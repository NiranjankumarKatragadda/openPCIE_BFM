# SPDX-FileCopyrightText: 2026 NK Verif Labs
# SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
#
# SPDX-License-Identifier: BSD-3-Clause

import struct
import zlib

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import Lock, RisingEdge, Timer
from cocotb.utils import get_sim_time
from cocotbext.pcie.core import RootComplex
from cocotbext.pcie.core.dllp import Dllp, DllpType, FcType, crc16
from cocotbext.pcie.core.tlp import Tlp, TlpType
from cocotbext.pcie.core.utils import PcieId

K_SDP = 0x5C
K_STP = 0xFB
K_END = 0xFD
K_EDB = 0xFE
LTSSM_L0 = 10

FC_INIT1_TYPES = (DllpType.INIT_FC1_P, DllpType.INIT_FC1_NP, DllpType.INIT_FC1_CPL)
FC_INIT2_TYPES = (DllpType.INIT_FC2_P, DllpType.INIT_FC2_NP, DllpType.INIT_FC2_CPL)
FC_UPDATE_TYPES = (DllpType.UPDATE_FC_P, DllpType.UPDATE_FC_NP, DllpType.UPDATE_FC_CPL)
FC_TYPE_ORDER = (FcType.P, FcType.NP, FcType.CPL)


def _calc_lcrc(seq, tlp_bytes):
    frame = struct.pack(">H", seq & 0xFFF) + tlp_bytes
    return zlib.crc32(frame) & 0xFFFFFFFF


def _pack_tlp_wire(seq, tlp_bytes, bad_lcrc=False):
    lcrc = _calc_lcrc(seq, tlp_bytes)
    if bad_lcrc:
        lcrc ^= 0x1
    frame = bytes([K_STP]) + struct.pack(">H", seq & 0xFFF) + tlp_bytes + struct.pack("<I", lcrc) + bytes([K_END])
    k_mask = (1 << 0) | (1 << (len(frame) - 1))
    return frame, k_mask


def _pack_dllp_wire(dllp_bytes_crc):
    frame = bytes([K_SDP]) + dllp_bytes_crc + bytes([K_END])
    k_mask = (1 << 0) | (1 << (len(frame) - 1))
    return frame, k_mask


class SideChecker:
    """Checks 3.sw/a7rc/README.md DL.* and FC.* rules for one transmitter."""

    def __init__(self, name, expect_cpl_inf=False, mps_bytes=256):
        self.name = name
        self.expect_cpl_inf = expect_cpl_inf
        self.mps_credits = mps_bytes // 16
        self.violations = []
        self.checks = {}

        # DL state
        self.next_seq = 0
        self.sent_tlps = {}
        self.unacked_seqs = []
        self.acked_seqs = set()
        self.replaying = False
        self.replay_idx = 0
        self.expect_replay_after_nak = False
        self.expect_replay_after_timeout = False
        self.last_ack_seq = None
        self.ack_lat_limit_ns = 1700.0

        # Partner's TX tracking (for checking our Ack/Nak/FC return)
        self.partner_unacked = {}
        self.partner_acked = set()
        self.partner_consumed_hdr = {FcType.P: 0, FcType.NP: 0, FcType.CPL: 0}
        self.partner_consumed_data = {FcType.P: 0, FcType.NP: 0, FcType.CPL: 0}

        # FC state
        self.fc_stage = "INIT1"
        self.init1_seen = {}
        self.init2_seen = {}
        self.last_fc_limit = {}
        self.last_fc_time_ns = {}
        self.fc_init_done = False

    def _hit(self, rule):
        self.checks[rule] = self.checks.get(rule, 0) + 1

    def _fail(self, rule, msg):
        self._hit(rule)
        self.violations.append(f"[{self.name}] {rule}: {msg}")

    def check_dllp(self, raw_6b, now_ns):
        self._hit("DL.DLLP-CRC")
        if len(raw_6b) != 6 or crc16(raw_6b) != 0x556F:
            self._fail("DL.DLLP-CRC", f"bad DLLP CRC raw={raw_6b.hex()}")
            return None

        dllp = Dllp.unpack(raw_6b[:4])
        self._hit("DL.DLLP-TYPE")
        valid_types = (
            DllpType.ACK,
            DllpType.NAK,
            *FC_INIT1_TYPES,
            *FC_INIT2_TYPES,
            *FC_UPDATE_TYPES,
        )
        if dllp.type not in valid_types or getattr(dllp, "vc", 0) != 0:
            self._fail("DL.DLLP-TYPE", f"invalid type={dllp.type} vc={getattr(dllp, 'vc', 0)}")
            return dllp

        self._hit("DL.DLLP-RSVD")
        if dllp.type in (DllpType.ACK, DllpType.NAK):
            rsvd = int.from_bytes(raw_6b[1:3], "big") & 0xFFF0
            if raw_6b[1] != 0 or (raw_6b[2] & 0xF0) != 0:
                self._fail("DL.DLLP-RSVD", f"non-zero reserved bits in Ack/Nak: {raw_6b[:4].hex()}")
            self._check_ack_nak(dllp, now_ns)
        else:
            self._check_fc_dllp(dllp, now_ns)
        return dllp

    def _check_ack_nak(self, dllp, now_ns):
        seq = dllp.seq
        self._hit("DL.ACK-SEQ")
        if seq not in self.partner_unacked and seq not in self.partner_acked:
            self._fail("DL.ACK-SEQ", f"Ack/Nak for unsent seq={seq}")
            return

        if dllp.type == DllpType.NAK:
            self._hit("DL.NAK")
            if not self.allow_nak:
                self._fail("DL.NAK", f"unexpected Nak seq={seq}")

        if dllp.type == DllpType.ACK:
            newly_acked = [s for s in list(self.partner_unacked.keys()) if ((seq - s) & 0xFFF) < 2048]
            for s in newly_acked:
                t_sent = self.partner_unacked.pop(s)
                self.partner_acked.add(s)
                self._hit("DL.ACK-LAT")
                if (now_ns - t_sent) > self.ack_lat_limit_ns:
                    self._fail("DL.ACK-LAT", f"seq={s} acked in {now_ns - t_sent:.1f} ns > {self.ack_lat_limit_ns} ns")

    def _check_fc_dllp(self, dllp, now_ns):
        fc_t = dllp.get_fc_type()
        if dllp.type in FC_INIT1_TYPES:
            self._hit("FC.INIT-ORDER")
            if self.fc_stage not in ("INIT1", "INIT2"):
                self._fail("FC.INIT-ORDER", f"InitFC1 {fc_t} seen in stage {self.fc_stage}")
            if fc_t not in self.init1_seen:
                self.init1_seen[fc_t] = (dllp.hdr_fc, dllp.data_fc)
                self._hit("FC.INIT-MIN")
                if fc_t in (FcType.P, FcType.CPL) and dllp.data_fc != 0 and dllp.data_fc < self.mps_credits:
                    self._fail("FC.INIT-MIN", f"{fc_t} data_fc={dllp.data_fc} < MPS={self.mps_credits}")
                if fc_t == FcType.NP and dllp.hdr_fc != 0 and dllp.hdr_fc < 1:
                    self._fail("FC.INIT-MIN", f"NP hdr_fc={dllp.hdr_fc} < 1")
                if self.expect_cpl_inf and fc_t == FcType.CPL:
                    self._hit("FC.CPL-INF")
                    if dllp.hdr_fc != 0 or dllp.data_fc != 0:
                        self._fail("FC.CPL-INF", f"EP Cpl credits not infinite: hdr={dllp.hdr_fc} data={dllp.data_fc}")

        elif dllp.type in FC_INIT2_TYPES:
            self._hit("FC.INIT-ORDER")
            if self.fc_stage == "INIT1":
                self.fc_stage = "INIT2"
            if fc_t in self.init1_seen:
                self._hit("FC.INIT-SAME")
                if self.init1_seen[fc_t] != (dllp.hdr_fc, dllp.data_fc):
                    self._fail("FC.INIT-SAME", f"{fc_t} InitFC2 {(dllp.hdr_fc, dllp.data_fc)} != InitFC1 {self.init1_seen[fc_t]}")
            self.init2_seen[fc_t] = (dllp.hdr_fc, dllp.data_fc)
            self.last_fc_limit[fc_t] = (dllp.hdr_fc, dllp.data_fc)
            self.last_fc_time_ns[fc_t] = now_ns
            if len(self.init2_seen) == 3:
                self.fc_init_done = True

        elif dllp.type in FC_UPDATE_TYPES:
            self._hit("FC.INIT-ORDER")
            if not self.fc_init_done:
                self._fail("FC.TLP-EARLY", f"UpdateFC {fc_t} before FC_INIT2 completed")
            self.fc_stage = "ACTIVE"
            init_pair = self.init1_seen.get(fc_t, (0, 0))
            if init_pair == (0, 0):
                self._hit("FC.INFINITE")
                if dllp.hdr_fc != 0 or dllp.data_fc != 0:
                    self._fail("FC.INFINITE", f"UpdateFC {fc_t} infinite type non-zero: {(dllp.hdr_fc, dllp.data_fc)}")
            else:
                prev_h, prev_d = self.last_fc_limit.get(fc_t, init_pair)
                self._hit("FC.FORWARD")
                dh = (dllp.hdr_fc - prev_h) & 0xFF
                dd = (dllp.data_fc - prev_d) & 0xFFF
                if dh > 127 or dd > 2047:
                    self._fail("FC.FORWARD", f"UpdateFC {fc_t} moved backward: {(prev_h, prev_d)} -> {(dllp.hdr_fc, dllp.data_fc)}")
                elif dh > 0 or dd > 0:
                    self._hit("FC.RETURN")
                self._hit("FC.RANGE")
                ah = (dllp.hdr_fc - self.partner_consumed_hdr[fc_t]) & 0xFF
                ad = (dllp.data_fc - self.partner_consumed_data[fc_t]) & 0xFFF
                if ah > 127 or ad > 2047:
                    self._fail("FC.RANGE", f"UpdateFC {fc_t} ahead out of range: ah={ah} ad={ad}")
                self._hit("FC.UPDATE-PERIOD")
                prev_t = self.last_fc_time_ns.get(fc_t, now_ns)
                if (now_ns - prev_t) > 45000.0:
                    self._fail("FC.UPDATE-PERIOD", f"UpdateFC {fc_t} gap {now_ns - prev_t:.1f} ns > 45000 ns")
                self.last_fc_limit[fc_t] = (dllp.hdr_fc, dllp.data_fc)
                self.last_fc_time_ns[fc_t] = now_ns

    def check_tlp(self, seq, tlp_bytes, lcrc_wire, now_ns, partner_checker):
        self._hit("FC.TLP-EARLY")
        if not self.fc_init_done:
            self._fail("FC.TLP-EARLY", f"TLP seq={seq} sent before FC_INIT2 done")

        self._hit("DL.LCRC")
        calc = _calc_lcrc(seq, tlp_bytes)
        if calc != lcrc_wire:
            self._fail("DL.LCRC", f"seq={seq} calc=0x{calc:08x} != wire=0x{lcrc_wire:08x}")

        tlp = Tlp.unpack(tlp_bytes)
        if seq in self.sent_tlps:
            self._hit("DL.REPLAY")
            if not self.expect_replay_after_nak and not self.expect_replay_after_timeout:
                self._fail("DL.REPLAY", f"unexpected replay of seq={seq}")
            self._hit("DL.REPLAY-ORDER")
            if self.unacked_seqs:
                if self.replay_idx >= len(self.unacked_seqs):
                    self.replay_idx = 0
                if seq != self.unacked_seqs[self.replay_idx]:
                    self._fail("DL.REPLAY-ORDER", f"replayed seq={seq}, expected {self.unacked_seqs[self.replay_idx]}")
            self.replay_idx += 1
            if self.replay_idx >= len(self.unacked_seqs):
                self.expect_replay_after_nak = False
                self.expect_replay_after_timeout = False
        else:
            self._hit("DL.SEQ")
            if seq != self.next_seq:
                self._fail("DL.SEQ", f"got seq={seq}, expected {self.next_seq}")
            self.next_seq = (self.next_seq + 1) & 0xFFF
            self.sent_tlps[seq] = tlp_bytes
            self.unacked_seqs.append(seq)
            fc_t = tlp.get_fc_type()
            dc = tlp.get_data_credits()
            partner_checker.partner_consumed_hdr[fc_t] += 1
            partner_checker.partner_consumed_data[fc_t] += dc

        if seq not in partner_checker.partner_unacked and seq not in partner_checker.partner_acked:
            partner_checker.partner_unacked[seq] = now_ns

    allow_nak = False


class DllMacBridge:
    """Bridges cocotbext-pcie RootComplex Port to openCologne-PCIE dll_top mac_if."""

    def __init__(self, dut, rp, rc_checker, ep_checker):
        self.dut = dut
        self.rp = rp
        self.rc_checker = rc_checker
        self.ep_checker = ep_checker
        self._rx_lock = Lock()
        self.rc_replay_buf = []
        self.rc_ackd_seq = 0xFFF
        self.rc_replay_timer_task = None
        self.rc_replay_timeout_ns = 30000.0
        self.drop_next_rc_tlp = False
        self.drop_next_ep_tlp = False
        self.corrupt_next_rc_lcrc = False
        self.last_rc_tlp = None
        self.last_ep_tlp = None

    def _start_rc_replay_timer(self):
        if self.rc_replay_timer_task is not None and not self.rc_replay_timer_task.done():
            return
        self.rc_replay_timer_task = cocotb.start_soon(self._run_rc_replay_timer())

    def _stop_rc_replay_timer(self):
        if self.rc_replay_timer_task is not None:
            self.rc_replay_timer_task.kill()
            self.rc_replay_timer_task = None

    async def _run_rc_replay_timer(self):
        await Timer(self.rc_replay_timeout_ns, "ns")
        if self.rc_replay_buf:
            self.rc_checker.expect_replay_after_timeout = True
            self.rc_checker.replay_idx = 0
            for seq, tlp_bytes in list(self.rc_replay_buf):
                if not any(s == seq for s, _ in self.rc_replay_buf):
                    continue
                frame, k_mask = _pack_tlp_wire(seq, tlp_bytes)
                self.rc_checker.check_tlp(seq, tlp_bytes, _calc_lcrc(seq, tlp_bytes), get_sim_time("ns"), self.ep_checker)
                await self._send_wire_to_dut(frame, k_mask)

    async def ext_recv(self, pkt):
        now_ns = get_sim_time("ns")
        if isinstance(pkt, Dllp):
            raw_6b = pkt.pack_crc()
            self.rc_checker.check_dllp(raw_6b, now_ns)
            if pkt.type in (DllpType.ACK, DllpType.NAK):
                while self.ep_checker.unacked_seqs and ((pkt.seq - self.ep_checker.unacked_seqs[0]) & 0xFFF) < 2048:
                    acked = self.ep_checker.unacked_seqs.pop(0)
                    self.ep_checker.acked_seqs.add(acked)
                    if self.ep_checker.replay_idx > 0:
                        self.ep_checker.replay_idx -= 1
            frame, k_mask = _pack_dllp_wire(raw_6b)
            await self._send_wire_to_dut(frame, k_mask)
            return

        tlp_bytes = pkt.pack()
        seq = pkt.seq
        self.rc_replay_buf.append((seq, tlp_bytes))
        self._start_rc_replay_timer()

        self.rc_checker.check_tlp(seq, tlp_bytes, _calc_lcrc(seq, tlp_bytes), now_ns, self.ep_checker)

        if self.drop_next_rc_tlp:
            self.drop_next_rc_tlp = False
            return

        bad_lcrc = False
        if self.corrupt_next_rc_lcrc:
            self.corrupt_next_rc_lcrc = False
            bad_lcrc = True
            self.ep_checker.allow_nak = True

        frame, k_mask = _pack_tlp_wire(seq, tlp_bytes, bad_lcrc=bad_lcrc)
        if not bad_lcrc:
            self.last_rc_tlp = (seq, tlp_bytes, frame, k_mask)
        await self._send_wire_to_dut(frame, k_mask)

    async def _send_wire_to_dut(self, frame, k_mask):
        async with self._rx_lock:
            n_words = (len(frame) + 7) // 8
            for w in range(n_words):
                data_val = 0
                k_val = 0
                for b in range(8):
                    idx = 8 * w + b
                    if idx < len(frame):
                        data_val |= frame[idx] << (8 * b)
                        if (k_mask >> idx) & 1:
                            k_val |= 1 << b
                self.dut.mac_rx_data_i.value = data_val
                self.dut.mac_rx_kcode_i.value = k_val
                await RisingEdge(self.dut.clk)
            self.dut.mac_rx_data_i.value = 0
            self.dut.mac_rx_kcode_i.value = 0

    async def _handle_rc_ack_nak(self, dllp, now_ns):
        seq = dllp.seq
        while self.rc_replay_buf and ((seq - self.rc_replay_buf[0][0]) & 0xFFF) < 2048:
            acked_seq, _ = self.rc_replay_buf.pop(0)
            if acked_seq in self.rc_checker.unacked_seqs:
                idx = self.rc_checker.unacked_seqs.index(acked_seq)
                self.rc_checker.unacked_seqs.pop(idx)
                if idx < self.rc_checker.replay_idx:
                    self.rc_checker.replay_idx -= 1
            self.rc_checker.acked_seqs.add(acked_seq)
        if not self.rc_replay_buf:
            self._stop_rc_replay_timer()
        else:
            self._stop_rc_replay_timer()
            self._start_rc_replay_timer()

        if dllp.type == DllpType.NAK:
            self.rc_checker.expect_replay_after_nak = True
            self.rc_checker.replay_idx = 0
            for rseq, rbytes in list(self.rc_replay_buf):
                frame, k_mask = _pack_tlp_wire(rseq, rbytes)
                self.rc_checker.check_tlp(rseq, rbytes, _calc_lcrc(rseq, rbytes), now_ns, self.ep_checker)
                await self._send_wire_to_dut(frame, k_mask)

    async def run_dut_mac_tx_monitor(self):
        in_pkt = None
        buf = bytearray()
        while True:
            await RisingEdge(self.dut.clk)
            data = int(self.dut.mac_tx_data_o.value)
            kcode = int(self.dut.mac_tx_kcode_o.value)
            now_ns = get_sim_time("ns")
            for b in range(8):
                sym = (data >> (8 * b)) & 0xFF
                is_k = (kcode >> b) & 1
                if in_pkt is None:
                    if is_k and sym == K_SDP:
                        in_pkt = "DLLP"
                        buf = bytearray()
                    elif is_k and sym == K_STP:
                        in_pkt = "TLP"
                        buf = bytearray()
                else:
                    if is_k and sym in (K_END, K_EDB):
                        if in_pkt == "DLLP":
                            dllp = self.ep_checker.check_dllp(bytes(buf), now_ns)
                            if dllp is not None:
                                if dllp.type in (DllpType.ACK, DllpType.NAK):
                                    await self._handle_rc_ack_nak(dllp, now_ns)
                                if dllp.type != DllpType.NAK:
                                    await self.rp.downstream_port.ext_recv(dllp)
                        elif in_pkt == "TLP" and sym == K_END:
                            seq = struct.unpack(">H", bytes(buf[:2]))[0] & 0xFFF
                            tlp_bytes = bytes(buf[2:-4])
                            lcrc_wire = struct.unpack("<I", bytes(buf[-4:]))[0]
                            self.ep_checker.check_tlp(seq, tlp_bytes, lcrc_wire, now_ns, self.rc_checker)
                            if self.drop_next_ep_tlp:
                                self.drop_next_ep_tlp = False
                            else:
                                tlp = Tlp.unpack(tlp_bytes)
                                tlp.seq = seq
                                self.last_ep_tlp = tlp
                                await self.rp.downstream_port.ext_recv(tlp)
                        in_pkt = None
                    else:
                        buf.append(sym)


async def trn_bar0_responder(dut, mem, dev_id):
    buf = bytearray()
    while True:
        await RisingEdge(dut.clk)
        if int(dut.trn_rsrc_rdy_o.value) and int(dut.trn_rdst_rdy_i.value):
            if int(dut.trn_rsof_o.value):
                buf = bytearray()
            val = int(dut.trn_rd_o.value)
            dw_hi = (val >> 32) & 0xFFFFFFFF
            dw_lo = val & 0xFFFFFFFF
            buf.extend(dw_hi.to_bytes(4, "big"))
            eof = int(dut.trn_reof_o.value)
            rem = int(dut.trn_rrem_o.value)
            if not eof or rem:
                buf.extend(dw_lo.to_bytes(4, "big"))
            if eof:
                tlp = Tlp.unpack(bytes(buf))
                offset = tlp.address & 0xFFFF
                if tlp.fmt_type == TlpType.MEM_WRITE:
                    data = bytes(tlp.data)
                    mem[offset : offset + len(data)] = data
                elif tlp.fmt_type == TlpType.MEM_READ:
                    nbytes = tlp.length * 4
                    sent = 0
                    while sent < nbytes:
                        chunk = min(64, nbytes - sent)
                        payload = bytes(mem[offset + sent : offset + sent + chunk])
                        cpl = Tlp.create_completion_data_for_tlp(tlp, dev_id)
                        cpl.set_data(payload)
                        cpl.byte_count = nbytes - sent
                        cpl.lower_address = (tlp.address + sent) & 0x7F
                        cpl_raw = cpl.pack()
                        dws = [int.from_bytes(cpl_raw[4 * k : 4 * k + 4], "big") for k in range(len(cpl_raw) // 4)]
                        n_beats = (len(dws) + 1) // 2
                        for i in range(n_beats):
                            hi = dws[2 * i]
                            lo = dws[2 * i + 1] if (2 * i + 1) < len(dws) else 0
                            dut.trn_td_i.value = (hi << 32) | lo
                            dut.trn_tsof_i.value = 1 if i == 0 else 0
                            dut.trn_teof_i.value = 1 if i == n_beats - 1 else 0
                            dut.trn_tsrc_rdy_i.value = 1
                            await RisingEdge(dut.clk)
                            while not int(dut.trn_tdst_rdy_o.value):
                                await RisingEdge(dut.clk)
                        dut.trn_tsrc_rdy_i.value = 0
                        dut.trn_tsof_i.value = 0
                        dut.trn_teof_i.value = 0
                        sent += chunk


async def _init_dll_dut(dut):
    cocotb.start_soon(Clock(dut.clk, 32, unit="ns").start())
    dut.rst_n.value = 0
    dut.link_up_i.value = 0
    dut.ltssm_state_i.value = 0
    dut.skp_due_i.value = 0
    dut.mac_rx_data_i.value = 0
    dut.mac_rx_kcode_i.value = 0
    dut.mac_rx_err_i.value = 0
    dut.trn_td_i.value = 0
    dut.trn_tsof_i.value = 0
    dut.trn_teof_i.value = 0
    dut.trn_tsrc_rdy_i.value = 0
    dut.trn_rdst_rdy_i.value = 1

    for _ in range(4):
        await RisingEdge(dut.clk)

    dut.rst_n.value = 1
    dut.link_up_i.value = 1
    dut.ltssm_state_i.value = LTSSM_L0

    bar_mem = bytearray(65536)
    cocotb.start_soon(trn_bar0_responder(dut, bar_mem, PcieId(1, 0, 0)))

    rc_checker = SideChecker("cocotbext-pcie-RC", expect_cpl_inf=False)
    ep_checker = SideChecker("openCologne-EP", expect_cpl_inf=True)

    rc = RootComplex()
    rc.max_payload_size = 1
    rp = rc.make_port()
    bridge = DllMacBridge(dut, rp, rc_checker, ep_checker)
    rp.downstream_port.handle_tx = bridge.ext_recv
    cocotb.start_soon(bridge.run_dut_mac_tx_monitor())

    n_cyc = 0
    while int(dut.trn_lnk_up_o.value) != 1 or not (rc_checker.fc_init_done and ep_checker.fc_init_done):
        await RisingEdge(dut.clk)
        n_cyc += 1
        if n_cyc in (10, 100, 1000, 10000):
            cocotb.log.info("wait cyc=%d t=%.1f trn_lnk_up=%d dl_state=%d rc_fc=%s ep_fc=%s",
                            n_cyc, get_sim_time("ns"), int(dut.trn_lnk_up_o.value), int(dut.dl_state_o.value),
                            rc_checker.fc_stage, ep_checker.fc_stage)
    cocotb.log.info("INIT DONE at cyc=%d t=%.1f trn_lnk_up=%d dl_state=%d rc_fc=%s ep_fc=%s",
                    n_cyc, get_sim_time("ns"), int(dut.trn_lnk_up_o.value), int(dut.dl_state_o.value),
                    rc_checker.fc_stage, ep_checker.fc_stage)

    return rc, bridge, rc_checker, ep_checker


@cocotb.test()
async def test_dll_fc_rules_both_models(dut):
    rc, bridge, rc_chk, ep_chk = await _init_dll_dut(dut)
    await rc.enumerate()
    ep = rc.find_device((1, 0, 0))
    if ep is None:
        cocotb.log.error("RC checks=%s violations=%s", rc_chk.checks, rc_chk.violations[:10])
        cocotb.log.error("EP checks=%s violations=%s", ep_chk.checks, ep_chk.violations[:10])
    assert ep is not None, "Endpoint not discovered"
    await rc.config_write(ep.pcie_id, 0x04, b"\x06\x00\x00\x00")
    bar0 = ep.bar[0] & ~0xF
    assert bar0 != 0, "BAR0 not assigned"

    for dws in (1, 2, 16, 64):
        pat = bytes(((dws + i) & 0xFF) for i in range(dws * 4))
        await rc.mem_write(bar0 + 0x100, pat)
        rd = await rc.mem_read(bar0 + 0x100, dws * 4)
        assert rd == pat, f"BAR0 mismatch at {dws} DW"

    # Wait 35 us to exercise periodic UpdateFC (30 us) and settle all Acks
    await Timer(35, "us")

    assert not rc_chk.violations, "RC DLL/FC violations:\n" + "\n".join(rc_chk.violations)
    assert not ep_chk.violations, "EP DLL/FC violations:\n" + "\n".join(ep_chk.violations)
    cocotb.log.info("RC checks: %s", rc_chk.checks)
    cocotb.log.info("EP checks: %s", ep_chk.checks)


@cocotb.test()
async def test_dll_replay_nak_and_duplicate_both_models(dut):
    rc, bridge, rc_chk, ep_chk = await _init_dll_dut(dut)
    await rc.enumerate()
    ep = rc.find_device((1, 0, 0))
    assert ep is not None, "Endpoint not discovered"
    await rc.config_write(ep.pcie_id, 0x04, b"\x06\x00\x00\x00")
    bar0 = ep.bar[0] & ~0xF

    # 1. Corrupt LCRC on RC->EP TLP -> openCologne-EP sends NAK -> RC replays
    pat1 = bytes(((0xA0 + i) & 0xFF) for i in range(64))
    bridge.corrupt_next_rc_lcrc = True
    await rc.mem_write(bar0 + 0x200, pat1)
    rd1 = await rc.mem_read(bar0 + 0x200, 64)
    assert rd1 == pat1, "BAR0 mismatch after LCRC-triggered NAK/replay"
    assert ep_chk.checks.get("DL.NAK", 0) >= 1, "Expected EP to send NAK on bad LCRC"
    assert rc_chk.checks.get("DL.REPLAY", 0) >= 1, "Expected RC to replay after NAK"

    # 2. Drop RC->EP TLP -> RC replay timer fires -> RC replays
    pat2 = bytes(((0x50 + i) & 0xFF) for i in range(64))
    bridge.drop_next_rc_tlp = True
    await rc.mem_write(bar0 + 0x300, pat2)
    rd2 = await rc.mem_read(bar0 + 0x300, 64)
    assert rd2 == pat2, "BAR0 mismatch after replay-timer replay"
    assert rc_chk.checks.get("DL.REPLAY", 0) >= 2, "Expected RC replay on timeout"

    # 3. Drop 1st completion of 128B read -> cocotbext-pcie sends NAK -> openCologne-EP replays
    pat3 = bytes(((0x20 + i) & 0xFF) for i in range(128))
    await rc.mem_write(bar0 + 0x400, pat3)
    rc_chk.allow_nak = True
    ep_chk.expect_replay_after_nak = True
    ep_chk.replay_idx = 0
    bridge.drop_next_ep_tlp = True
    rd3 = await rc.mem_read(bar0 + 0x400, 128)
    assert rd3 == pat3, "BAR0 mismatch after EP->RC NAK/replay"
    assert rc_chk.checks.get("DL.NAK", 0) >= 1, "Expected cocotbext-pcie RC to send NAK"
    assert ep_chk.checks.get("DL.REPLAY", 0) >= 1, "Expected openCologne-EP to replay after NAK"

    # 4. Duplicate already-acked TLP to both sides -> Acked without error
    await Timer(5, "us")
    acks_ep_before = ep_chk.checks.get("DL.ACK-SEQ", 0)
    acks_rc_before = rc_chk.checks.get("DL.ACK-SEQ", 0)
    assert bridge.last_rc_tlp is not None and bridge.last_ep_tlp is not None
    _, _, dup_frame, dup_k = bridge.last_rc_tlp
    await bridge._send_wire_to_dut(dup_frame, dup_k)
    await bridge.rp.downstream_port.ext_recv(bridge.last_ep_tlp)
    await Timer(5, "us")
    assert ep_chk.checks.get("DL.ACK-SEQ", 0) > acks_ep_before, "EP did not Ack duplicate TLP"
    assert rc_chk.checks.get("DL.ACK-SEQ", 0) > acks_rc_before, "RC did not Ack duplicate TLP"

    assert not rc_chk.violations, "RC DLL/FC violations:\n" + "\n".join(rc_chk.violations)
    assert not ep_chk.violations, "EP DLL/FC violations:\n" + "\n".join(ep_chk.violations)
    cocotb.log.info("Replay/NAK/Dup RC checks: %s", rc_chk.checks)
    cocotb.log.info("Replay/NAK/Dup EP checks: %s", ep_chk.checks)
