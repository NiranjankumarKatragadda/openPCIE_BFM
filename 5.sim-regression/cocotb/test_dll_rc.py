# SPDX-FileCopyrightText: 2026 NK Verif Labs
# SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
#
# SPDX-License-Identifier: BSD-3-Clause

import struct
import zlib

import cocotb
from cocotb.clock import Clock
from cocotb.queue import Queue
from cocotb.triggers import Event, First, Lock, RisingEdge, Timer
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

EP_NORMAL_RULES = (
    "DL.DLLP-CRC",
    "DL.DLLP-TYPE",
    "DL.DLLP-RSVD",
    "DL.LCRC",
    "DL.SEQ",
    "DL.ACK-SEQ",
    "DL.ACK-LAT",
    "FC.INIT-ORDER",
    "FC.INIT-MIN",
    "FC.INIT-SAME",
    "FC.INFINITE",
    "FC.FORWARD",
    "FC.RANGE",
    "FC.UPDATE-PERIOD",
    "FC.TLP-EARLY",
    "FC.CPL-INF",
    "FC.EP-CREDITS",
    "FC.RETURN",
)

RC_NORMAL_RULES = (
    "DL.DLLP-TYPE",
    "DL.DLLP-RSVD",
    "DL.SEQ",
    "DL.ACK-SEQ",
    "DL.ACK-LAT",
    "FC.INIT-ORDER",
    "FC.INIT-MIN",
    "FC.INIT-SAME",
    "FC.FORWARD",
    "FC.RANGE",
    "FC.UPDATE-PERIOD",
    "FC.TLP-EARLY",
    "FC.RETURN",
)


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
        self.replay_idx = 0
        self.expect_replay_after_nak = False
        self.expect_replay_after_timeout = False
        self.last_ack_seq = None
        # PCIe 2.1 Table 3-7 Ack/Nak Latency Timer for x1, MPS=256B:
        # ~377 symbol times * 4 ns/sym (2.5 GT/s) = ~1508 ns, plus margin -> 1700 ns
        self.ack_lat_limit_ns = 1700.0
        self.allow_nak = False
        self.expect_bad_tlp_seq = None
        self.pending_dup_checks = []

        # Partner's TX tracking (for checking our Ack/Nak/FC return)
        self.partner_next_seq = 0
        self.partner_unacked = {}
        self.partner_acked = set()
        self.partner_consumed_hdr = {FcType.P: 0, FcType.NP: 0, FcType.CPL: 0}
        self.partner_consumed_data = {FcType.P: 0, FcType.NP: 0, FcType.CPL: 0}

        # FC state
        self.fc_stage = "INIT1"
        self.init1_seen = {}
        self.init1_order = []
        self.init2_seen = {}
        self.init2_order = []
        self.initial_fc_limit = {}
        self.last_fc_limit = {}
        self.last_fc_time_ns = {}
        self.fc_init_done = False

    def _hit(self, rule):
        self.checks[rule] = self.checks.get(rule, 0) + 1

    def _fail(self, rule, msg):
        self._hit(rule)
        self.violations.append(f"[{self.name}] {rule}: {msg}")

    def mark_delivered(self, seq, now_ns):
        if seq not in self.partner_unacked and seq not in self.partner_acked:
            self.partner_unacked[seq] = now_ns

    def expect_duplicate(self, dup_seq, now_ns):
        self.pending_dup_checks.append((dup_seq, now_ns))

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
            if raw_6b[1] != 0 or (raw_6b[2] & 0xF0) != 0:
                self._fail("DL.DLLP-RSVD", f"non-zero reserved bits in Ack/Nak: {raw_6b[:4].hex()}")
            self._check_ack_nak(dllp, now_ns)
        else:
            # TODO: check FC DLLP reserved bits (byte 1 [7:6], byte 2 [5:4])
            self._check_fc_dllp(dllp, now_ns)
        return dllp

    def _check_ack_nak(self, dllp, now_ns):
        seq = dllp.seq
        self._hit("DL.ACK-SEQ")
        empty_rx = (not self.partner_unacked and not self.partner_acked and seq == ((self.partner_next_seq - 1) & 0xFFF))
        if seq not in self.partner_unacked and seq not in self.partner_acked and not empty_rx:
            self._fail("DL.ACK-SEQ", f"Ack/Nak for unsent seq={seq}")
            return

        if self.last_ack_seq is not None and ((seq - self.last_ack_seq) & 0xFFF) >= 2048:
            self._fail("DL.ACK-SEQ", f"{dllp.type.name} seq={seq} older than last_ack_seq={self.last_ack_seq}")

        if dllp.type == DllpType.NAK:
            self._hit("DL.NAK")
            if not self.allow_nak:
                self._fail("DL.NAK", f"unexpected Nak seq={seq}")
            else:
                self.allow_nak = False
            if self.expect_bad_tlp_seq is not None:
                self._hit("DL.BAD-TLP")
                exp_nak = (self.expect_bad_tlp_seq - 1) & 0xFFF
                if seq != exp_nak:
                    self._fail("DL.BAD-TLP", f"Nak seq={seq} != last good seq={exp_nak} for bad TLP seq={self.expect_bad_tlp_seq}")
                self.expect_bad_tlp_seq = None

        if dllp.type == DllpType.ACK:
            self.last_ack_seq = seq

            remaining_dups = []
            for dup_seq, t_dup_ns in self.pending_dup_checks:
                if ((seq - dup_seq) & 0xFFF) < 2048:
                    self._hit("DL.DUPLICATE")
                    if (now_ns - t_dup_ns) > self.ack_lat_limit_ns:
                        self._fail("DL.DUPLICATE", f"duplicate seq={dup_seq} acked in {now_ns - t_dup_ns:.1f} ns > {self.ack_lat_limit_ns} ns")
                else:
                    remaining_dups.append((dup_seq, t_dup_ns))
            self.pending_dup_checks = remaining_dups

            newly_acked = [s for s in list(self.partner_unacked.keys()) if ((seq - s) & 0xFFF) < 2048]
            for s in newly_acked:
                t_sent = self.partner_unacked.pop(s)
                self.partner_acked.add(s)
                self._hit("DL.ACK-LAT")
                if (now_ns - t_sent) > self.ack_lat_limit_ns:
                    self._fail("DL.ACK-LAT", f"seq={s} acked in {now_ns - t_sent:.1f} ns > {self.ack_lat_limit_ns} ns")

    def _check_fc_dllp(self, dllp, now_ns):
        fc_t = dllp.get_fc_type()
        # TODO: check InitFC1/InitFC2 order beyond the first set
        if dllp.type in FC_INIT1_TYPES:
            if self.fc_stage not in ("INIT1", "INIT2"):
                self._fail("FC.INIT-ORDER", f"InitFC1 {fc_t} seen in stage {self.fc_stage}")
            if fc_t not in self.init1_seen:
                self._hit("FC.INIT-ORDER")
                self.init1_order.append(fc_t)
                expected_t = FC_TYPE_ORDER[len(self.init1_order) - 1]
                if fc_t != expected_t:
                    self._fail("FC.INIT-ORDER", f"InitFC1 order={self.init1_order}, expected {expected_t}")
                self.init1_seen[fc_t] = (dllp.hdr_fc, dllp.data_fc)
                if (dllp.hdr_fc, dllp.data_fc) == (0, 0):
                    self._hit("FC.INFINITE")
                self._hit("FC.INIT-MIN")
                if fc_t in (FcType.P, FcType.CPL) and dllp.data_fc != 0 and dllp.data_fc < self.mps_credits:
                    self._fail("FC.INIT-MIN", f"{fc_t} data_fc={dllp.data_fc} < MPS={self.mps_credits}")
                if fc_t == FcType.NP and dllp.hdr_fc == 0 and dllp.data_fc != 0:
                    self._fail("FC.INIT-MIN", f"NP hdr_fc=0 with non-zero data_fc={dllp.data_fc}")
                if self.expect_cpl_inf and fc_t == FcType.CPL:
                    self._hit("FC.CPL-INF")
                    if dllp.hdr_fc != 0 or dllp.data_fc != 0:
                        self._fail("FC.CPL-INF", f"EP Cpl credits not infinite: hdr={dllp.hdr_fc} data={dllp.data_fc}")

        elif dllp.type in FC_INIT2_TYPES:
            if self.fc_stage == "INIT1":
                self.fc_stage = "INIT2"
            if fc_t not in self.init2_seen:
                self._hit("FC.INIT-ORDER")
                self.init2_order.append(fc_t)
                if self.expect_cpl_inf:
                    expected_t = FC_TYPE_ORDER[len(self.init2_order) - 1]
                elif len(self.init2_order) == 1:
                    expected_t = fc_t
                else:
                    prev_idx = FC_TYPE_ORDER.index(self.init2_order[-2])
                    expected_t = FC_TYPE_ORDER[(prev_idx + 1) % 3]
                if fc_t != expected_t:
                    self._fail("FC.INIT-ORDER", f"InitFC2 order={self.init2_order}, expected {expected_t}")
            if fc_t in self.init1_seen:
                self._hit("FC.INIT-SAME")
                if self.init1_seen[fc_t] != (dllp.hdr_fc, dllp.data_fc):
                    self._fail("FC.INIT-SAME", f"{fc_t} InitFC2 {(dllp.hdr_fc, dllp.data_fc)} != InitFC1 {self.init1_seen[fc_t]}")
            self.init2_seen[fc_t] = (dllp.hdr_fc, dllp.data_fc)
            self.initial_fc_limit[fc_t] = (dllp.hdr_fc, dllp.data_fc)
            self.last_fc_limit[fc_t] = (dllp.hdr_fc, dllp.data_fc)
            self.last_fc_time_ns[fc_t] = now_ns
            if len(self.init2_seen) == 3:
                self.fc_init_done = True

        elif dllp.type in FC_UPDATE_TYPES:
            if not self.fc_init_done:
                self._fail("FC.INIT-ORDER", f"UpdateFC {fc_t} before FC_INIT2 completed")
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

    def check_tlp(self, seq, tlp_bytes, lcrc_wire, now_ns, partner_checker, delivered=True):
        self._hit("FC.TLP-EARLY")
        if not (self.fc_init_done or partner_checker.fc_init_done):
            if self.expect_cpl_inf:
                self._fail("FC.TLP-EARLY", f"TLP seq={seq} sent before own or partner FC_INIT2 done (self={self.fc_init_done}, partner={partner_checker.fc_init_done})")

        self._hit("DL.LCRC")
        calc = _calc_lcrc(seq, tlp_bytes)
        if calc != lcrc_wire:
            self._fail("DL.LCRC", f"seq={seq} calc=0x{calc:08x} != wire=0x{lcrc_wire:08x}")

        tlp = Tlp.unpack(tlp_bytes)
        if seq in self.sent_tlps:
            self._hit("DL.REPLAY")
            if not self.expect_replay_after_nak and not self.expect_replay_after_timeout:
                self._fail("DL.REPLAY", f"unexpected replay of seq={seq}")
            if tlp_bytes != self.sent_tlps[seq]:
                self._fail("DL.REPLAY", f"replayed seq={seq} bytes differ from original")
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
            if self.expect_cpl_inf:
                init_pair = partner_checker.init1_seen.get(fc_t, (0, 0))
                if init_pair != (0, 0) and fc_t in partner_checker.last_fc_limit:
                    self._hit("FC.EP-CREDITS")
                    lim_h, lim_d = partner_checker.last_fc_limit[fc_t]
                    rem_h = (lim_h - partner_checker.partner_consumed_hdr[fc_t]) & 0xFF
                    rem_d = (lim_d - partner_checker.partner_consumed_data[fc_t]) & 0xFFF
                    if rem_h > 127 or rem_d > 2047:
                        self._fail(
                            "FC.EP-CREDITS",
                            f"EP {fc_t} exceeded RC credits: lim=({lim_h},{lim_d}) consumed=({partner_checker.partner_consumed_hdr[fc_t]},{partner_checker.partner_consumed_data[fc_t]})",
                        )

        if delivered:
            partner_checker.mark_delivered(seq, now_ns)

    def end_check(self, now_ns, required_rules):
        for seq, t_sent in self.partner_unacked.items():
            self._fail("DL.ACK-LAT", f"unacked seq={seq} sent at {t_sent:.1f} ns never acked by {now_ns:.1f} ns")

        for dup_seq, t_dup_ns in self.pending_dup_checks:
            self._fail("DL.DUPLICATE", f"duplicate seq={dup_seq} sent at {t_dup_ns:.1f} ns never acked by {now_ns:.1f} ns")

        for fc_t, init_pair in self.init1_seen.items():
            if init_pair != (0, 0) and self.fc_init_done:
                last_t = self.last_fc_time_ns.get(fc_t, now_ns)
                if (now_ns - last_t) > 45000.0:
                    self._fail("FC.UPDATE-PERIOD", f"UpdateFC {fc_t} stopped: idle {now_ns - last_t:.1f} ns > 45000 ns")
                if self.partner_consumed_hdr[fc_t] > 0:
                    init_h, init_d = self.initial_fc_limit.get(fc_t, init_pair)
                    last_h, last_d = self.last_fc_limit.get(fc_t, init_pair)
                    dh = (last_h - init_h) & 0xFF
                    dd = (last_d - init_d) & 0xFFF
                    exp_h = self.partner_consumed_hdr[fc_t] & 0xFF
                    exp_d = self.partner_consumed_data[fc_t] & 0xFFF
                    if dh != exp_h or dd != exp_d:
                        self._fail("FC.RETURN", f"{fc_t} returned hdr={dh} data={dd} != consumed hdr={exp_h} data={exp_d}")

        assert not self.violations, f"[{self.name}] DLL/FC violations:\n" + "\n".join(self.violations)
        for rule in required_rules:
            assert self.checks.get(rule, 0) >= 1, f"[{self.name}] required rule {rule} never fired (checks={self.checks})"


class DllMacBridge:
    """Bridges cocotbext-pcie RootComplex Port to openCologne-PCIE dll_top mac_if.

    Note: cocotbext-pcie lacks Nak replay, REPLAY_TIMER, and wire framing, so
    this bridge keeps a labelled RC-side replay/framing stub until forked.
    """

    def __init__(self, dut, rp, rc_checker, ep_checker):
        self.dut = dut
        self.rp = rp
        self.rc_checker = rc_checker
        self.ep_checker = ep_checker
        self._rx_lock = Lock()
        self._tx_queue = Queue()
        self.rc_replay_buf = []
        self.rc_replay_timer_task = None
        self.rc_timer_cancel = None
        self.rc_replay_timeout_ns = 30000.0
        self.drop_next_rc_tlp = False
        self.drop_next_ep_tlp = False
        self.corrupt_next_rc_lcrc = False
        self.last_rc_tlp = None
        self.last_ep_tlp = None

    def _start_rc_replay_timer(self):
        if self.rc_replay_timer_task is not None and not self.rc_replay_timer_task.done():
            return
        self.rc_timer_cancel = Event()
        self.rc_replay_timer_task = cocotb.start_soon(self._run_rc_replay_timer(self.rc_timer_cancel))

    def _stop_rc_replay_timer(self):
        if self.rc_timer_cancel is not None:
            self.rc_timer_cancel.set()
            self.rc_timer_cancel = None
        self.rc_replay_timer_task = None

    async def _run_rc_replay_timer(self, cancel_ev):
        # Labelled RC REPLAY_TIMER stub (cocotbext-pcie has no REPLAY_TIMER;
        # does not restart after a timeout replay)
        await First(Timer(self.rc_replay_timeout_ns, "ns"), cancel_ev.wait())
        if cancel_ev.is_set():
            return
        if self.rc_replay_buf:
            self.rc_checker.expect_replay_after_timeout = True
            self.rc_checker.replay_idx = 0
            for seq, tlp_bytes in list(self.rc_replay_buf):
                if not any(s == seq for s, _ in self.rc_replay_buf):
                    continue
                frame, k_mask = _pack_tlp_wire(seq, tlp_bytes)
                self.rc_checker.check_tlp(seq, tlp_bytes, _calc_lcrc(seq, tlp_bytes), get_sim_time("ns"), self.ep_checker, delivered=False)
                end_ns = await self._send_wire_to_dut(frame, k_mask)
                self.ep_checker.mark_delivered(seq, end_ns)

    async def ext_recv(self, pkt):
        now_ns = get_sim_time("ns")
        if isinstance(pkt, Dllp):
            raw_6b = pkt.pack_crc()
            self.rc_checker.check_dllp(raw_6b, now_ns)
            if pkt.type in (DllpType.ACK, DllpType.NAK):
                if pkt.type == DllpType.NAK:
                    self.ep_checker.expect_replay_after_nak = True
                    self.ep_checker.replay_idx = 0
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

        dropped = False
        if self.drop_next_rc_tlp:
            self.drop_next_rc_tlp = False
            dropped = True

        bad_lcrc = False
        if not dropped and self.corrupt_next_rc_lcrc:
            self.corrupt_next_rc_lcrc = False
            bad_lcrc = True
            self.ep_checker.allow_nak = True
            self.ep_checker.expect_bad_tlp_seq = seq

        self.rc_checker.check_tlp(
            seq, tlp_bytes, _calc_lcrc(seq, tlp_bytes), now_ns, self.ep_checker,
            delivered=False,
        )
        if dropped:
            return

        frame, k_mask = _pack_tlp_wire(seq, tlp_bytes, bad_lcrc=bad_lcrc)
        if not bad_lcrc:
            self.last_rc_tlp = (seq, tlp_bytes, frame, k_mask)
        end_ns = await self._send_wire_to_dut(frame, k_mask)
        if not bad_lcrc:
            self.ep_checker.mark_delivered(seq, end_ns)

    async def _send_wire_to_dut(self, frame, k_mask):
        async with self._rx_lock:
            n_words = (len(frame) + 7) // 8
            end_ns = get_sim_time("ns")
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
                end_ns = get_sim_time("ns")
            self.dut.mac_rx_data_i.value = 0
            self.dut.mac_rx_kcode_i.value = 0
            return end_ns

    async def _handle_rc_ack_nak(self, dllp, now_ns):
        # Labelled RC Ack/Nak replay stub (cocotbext-pcie raises TODO on Nak)
        seq = dllp.seq
        while self.rc_replay_buf and ((seq - self.rc_replay_buf[0][0]) & 0xFFF) < 2048:
            acked_seq, _ = self.rc_replay_buf.pop(0)
            if acked_seq in self.rc_checker.unacked_seqs:
                idx = self.rc_checker.unacked_seqs.index(acked_seq)
                self.rc_checker.unacked_seqs.pop(idx)
                if idx < self.rc_checker.replay_idx:
                    self.rc_checker.replay_idx -= 1
            self.rc_checker.acked_seqs.add(acked_seq)
        self._stop_rc_replay_timer()
        if self.rc_replay_buf:
            self._start_rc_replay_timer()

        if dllp.type == DllpType.NAK:
            self.rc_checker.expect_replay_after_nak = True
            self.rc_checker.replay_idx = 0
            for rseq, rbytes in list(self.rc_replay_buf):
                frame, k_mask = _pack_tlp_wire(rseq, rbytes)
                self.rc_checker.check_tlp(rseq, rbytes, _calc_lcrc(rseq, rbytes), now_ns, self.ep_checker, delivered=False)
                end_ns = await self._send_wire_to_dut(frame, k_mask)
                self.ep_checker.mark_delivered(rseq, end_ns)

    async def run_tx_worker(self):
        while True:
            kind, payload, now_ns = await self._tx_queue.get()
            if kind == "DLLP":
                dllp = payload
                if dllp.type in (DllpType.ACK, DllpType.NAK):
                    await self._handle_rc_ack_nak(dllp, now_ns)
                if dllp.type != DllpType.NAK:
                    await self.rp.downstream_port.ext_recv(dllp)
            elif kind == "TLP":
                await self.rp.downstream_port.ext_recv(payload)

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
                                self._tx_queue.put_nowait(("DLLP", dllp, now_ns))
                        elif in_pkt == "TLP" and sym == K_END:
                            seq = struct.unpack(">H", bytes(buf[:2]))[0] & 0xFFF
                            tlp_bytes = bytes(buf[2:-4])
                            lcrc_wire = struct.unpack("<I", bytes(buf[-4:]))[0]
                            ep_dropped = False
                            if self.drop_next_ep_tlp:
                                self.drop_next_ep_tlp = False
                                ep_dropped = True
                            self.ep_checker.check_tlp(
                                seq, tlp_bytes, lcrc_wire, now_ns, self.rc_checker,
                                delivered=(not ep_dropped),
                            )
                            if not ep_dropped:
                                tlp = Tlp.unpack(tlp_bytes)
                                tlp.seq = seq
                                self.last_ep_tlp = tlp
                                self._tx_queue.put_nowait(("TLP", tlp, now_ns))
                        in_pkt = None
                    else:
                        buf.append(sym)


async def trn_bar0_responder(dut, mem, dev_id, stats):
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
                    stats["mwr_count"] += 1
                    data = bytes(tlp.data)
                    mem[offset : offset + len(data)] = data
                elif tlp.fmt_type == TlpType.MEM_READ:
                    stats["mrd_count"] += 1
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
    trn_stats = {"mwr_count": 0, "mrd_count": 0}
    cocotb.start_soon(trn_bar0_responder(dut, bar_mem, PcieId(1, 0, 0), trn_stats))

    rc_checker = SideChecker("cocotbext-pcie-RC", expect_cpl_inf=False)
    ep_checker = SideChecker("openCologne-EP", expect_cpl_inf=True)

    rc = RootComplex()
    rc.max_payload_size = 1
    rp = rc.make_port()
    bridge = DllMacBridge(dut, rp, rc_checker, ep_checker)
    rp.downstream_port.handle_tx = bridge.ext_recv
    cocotb.start_soon(bridge.run_tx_worker())
    cocotb.start_soon(bridge.run_dut_mac_tx_monitor())

    n_cyc = 0
    while int(dut.trn_lnk_up_o.value) != 1 or not (rc_checker.fc_init_done and ep_checker.fc_init_done):
        await RisingEdge(dut.clk)
        n_cyc += 1
    cocotb.log.info("INIT DONE at cyc=%d t=%.1f trn_lnk_up=%d dl_state=%d",
                    n_cyc, get_sim_time("ns"), int(dut.trn_lnk_up_o.value), int(dut.dl_state_o.value))

    return rc, bridge, rc_checker, ep_checker, trn_stats


@cocotb.test(timeout_time=500, timeout_unit="us")
async def test_dll_fc_rules_both_models(dut):
    rc, bridge, rc_chk, ep_chk, _ = await _init_dll_dut(dut)
    await rc.enumerate()
    ep = rc.find_device((1, 0, 0))
    assert ep is not None, "Endpoint not discovered"
    await rc.config_write(ep.pcie_id, 0x04, b"\x06\x00\x00\x00")
    bar0 = ep.bar[0] & ~0xF
    assert bar0 != 0, "BAR0 not assigned"

    for dws in (1, 2, 16, 64):
        pat = bytes(((dws + i) & 0xFF) for i in range(dws * 4))
        await rc.mem_write(bar0 + 0x100, pat)
        rd = await rc.mem_read(bar0 + 0x100, dws * 4)
        assert rd == pat, f"BAR0 mismatch at {dws} DW"

    # Wait 60 us (> 45 us UpdateFC limit) to verify periodic UpdateFC continues and all Acks arrive
    await Timer(60, "us")

    now_ns = get_sim_time("ns")
    ep_chk.end_check(now_ns, EP_NORMAL_RULES)
    rc_chk.end_check(now_ns, RC_NORMAL_RULES)
    cocotb.log.info("RC checks: %s", rc_chk.checks)
    cocotb.log.info("EP checks: %s", ep_chk.checks)


@cocotb.test(timeout_time=500, timeout_unit="us")
async def test_dll_replay_nak_and_duplicate_both_models(dut):
    rc, bridge, rc_chk, ep_chk, trn_stats = await _init_dll_dut(dut)
    await rc.enumerate()
    ep = rc.find_device((1, 0, 0))
    assert ep is not None, "Endpoint not discovered"
    await rc.config_write(ep.pcie_id, 0x04, b"\x06\x00\x00\x00")
    bar0 = ep.bar[0] & ~0xF

    # 1. Corrupt LCRC on RC->EP TLP -> openCologne-EP drops bad TLP (DL.BAD-TLP), sends NAK -> RC replays
    pat1 = bytes(((0xA0 + i) & 0xFF) for i in range(64))
    mwr_before = trn_stats["mwr_count"]
    bridge.corrupt_next_rc_lcrc = True
    await rc.mem_write(bar0 + 0x200, pat1)
    await Timer(2, "us")
    rd1 = await rc.mem_read(bar0 + 0x200, 64)
    assert trn_stats["mwr_count"] == mwr_before + 1, "Bad-LCRC TLP should not reach TRN twice"
    assert rd1 == pat1, "BAR0 mismatch after LCRC-triggered NAK/replay"
    assert ep_chk.checks.get("DL.NAK", 0) >= 1, "Expected EP to send NAK on bad LCRC"
    assert rc_chk.checks.get("DL.REPLAY", 0) >= 1, "Expected RC to replay after NAK"

    # 2. Drop RC->EP TLP -> RC replay timer fires -> RC replays
    pat2 = bytes(((0x50 + i) & 0xFF) for i in range(64))
    bridge.drop_next_rc_tlp = True
    await rc.mem_write(bar0 + 0x300, pat2)
    await Timer(35, "us")
    rd2 = await rc.mem_read(bar0 + 0x300, 64)
    assert rd2 == pat2, "BAR0 mismatch after replay-timer replay"
    assert rc_chk.checks.get("DL.REPLAY", 0) >= 2, "Expected RC replay on timeout"

    # 3. Drop 1st completion of 128B read -> cocotbext-pcie sends NAK -> openCologne-EP replays
    pat3 = bytes(((0x20 + i) & 0xFF) for i in range(128))
    await rc.mem_write(bar0 + 0x400, pat3)
    rc_chk.allow_nak = True
    bridge.drop_next_ep_tlp = True
    rd3 = await rc.mem_read(bar0 + 0x400, 128)
    assert rd3 == pat3, "BAR0 mismatch after EP->RC NAK/replay"
    assert rc_chk.checks.get("DL.NAK", 0) >= 1, "Expected cocotbext-pcie RC to send NAK"
    assert ep_chk.checks.get("DL.REPLAY", 0) >= 1, "Expected openCologne-EP to replay after NAK"
    assert ep_chk.checks.get("DL.REPLAY-ORDER", 0) >= 1, "Expected EP replay order check"

    # 4. Duplicate already-acked TLP to both sides -> Acked without forwarding to TRN (DL.DUPLICATE)
    await Timer(5, "us")
    mwr_dup_before = trn_stats["mwr_count"]
    mrd_dup_before = trn_stats["mrd_count"]
    assert bridge.last_rc_tlp is not None and bridge.last_ep_tlp is not None
    dup_seq, _, dup_frame, dup_k = bridge.last_rc_tlp
    end_ns = await bridge._send_wire_to_dut(dup_frame, dup_k)
    ep_chk.expect_duplicate(dup_seq, end_ns)
    rc_chk.expect_duplicate(bridge.last_ep_tlp.seq, get_sim_time("ns"))
    await bridge.rp.downstream_port.ext_recv(bridge.last_ep_tlp)
    await Timer(5, "us")
    assert trn_stats["mwr_count"] == mwr_dup_before and trn_stats["mrd_count"] == mrd_dup_before, "Duplicate TLP forwarded to TRN"

    # 5 us idle only drains the duplicate Acks; UpdateFC-stopped check is covered by the 60 us idle in test 1.
    now_ns = get_sim_time("ns")
    ep_chk.end_check(now_ns, EP_NORMAL_RULES + ("DL.NAK", "DL.REPLAY", "DL.REPLAY-ORDER", "DL.DUPLICATE", "DL.BAD-TLP"))
    rc_chk.end_check(now_ns, RC_NORMAL_RULES + ("DL.NAK", "DL.DUPLICATE"))
    cocotb.log.info("Replay/NAK/Dup RC checks: %s", rc_chk.checks)
    cocotb.log.info("Replay/NAK/Dup EP checks: %s", ep_chk.checks)
