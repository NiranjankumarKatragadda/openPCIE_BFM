# SPDX-FileCopyrightText: 2026 NK Verif Labs
# SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
#
# SPDX-License-Identifier: BSD-3-Clause

import os
import random
import re
import subprocess
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, Lock, RisingEdge
from cocotbext.pcie.core import RootComplex
from cocotbext.pcie.core.dllp import Dllp, DllpType
from cocotbext.pcie.core.tlp import CplStatus, Tlp, TlpType
from cocotbext.pcie.core.utils import PcieId


def _tlp_type_name(fmt_type):
    if fmt_type == TlpType.CFG_READ_0:
        return "CfgRd0"
    if fmt_type == TlpType.CFG_WRITE_0:
        return "CfgWr0"
    if fmt_type == TlpType.MEM_WRITE:
        return "MWr32"
    if fmt_type == TlpType.MEM_READ:
        return "MRd32"
    return str(fmt_type)


def _format_tlp_record(tlp):
    tname = _tlp_type_name(tlp.fmt_type)
    if tlp.fmt_type in (TlpType.CFG_READ_0, TlpType.CFG_WRITE_0):
        raw = tlp.pack()
        addr = int.from_bytes(raw[8:12], 'big') & 0xFFFFFFFC
    else:
        addr = tlp.address
    data_hex = bytes(tlp.data).hex() if getattr(tlp, "data", None) else ""
    return {
        "type": tname,
        "addr": addr,
        "len": int(tlp.length),
        "data": data_hex,
    }


class TlDllLink:
    def __init__(self, dut, rp):
        self.dut = dut
        self.rp = rp
        self.port_delay = 0
        self._rx_lock = Lock()
        self.sent_tlps = []
        self.backpressure_active = False

    async def ext_recv(self, pkt):
        if isinstance(pkt, Dllp):
            if pkt.type in (
                DllpType.INIT_FC1_P,
                DllpType.INIT_FC1_NP,
                DllpType.INIT_FC1_CPL,
                DllpType.INIT_FC2_P,
                DllpType.INIT_FC2_NP,
                DllpType.INIT_FC2_CPL,
            ):
                reply = Dllp(pkt)
                reply.hdr_fc = 0
                reply.data_fc = 0
                await self.rp.downstream_port.ext_recv(reply)
            return
        self.sent_tlps.append(_format_tlp_record(pkt))
        await self._to_dut(pkt)

    async def _to_dut(self, pkt):
        async with self._rx_lock:
            raw = pkt.pack()
            n_beats = (len(raw) + 7) // 8
            for i in range(n_beats):
                chunk = raw[8 * i : 8 * i + 8].ljust(8, b"\x00")
                self.dut.rx_data_i.value = int.from_bytes(chunk, "little")
                self.dut.rx_valid_i.value = 1
                self.dut.rx_first_i.value = 1 if i == 0 else 0
                self.dut.rx_last_i.value = 1 if i == n_beats - 1 else 0
                # the last word holds one DW: the TL checks Length to the DW
                self.dut.rx_half_i.value = 1 if i == n_beats - 1 and len(raw) % 8 == 4 else 0
                await RisingEdge(self.dut.clk)
            self.dut.rx_valid_i.value = 0
            self.dut.rx_first_i.value = 0
            self.dut.rx_last_i.value = 0
            self.dut.rx_half_i.value = 0
            self.dut.rx_data_i.value = 0

    async def run_dut_tx_monitor(self):
        buf = bytearray()
        while True:
            await RisingEdge(self.dut.clk)
            if int(self.dut.tx_valid_o.value):
                if int(self.dut.tx_first_o.value):
                    buf = bytearray()
                word = int(self.dut.tx_data_o.value).to_bytes(8, "little")
                if int(self.dut.tx_last_o.value) and int(self.dut.tx_half_o.value):
                    buf.extend(word[:4])
                else:
                    buf.extend(word)
                if int(self.dut.tx_last_o.value):
                    tlp = Tlp.unpack(bytes(buf))
                    if not self.backpressure_active:
                        self.dut.tx_ready_i.value = 0
                        await RisingEdge(self.dut.clk)
                        self.dut.tx_ready_i.value = 1
                    await self.rp.downstream_recv(tlp)


def _first_be_offset(be):
    for i in range(4):
        if (be >> i) & 1:
            return i
    return 0


def _last_be_pad(be):
    for i in range(3, -1, -1):
        if (be >> i) & 1:
            return 3 - i
    return 0


async def _send_trn_tlp(dut, raw):
    dws = [
        int.from_bytes(raw[4 * k : 4 * k + 4], "big")
        for k in range(len(raw) // 4)
    ]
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


async def trn_bar0_responder(dut, mem, dev_id, cpl_max_bytes=64):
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
                    for k in range(tlp.length):
                        if k == 0:
                            be = tlp.first_be
                        elif k == tlp.length - 1:
                            be = tlp.last_be
                        else:
                            be = 0xF
                        for b in range(4):
                            if (be >> b) & 1:
                                mem[offset + 4 * k + b] = data[4 * k + b]
                elif tlp.fmt_type == TlpType.MEM_READ:
                    if tlp.first_be == 0:
                        total_bytes = 1
                        first_off = 0
                    else:
                        first_off = _first_be_offset(tlp.first_be)
                        last_be = tlp.last_be if tlp.length > 1 else tlp.first_be
                        last_pad = _last_be_pad(last_be)
                        total_bytes = tlp.length * 4 - first_off - last_pad
                    rem_bytes = total_bytes
                    cur_dw_off = offset
                    cur_lower_addr = (tlp.address & 0x7C) | first_off
                    cur_first_off = first_off
                    while rem_bytes > 0:
                        max_pay = min(cpl_max_bytes, rem_bytes + cur_first_off)
                        chunk_dws = (max_pay + 3) // 4
                        if chunk_dws == 0:
                            chunk_dws = 1
                        payload = bytes(mem[cur_dw_off : cur_dw_off + chunk_dws * 4])
                        cpl = Tlp.create_completion_data_for_tlp(tlp, dev_id)
                        cpl.set_data(payload)
                        cpl.byte_count = rem_bytes
                        cpl.lower_address = cur_lower_addr
                        await _send_trn_tlp(dut, cpl.pack())
                        sent_bytes = min(rem_bytes, chunk_dws * 4 - cur_first_off)
                        rem_bytes -= sent_bytes
                        cur_dw_off += chunk_dws * 4
                        cur_lower_addr = (cur_lower_addr + sent_bytes) & 0x7F
                        cur_first_off = 0


async def _init_dut_and_link(dut, rc_mps=0):
    cocotb.start_soon(Clock(dut.clk, 8, unit="ns").start())
    dut.rst_n.value = 0
    dut.dl_state_i.value = 0
    dut.rx_valid_i.value = 0
    dut.rx_first_i.value = 0
    dut.rx_last_i.value = 0
    dut.rx_half_i.value = 0
    dut.rx_data_i.value = 0
    dut.tx_ready_i.value = 1
    dut.fc_valid_i.value = 0
    dut.fc_pkt_type_i.value = 0
    dut.fc_class_i.value = 0
    dut.fc_hdr_i.value = 0
    dut.fc_data_i.value = 0
    dut.trn_td_i.value = 0
    dut.trn_tsof_i.value = 0
    dut.trn_teof_i.value = 0
    dut.trn_tsrc_rdy_i.value = 0
    dut.trn_rdst_rdy_i.value = 1

    for _ in range(4):
        await RisingEdge(dut.clk)

    dut.rst_n.value = 1
    for st, pt in [(1, 1), (2, 3)]:
        dut.dl_state_i.value = st
        for fc_cls in range(3):
            dut.fc_valid_i.value = 1
            dut.fc_pkt_type_i.value = pt
            dut.fc_class_i.value = fc_cls
            dut.fc_hdr_i.value = 0 if fc_cls == 2 else 64
            dut.fc_data_i.value = 0 if fc_cls == 2 else 512
            await RisingEdge(dut.clk)
    dut.dl_state_i.value = 3
    dut.fc_valid_i.value = 0
    await RisingEdge(dut.clk)
    assert int(dut.trn_lnk_up_o.value) == 1

    bar_mem = bytearray(65536)
    cocotb.start_soon(trn_bar0_responder(dut, bar_mem, PcieId(1, 0, 0)))

    rc = RootComplex()
    rc.max_payload_size = rc_mps
    rp = rc.make_port()
    ep_link = TlDllLink(dut, rp)
    rp.downstream_port.other = ep_link
    cocotb.start_soon(ep_link.run_dut_tx_monitor())
    return rc, ep_link


def _run_pcievhost_rc():
    sim_dir = Path(__file__).resolve().parent.parent
    env = os.environ.copy()
    env["RC_TLP_LOG"] = "1"
    proc = subprocess.run(
        ["make", "-C", str(sim_dir), "run", "SIM=verilator", "A7RC=1"],
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, f"pcieVHost run failed:\n{proc.stdout}\n{proc.stderr}"
    tlps = []
    pat = re.compile(r"RC_TLP type=(\S+) addr=(0x[0-9a-fA-F]+) len=(\d+) data=([0-9a-fA-F]*)")
    for line in proc.stdout.splitlines():
        m = pat.search(line)
        if m:
            tlps.append(
                {
                    "type": m.group(1),
                    "addr": int(m.group(2), 16),
                    "len": int(m.group(3)),
                    "data": m.group(4).lower(),
                }
            )
    assert tlps, "No RC_TLP records captured from pcieVHost run"
    return tlps


@cocotb.test()
async def test_enum_and_bar0_rw(dut):
    rc, _ = await _init_dut_and_link(dut)
    await rc.enumerate()
    ep = rc.find_device((1, 0, 0))
    assert ep is not None, "Endpoint not discovered during enumeration"
    await rc.config_write(ep.pcie_id, 0x04, b"\x06\x00\x00\x00")
    bar0 = ep.bar[0] & ~0xF
    assert bar0 != 0, "BAR0 not assigned"

    await rc.mem_write(bar0 + 0x10, b"\xDE\xAD\xBE\xEF\xCA\xFE\xBA\xBE")
    rd = await rc.mem_read(bar0 + 0x10, 8)
    assert rd == b"\xDE\xAD\xBE\xEF\xCA\xFE\xBA\xBE", f"BAR0 mismatch: {rd.hex()}"
    await rc.mem_write(bar0 + 0x24, b"\x12\x34\x56\x78")
    rd4 = await rc.mem_read(bar0 + 0x24, 4)
    assert rd4 == b"\x12\x34\x56\x78", f"BAR0 1-DW mismatch: {rd4.hex()}"


@cocotb.test()
async def test_compare_with_rc_model(dut):
    rc_tlps = _run_pcievhost_rc()
    rc_seq = [
        t
        for t in rc_tlps
        if (t["type"] == "CfgWr0" and t["addr"] == 0x01000004 and t["data"] == "06000000")
        or (t["type"] in ("MWr32", "MRd32") and t["addr"] == 0x80000000)
    ]
    assert len(rc_seq) >= 3, f"Expected Command+MWr32+MRd32 from pcieVHost, got {rc_seq}"
    rc_seq = rc_seq[:3]

    rc, ep_link = await _init_dut_and_link(dut)
    await rc.enumerate()
    ep = rc.find_device((1, 0, 0))
    assert ep is not None, "Endpoint not discovered during enumeration"
    bar0 = ep.bar[0] & ~0xF
    assert bar0 != 0, "BAR0 not assigned"

    ep_link.sent_tlps.clear()
    await rc.config_write(ep.pcie_id, 0x04, b"\x06\x00\x00\x00")
    await rc.mem_write(bar0, b"\x00\x00\x00\x06")
    rd = await rc.mem_read(bar0, 4)
    assert rd == b"\x00\x00\x00\x06", f"cocotbext-pcie BAR0 readback mismatch: {rd.hex()}"

    cc_seq = list(ep_link.sent_tlps)
    assert len(cc_seq) == len(rc_seq), f"TLP count mismatch: pcieVHost={len(rc_seq)} cocotbext={len(cc_seq)}"

    for idx, (vh, cc) in enumerate(zip(rc_seq, cc_seq)):
        vh_key = (
            vh["type"],
            vh["addr"] - 0x80000000 if vh["type"] in ("MWr32", "MRd32") else vh["addr"],
            vh["len"],
            vh["data"],
        )
        cc_key = (
            cc["type"],
            cc["addr"] - bar0 if cc["type"] in ("MWr32", "MRd32") else cc["addr"],
            cc["len"],
            cc["data"],
        )
        cocotb.log.info(
            "[%d] pcieVHost:      type=%s addr=0x%08x len=%d data=%s",
            idx,
            vh["type"],
            vh["addr"],
            vh["len"],
            vh["data"] or "-",
        )
        cocotb.log.info(
            "[%d] cocotbext-pcie: type=%s addr=0x%08x len=%d data=%s",
            idx,
            cc["type"],
            cc["addr"],
            cc["len"],
            cc["data"] or "-",
        )
        assert vh_key == cc_key, f"TLP {idx} mismatch: pcieVHost={vh_key} != cocotbext-pcie={cc_key}"


async def _drive_random_stalls(dut, rng):
    while True:
        await FallingEdge(dut.clk)
        dut.trn_rdst_rdy_i.value = 0 if rng.random() < 0.25 else 1
        dut.tx_ready_i.value = 0 if rng.random() < 0.25 else 1


@cocotb.test()
async def test_backpressure(dut):
    seed = int(os.environ.get("SEED", "1"))
    cocotb.log.info("SEED=%d", seed)
    rng = random.Random(seed)
    rc, ep_link = await _init_dut_and_link(dut)
    ep_link.backpressure_active = True
    cocotb.start_soon(_drive_random_stalls(dut, rng))

    await rc.enumerate()
    ep = rc.find_device((1, 0, 0))
    assert ep is not None, "Endpoint not discovered under backpressure"
    await rc.config_write(ep.pcie_id, 0x04, b"\x06\x00\x00\x00")
    bar0 = ep.bar[0] & ~0xF
    assert bar0 != 0, "BAR0 not assigned under backpressure"

    await rc.mem_write(bar0 + 0x10, b"\xDE\xAD\xBE\xEF\xCA\xFE\xBA\xBE")
    rd = await rc.mem_read(bar0 + 0x10, 8)
    assert rd == b"\xDE\xAD\xBE\xEF\xCA\xFE\xBA\xBE", f"BAR0 2-DW mismatch (SEED={seed}): {rd.hex()}"
    await rc.mem_write(bar0 + 0x24, b"\x12\x34\x56\x78")
    rd4 = await rc.mem_read(bar0 + 0x24, 4)
    assert rd4 == b"\x12\x34\x56\x78", f"BAR0 1-DW mismatch (SEED={seed}): {rd4.hex()}"


@cocotb.test()
async def test_more_transactions(dut):
    rc, ep_link = await _init_dut_and_link(dut, rc_mps=1)
    await rc.enumerate()
    ep = rc.find_device((1, 0, 0))
    assert ep is not None, "Endpoint not discovered"
    dev_ctl = int.from_bytes(await rc.config_read(ep.pcie_id, 0x58, 4), "little")
    assert ((dev_ctl >> 5) & 0x7) == 1, f"Expected 256B MPS (1) in DevCtl, got {(dev_ctl >> 5) & 0x7}"
    await rc.config_write(ep.pcie_id, 0x04, b"\x06\x00\x00\x00")
    bar0 = ep.bar[0] & ~0xF
    assert bar0 != 0, "BAR0 not assigned"

    # 1. Every DW length from 1 DW (4B) to Max_Payload_Size (64 DWs = 256B)
    for dws in range(1, 65):
        nbytes = dws * 4
        pattern = bytes(((dws + i) & 0xFF) for i in range(nbytes))
        await rc.mem_write(bar0 + 0x100, pattern)
        rd = await rc.mem_read(bar0 + 0x100, nbytes)
        assert rd == pattern, f"MPS sweep mismatch at {dws} DW ({nbytes}B)"

    # 2. First/Last Byte Enables (sub-DW and unaligned multi-DW accesses)
    await rc.mem_write(bar0 + 0x200, b"\xAA\xBB\xCC\xDD\xEE\xFF\x11\x22")
    await rc.mem_write(bar0 + 0x201, b"\x55\x66")
    rd_sub = await rc.mem_read(bar0 + 0x200, 4)
    assert rd_sub == b"\xAA\x55\x66\xDD", f"FBE 1-DW mismatch: {rd_sub.hex()}"
    await rc.mem_write(bar0 + 0x202, b"\x77\x88\x99\x00\x12")
    rd_unaligned = await rc.mem_read(bar0 + 0x201, 6)
    assert rd_unaligned == b"\x55\x77\x88\x99\x00\x12", f"FBE/LBE multi-DW mismatch: {rd_unaligned.hex()}"

    # 3. Read spanning several completions (512B split into 64B completions)
    big_pat = bytes(((i * 7 + 3) & 0xFF) for i in range(512))
    await rc.mem_write(bar0 + 0x400, big_pat[:256])
    await rc.mem_write(bar0 + 0x500, big_pat[256:])
    ep_link.sent_tlps.clear()
    rd_big = await rc.mem_read(bar0 + 0x400, 512)
    assert rd_big == big_pat, "Multi-completion 512B readback mismatch"

    # 4. Unmapped BAR address -> Unsupported Request (Cpl with UR)
    unmapped_addr = bar0 + 0x20000
    req = Tlp()
    req.fmt_type = TlpType.MEM_READ
    req.requester_id = PcieId(0, 0, 0)
    req.set_addr_be(unmapped_addr, 4)
    cpl_list = await rc.perform_nonposted_operation(req)
    assert len(cpl_list) == 1, f"Expected 1 UR completion, got {len(cpl_list)}"
    assert cpl_list[0].status == CplStatus.UR, f"Expected UR status, got {cpl_list[0].status}"
