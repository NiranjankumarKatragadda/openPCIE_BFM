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
from cocotbext.pcie.core.tlp import Tlp, TlpType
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
                reply.hdr_fc = 64
                reply.data_fc = 512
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
                await RisingEdge(self.dut.clk)
            self.dut.rx_valid_i.value = 0
            self.dut.rx_first_i.value = 0
            self.dut.rx_last_i.value = 0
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
                offset = tlp.address & 0xFFF
                if tlp.fmt_type == TlpType.MEM_WRITE:
                    data = bytes(tlp.data)
                    mem[offset : offset + len(data)] = data
                elif tlp.fmt_type == TlpType.MEM_READ:
                    nbytes = tlp.length * 4
                    payload = bytes(mem[offset : offset + nbytes])
                    cpl = Tlp.create_completion_data_for_tlp(tlp, dev_id)
                    cpl.set_data(payload)
                    cpl.byte_count = nbytes
                    cpl.lower_address = tlp.address & 0x7F
                    cpl_raw = cpl.pack()
                    dws = [
                        int.from_bytes(cpl_raw[4 * k : 4 * k + 4], "big")
                        for k in range(len(cpl_raw) // 4)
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


async def _init_dut_and_link(dut):
    cocotb.start_soon(Clock(dut.clk, 8, unit="ns").start())
    dut.rst_n.value = 0
    dut.dl_state_i.value = 0
    dut.rx_valid_i.value = 0
    dut.rx_first_i.value = 0
    dut.rx_last_i.value = 0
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
            dut.fc_hdr_i.value = 64
            dut.fc_data_i.value = 512
            await RisingEdge(dut.clk)
    dut.dl_state_i.value = 3
    dut.fc_valid_i.value = 0
    await RisingEdge(dut.clk)
    assert int(dut.trn_lnk_up_o.value) == 1

    bar_mem = bytearray(4096)
    cocotb.start_soon(trn_bar0_responder(dut, bar_mem, PcieId(1, 0, 0)))

    rc = RootComplex()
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
