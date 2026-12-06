<!--
SPDX-FileCopyrightText: 2026 NK Verif Labs
SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC

SPDX-License-Identifier: BSD-3-Clause
-->

# Cocotb + cocotbext-pcie Step 1 (tl_top + trn_compat)

Drives openCologne-PCIE's Transaction Layer (`tl_top`) and 7-series TRN shim (`trn_compat`) using `cocotbext-pcie`'s `RootComplex` (`cocotb 2.x`).

- **Tested `openCologne-PCIE` commit:** `8393d36`
- **Simulators:** Verilator (`--timing --timescale 1ns/10ps`, with scoped `cocotb_waivers.vlt` for upstream `tlp_rx.sv::h_ctx` `UNOPTFLAT`). Icarus Verilog is not supported because `openCologne-PCIE` uses SystemVerilog interface ports and unpacked structs in `csr_pkg.sv`.

## Tests

1. `test_enum_and_bar0_rw`: Enumerates the endpoint, assigns `BAR0`, enables Memory Space + Bus Master, and performs 2-DW and 1-DW BAR0 write/readback checks.
2. `test_compare_with_rc_model` (Issue #9, Item 1b): Runs `pcieVHost` (`make -C .. run SIM=verilator A7RC=1` with `RC_TLP_LOG=1`) and `cocotbext-pcie` through the same Config + `BAR0` 1-DW `MWr32`/`MRd32` sequence, prints every TLP each model sends, and fails on any mismatch in `type`, `address`, `length`, or `data`.

3. `test_backpressure` (Issue #9, Item 1c): Drives random stalls on `trn_rdst_rdy` and `tx_ready` from a printed `SEED=` (`SEED ?= 1`), verified across 5 seeds.
4. `test_more_transactions` (Issue #9, Item 1d): Sweeps every `MWr32`/`MRd32` length from 1 DW to `Max_Payload_Size` (64 DWs / 256 B), checks sub-DW and unaligned `first_be`/`last_be` accesses, verifies a 512 B read spanning multiple completions, and confirms an unmapped BAR address returns a `Cpl` with Unsupported Request (`UR`) status.

## Usage

Run `make -C 5.sim-regression cocotb OC_RTL=/path/to/openCologne-PCIE` (`OC_RTL` defaults to `$(HOME)/openCologne-PCIE` and fails with an explicit message if `$(OC_RTL)/5.sim/rtl.f` is missing). Both `make sanity` and `make regression` run `cocotb` when `cocotb-config` and `OC_RTL` are present, and skip with a message otherwise.

## Unsupported Endpoint Features (`openCologne-PCIE` `8393d36`)

- **64-bit and prefetchable BARs:** Only 32-bit non-prefetchable `BAR0` (64 KB) and `BAR2` (`PLUS_BAR2_BURSTPIO`, 64 KB) are implemented; 64-bit BARs are absent, so prefetchable BARs are unsupported per PCIe 2.1 §7.5.2.1.
- **I/O requests, Type 1 Config, Locked Reads, and AtomicOps (`IORd`/`IOWr`, `CfgRd1`/`CfgWr1`, `MRdLk`, `AtomicOp`):** Not implemented on the endpoint; `tlp_rx_dispatch` returns `Cpl`/`CplLk` with `UR` status.
- **ECRC checking/generation (`TD`):** Digest length is accounted for during framing, but ECRC is not verified (`trn_recrc_err` is tied to `0` and `trn_tecrc_gen` is ignored).
- **Legacy INTx and multi-vector MSI:** Only single-vector MSI is supported (`cfg_interrupt_assert` and `cfg_interrupt_mmenable` have no ports).
- **ASPM L0s/L1:** Link Capabilities advertises `ASPM_NONE` because the MAC implements neither L0s nor L1.
- **Multiple Virtual Channels / Traffic Classes:** Only `VC0` is implemented.
- **TRN error/cut-through sidebands:** `trn_tsrc_dsc`, `trn_terrfwd`, `trn_tstr`, `trn_trem`, `trn_rerrfwd`, and `trn_rsrc_dsc` are unsupported (poisoned completions reach user logic unflagged, and TX length is decoded from the TLP header).

## Data Link Layer (`mac_if`) Tests (`test_dll_rc.py`)

`cocotb_dll_tl_trn_wrap.sv` wraps `openCologne-PCIE` `dll_top` + `tl_top` + `trn_compat` at `mac_if` (tested against `openCologne-PCIE` commit `8393d36`). `test_dll_rc.py` bridges `cocotbext-pcie`'s `RootComplex` / `Port` DLL to `mac_if` and runs `SideChecker` on **both** `cocotbext-pcie` and `openCologne-PCIE` for `DL.*` (`DL.DLLP-CRC`, `DL.DLLP-TYPE`, `DL.DLLP-RSVD`, `DL.LCRC`, `DL.SEQ`, `DL.ACK-SEQ`, `DL.ACK-LAT`, `DL.NAK`, `DL.REPLAY`, `DL.REPLAY-ORDER`) and `FC.*` (`FC.INIT-ORDER`, `FC.INIT-MIN`, `FC.INIT-SAME`, `FC.INFINITE`, `FC.FORWARD`, `FC.RANGE`, `FC.UPDATE-PERIOD`, `FC.TLP-EARLY`, `FC.CPL-INF`, `FC.RETURN`) rules:

```bash
# Run both TRN and DLL suites (also invoked by `make -C 5.sim-regression cocotb`)
make -C 5.sim-regression/cocotb sim-all

# Run only the DLL suite with Verilator or Icarus
make -C 5.sim-regression/cocotb sim WRAPPER=cocotb_dll_tl_trn_wrap COCOTB_TEST_MODULES=test_dll_rc SIM_BUILD=../work/cocotb_dll
make -C 5.sim-regression/cocotb sim SIM=icarus WRAPPER=cocotb_dll_tl_trn_wrap COCOTB_TEST_MODULES=test_dll_rc SIM_BUILD=../work/cocotb_dll_icarus
```
