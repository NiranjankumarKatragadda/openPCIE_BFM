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

## Usage

Run `make -C 5.sim-regression cocotb OC_RTL=/path/to/openCologne-PCIE` (`OC_RTL` defaults to `$(HOME)/openCologne-PCIE` and fails with an explicit message if `$(OC_RTL)/5.sim/rtl.f` is missing). Both `make sanity` and `make regression` run `cocotb` when `cocotb-config` and `OC_RTL` are present, and skip with a message otherwise.
