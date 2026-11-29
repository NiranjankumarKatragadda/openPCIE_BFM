//==========================================================================
// Copyright (C) 2026 Chili.CHIPS
//--------------------------------------------------------------------------
// SPDX-License-Identifier: BSD-3-Clause
//--------------------------------------------------------------------------
// Description:
//   pipe_x4_view: a x4 PIPE link, both directions, lane by lane under the
//   names the multi-lane PIPE and Data Link Layer decoders auto-bind
//   (wavecrux-decoders decoders/pcie SPEC.md §12: data, datak, then
//   data<l>, datak<l> per lane). dn = RC -> EP, up = EP -> RC.
//
//   openPCIE's phy_top.EP-PIPE-BFM.sv has one next to the pcieVHost EP; tb.sv
//   dumps it only at x4 (make LANES=4 WAVES=1; openPCIE: SIM_LANES=4), so an x1 dump has no lanes 1 to 3 for
//   auto-bind to find. A module beside the EP, not a scope inside it:
//   xsim drops $dumpvars on a scope below one already dumped, and cannot
//   name a generate block at all.
//==========================================================================

module pipe_x4_view
  import openPCIE_BFM_pkg::*;
#(
    parameter int DataWidth = 16
) (
    // one symbol per element, lane l in [l*DataWidth/8 +: DataWidth/8]
    input logic                        pclk,
    input vh_sym_t [4*DataWidth/8-1:0] dn,     // RC -> EP
    input vh_sym_t [4*DataWidth/8-1:0] up      // EP -> RC
);

  localparam int B = DataWidth / 8;   // symbols per lane

  logic                   pipe_dn_pclk, pipe_up_pclk;
  logic [  DataWidth-1:0] pipe_dn_data,  pipe_dn_data1,  pipe_dn_data2,  pipe_dn_data3;
  logic [DataWidth/8-1:0] pipe_dn_datak, pipe_dn_datak1, pipe_dn_datak2, pipe_dn_datak3;
  logic [  DataWidth-1:0] pipe_up_data,  pipe_up_data1,  pipe_up_data2,  pipe_up_data3;
  logic [DataWidth/8-1:0] pipe_up_datak, pipe_up_datak1, pipe_up_datak2, pipe_up_datak3;

  // the symbols as words and K flags, lane l in [l*DataWidth +: DataWidth]
  logic [4*DataWidth  -1:0] dn_data, up_data;
  logic [4*DataWidth/8-1:0] dn_k,    up_k;

  for (genvar s = 0; s < 4 * B; s++) begin : g_sym
    assign dn_data[8*s +: 8] = dn[s].data;
    assign dn_k   [s]        = dn[s].k;
    assign up_data[8*s +: 8] = up[s].data;
    assign up_k   [s]        = up[s].k;
  end

  assign pipe_dn_pclk = pclk;
  assign pipe_up_pclk = pclk;
  assign {pipe_dn_data3,  pipe_dn_data2,  pipe_dn_data1,  pipe_dn_data}  = dn_data;
  assign {pipe_dn_datak3, pipe_dn_datak2, pipe_dn_datak1, pipe_dn_datak} = dn_k;
  assign {pipe_up_data3,  pipe_up_data2,  pipe_up_data1,  pipe_up_data}  = up_data;
  assign {pipe_up_datak3, pipe_up_datak2, pipe_up_datak1, pipe_up_datak} = up_k;

endmodule: pipe_x4_view

// -----------------------------------------------------------------------------
// Project:     openPCIE_BFM
// Description: PCIE simulation model on pcieVHost
// Version:     1.0
// Date:        Oct 24, 2026
// -----------------------------------------------------------------------------
