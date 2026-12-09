// SPDX-FileCopyrightText: 2026 Chili.CHIPS
//
// SPDX-License-Identifier: BSD-3-Clause

//==========================================================================
// openPCIE_BFM * PCIE simulation model, built on pcieVHost
//--------------------------------------------------------------------------
//                   Copyright (C) 2026 Chili.CHIPS
//
//              https://opensource.org/license/bsd-3-clause
//--------------------------------------------------------------------------
// Description:
//   Self-test: two pcieVHost nodes back to back on a PIPE link, x1 or x4,
//   Gen1 or Gen2. The bench of openPCIE's make RC=model (tb_rc.sv), without
//   its project package: the width comes from LANES.
//
//        u_rc  PIPExN__pcieVHost, EndPoint = 0   <-- the Artix-7 RC model,
//          |   PIPE                                  node 2 (3.sw/a7rc/)
//        u_ep  PIPExN__pcieVHost, EndPoint = 1   <-- the endpoint model,
//                                                    node 1 (usercode/)
//
//   PHY (make PHY=core): a PIPE PHY between them, the RC model as its MAC
//
//        u_rc  -> u_mac  pipe_mac_adapter (the MAC side of the PIPE)
//                 |      PIPE, with its handshakes
//                 u_phy  pipe_phy_core    (the PHY side) -> u_ep
//
//   X1 (make WRAP=x1): the x1 Gen1 wrappers instead. The wrappers sit in
//   g_xn (default) or g_x1, the PHY in g_phy, the plain link in g_link.
//
//   The run ends when the RC model has checked the endpoint (RC MODEL
//   RESULT), or at the time limit RUN_US. Every setting is a parameter (the
//   Makefile sets them per simulator); no macros.
//==========================================================================

module tb #(
    parameter int LANES     = 1,     // make LANES: 1 or 4
    parameter int RUN_US    = 2000,  // make RUN_US: the time limit
    parameter bit PHY       = 0,     // make PHY=core: the PIPE PHY between the models
    parameter bit X1        = 0,     // make WRAP=x1: the x1 wrappers
    parameter bit WAVES     = 0,     // make WAVES=1: the waveform
    parameter bit WAVES_X4  = 0,     // ... with all four lanes (pipe_x4_view)
    parameter bit WAVES_VCD = 0      // ... as VCD (XSIM, JanusHDL), else FST
);

  import openPCIE_BFM_pkg::*;

  // PCLK at 16 bits per lane: 125 MHz at Gen1, 250 MHz at Gen2. The RC model
  // sets the rate (Gen2ClkSel); both models make their symbol clock from PCLK
  localparam int PCLK_HALF_GEN1_PS = 4000;
  localparam int PCLK_HALF_GEN2_PS = 2000;

  bit   pclk;
  bit   nreset;     // PERST#: the RC model
  bit   ep_nreset;  // the endpoint, a little later
  bit   rate_sel;
  logic rc_gen2;
  logic rc_perst_n;  // PERST# from the RC model (its PERST_N register): a Fundamental Reset in the run
  logic ep_rst_n;    // the endpoint's reset: both

  assign ep_rst_n = ep_nreset & rc_perst_n;

  initial begin
    pclk      = 1'b0;
    nreset    = 1'b0;
    ep_nreset = 1'b0;
    rate_sel  = 1'b0;
  end

  always @(rc_gen2) rate_sel = (rc_gen2 === 1'b1);

  always #((rate_sel ? PCLK_HALF_GEN2_PS : PCLK_HALF_GEN1_PS) * 1ns / 1000.0) pclk = ~pclk;

  initial begin
    #(1us) nreset <= 1'b1;
    #(487ns) ep_nreset <= 1'b1;
    #(RUN_US * 1us - 1us - 487ns);
    $fatal(1, "time limit of %0d us: no RC MODEL RESULT", RUN_US);
  end

  localparam int L = LANES;

  localparam int N = 2 * L;   // symbols per PCLK: two per lane

  // the link, one symbol per element (openPCIE_BFM_pkg); what the models
  // receive carries the Receiver Errors a PHY reported (PHY=core: none)
  vh_rx_sym_t [N-1:0] rc_rx, ep_rx;
  vh_sym_t    [N-1:0] rc_tx, ep_tx;

  if (PHY) begin : g_phy
    logic [16*L-1:0] p_tx_data, p_rx_data;
    logic [ 2*L-1:0] p_tx_datak, p_rx_datak;
    vh_sym_t [N-1:0] ep_tx_q;
    logic [   L-1:0] p_tx_elec_idle, p_rx_valid, p_rx_elec_idle;
    logic [     1:0] p_powerdown;
    logic [     2:0] p_rx_status;
    logic            p_mac_reset, p_rate, p_tx_detect_rx, p_phy_status;

    pipe_mac_adapter #(
        .LANES (L),
        .BYTES (2)
    ) u_mac (
        .pclk         (pclk),
        .rst_n        (nreset),
        .link_up      (),
        .vh_gen2      (rc_gen2),
        .vh_tx        (rc_tx),
        .vh_rx        (rc_rx),
        .mac_reset    (p_mac_reset),
        .powerdown    (p_powerdown),
        .rate         (p_rate),
        .tx_detect_rx (p_tx_detect_rx),
        .tx_elec_idle (p_tx_elec_idle),
        .tx_data      (p_tx_data),
        .tx_datak     (p_tx_datak),
        .phy_status   (p_phy_status),
        .rx_status    ({L{p_rx_status}}),   // pipe_phy_core: one RxStatus for all lanes
        .rx_valid     (p_rx_valid),
        .rx_elec_idle (p_rx_elec_idle),
        .rx_data      (p_rx_data),
        .rx_datak     (p_rx_datak)
    );

    pipe_phy_core #(
        .LANES   (L),
        .BYTES   (2),
        .TX_FLOP (1)
    ) u_phy (
        .pclk         (pclk),
        .rst_n        (nreset),
        .phy_rdy      (),
        .mac_reset    (p_mac_reset),
        .powerdown    (p_powerdown),
        .rate         (p_rate),
        .tx_detect_rx (p_tx_detect_rx),
        .tx_elec_idle (p_tx_elec_idle),
        .tx_data      (p_tx_data),
        .tx_datak     (p_tx_datak),
        .phy_status   (p_phy_status),
        .rx_status    (p_rx_status),
        .rx_valid     (p_rx_valid),
        .rx_elec_idle (p_rx_elec_idle),
        .rx_data      (p_rx_data),
        .rx_datak     (p_rx_datak),
        .rcvr_present (ep_rst_n),
        .host_rx      (ep_rx),
        .host_tx      (ep_tx_q)
    );

    // the endpoint's TX through one register stage, as on the link without PHY
    always_ff @(posedge pclk or negedge nreset) begin
      if (!nreset) ep_tx_q <= {N{NOSIG_SYM}};
      else         ep_tx_q <= ep_tx;
    end
  end : g_phy
  else begin : g_link
    // the link: one register stage each way, idle (NOSIG) in reset; no PHY,
    // so no Receiver Error (err 0)
    always_ff @(posedge pclk or negedge nreset) begin
      if (!nreset) begin
        rc_rx <= {N{1'b0, NOSIG_SYM}};
        ep_rx <= {N{1'b0, NOSIG_SYM}};
      end
      else begin
        for (int i = 0; i < N; i++) begin
          rc_rx[i] <= {1'b0, ep_tx[i]};
          ep_rx[i] <= {1'b0, rc_tx[i]};
        end
      end
    end
  end : g_link

  // make WAVES=1: all four lanes, for the multi-lane PIPE and Data Link Layer
  // decoders (dumped with WAVES_X4)
  if (WAVES) begin : g_view
    pipe_x4_view #(
        .DataWidth (16)
    ) pipe_view (
        .pclk (pclk),
        .dn   (rc_tx),
        .up   (ep_tx)
    );
  end : g_view

  if (X1) begin : g_x1
    // make WRAP=x1: the x1 Gen1 wrappers, RCPIPEx1__pcieVHost and
    // PIPEx1__pcieVHost (no gen2 input, no Gen2ClkSel: the rate stays Gen1).
    // Driven: undriven, Verilator's random start value (INIT_SEED) could be 1,
    // and PCLK ran at the Gen2 rate
    assign rc_gen2 = 1'b0;
    RCPIPEx1__pcieVHost #(
        .NodeNum   (2),  // 3.sw/a7rc/VUserMain2.cpp: the Artix-7 RC model
        .DataWidth (16)
    ) u_rc (
        .pclk               (pclk),
        .nreset             (nreset),
        .PerstN             (rc_perst_n),
        .Rx               (rc_rx),
        .Tx               (rc_tx),
        .pipe_dn_pclk       (),
        .pipe_dn_data       (),
        .pipe_dn_datak      (),
        .pipe_up_pclk       (),
        .pipe_up_data       (),
        .pipe_up_datak      (),
        .dll_clk            (pclk),
        .dll_rx_data        (),
        .dll_rx_tlp_valid   (),
        .dll_rx_tlp_first   (),
        .dll_rx_tlp_last    (),
        .dll_rx_hdr_credit  (),
        .dll_rx_data_credit (),
        .dll_rx_update_type (),
        .dll_rx_packet_type (),
        .dll_rx_dllp_valid  (),
        .dllp_clk           (),
        .dllp_dn_data       (),
        .dllp_dn_valid      (),
        .dllp_up_data       (),
        .dllp_up_valid      (),
        .tx_clk             (),
        .tx_tlp_data        (),
        .tx_tlp_sop         (),
        .tx_tlp_eop         (),
        .tx_tlp_valid       (),
        .tx_peer_data       (),
        .tx_peer_sop        (),
        .tx_peer_eop        (),
        .tx_peer_valid      (),
        .rx_clk             (),
        .rx_tlp_data        (),
        .rx_tlp_sop         (),
        .rx_tlp_eop         (),
        .rx_tlp_valid       (),
        .rx_peer_data       (),
        .rx_peer_sop        (),
        .rx_peer_eop        (),
        .rx_peer_valid      ()
    );

    PIPEx1__pcieVHost #(
        .NodeNum   (1),  // usercode/VUserMain1.cpp: the endpoint model
        .EndPoint  (1),
        .DataWidth (16)
    ) u_ep (
        .pclk               (pclk),
        .nreset             (ep_rst_n),
        .PerstN             (),
        .Rx               (ep_rx),
        .Tx               (ep_tx),
        .pipe_dn_pclk       (),
        .pipe_dn_data       (),
        .pipe_dn_datak      (),
        .pipe_up_pclk       (),
        .pipe_up_data       (),
        .pipe_up_datak      (),
        .dll_clk            (pclk),
        .dll_rx_data        (),
        .dll_rx_tlp_valid   (),
        .dll_rx_tlp_first   (),
        .dll_rx_tlp_last    (),
        .dll_rx_hdr_credit  (),
        .dll_rx_data_credit (),
        .dll_rx_update_type (),
        .dll_rx_packet_type (),
        .dll_rx_dllp_valid  (),
        .dllp_clk           (),
        .dllp_dn_data       (),
        .dllp_dn_valid      (),
        .dllp_up_data       (),
        .dllp_up_valid      (),
        .tx_clk             (),
        .tx_tlp_data        (),
        .tx_tlp_sop         (),
        .tx_tlp_eop         (),
        .tx_tlp_valid       (),
        .tx_peer_data       (),
        .tx_peer_sop        (),
        .tx_peer_eop        (),
        .tx_peer_valid      (),
        .rx_clk             (),
        .rx_tlp_data        (),
        .rx_tlp_sop         (),
        .rx_tlp_eop         (),
        .rx_tlp_valid       (),
        .rx_peer_data       (),
        .rx_peer_sop        (),
        .rx_peer_eop        (),
        .rx_peer_valid      ()
    );

    // make WAVES=1: the RC wrapper's own level (see g_xn)
    if (WAVES) begin : g_dump
      initial begin
        $dumpfile(WAVES_VCD ? "tb.vcd" : "tb.fst");
        if (WAVES_X4) $dumpvars(1, g_view.pipe_view);
        $dumpvars(1, u_rc);
      end
    end : g_dump
  end : g_x1
  else begin : g_xn
    PIPExN__pcieVHost #(
        .NodeNum   (2),  // 3.sw/a7rc/VUserMain2.cpp: the Artix-7 RC model
        .EndPoint  (0),
        .Lanes     (L),
        .DataWidth (16)
    ) u_rc (
        .pclk               (pclk),
        .gen2               (rate_sel),
        .nreset             (nreset),
        .Gen2ClkSel         (rc_gen2),
        .PerstN             (rc_perst_n),
        .Rx               (rc_rx),
        .Tx               (rc_tx),
        .pipe_dn_pclk       (),
        .pipe_dn_data       (),
        .pipe_dn_datak      (),
        .pipe_up_pclk       (),
        .pipe_up_data       (),
        .pipe_up_datak      (),
        .dll_clk            (pclk),
        .dll_rx_data        (),
        .dll_rx_tlp_valid   (),
        .dll_rx_tlp_first   (),
        .dll_rx_tlp_last    (),
        .dll_rx_hdr_credit  (),
        .dll_rx_data_credit (),
        .dll_rx_update_type (),
        .dll_rx_packet_type (),
        .dll_rx_dllp_valid  (),
        .dllp_clk           (),
        .dllp_dn_data       (),
        .dllp_dn_valid      (),
        .dllp_up_data       (),
        .dllp_up_valid      (),
        .tx_clk             (),
        .tx_tlp_data        (),
        .tx_tlp_sop         (),
        .tx_tlp_eop         (),
        .tx_tlp_valid       (),
        .tx_peer_data       (),
        .tx_peer_sop        (),
        .tx_peer_eop        (),
        .tx_peer_valid      (),
        .rx_clk             (),
        .rx_tlp_data        (),
        .rx_tlp_sop         (),
        .rx_tlp_eop         (),
        .rx_tlp_valid       (),
        .rx_peer_data       (),
        .rx_peer_sop        (),
        .rx_peer_eop        (),
        .rx_peer_valid      ()
    );

    PIPExN__pcieVHost #(
        .NodeNum   (1),  // usercode/VUserMain1.cpp: the endpoint model
        .EndPoint  (1),
        .Lanes     (L),
        .DataWidth (16)
    ) u_ep (
        .pclk               (pclk),
        .gen2               (rate_sel),
        .nreset             (ep_rst_n),
        .Gen2ClkSel         (),
        .PerstN             (),
        .Rx               (ep_rx),
        .Tx               (ep_tx),
        .pipe_dn_pclk       (),
        .pipe_dn_data       (),
        .pipe_dn_datak      (),
        .pipe_up_pclk       (),
        .pipe_up_data       (),
        .pipe_up_datak      (),
        .dll_clk            (pclk),
        .dll_rx_data        (),
        .dll_rx_tlp_valid   (),
        .dll_rx_tlp_first   (),
        .dll_rx_tlp_last    (),
        .dll_rx_hdr_credit  (),
        .dll_rx_data_credit (),
        .dll_rx_update_type (),
        .dll_rx_packet_type (),
        .dll_rx_dllp_valid  (),
        .dllp_clk           (),
        .dllp_dn_data       (),
        .dllp_dn_valid      (),
        .dllp_up_data       (),
        .dllp_up_valid      (),
        .tx_clk             (),
        .tx_tlp_data        (),
        .tx_tlp_sop         (),
        .tx_tlp_eop         (),
        .tx_tlp_valid       (),
        .tx_peer_data       (),
        .tx_peer_sop        (),
        .tx_peer_eop        (),
        .tx_peer_valid      (),
        .rx_clk             (),
        .rx_tlp_data        (),
        .rx_tlp_sop         (),
        .rx_tlp_eop         (),
        .rx_tlp_valid       (),
        .rx_peer_data       (),
        .rx_peer_sop        (),
        .rx_peer_eop        (),
        .rx_peer_valid      ()
    );

    // make WAVES=1: the waveform for WaveCrux (tb.fst; XSIM and JanusHDL
    // write tb.vcd, the Makefile converts it). Only the RC wrapper's own
    // level: its reset and rate, and its taps, which carry the link at the
    // PIPE (pipe_dn_*, pipe_up_*, lane 0), the DLLPs (dllp_*) and the TLPs
    // (tx_*, rx_*) both ways; the model below it would make the file many
    // times larger. Not tb itself: XSIM then drops the scopes below it.
    if (WAVES) begin : g_dump
      initial begin
        $dumpfile(WAVES_VCD ? "tb.vcd" : "tb.fst");
        if (WAVES_X4) $dumpvars(1, g_view.pipe_view);
        $dumpvars(1, u_rc);
      end
    end : g_dump
  end : g_xn

endmodule : tb

// -----------------------------------------------------------------------------
// Project:     openPCIE_BFM
// Description: PCIE simulation model, built on pcieVHost
// Version:     1.0
// Date:        Nov 24, 2026
// -----------------------------------------------------------------------------
