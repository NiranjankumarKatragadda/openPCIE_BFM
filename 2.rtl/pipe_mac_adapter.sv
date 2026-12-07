//==========================================================================
// Copyright (C) 2026 Chili.CHIPS
//--------------------------------------------------------------------------
// SPDX-License-Identifier: BSD-3-Clause
//--------------------------------------------------------------------------
// Description:
//   pipe_mac_adapter: the MAC side of a PIPE, for a pcieVHost model. It is
//   the mirror of pipe_phy_core: there the model is the PHY's link partner,
//   here it is the MAC above a PHY. The model has only symbols ({K, byte},
//   NOSIG for electrical idle); the adapter adds what a PIPE MAC does with
//   the PHY's side-band signals:
//     1. PIPE reset: Reset high RST_CYC PCLK, in P1 at Gen1; then it waits
//        for PhyStatus low (the PHY ready)
//     2. receiver detection in P1: TxDetectRx high until the PhyStatus
//        pulse; RxStatus 011 is a receiver. None: DET_QUIET PCLK in P1,
//        then again (Detect.Quiet, shortened)
//     3. P0: requested after a receiver is found, granted by the PhyStatus
//        pulse
//     4. L0 (P0 granted): the model's symbols both ways. TX: TxElecIdle
//        per lane while the model sends NOSIG on every symbol of the word;
//        a NOSIG symbol in a word that is not all idle goes out as D0.0
//        (PIPE has no idle per symbol). RX: the PHY's data while RxValid
//        and not RxElecIdle, NOSIG otherwise; a lane's RxStatus 100 or 111
//        marks its symbols of the PCLK as Receiver Errors (vh_rx[].err)
//     5. rate change: Rate follows the model's Gen2 clock request; TX idle
//        and RX NOSIG until the PhyStatus pulse that answers it
//   Until L0 the model receives NOSIG and its TX is held idle. One bring-up
//   per reset: a model back in Detect is not seen. One PhyStatus and
//   TxDetectRx for all lanes, as pipe_phy_core has; RxStatus per lane (PIPE),
//   receiver detection read on lane 0.
//
//   Assertions end the run: on the adapter's own PIPE rules, and on the
//   PHY's answers (PhyStatus within PHYSTATUS_TO PCLK, never unasked, no X
//   out of Reset).
//
//   Master: this file (openPCIE_BFM 2.rtl), a submodule of openPCIE and
//   openCologne-PCIE.
//==========================================================================

module pipe_mac_adapter
  import openPCIE_BFM_pkg::*;
#(
    parameter int LANES         = 1,
    parameter int BYTES         = 2,    // symbols per lane per PCLK
    parameter int RST_CYC       = 4,    // PCLK of PIPE Reset
    parameter int DET_QUIET     = 64,   // PCLK in P1 between two detections
    parameter int PHYSTATUS_TO  = 10000 // PCLK the PHY may take to answer
) (
    input  logic                     pclk,
    input  logic                     rst_n,
    output logic                     link_up,       // P0 granted: L0 or a rate change

    // the model (pcieVHost)
    input  logic                     vh_gen2,       // its Gen2 clock request
    input  vh_sym_t    [LANES*BYTES-1:0] vh_tx,     // model -> PHY, one symbol per element
    output vh_rx_sym_t [LANES*BYTES-1:0] vh_rx,     // PHY -> model, with its Receiver Errors

    // MAC -> PHY
    output logic                     mac_reset,     // PIPE Reset: 1 = in reset
    output logic [              1:0] powerdown,
    output logic                     rate,          // 1 = 5.0 GT/s
    output logic                     tx_detect_rx,
    output logic [        LANES-1:0] tx_elec_idle,
    output logic [LANES*BYTES*8-1:0] tx_data,
    output logic [  LANES*BYTES-1:0] tx_datak,

    // PHY -> MAC
    input  logic                     phy_status,
    input  logic [LANES-1:0][   2:0] rx_status,     // per lane
    input  logic [        LANES-1:0] rx_valid,
    input  logic [        LANES-1:0] rx_elec_idle,
    input  logic [LANES*BYTES*8-1:0] rx_data,
    input  logic [  LANES*BYTES-1:0] rx_datak
);

  localparam bit   [1:0] P0        = 2'b00;
  localparam bit   [1:0] P1        = 2'b10;

  //------------------------------------------------------------------
  // Bring-up and rate change
  //------------------------------------------------------------------
  typedef enum bit [2:0] {RESET, PHY_RDY, DETECT, QUIET, TO_P0, L0, RATE} state_t;

  state_t state;
  int     cnt;

  always_ff @(posedge pclk or negedge rst_n) begin
    if (!rst_n) begin
      state        <= RESET;
      cnt          <= RST_CYC;
      mac_reset    <= 1'b1;
      powerdown    <= P1;
      rate         <= 1'b0;
      tx_detect_rx <= 1'b0;
    end
    else begin
      case (state)
        RESET: begin
          if (cnt > 1) begin
            cnt <= cnt - 1;
          end
          else begin
            mac_reset <= 1'b0;
            state     <= PHY_RDY;
          end
        end
        PHY_RDY: begin
          if (phy_status === 1'b0) begin
            tx_detect_rx <= 1'b1;
            state        <= DETECT;
          end
        end
        DETECT: begin
          if (phy_status === 1'b1) begin
            tx_detect_rx <= 1'b0;
            if (rx_status[0] == 3'b011) begin
              powerdown <= P0;
              state     <= TO_P0;
            end
            else begin
              cnt   <= DET_QUIET;
              state <= QUIET;
            end
          end
        end
        QUIET: begin
          if (cnt > 1) begin
            cnt <= cnt - 1;
          end
          else begin
            tx_detect_rx <= 1'b1;
            state        <= DETECT;
          end
        end
        TO_P0: begin
          if (phy_status === 1'b1) state <= L0;
        end
        L0: begin
          if ((vh_gen2 === 1'b1) != rate) begin
            rate  <= !rate;
            state <= RATE;
          end
        end
        default: begin   // RATE
          if (phy_status === 1'b1) state <= L0;
        end
      endcase
    end
  end

  assign link_up = (state == L0) || (state == RATE);

  // PCLK the adapter has waited for a PhyStatus
  int  wait_cnt;
  bit  waiting;

  assign waiting = (state == PHY_RDY) || (state == DETECT) || (state == TO_P0) || (state == RATE);

  always_ff @(posedge pclk or negedge rst_n) begin
    if (!rst_n)       wait_cnt <= 0;
    else if (waiting) wait_cnt <= wait_cnt + 1;
    else              wait_cnt <= 0;
  end

  //------------------------------------------------------------------
  // Symbols
  //------------------------------------------------------------------
  for (genvar l = 0; l < LANES; l++) begin : g_lane
    logic [BYTES-1:0] tx_nosig;
    logic             rx_ok;
    logic             rx_err;

    assign rx_ok           = (state == L0) && (rx_valid[l] === 1'b1) && (rx_elec_idle[l] === 1'b0);
    // RxStatus 100 (8b/10b decode error) or 111 (disparity error): a Receiver
    // Error (PIPE 3.0, Base 2.1 4.2.1.3); one RxStatus for the PCLK, so every
    // symbol of it
    assign rx_err          = (rx_status[l] == 3'b100) || (rx_status[l] == 3'b111);
    assign tx_elec_idle[l] = (state != L0) || (&tx_nosig);

    for (genvar b = 0; b < BYTES; b++) begin : g_b
      localparam int S = BYTES*l + b;

      assign tx_nosig[b]        = (vh_tx[S] === vh_sym_t'(NOSIG_SYM));
      assign tx_data [8*S +: 8] = tx_nosig[b] ? 8'h00 : vh_tx[S].data;
      assign tx_datak[S]        = tx_nosig[b] ? 1'b0  : vh_tx[S].k;

      assign vh_rx[S]           = {rx_ok && rx_err,                                    // .err
                                   rx_ok ? {rx_datak[S], rx_data[8*S +: 8]} : NOSIG_SYM};   // .sym
    end
  end

  //------------------------------------------------------------------
  // The PIPE rules the adapter keeps (PIPE 3.0, Base 2.1 4.2.6.1)
  //------------------------------------------------------------------
  // Concurrent assertions; on Icarus, which has none, the same rules as
  // immediate assertions (below). Keep the two alike
`ifndef __ICARUS__
  // receiver detection only in P1, with the transmitter idle, and held until
  // PhyStatus answers it
  a_det_p1: assert property (@(posedge pclk) disable iff (!rst_n)
      tx_detect_rx |-> (powerdown == P1) && (&tx_elec_idle))
    else $fatal(1, "pipe_mac_adapter: TxDetectRx outside P1 or with TX active");

  a_det_held: assert property (@(posedge pclk) disable iff (!rst_n)
      $fell(tx_detect_rx) |-> $past(phy_status === 1'b1))
    else $fatal(1, "pipe_mac_adapter: TxDetectRx dropped before PhyStatus");

  // P0 only after a receiver was found
  a_p0_found: assert property (@(posedge pclk) disable iff (!rst_n)
      $rose(powerdown == P0) |-> $past(rx_status[0] == 3'b011 && phy_status))
    else $fatal(1, "pipe_mac_adapter: P0 without a receiver");

  // data only in P0; a rate change only when the model was idle
  a_tx_p0: assert property (@(posedge pclk) disable iff (!rst_n)
      !(&tx_elec_idle) |-> (powerdown == P0))
    else $fatal(1, "pipe_mac_adapter: TX active outside P0");

  a_rate_idle: assert property (@(posedge pclk) disable iff (!rst_n)
      $changed(rate) |-> $past(&tx_elec_idle))
    else $fatal(1, "pipe_mac_adapter: Rate change asked with TX active");

  // the PHY: it answers, only when asked, and drives no X out of Reset
  a_phy_answers: assert property (@(posedge pclk) disable iff (!rst_n)
      wait_cnt < PHYSTATUS_TO)
    else $fatal(1, "pipe_mac_adapter: no PhyStatus in %0d PCLK (state %s)", PHYSTATUS_TO,
                state.name());

  a_phy_asked: assert property (@(posedge pclk) disable iff (!rst_n)
      (phy_status === 1'b1) |-> (state inside {RESET, PHY_RDY, DETECT, TO_P0, RATE}))
    else $fatal(1, "pipe_mac_adapter: PhyStatus unasked (state %s)", state.name());

  a_phy_known: assert property (@(posedge pclk) disable iff (!rst_n)
      !mac_reset |-> !$isunknown({phy_status, rx_status}))
    else $fatal(1, "pipe_mac_adapter: PhyStatus or RxStatus unknown");
`else
  // Icarus: immediate assertions at the PCLK edge read the values before the
  // edge, as a concurrent assertion samples them; the _q flops hold the PCLK
  // before ($past, $rose, $fell, $changed)
  logic det_q;    // TxDetectRx
  logic stat_q;   // PhyStatus
  logic found_q;  // a receiver, answered
  logic p0_q;     // in P0
  logic rate_q;
  logic idle_q;   // TX idle on every lane

  always_ff @(posedge pclk) begin
    det_q   <= tx_detect_rx;
    stat_q  <= (phy_status === 1'b1);
    found_q <= (rx_status[0] == 3'b011) && (phy_status === 1'b1);
    p0_q    <= (powerdown == P0);
    rate_q  <= rate;
    idle_q  <= &tx_elec_idle;
  end

  always @(posedge pclk) begin
    if (rst_n) begin
      // receiver detection only in P1, with the transmitter idle, and held
      // until PhyStatus answers it
      if (tx_detect_rx) begin
        a_det_p1: assert ((powerdown == P1) && (&tx_elec_idle))
          else $fatal(1, "pipe_mac_adapter: TxDetectRx outside P1 or with TX active");
      end
      if (det_q && !tx_detect_rx) begin
        a_det_held: assert (stat_q)
          else $fatal(1, "pipe_mac_adapter: TxDetectRx dropped before PhyStatus");
      end

      // P0 only after a receiver was found
      if ((powerdown == P0) && !p0_q) begin
        a_p0_found: assert (found_q)
          else $fatal(1, "pipe_mac_adapter: P0 without a receiver");
      end

      // data only in P0; a rate change only when the model was idle
      if (!(&tx_elec_idle)) begin
        a_tx_p0: assert (powerdown == P0)
          else $fatal(1, "pipe_mac_adapter: TX active outside P0");
      end
      if (rate != rate_q) begin
        a_rate_idle: assert (idle_q)
          else $fatal(1, "pipe_mac_adapter: Rate change asked with TX active");
      end

      // the PHY: it answers, only when asked, and drives no X out of Reset
      a_phy_answers: assert (wait_cnt < PHYSTATUS_TO)
        else $fatal(1, "pipe_mac_adapter: no PhyStatus in %0d PCLK (state %s)", PHYSTATUS_TO,
                    state.name());
      if (phy_status === 1'b1) begin
        a_phy_asked: assert ((state != QUIET) && (state != L0))
          else $fatal(1, "pipe_mac_adapter: PhyStatus unasked (state %s)", state.name());
      end
      if (!mac_reset) begin
        a_phy_known: assert (!$isunknown({phy_status, rx_status}))
          else $fatal(1, "pipe_mac_adapter: PhyStatus or RxStatus unknown");
      end
    end
  end
`endif

endmodule: pipe_mac_adapter

// -----------------------------------------------------------------------------
// Project:     openPCIE_BFM
// Description: PCIE simulation model on pcieVHost
// Version:     1.0
// Date:        Nov 2, 2026
// -----------------------------------------------------------------------------
