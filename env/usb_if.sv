// USB 2.0 PHY UVM interface
//
// /   Testbench/agents drive: rst_n, sie_clk_en gate, cap_speed (legacy name speed),
//   SIE TX inputs, analog peer inputs, connect_en, hs_squelch, wakeup_req,
//   test_sel and loopback_enable.
//
//   DUT drives: dp/dm/tx_valid, sie_ready, RX outputs, negotiated phy_speed,
//   power-control outputs and status outputs.


interface usb_if(input logic clk);
  import usb_phy_pkg::*;

  // Clock/reset and testbench controls.
  logic rst_n;
  logic sie_clk_en;
  logic sie_gate;
  logic diag_mode;
  int unsigned sie_violation_count;
  longint unsigned cycle_count;

  // Static device speed capability, connected to phy_top.usb_speed.
  // Keep the legacy name 'speed' to avoid breaking existing test configuration.
  // This is NOT the negotiated runtime speed after reset/chirp.
  speed_t speed;

  // Negotiated runtime PHY speed, driven by phy_top.phy_speed.
  speed_t phy_speed;

  // SIE TX interface: testbench drives, DUT consumes.
  logic sof;
  logic sie_valid;
  logic sie_sop;
  logic sie_eop;
  logic sie_ready;
  logic [7:0] sie_data;

  // DUT TX physical outputs.
  logic dp;
  logic dm;
  logic tx_valid;

  // External USB peer / AFE-to-CDR inputs.
  logic analog_dp;
  logic analog_dm;

  // Speed/power-control inputs to phy_top.
  // connect_en: VBUS-valid / soft-connect indication.
  // hs_squelch: 1 means no valid HS differential signal is present.
  // wakeup_req: protocol/device-framework remote-wakeup request.
  logic connect_en;
  logic hs_squelch;
  logic wakeup_req;

  // Speed/power-control outputs from phy_top.
  logic pu_en;
  logic hs_term_en;
  logic chirp_k_en;
  logic resume_k_en;
  logic suspended;

  // SIE RX outputs from DUT.
  logic [7:0] data_out;
  logic rx_valid;
  logic rx_active;
  logic rx_error;
  logic [1:0] line_state;
  logic rx_sop;
  logic rx_eop;
  logic rx_stuff_err;
  logic rx_align_err;
  logic rx_line_err;
  logic rx_sync_err;
  logic rx_bus_reset;

  // Verification/diagnostic observation signals.
  logic rx_eb_overflow;
  logic cdr_strobe;
  logic tx_underrun;
  logic [31:0] phy01_eb_level;
  speed_t phy01_selected_speed;

  // Testbench-only routing/control.
  // loopback_enable=1 routes DUT dp/dm to CDR inputs in top_tb.
  logic loopback_enable;

  // USB 2.0 device TEST_MODE selector from protocol-layer test stimulus.
  // 0=normal; 1=Test_J; 2=Test_K; 3=Test_SE0_NAK; 4=Test_Packet.
  logic [2:0] test_sel;

endinterface

