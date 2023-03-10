interface usb_if(input logic clk);
  import usb_phy_pkg::*;
  logic rst_n, sie_clk_en, sie_gate, diag_mode;
  int unsigned sie_violation_count;
  longint unsigned cycle_count;
  speed_t speed;
  logic sof, sie_valid, sie_sop, sie_eop, sie_ready;
  logic [7:0] sie_data, data_out;
  logic dp, dm, tx_valid, analog_dp, analog_dm;
  logic rx_valid, rx_active, rx_error, rx_sop, rx_eop;
  logic [1:0] line_state;
  logic rx_stuff_err, rx_align_err, rx_line_err, rx_sync_err, rx_bus_reset;
  logic rx_eb_overflow, cdr_strobe, tx_underrun;
  // PHY-01 observation taps, driven in top_tb.
  logic [31:0] phy01_eb_level;
  logic [1:0]  phy01_selected_speed;

  logic loopback_enable;
  logic [2:0] test_sel; // USB 2.0 HS device TEST_MODE selector (0=off)
endinterface

