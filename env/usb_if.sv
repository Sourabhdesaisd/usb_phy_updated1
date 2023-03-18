interface usb_if(input logic clk);

  import usb_phy_pkg::*;


  // ----------------------------------------------------------
  // Reset, clock enable and testbench controls
  // ----------------------------------------------------------

  logic rst_n;
  logic sie_clk_en;
  logic sie_gate;
  logic diag_mode;

  int unsigned     sie_violation_count;
  longint unsigned cycle_count;


  // ----------------------------------------------------------
  // Device speed capability and active PHY speed
  // ----------------------------------------------------------

  speed_t speed;
  speed_t phy_speed;


  // ----------------------------------------------------------
  // Device-control inputs
  // ----------------------------------------------------------

  logic connect_en;
  logic hs_squelch;
  logic wakeup_req;

  logic       test_mode_active;
logic [7:0] test_sel;
logic       bus_idle;


  // ----------------------------------------------------------
  // Device-control outputs
  // ----------------------------------------------------------

  logic pu_en;
  logic hs_term_en;
  logic chirp_k_en;
  logic resume_k_en;
  logic suspended;


  // ----------------------------------------------------------
  // SIE-to-PHY TX interface
  // ----------------------------------------------------------

  logic sof;

  logic sie_valid;
  logic sie_sop;
  logic sie_eop;
  logic sie_ready;

  logic [7:0] sie_data;


  // ----------------------------------------------------------
  // PHY-to-SIE RX interface
  // ----------------------------------------------------------

  logic [7:0] data_out;

  logic rx_valid;
  logic rx_active;
  logic rx_sop;
  logic rx_eop;

  // Individual RX error/status outputs remain PHY ports.

  logic rx_stuff_err;
  logic rx_align_err;
  logic rx_line_err;
  logic rx_sync_err;
  logic rx_bus_reset;


  // ----------------------------------------------------------
  // Digital PHY line signals
  // ----------------------------------------------------------

  logic dp;
  logic dm;

  logic analog_dp;
  logic analog_dm;


  // ----------------------------------------------------------
  // Internal DUT observations
  //
  // These are NOT phy_top ports in the updated RTL.
  //
  // top_tb.sv connects them using:
  //
  //   vif.tx_valid   <- dut.tx_valid
  //   vif.rx_error   <- dut.RxError
  //   vif.line_state <- dut.LineState
  //
  // Existing testbench monitors and checks may use them as
  // internal verification observations.
  // ----------------------------------------------------------

  logic       tx_valid;
  logic       rx_error;
  logic [1:0] line_state;


  // ----------------------------------------------------------
  // Other internal verification taps
  // ----------------------------------------------------------

  logic rx_eb_overflow;
  logic cdr_strobe;
  logic tx_underrun;

  // PHY-01 reset / elastic-buffer observations.

  logic [31:0] phy01_eb_level;
  logic [1:0]  phy01_selected_speed;

  // RX drain observations.

  logic ctrl_drain;
  logic ctrl_sync_search_en;
  logic ctrl_line_j;

endinterface
