`timescale 1ps/1fs

module top_tb #(
  parameter int EB_DEPTH   = 16,
  parameter int EB_PREFILL = 2
);

  import uvm_pkg::*;
  import usb_phy_pkg::*;
  import usb_tb_pkg::*;


  // ----------------------------------------------------------
  // PHY clock: nominal 480 MHz
  // ----------------------------------------------------------

  bit clk = 0;

  always #1041.666667 clk = ~clk;


  // ----------------------------------------------------------
  // Testbench interface
  // ----------------------------------------------------------

  usb_if vif(clk);

  initial
    vif.cycle_count = 0;

  always @(posedge clk)
    vif.cycle_count <= vif.cycle_count + 1;


  // ----------------------------------------------------------
  // SIE clock enable
  // ----------------------------------------------------------

  logic unused_sie_clk;
  logic raw_sie_clk_en;

  usb_sie_clk_gen #(
    .DIV(8)
  ) sie_clock (
    .clk        (clk),
    .rst_n      (vif.rst_n),
    .sie_clk    (unused_sie_clk),
    .sie_clk_en (raw_sie_clk_en)
  );

  assign vif.sie_clk_en = raw_sie_clk_en & vif.sie_gate;


  // ----------------------------------------------------------
  // Assertions
  // ----------------------------------------------------------

  usb_assertions assertions(vif);


  // ----------------------------------------------------------
  // PHY DUT
  //
  // Removed from phy_top port connections:
  //   tx_valid
  //   RxError
  //   LineState
  //
  // These are observed as internal DUT signals below.
  // ----------------------------------------------------------

  phy_top #(
    .EB_DEPTH   (EB_DEPTH),
    .EB_PREFILL (EB_PREFILL)
  ) dut (

    // Clock and reset

    .clk              (clk),
    .rst_n            (vif.rst_n),

    // Speed capability and SIE enable

    .usb_speed        (vif.speed),
    .sie_clk_en       (vif.sie_clk_en),

    // Device-control inputs

.connect_en       (vif.connect_en),
.hs_squelch       (vif.hs_squelch),
.wakeup_req       (vif.wakeup_req),
.test_sel         (vif.test_sel),
.test_mode_active (vif.test_mode_active),

// Device-control outputs

.phy_speed        (vif.phy_speed),
.pu_en            (vif.pu_en),
.hs_term_en       (vif.hs_term_en),
.chirp_k_en       (vif.chirp_k_en),
.resume_k_en      (vif.resume_k_en),
.suspended        (vif.suspended),
.bus_idle         (vif.bus_idle),  

// PHY transmitter outputs

    .dp               (vif.dp),
    .dm               (vif.dm),

    // Analog receiver digital outputs / peer inputs

    .analog_d_plus    (vif.analog_dp),
    .analog_d_minus   (vif.analog_dm),

    // SIE-to-PHY transmit interface

    .sof_packet       (vif.sof),
    .sie_data         (vif.sie_data),
    .sie_valid        (vif.sie_valid),
    .sie_sop          (vif.sie_sop),
    .sie_eop          (vif.sie_eop),
    .sie_ready        (vif.sie_ready),

    // PHY-to-SIE receive interface

    .DataOut          (vif.data_out),
    .RxValid          (vif.rx_valid),
    .RxActive         (vif.rx_active),

    // Byte-qualified RX packet markers

    .rx_sop           (vif.rx_sop),
    .rx_eop           (vif.rx_eop),

    // Individual RX status outputs

    .rx_stuff_err     (vif.rx_stuff_err),
    .rx_align_err     (vif.rx_align_err),
    .rx_line_err      (vif.rx_line_err),
    .rx_sync_err      (vif.rx_sync_err),
    .rx_bus_reset     (vif.rx_bus_reset)

  );


  // ----------------------------------------------------------
  // Internal observation taps for removed top-level ports
  //
  // These assignments assume the updated phy_top retains the
  // exact internal names:
  //   tx_valid
  //   RxError
  //   LineState
  //
  // They are verification observations, not PHY ports.
  // ----------------------------------------------------------

  assign vif.tx_valid  = dut.tx_valid;
  assign vif.rx_error  = dut.RxError;
  assign vif.line_state = dut.LineState;


  // ----------------------------------------------------------
  // Elastic-buffer reference checker
  // ----------------------------------------------------------

  eb_reference_checker #(
    .DEPTH   (EB_DEPTH),
    .PREFILL (EB_PREFILL)
  ) eb_checker (

    .clk             (clk),
    .rst_n           (vif.rst_n),
    .sie_clk_en      (vif.sie_clk_en),

    // Inputs from RX control toward the elastic buffer

    .in_active       (dut.dut_rx.ctl_active),
    .in_valid        (dut.dut_rx.ctl_valid),
    .in_data         (dut.dut_rx.ctl_data),
    .in_sop          (dut.dut_rx.ctl_sop),
    .in_eop          (dut.dut_rx.ctl_eop),
    .in_error        (dut.dut_rx.ctl_error),
    .in_stuff_err    (dut.dut_rx.ctl_stuff_err),
    .in_align_err    (dut.dut_rx.ctl_align_err),
    .in_line_err     (dut.dut_rx.ctl_line_err),

    // SIE-facing outputs

    .DataOut         (vif.data_out),
    .RxValid         (vif.rx_valid),
    .RxActive        (vif.rx_active),
    .RxError         (vif.rx_error),
    .rx_sop          (vif.rx_sop),
    .rx_eop          (vif.rx_eop),
    .rx_stuff_err    (vif.rx_stuff_err),
    .rx_align_err    (vif.rx_align_err),
    .rx_line_err     (vif.rx_line_err),
    .rx_eb_overflow  (dut.rx_eb_overflow)

  );


  // ----------------------------------------------------------
  // Existing internal debug / verification taps
  //
  // Hierarchical access is placed in this module rather than
  // inside the UVM package.
  // ----------------------------------------------------------

  assign vif.phy01_eb_level =
    dut.dut_rx.u_eb.level;

  assign vif.phy01_selected_speed =
    dut.speed;

  assign vif.rx_eb_overflow =
    dut.rx_eb_overflow;

  assign vif.cdr_strobe =
    dut.recovered_bit_clk;

  assign vif.tx_underrun =
    dut.dut_tx.tx_underrun;

  assign vif.ctrl_drain =
    dut.dut_rx.u_ctrl.drain;

  assign vif.ctrl_sync_search_en =
    dut.dut_rx.u_ctrl.sync_search_en;

  assign vif.ctrl_line_j =
    dut.dut_rx.line_j;


  // ----------------------------------------------------------
  // Initial interface values and UVM start
  // ----------------------------------------------------------

  initial begin

    vif.rst_n      = 0;
    vif.sie_gate   = 1;
    vif.diag_mode  = 0;

    vif.sie_valid  = 0;
    vif.sie_data   = 0;
    vif.sie_sop    = 0;
    vif.sie_eop    = 0;
    vif.sof        = 0;

    vif.speed      = FS;

    vif.analog_dp  = 1;
    vif.analog_dm  = 0;

    vif.connect_en = 0;
    vif.hs_squelch = 1;
    vif.wakeup_req = 0;
 //   vif.test_sel   = 0;
    vif.test_mode_active = 1'b0;
vif.test_sel         = 8'h00;

    uvm_config_db#(virtual usb_if)::set(
      null,
      "*",
      "vif",
      vif
    );

    run_test();

  end


  // ----------------------------------------------------------
  // SimVision waveform dump
  // ----------------------------------------------------------

  initial begin : WAVEFORM_DUMP

    $shm_open("wave.shm");
    $shm_probe("ACTMF");

  end

endmodule
