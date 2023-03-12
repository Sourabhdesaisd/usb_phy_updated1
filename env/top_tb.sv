`timescale 1ps/1fs



module top_tb #(parameter int EB_DEPTH = 16, EB_PREFILL = 2);

  import uvm_pkg::*;
  import usb_phy_pkg::*;
  import usb_tb_pkg::*;

  bit clk = 1'b0;

  // 480 MHz nominal PHY clock; half period is 1041.666667 ps.
  always #1041.666667 clk = ~clk;

  usb_if vif(clk);

  logic unused_sie_clk;
  logic raw_sie_clk_en;
  logic cdr_dp_in;
  logic cdr_dm_in;

  // Free-running count used by monitors and scoreboards.
  initial vif.cycle_count = 0;
  always @(posedge clk)
    vif.cycle_count <= vif.cycle_count + 1;

  // The SIE interface is represented in the single PHY clock domain by an
  // enable pulse every eight PHY clocks (480 MHz / 8 = 60 MHz).
  usb_sie_clk_gen #(.DIV(8)) sie_clock (
    .clk        (clk),
    .rst_n      (vif.rst_n),
    .sie_clk    (unused_sie_clk),
    .sie_clk_en (raw_sie_clk_en)
  );

  assign vif.sie_clk_en = raw_sie_clk_en & vif.sie_gate;

  // Assertions sample only testbench/DUT interface signals.
  usb_assertions assertions (vif);

  // DUT: all public phy_top ports are connected explicitly.
  phy_top #(
    .EB_DEPTH   (EB_DEPTH),
    .EB_PREFILL (EB_PREFILL)
  ) dut (
    .clk            (clk),
    .rst_n          (vif.rst_n),
    .usb_speed      (vif.speed),
    .sie_clk_en     (vif.sie_clk_en),

    // TX line outputs.
    .dp             (vif.dp),
    .dm             (vif.dm),
    .tx_valid       (vif.tx_valid),

    // Analog receiver inputs are selected by the testbench mux below.
    .analog_d_plus  (cdr_dp_in),
    .analog_d_minus (cdr_dm_in),

    // USB HS test-mode selector.
    .test_sel       (vif.test_sel),

    // Speed and power-control inputs.
    .connect_en     (vif.connect_en),
    .hs_squelch     (vif.hs_squelch),
    .wakeup_req     (vif.wakeup_req),

    // SIE transmit interface.
    .sof_packet     (vif.sof),
    .sie_data       (vif.sie_data),
    .sie_valid      (vif.sie_valid),
    .sie_sop        (vif.sie_sop),
    .sie_eop        (vif.sie_eop),
    .sie_ready      (vif.sie_ready),

    // SIE receive interface.
    .DataOut        (vif.data_out),
    .RxValid        (vif.rx_valid),
    .RxActive       (vif.rx_active),
    .RxError        (vif.rx_error),
    .LineState      (vif.line_state),
    .rx_sop         (vif.rx_sop),
    .rx_eop          (vif.rx_eop),
    .rx_stuff_err   (vif.rx_stuff_err),
    .rx_align_err   (vif.rx_align_err),
    .rx_line_err    (vif.rx_line_err),
    .rx_sync_err    (vif.rx_sync_err),
    .rx_bus_reset   (vif.rx_bus_reset),

    // Speed and power-control outputs.
    .phy_speed      (vif.phy_speed),
    .pu_en          (vif.pu_en),
    .hs_term_en     (vif.hs_term_en),
    .chirp_k_en     (vif.chirp_k_en),
    .resume_k_en    (vif.resume_k_en),
    .suspended      (vif.suspended)
  );

  // Diagnostic-only white-box taps retained for existing directed tests.
  // These signals are observations, not golden/reference-model inputs.
  //
  // EB level: used only by the reset-with-queued-data diagnostic test.
  assign vif.phy01_eb_level = dut.dut_rx.u_eb.level;

  // Legacy PHY-01 speed observation is driven from the public negotiated-speed
  // output, not from the internal speed-control net.
  assign vif.phy01_selected_speed = vif.phy_speed;

  // rx_eb_overflow is an output of phy_rx_top but is not promoted to a
  // top-level phy_top port in this RTL revision.
  assign vif.rx_eb_overflow = dut.rx_eb_overflow;

  // CDR recovered-bit strobe and TX underrun are internal diagnostics; the
  // public interface does not currently export either signal.
  assign vif.cdr_strobe  = dut.recovered_bit_clk;
  assign vif.tx_underrun = dut.dut_tx.tx_underrun;

  // Optional digital TX-to-CDR loopback. External analog stimulus is selected
  // only when loopback_enable is low.
  assign cdr_dp_in = vif.loopback_enable ? vif.dp : vif.analog_dp;
  assign cdr_dm_in = vif.loopback_enable ? vif.dm : vif.analog_dm;

  // Initialize the testbench interface before UVM starts.
  initial begin : TB_INIT
    vif.rst_n           = 1'b0;
    vif.sie_gate        = 1'b1;
    vif.diag_mode       = 1'b0;

    vif.sie_valid       = 1'b0;
    vif.sie_data        = '0;
    vif.sie_sop         = 1'b0;
    vif.sie_eop         = 1'b0;
    vif.sof             = 1'b0;

    // Default static device capability; individual tests select LS/FS/HS.
    vif.speed           = FS;

    // Keep the device disconnected until usb_link_session::bring_up() runs.
    vif.connect_en      = 1'b0;

    // No HS envelope is present while the bus is idle.
    vif.hs_squelch      = 1'b1;
    vif.wakeup_req      = 1'b0;

    // Default FS idle/J line state. Peer sequences override this during RX.
    vif.analog_dp       = 1'b1;
    vif.analog_dm       = 1'b0;

    vif.loopback_enable = 1'b0;
    vif.test_sel        = 3'd0;

    uvm_config_db#(virtual usb_if)::set(
      null,
      "*",
      "vif",
      vif
    );

    run_test();
  end

  // SimVision waveform dump.
  initial begin : WAVEFORM_DUMP
    $shm_open("wave.shm");
    $shm_probe("ACTMF");
  end

endmodule

