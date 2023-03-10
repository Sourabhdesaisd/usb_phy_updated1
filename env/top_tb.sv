`timescale 1ps/1fs
module top_tb #(parameter int EB_DEPTH=16, EB_PREFILL=2);
  import uvm_pkg::*;
  import usb_phy_pkg::*;
  import usb_tb_pkg::*;
  bit clk=0;
  // 480 MHz nominal; 1 ps timescale / 1 fs precision.
  always #1041.666667 clk=~clk;
  usb_if vif(clk);
  initial vif.cycle_count=0;
  always @(posedge clk) vif.cycle_count <= vif.cycle_count+1;
  logic unused_sie_clk, raw_sie_clk_en;
  logic cdr_dp_in;
  logic cdr_dm_in;
  usb_sie_clk_gen #(.DIV(8)) sie_clock(.clk(clk),.rst_n(vif.rst_n),
    .sie_clk(unused_sie_clk),.sie_clk_en(raw_sie_clk_en));
  assign vif.sie_clk_en = raw_sie_clk_en & vif.sie_gate;
  usb_assertions assertions(vif);
  phy_top #(.EB_DEPTH(EB_DEPTH),.EB_PREFILL(EB_PREFILL)) dut(.clk(clk),.rst_n(vif.rst_n),.usb_speed(vif.speed),.sie_clk_en(vif.sie_clk_en),
    .dp(vif.dp),.dm(vif.dm),.tx_valid(vif.tx_valid),
    .analog_d_plus(cdr_dp_in),.analog_d_minus(cdr_dm_in),.test_sel(vif.test_sel),
    .sof_packet(vif.sof),.sie_data(vif.sie_data),.sie_valid(vif.sie_valid),
    .sie_sop(vif.sie_sop),.sie_eop(vif.sie_eop),.sie_ready(vif.sie_ready),
    .DataOut(vif.data_out),.RxValid(vif.rx_valid),.RxActive(vif.rx_active),.RxError(vif.rx_error),
    .LineState(vif.line_state),.rx_sop(vif.rx_sop),.rx_eop(vif.rx_eop),
    .rx_stuff_err(vif.rx_stuff_err),.rx_align_err(vif.rx_align_err),
    .rx_line_err(vif.rx_line_err),.rx_sync_err(vif.rx_sync_err),.rx_bus_reset(vif.rx_bus_reset));
  eb_reference_checker #(.DEPTH(EB_DEPTH),.PREFILL(EB_PREFILL)) eb_checker (
    .clk(clk), .rst_n(vif.rst_n), .sie_clk_en(vif.sie_clk_en),
    .in_active(dut.dut_rx.ctl_active), .in_valid(dut.dut_rx.ctl_valid),
    .in_data(dut.dut_rx.ctl_data), .in_sop(dut.dut_rx.ctl_sop), .in_eop(dut.dut_rx.ctl_eop),
    .in_error(dut.dut_rx.ctl_error), .in_stuff_err(dut.dut_rx.ctl_stuff_err),
    .in_align_err(dut.dut_rx.ctl_align_err), .in_line_err(dut.dut_rx.ctl_line_err),
    .DataOut(vif.data_out), .RxValid(vif.rx_valid), .RxActive(vif.rx_active),
    .RxError(vif.rx_error), .rx_sop(vif.rx_sop), .rx_eop(vif.rx_eop),
    .rx_stuff_err(vif.rx_stuff_err), .rx_align_err(vif.rx_align_err),
    .rx_line_err(vif.rx_line_err), .rx_eb_overflow(dut.rx_eb_overflow));
  // Hierarchical DUT access belongs in the module, not the UVM package.
  assign vif.phy01_eb_level = dut.dut_rx.u_eb.level;
  assign vif.phy01_selected_speed = dut.speed;
  assign vif.rx_eb_overflow = dut.rx_eb_overflow;
  assign vif.cdr_strobe = dut.recovered_bit_clk;
  assign vif.tx_underrun = dut.dut_tx.tx_underrun;

  assign cdr_dp_in = vif.loopback_enable ? vif.dp : vif.analog_dp;
  assign cdr_dm_in = vif.loopback_enable ? vif.dm : vif.analog_dm;

initial begin

  vif.rst_n           = 1'b0;
  vif.sie_gate        = 1'b1;
  vif.diag_mode       = 1'b0;
  vif.sie_valid       = 1'b0;
  vif.sie_data        = '0;
  vif.sie_sop         = 1'b0;
  vif.sie_eop         = 1'b0;
  vif.sof             = 1'b0;
  vif.speed           = FS;
  vif.analog_dp       = 1'b1;
  vif.analog_dm       = 1'b0;
  vif.loopback_enable = 1'b0;
  vif.test_sel        = 3'd0;

  // Publish virtual interface to all UVM components.
  uvm_config_db#(virtual usb_if)::set(
    null,
    "*",
    "vif",
    vif
  );

  run_test();

end
    // --------------------------------------------------
  // SimVision waveform dump
  // --------------------------------------------------

  initial begin : WAVEFORM_DUMP

    $shm_open("wave.shm");
    $shm_probe("ACTMF");

  end

endmodule

