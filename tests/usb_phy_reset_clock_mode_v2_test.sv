// PHY-01 incremental test for the scoreboard-update environment.
// Include this file AFTER usb_fault_tests.sv in usb_tb_pkg.sv.
// Uses the existing reset_during_tx() helper and scoreboard.
class usb_phy_reset_clock_mode_v2_test extends usb_phy_reset_inflight_test;
  `uvm_component_utils(usb_phy_reset_clock_mode_v2_test)

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  task check_sie_enable();
    int last_cycle, seen;
    last_cycle = -1; seen = 0;
    for (int cycle = 0; cycle < 96; cycle++) begin
      @(posedge vif.clk);
      if (vif.sie_clk_en === 1'b1) begin
        if (last_cycle >= 0 && cycle - last_cycle != 8)
          `uvm_error("PHY01_SIE_CLK", $sformatf("Expected 8 PHY clocks between SIE enables; got %0d", cycle-last_cycle))
        last_cycle = cycle; seen++;
      end else if (vif.sie_clk_en !== 1'b0)
        `uvm_error("PHY01_SIE_CLK", "sie_clk_en is unknown")
    end
    if (seen < 11) `uvm_error("PHY01_SIE_CLK", $sformatf("Only %0d SIE enables observed", seen))
    `uvm_info("PHY01_SIE_CLK", $sformatf("Observed %0d SIE enables", seen), UVM_LOW)
  endtask

  task check_reset_values();
    if (vif.tx_valid !== 1'b0)
      `uvm_error("PHY01_RESET", "tx_valid must be low during reset")
    if ({vif.rx_valid,vif.rx_active,vif.rx_error,vif.rx_sop,vif.rx_eop} !== 5'b0)
      `uvm_error("PHY01_RESET", "RX valid/active/error or markers not cleared during reset")
    if ({vif.rx_stuff_err,vif.rx_align_err,vif.rx_line_err,vif.rx_sync_err,vif.rx_bus_reset,vif.rx_eb_overflow} !== 6'b0)
      `uvm_error("PHY01_RESET", "RX status flags not cleared during reset")
  endtask

  // Drive a packet for a chosen number of symbols, then assert reset. The
  // source returns to idle immediately; it does not send the packet tail.
  task reset_during_rx(int symbol_offset, bit stall_sie);
    usb_packet p; logic [1:0] bits[$], idle; int cpb;
    cpb = usb_model::clocks_per_bit(vif.speed);
    p = packet(8'h55, 32); usb_model::encode(p, bits);
    idle = (vif.speed == HS) ? 2'b00 : usb_model::symbol(vif.speed, 1);
    vif.diag_mode = 1;
    if (stall_sie) vif.sie_gate = 0;
    @(negedge vif.clk);
    for (int s = 0; s < symbol_offset && s < bits.size(); s++) begin
      {vif.analog_dp,vif.analog_dm} = bits[s];
      repeat(cpb) @(negedge vif.clk);
    end
    if (stall_sie && top_tb.dut.dut_rx.u_eb.level == 0)
      `uvm_error("PHY01_QUEUED", "No elastic-buffer token was queued before reset")
    vif.rst_n = 0;
    {vif.analog_dp,vif.analog_dm} = idle;
    repeat(20) @(negedge vif.clk);
    check_reset_values();
    vif.rst_n = 1; vif.sie_gate = 1;
    repeat(4000) @(negedge vif.clk);
    if (vif.rx_active !== 1'b0 || vif.rx_valid !== 1'b0 || vif.rx_error !== 1'b0)
      `uvm_error("PHY01_RX_STALE", "RX output remained active after reset and idle")
    vif.diag_mode = 0;
    send_rx(packet(8'h5a, 3));
  endtask

  task check_idle_speed_changes();
    for (int s = 0; s < 3; s++) begin
      @(negedge vif.clk);
      vif.speed = speed_t'(s);
      {vif.analog_dp,vif.analog_dm} = (s == 2) ? 2'b00 : usb_model::symbol(vif.speed, 1);
      repeat(80) @(negedge vif.clk);
      if (vif.tx_valid !== 1'b0 || vif.rx_active !== 1'b0)
        `uvm_error("PHY01_SPEED", $sformatf("PHY not idle before speed %0d packet", s))
      send_tx(packet(8'h3c));
      send_rx(packet(8'hc3, 2));
    end
    // Reserved input encoding: inspect the top-level selected speed.
    @(negedge vif.clk); vif.speed = speed_t'(2'b11);
    {vif.analog_dp,vif.analog_dm} = 2'b10;
    repeat(80) @(negedge vif.clk);
    if (top_tb.dut.speed !== FS)
      `uvm_error("PHY01_RESERVED", "Reserved usb_speed did not select FS internally")
    `uvm_info("PHY01_RESERVED", "Checked reserved-speed mapping to FS", UVM_LOW)
    @(negedge vif.clk); vif.speed = FS;
    repeat(80) @(negedge vif.clk);
    send_tx(packet(8'h69));
    send_rx(packet(8'h96, 2));
  endtask

  task run_phase(uvm_phase phase);
    int sync_len;
    phase.raise_objection(this);
    initialize();
    sync_len = (vif.speed == HS) ? 32 : 8;
    check_sie_enable();
    @(negedge vif.clk); vif.rst_n = 0;
    repeat(20) @(negedge vif.clk); check_reset_values();
    vif.rst_n = 1; repeat(80) @(negedge vif.clk);
    send_tx(packet(8'h55)); send_rx(packet(8'h33, 2));

    // Existing helper drives an intentionally interrupted packet in diag mode
    // and sends a normally scored clean TX packet after each reset.
    reset_during_tx(1, 8'h00);                   // early SYNC
    reset_during_tx(sync_len+3, 8'h00);          // data
    reset_during_tx(sync_len+8, 8'hfc);          // near trailing stuff
    reset_during_tx(sync_len+10, 8'h00);         // near EOP

    reset_during_rx(2, 0);                      // early SYNC
    reset_during_rx(sync_len+40, 0);            // data
    reset_during_rx(sync_len+256, 0);           // near EOP
    reset_during_rx(sync_len+80, 1);             // queued EB tokens
    check_idle_speed_changes();
    phase.drop_objection(this);
  endtask
endclass
