// Exercise short-packet release, prefill, ordered bytes, and status propagation
// at LS, FS and HS. HS RX is deliberately attempted and must fail visibly if
// the current RTL does not supply recovered HS samples.
class usb_phy_elastic_buffer_test extends usb_phy_base_test;
  `uvm_component_utils(usb_phy_elastic_buffer_test)

  function new(string name="usb_phy_elastic_buffer_test", uvm_component parent=null);
    super.new(name,parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    byte unsigned payload[$];
    int period;
    int expected_packets;
    phase.raise_objection(this);
    wait (env_cfg.phy_cfg.vif.rst_n === 1'b1);
    // Run at HS as well. Valid peer bytes are scored by the base test's
    // HS expected-byte mode; missing HS decode must be reported as a failure.
    env.scoreboard.require_expected_rx = 1;
    period=env_cfg.usb_bfm_cfg.default_bit_time_cycles;
    expected_packets=0;
    repeat(period*10) @(posedge env_cfg.phy_cfg.vif.clk);

    for (int n=1;n<=4;n++) begin
      if (n==3) continue;
      payload.delete();
      for (int i=0;i<n;i++) payload.push_back(8'(8'h2d+i));
      expected_packets++;
      env.usb_ag.send_packet(payload);
      for (int t=0;t<period*15 &&
                       env.scoreboard.rx_eop_count<expected_packets;t++)
        @(posedge env_cfg.phy_cfg.vif.clk);
      // The status token follows the last data byte and closes RxActive one
      // further SIE edge later.
      repeat(32) @(posedge env_cfg.phy_cfg.vif.clk);
      if (env.scoreboard.rx_eop_count != expected_packets)
        `uvm_error("EB_TEST",$sformatf("Expected %0d complete RX packets, saw %0d",
                    expected_packets,env.scoreboard.rx_eop_count))
      if (env_cfg.phy_cfg.vif.RxActive !== 1'b0)
        `uvm_error("EB_TEST","RxActive did not close after elastic-buffer end token")
      if (env.scoreboard.rx_eb_overflow_count != 0 ||
          env.scoreboard.rx_error_count != 0)
        `uvm_error("EB_TEST","Unexpected overflow or RxError on clean packet")
      repeat(period*4) @(posedge env_cfg.phy_cfg.vif.clk);
    end
    phase.drop_objection(this);
  endtask
endclass
