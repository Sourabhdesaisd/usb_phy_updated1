// Two consecutive DUT TX packets and two consecutive external-peer RX packets
// at LS, FS and HS. HS RX is scored and must fail if the DUT cannot decode it.
class usb_phy_back_to_back_test extends usb_phy_base_test;
  `uvm_component_utils(usb_phy_back_to_back_test)

  function new(string name="usb_phy_back_to_back_test", uvm_component parent=null);
    super.new(name,parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    usb_directed_tx_seq tx;
    byte unsigned rx_payload[$];
    int unsigned before_tx;
    int unsigned before_rx;
    int unsigned period;
    int unsigned timeout;

    phase.raise_objection(this);
    wait(env_cfg.phy_cfg.vif.rst_n===1'b1);

    if (env.scoreboard == null || env.tx_wire_checker == null ||
        env.phy_ag.sequencer == null || env.usb_ag.sequencer == null)
      `uvm_fatal("BACK_TO_BACK", "Both agents, TX checker and scoreboard are required")

    period = env_cfg.usb_bfm_cfg.default_bit_time_cycles;
    before_tx = env.tx_wire_checker.packets_checked;
    before_rx = env.scoreboard.rx_eop_count;
    env.scoreboard.require_expected_rx = 1'b1;

    for (int n=0; n<2; n++) begin
      tx=usb_directed_tx_seq::type_id::create($sformatf("tx_back_to_back_%0d",n));
      tx.packet_speed=env_cfg.speed;
      tx.bytes.push_back(n==0 ? 8'h00 : 8'hff);
      tx.bytes.push_back(8'ha5);
      tx.start(env.phy_ag.sequencer);
    end

    // The DUT TX path is locally squelched at the analog RX input. Drive
    // independent peer-owned packets after TX has completed.
    repeat(period*10) @(posedge env_cfg.phy_cfg.vif.clk);
    for (int n=0; n<2; n++) begin
      rx_payload.delete();
      rx_payload.push_back(n==0 ? 8'h2d : 8'hc3);
      rx_payload.push_back(8'hff);
      env.usb_ag.send_packet(rx_payload);
    end

    timeout=0;
    while (env.scoreboard.rx_eop_count < before_rx+2 && timeout < period*80) begin
      @(posedge env_cfg.phy_cfg.vif.clk);
      timeout++;
    end

    if (env.scoreboard.rx_eop_count != before_rx+2)
      `uvm_error("BACK_TO_BACK", $sformatf(
        "Expected two completed RX packets at %s; before=%0d after=%0d",
        env_cfg.speed.name(), before_rx, env.scoreboard.rx_eop_count))

    if (env.tx_wire_checker.packets_checked != before_tx+2)
      `uvm_error("BACK_TO_BACK", $sformatf(
        "Expected two checked TX packets; before=%0d after=%0d",
        before_tx, env.tx_wire_checker.packets_checked))

    phase.drop_objection(this);
  endtask
endclass
