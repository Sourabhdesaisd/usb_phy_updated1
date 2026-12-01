

class usb_phy_tx_test extends usb_phy_base_test;

  `uvm_component_utils(usb_phy_tx_test)

  phy_simple_tx_seq tx_seq;

  function new(
    string name = "usb_phy_tx_test",
    uvm_component parent = null
  );
    super.new(name, parent);
  endfunction


  virtual task run_phase(uvm_phase phase);

    int unsigned before_packets;
    int unsigned before_bytes;
    int unsigned timeout;

    phase.raise_objection(this);

    `uvm_info(
      "TX_TEST",
      "USB PHY TX test started",
      UVM_LOW
    )

    if (env == null)
      `uvm_fatal("TX_TEST", "Environment handle is NULL")

    if (env_cfg == null)
      `uvm_fatal("TX_TEST", "Environment configuration is NULL")

    if (!env_cfg.enable_phy_agent)
      `uvm_fatal("TX_TEST", "PHY agent is disabled in env_cfg")

    if (env.phy_ag == null)
      `uvm_fatal("TX_TEST", "PHY agent was not created")

    if (env.phy_ag.sequencer == null)
      `uvm_fatal("TX_TEST", "PHY sequencer was not created")

    if (env.phy_ag.driver == null)
      `uvm_fatal("TX_TEST", "PHY driver was not created")

    tx_seq = phy_simple_tx_seq::type_id::create("tx_seq");

    tx_seq.packet_speed = env_cfg.speed;
    if (env.tx_wire_checker == null || env.scoreboard == null)
      `uvm_fatal("TX_TEST", "TX wire checker and scoreboard are required")
    before_packets = env.tx_wire_checker.packets_checked;
    before_bytes = env.scoreboard.serial_tx_bytes_checked;

    `uvm_info(
      "TX_TEST",
      $sformatf("Starting TX sequence at speed=%0d", env_cfg.speed),
      UVM_LOW
    )

    tx_seq.start(env.phy_ag.sequencer);

    `uvm_info(
      "TX_TEST",
      "PHY TX sequence returned",
      UVM_LOW
    )

    // Sequence completion follows pad EOP, but monitor/scoreboard processing
    // can occur later in the same or next clock. Wait for observed results.
    for (timeout=0;timeout<1_000_000 &&
         (env.tx_wire_checker.packets_checked != before_packets+1 ||
          env.scoreboard.serial_tx_bytes_checked !=
            before_bytes+tx_seq.packet_length);timeout++)
      @(posedge env_cfg.phy_cfg.vif.clk);
    if (env.tx_wire_checker.packets_checked != before_packets+1 ||
        env.scoreboard.serial_tx_bytes_checked !=
          before_bytes+tx_seq.packet_length)
      `uvm_error("TX_TEST",$sformatf(
        "TX result timed out: packets=%0d/%0d bytes=%0d/%0d",
        env.tx_wire_checker.packets_checked,before_packets+1,
        env.scoreboard.serial_tx_bytes_checked,
        before_bytes+tx_seq.packet_length))

    phase.drop_objection(this);

  endtask


  function void report_phase(uvm_phase phase);
    super.report_phase(phase);

    `uvm_info(
      "TX_TEST",
      "USB PHY TX test report phase completed",
      UVM_LOW
    )
  endfunction

endclass

