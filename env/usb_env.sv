

class usb_env extends uvm_env;
  `uvm_component_utils(usb_env)

  // Traffic agents.
  sie_agent  sie;
  usb_agent  usb;

  // Power/reset/chirp/suspend/resume control and observation agent.
  usb_power_agent power;

  // Existing packet/wire scoreboard and functional coverage.
  usb_scoreboard scb;
  usb_coverage   cov;

  // New independent checker for public power-control interface behavior.
  usb_power_scoreboard power_scb;

  function new(string name = "usb_env", uvm_component parent = null);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);

    sie      = sie_agent::type_id::create("sie", this);
    usb      = usb_agent::type_id::create("usb", this);
    power    = usb_power_agent::type_id::create("power", this);

    scb      = usb_scoreboard::type_id::create("scb", this);
    cov      = usb_coverage::type_id::create("cov", this);
    power_scb = usb_power_scoreboard::type_id::create("power_scb", this);
  endfunction

  function void connect_phase(uvm_phase phase);
    super.connect_phase(phase);

    // ------------------------------------------------------------
    // TX transaction path:
    // requested transaction -> SIE accepted transaction -> wire frame
    // ------------------------------------------------------------
    sie.drv.requested_ap.connect(scb.requested_tx_imp);
    sie.mon.tx_ap.connect(scb.sie_tx_imp);
    usb.mon.ap.connect(scb.wire_tx_imp);

    // ------------------------------------------------------------
    // RX transaction path:
    // USB peer transmitted packet -> DUT SIE received packet
    // ------------------------------------------------------------
    usb.peer.sent_ap.connect(scb.peer_rx_imp);
    sie.mon.rx_ap.connect(scb.sie_rx_imp);

    // ------------------------------------------------------------
    // Functional coverage paths.
    // ------------------------------------------------------------
    sie.mon.tx_ap.connect(cov.tx_imp);
    usb.peer.sent_ap.connect(cov.rx_imp);

    // ------------------------------------------------------------
    // Power/control observation path.
    // One monitor publication feeds:
    //   1. Existing main scoreboard, for transition accounting.
    //   2. Functional coverage, for speed/power-state coverage.
    //   3. Dedicated power scoreboard, for independent interface checks.
    // ------------------------------------------------------------
    power.mon.ap.connect(scb.power_imp);
    power.mon.ap.connect(cov.power_imp);
    power.mon.ap.connect(power_scb.power_imp);
  endfunction

  function void report_phase(uvm_phase phase);
    super.report_phase(phase);

    `uvm_info("USB_ENV_SUMMARY",
      $sformatf("Environment built: SIE agent, USB peer agent, power agent, packet scoreboard, power scoreboard and coverage are connected"),
      UVM_LOW)
  endfunction

endclass

