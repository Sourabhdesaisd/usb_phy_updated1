class usb_env extends uvm_env;
  `uvm_component_utils(usb_env)
  sie_agent sie; usb_agent usb; usb_scoreboard scb; usb_coverage cov;
  function new(string n,uvm_component p); super.new(n,p); endfunction
  function void build_phase(uvm_phase phase);
    super.build_phase(phase); sie=sie_agent::type_id::create("sie",this);
    usb=usb_agent::type_id::create("usb",this); scb=usb_scoreboard::type_id::create("scb",this); cov=usb_coverage::type_id::create("cov",this);
  endfunction
  function void connect_phase(uvm_phase phase);
    sie.drv.requested_ap.connect(scb.requested_tx_imp);
    sie.mon.tx_ap.connect(scb.sie_tx_imp); sie.mon.rx_ap.connect(scb.sie_rx_imp);
    sie.mon.tx_ap.connect(cov.tx_imp); usb.peer.sent_ap.connect(cov.rx_imp);
    usb.mon.ap.connect(scb.wire_tx_imp); usb.peer.sent_ap.connect(scb.peer_rx_imp);
  endfunction
endclass
