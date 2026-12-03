// Additional tests supplement, rather than replace, the plan-named classes.
class usb_phy_tx_byte_exhaustive_test extends usb_base_test;
  `uvm_component_utils(usb_phy_tx_byte_exhaustive_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    usb_packet p;
    phase.raise_objection(this); initialize();
    // Exhaust all byte values. The independent decoder and waveform oracle
    // check the actual wire data against the accepted SIE data.
    for(int value=0;value<256;value++) send_tx(packet(byte'(value)));
    // Cross-byte run of ones: all trailing-one/leading-one combinations.
    for(int trailing=0;trailing<=6;trailing++) begin
      for(int leading=0;leading<=6;leading++) begin
        p=packet(0,2);
        p.data[0]=(trailing==0)?8'h00:byte'(8'hff << (8-trailing));
        p.data[1]=(leading==0)?8'h00:byte'((1<<leading)-1);
        send_tx(p);
      end
    end
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_rx_byte_exhaustive_test extends usb_base_test;
  `uvm_component_utils(usb_phy_rx_byte_exhaustive_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    phase.raise_objection(this); initialize();
    for(int value=0;value<256;value++) send_rx(packet(byte'(value)));
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_rx_input_phase_sweep_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_rx_input_phase_sweep_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    usb_packet p; real phase_ps;
    phase.raise_objection(this); initialize();
    for(int offset=0;offset<8;offset++) begin
      // HS retimer does not implement asynchronous clock recovery. Exercise
      // aligned HS only; LS/FS phase is swept within a PHY clock period.
      if(vif.speed==HS && offset!=0) continue;
      phase_ps=offset*250.0;
      p=packet(byte'(offset),16,1);
      timed_packet(p,0.0,0.0,phase_ps);
    end
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_hs_eop_sof_matrix_test extends usb_base_test;
  `uvm_component_utils(usb_phy_hs_eop_sof_matrix_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    usb_packet p;
    phase.raise_objection(this); initialize();
    if(vif.speed!=HS) `uvm_fatal("SPEED","HS EOP/SOF test requires USB_SPEED=2")
    for(int sof=0;sof<2;sof++) begin
      // Values exercise both terminal polarities and trailing stuffing.
      p=packet(8'h00,1,0,sof); send_tx(p);
      p=packet(8'h01,1,0,sof); send_tx(p);
      p=packet(8'hfc,1,0,sof); send_tx(p);
      p=packet(8'hff,2,0,sof); send_tx(p);
    end
    phase.drop_objection(this);
  endtask
endclass
