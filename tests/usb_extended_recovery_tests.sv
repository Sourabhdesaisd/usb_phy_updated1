// Randomized ordering of the directed recovery scenarios. A clean packet is
// checked by the normal scoreboard after every injected fault.
class usb_phy_random_recovery_matrix_test extends usb_phy_rx_fault_recovery_matrix_test;
  `uvm_component_utils(usb_phy_random_recovery_matrix_test)
  function new(string n, uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    int count=50, speed_index, kind, position;
    phase.raise_objection(this); initialize();
    if ($value$plusargs("FAULTS=%d",count)) begin end
    if (count<1) `uvm_fatal("COUNT","FAULTS must be positive")
    repeat(count) begin
      speed_index=$urandom_range(2,0);
      @(negedge vif.clk); vif.speed=speed_t'(speed_index);
      {vif.analog_dp,vif.analog_dm}=(speed_index==2)?2'b00:usb_model::symbol(vif.speed,1);
      repeat(40) @(negedge vif.clk);
      kind=$urandom_range((speed_index==2)?3:4,0);
      position=(kind==4)?0:$urandom_range(2,0);
      run_one(kind,position);
    end
    phase.drop_objection(this);
  endtask
endclass

// Exercise the RX interruption helper for every selected field and phase.
// The helper may advance an HS reset by up to seven symbols when aligning to
// the phase; these runs characterize resets and do not prove an exact cross.
class usb_phy_rx_reset_position_phase_cross_test extends usb_phy_reset_rx_inflight_test;
  `uvm_component_utils(usb_phy_rx_reset_position_phase_cross_test)
  function new(string n, uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    int sync_len;
    phase.raise_objection(this); initialize(); sync_len=(vif.speed==HS)?32:8;
    for(int pos=0;pos<4;pos++) begin
      for(int phase_index=0;phase_index<8;phase_index++) begin
        case(pos)
          0: interrupted_rx(0,2,phase_index);
          1: interrupted_rx(0,sync_len+40,phase_index);
          2: interrupted_rx(0,sync_len+256,phase_index);
          3: interrupted_rx(1,sync_len+40,phase_index);
        endcase
      end
    end
    phase.drop_objection(this);
  endtask
endclass
