// Additional plan-directed tests. Definitions use the external pins; they do
// not force the internal receive datapath or waive missing HS results.
class usb_phy_sync_tolerance_matrix_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_sync_tolerance_matrix_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    usb_packet p; logic [1:0] b[$]; int sync_len;
    phase.raise_objection(this); initialize();
    sync_len=(vif.speed==HS)?32:8;
    if(vif.speed==HS) begin
      // Five cascaded repeaters may each remove up to four SYNC symbols.
      for(int drop=0;drop<=20;drop+=4) begin
        p=packet(8'h96,3); usb_model::encode(p,b);
        repeat(drop) b.delete(0);
        env.scb.expected_rx++; env.scb.write_peer_rx(p);
        drive_symbols(b,2083.333333); repeat(4000) @(negedge vif.clk);
      end
    end else begin
      // Rev3 configurable detector tolerates extra KJ pairs beyond source SYNC.
      for(int pairs=0;pairs<=4;pairs++) begin
        p=packet(8'h96,3); usb_model::encode(p,b);
        repeat(pairs) begin
          b.push_front(usb_model::symbol(vif.speed,1));
          b.push_front(usb_model::symbol(vif.speed,0));
        end
        env.scb.expected_rx++; env.scb.write_peer_rx(p);
        drive_symbols(b,2083.333333*usb_model::clocks_per_bit(vif.speed));
        repeat(4000) @(negedge vif.clk);
      end
    end
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_mixed_fault_recovery_test extends usb_phy_rx_fault_recovery_matrix_test;
  `uvm_component_utils(usb_phy_mixed_fault_recovery_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    int count=30,choice,kind,position; usb_packet p;
    phase.raise_objection(this); initialize();
    if($value$plusargs("PACKETS=%d",count)) begin end
    if(count<1) `uvm_fatal("COUNT","PACKETS must be positive")
    repeat(count) begin
      choice=$urandom_range(2,0); @(negedge vif.clk); vif.speed=speed_t'(choice);
      {vif.analog_dp,vif.analog_dm}=(choice==2)?2'b00:usb_model::symbol(vif.speed,1);
      repeat(20) @(negedge vif.clk);
      p=packet($urandom_range(255,0),$urandom_range(8,1),1);
      send_tx(p);
      kind=$urandom_range(3,0); position=$urandom_range(2,0);
      run_one(kind,position);
    end
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_reset_position_phase_cross_test extends usb_phy_reset_inflight_test;
  `uvm_component_utils(usb_phy_reset_position_phase_cross_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    int sync_len;
    phase.raise_objection(this); initialize(); sync_len=(vif.speed==HS)?32:8;
    // Phase adjustment after reaching the target may move HS by up to seven
    // bit times; this test therefore does not claim precise HS symbol cross.
    for(int position=0;position<4;position++)
      for(int phase_index=0;phase_index<8;phase_index++) begin
        case(position)
          0:reset_during_tx(1,0,phase_index);
          1:reset_during_tx(sync_len,0,phase_index);
          2:reset_during_tx(sync_len+8,0,phase_index);
          3:reset_during_tx(sync_len+8,8'hfc,phase_index);
        endcase
      end
    phase.drop_objection(this);
  endtask
endclass
