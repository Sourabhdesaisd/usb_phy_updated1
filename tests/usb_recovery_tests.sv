// RX recovery matrix. Negative packet traffic is observed in a separate
// window; each injection is followed by a normally scored clean packet.
class usb_phy_rx_fault_recovery_matrix_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_rx_fault_recovery_matrix_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_one(int kind,int pos);
    usb_packet p; logic [1:0] b[$]; int sync_len,end_len,index,cpb;
    logic [1:0] hold_state;
    cpb=usb_model::clocks_per_bit(vif.speed);
    sync_len=(vif.speed==HS)?32:8; end_len=(vif.speed==HS)?8:3;
    p=packet(8'h00,16); usb_model::encode(p,b);
    case(pos) 0:index=sync_len+4; 1:index=sync_len+60; default:index=sync_len+116; endcase
    case(kind)
      0:b[index]=2'b11; // SE1 within data
      1:begin // missing EOP; return to the selected idle state
        repeat(end_len) void'(b.pop_back());
      end
      2:begin // stuck differential symbol; protocol-invalid run
        hold_state=b[index-1];
        for(int i=index;i<index+20 && i<b.size()-end_len;i++) b[i]=hold_state;
      end
      3:begin // partial byte near data start, middle or end
        b.delete(index);
      end
      4:begin // LS/FS SE0-to-K instead of EOP J
        if(vif.speed==HS) return;
        b[b.size()-1]=usb_model::symbol(vif.speed,0);
      end
      default:`uvm_fatal("FAULT_SETUP","unknown fault kind")
    endcase
    observe_begin(); drive_symbols(b,2083.333333*cpb); observe_end();
    if(!env.sie.mon.saw_active) `uvm_error("FAULT_NO_PACKET",$sformatf("fault kind=%0d pos=%0d never entered RX active",kind,pos))
    if(vif.rx_active!==0) `uvm_error("FAULT_TIMEOUT",$sformatf("RX remains active after fault kind=%0d pos=%0d",kind,pos))
    if(env.sie.mon.fault_active_rises>1)
      `uvm_error("FAULT_GHOST",$sformatf("more than one RX active interval kind=%0d pos=%0d",kind,pos))
    if(kind==0 || kind==4) begin
      if(!env.sie.mon.saw_line && !env.sie.mon.saw_error)
        `uvm_error("FAULT_LINE",$sformatf("missing error kind=%0d pos=%0d",kind,pos))
    end
    if(kind==2 && vif.speed!=HS && !env.sie.mon.saw_stuff && !env.sie.mon.saw_error)
      `uvm_error("FAULT_STUCK",$sformatf("LS/FS stuck-symbol run was not flagged, pos=%0d",pos))
    if(kind==3 && !env.sie.mon.saw_align)
      `uvm_error("FAULT_ALIGN",$sformatf("partial-byte frame did not report alignment error, pos=%0d",pos))
    if(kind==2 && vif.speed==HS && !env.sie.mon.saw_active)
      `uvm_error("FAULT_HS_EOP","HS run/early EOP produced no packet activity")
    // For missing EOP and HS early EOP the exact status can depend on
    // termination cause; enforce bounded idle and a clean next packet.
    // Only sample bins that actually correspond to the injected condition.
    // Missing EOP, stuck symbol, and malformed EOP have no dedicated bins.
    if(kind==0) fault_cg.sample(int'(vif.speed),1,pos);
    if(kind==3) fault_cg.sample(int'(vif.speed),3,pos);
    clean_recovery();
  endtask
  task run_phase(uvm_phase phase);
    phase.raise_objection(this); initialize();
    for(int kind=0;kind<5;kind++)
      for(int pos=0;pos<3;pos++) begin
        if(kind==4 && pos>0) continue; // EOP has a single applicable position
        run_one(kind,pos);
      end
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_sie_phase_matrix_test extends usb_base_test;
  `uvm_component_utils(usb_phy_sie_phase_matrix_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    usb_packet p; int count_before,len;
    phase.raise_objection(this); initialize();
    for(int offset=0;offset<8;offset++) begin
      for(int size_case=0;size_case<4;size_case++) begin
        case(size_case) 0:len=1; 1:len=2; 2:len=3; default:len=16; endcase
        while((vif.cycle_count%8)!=((offset+7)%8)) @(negedge vif.clk);
        p=packet(8'h55,len); p.gap_clks=(vif.speed==HS)?0:24;
        count_before=env.scb.tx_requested.size(); send_tx(p);
        if(env.scb.tx_requested.size()!=count_before+1)
          `uvm_error("PHASE_COUNT","expected SIE transaction missing")
        else if((env.scb.tx_requested[count_before].present_cycle%8)!=offset)
          `uvm_error("PHASE_SELECT",$sformatf("expected phase %0d got %0d",offset,env.scb.tx_requested[count_before].present_cycle%8))
      end
    end
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_tx_reset_phase_matrix_test extends usb_phy_reset_inflight_test;
  `uvm_component_utils(usb_phy_tx_reset_phase_matrix_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    int sync_len;
    phase.raise_objection(this); initialize(); sync_len=(vif.speed==HS)?32:8;
    for(int offset=0;offset<8;offset++) begin
      while((vif.cycle_count%8)!=offset) @(negedge vif.clk);
      case(offset%4)
        0:reset_during_tx(1,0,offset);
        1:reset_during_tx(sync_len,0,offset);
        2:reset_during_tx(sync_len+8,0,offset);
        3:reset_during_tx(sync_len+8,8'hfc,offset);
      endcase
    end
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_rx_reset_phase_matrix_test extends usb_phy_reset_rx_inflight_test;
  `uvm_component_utils(usb_phy_rx_reset_phase_matrix_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    int sync_len;
    phase.raise_objection(this); initialize(); sync_len=(vif.speed==HS)?32:8;
    for(int offset=0;offset<8;offset++) begin
      while((vif.cycle_count%8)!=offset) @(negedge vif.clk);
      case(offset%4)
        0:interrupted_rx(0,2,offset);
        1:interrupted_rx(0,sync_len+40,offset);
        2:interrupted_rx(0,sync_len+256,offset);
        3:interrupted_rx(1,sync_len+40,offset);
      endcase
    end
    phase.drop_objection(this);
  endtask
endclass
