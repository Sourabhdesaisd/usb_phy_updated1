class usb_sequencer extends uvm_sequencer #(usb_packet);
  `uvm_component_utils(usb_sequencer)
  function new(string n,uvm_component p); super.new(n,p); endfunction
endclass

// External peer: drives the top's actual analog input pins. No forced or
// hierarchical DUT connections. Stimulus changes on falling PHY clock edges.
class usb_peer extends uvm_driver #(usb_packet);
  `uvm_component_utils(usb_peer)
  virtual usb_if vif;
  uvm_analysis_port #(usb_packet) sent_ap;
  function new(string n,uvm_component p); super.new(n,p); sent_ap=new("sent_ap",this); endfunction
  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if(!uvm_config_db#(virtual usb_if)::get(this,"","vif",vif)) `uvm_fatal("NOVIF","USB peer has no interface")
  endfunction
  task run_phase(uvm_phase phase);
    usb_packet p; logic [1:0] bits[$], idle; int cpb;
    forever begin
      seq_item_port.get_next_item(p);
      if(p.data.size()==0) `uvm_fatal("EMPTY","RX source needs at least a PID")
      usb_model::encode(p,bits); cpb=usb_model::clocks_per_bit(p.speed);
      idle=(p.speed==HS) ? 2'b00 : usb_model::symbol(p.speed,1);
      sent_ap.write(p);
      foreach(bits[i]) begin
        @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=bits[i];
        repeat(cpb-1) @(negedge vif.clk);
      end
      @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=idle;
      repeat(cpb*8+32) @(negedge vif.clk);
      seq_item_port.item_done();
    end
  endtask
endclass

class usb_wire_monitor extends uvm_monitor;
  `uvm_component_utils(usb_wire_monitor)
  virtual usb_if vif;
  uvm_analysis_port #(usb_wire_frame) ap;
  function new(string n,uvm_component p); super.new(n,p); ap=new("ap",this); endfunction
  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if(!uvm_config_db#(virtual usb_if)::get(this,"","vif",vif)) `uvm_fatal("NOVIF","wire monitor has no interface")
  endfunction
  task run_phase(uvm_phase phase);
    usb_wire_frame f; longint unsigned cycle=0;
    forever begin
      @(negedge vif.clk); cycle++;
      if(!vif.rst_n || vif.diag_mode) f=null;
      else if(vif.tx_valid === 1'b1) begin
        if(f==null) begin f=usb_wire_frame::type_id::create("frame"); f.speed=vif.speed; f.start_cycle=cycle; end
        f.samples.push_back({vif.dp,vif.dm}); f.end_cycle=cycle;
      end else if(vif.tx_valid === 1'b0) begin
        if(f!=null) begin ap.write(f); f=null; end
      end else `uvm_error("TX_X","tx_valid is unknown")
    end
  endtask
endclass

class usb_agent extends uvm_agent;
  `uvm_component_utils(usb_agent)
  usb_sequencer sqr; usb_peer peer; usb_wire_monitor mon;
  function new(string n,uvm_component p); super.new(n,p); endfunction
  function void build_phase(uvm_phase phase);
    super.build_phase(phase); sqr=usb_sequencer::type_id::create("sqr",this);
    peer=usb_peer::type_id::create("peer",this); mon=usb_wire_monitor::type_id::create("mon",this);
  endfunction
  function void connect_phase(uvm_phase phase); peer.seq_item_port.connect(sqr.seq_item_export); endfunction
endclass
