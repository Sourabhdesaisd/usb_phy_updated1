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
    usb_wire_frame f;
    longint unsigned cycle=0;
    logic [1:0] pin_now;
    bit first_eight_same;
    bit static_mode_ignored;

    f=null;
    static_mode_ignored=0;

    forever begin
      @(negedge vif.clk);
      cycle++;
      pin_now={vif.dp,vif.dm};

      if(!vif.rst_n || vif.diag_mode) begin
        f=null;
        static_mode_ignored=0;
      end
      else if(vif.tx_valid === 1'b1) begin
        if(!static_mode_ignored) begin
          if(f==null) begin
            f=usb_wire_frame::type_id::create("frame");
            f.speed=vif.speed;
            f.test_sel=(vif.speed==HS) ? vif.test_sel : 3'd0;
            f.start_cycle=cycle;
          end

          f.samples.push_back(pin_now);
          f.end_cycle=cycle;

          // Test_J/Test_K are continuous HS levels, not packets. A real USB
          // packet begins with a changing SYNC sequence, so the first eight
          // equal samples only identify the static test-mode drive. This check
          // is deliberately limited to the first eight samples: HS EOP itself
          // is also a run of eight equal symbols and must not be discarded.
          if(vif.speed==HS && f.samples.size()==8 &&
             ((vif.test_sel==3'd1) || (vif.test_sel==3'd2))) begin
            first_eight_same=1'b1;
            for(int n=1;n<8;n++) begin
              if(f.samples[n] !== f.samples[0])
                first_eight_same=1'b0;
            end
            if(first_eight_same) begin
              f=null;
              static_mode_ignored=1'b1;
            end
          end
        end
      end
      else if(vif.tx_valid === 1'b0) begin
        if(f!=null) begin
          // A Test_J/Test_K request can be made during an ordinary packet. If
          // the first eight samples were SYNC, it remains a normal TX frame.
          if(f.test_sel==3'd1 || f.test_sel==3'd2)
            f.test_sel=3'd0;
          ap.write(f);
          f=null;
        end
        static_mode_ignored=0;
      end
      else begin
        `uvm_error("TX_X","tx_valid is unknown")
      end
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

