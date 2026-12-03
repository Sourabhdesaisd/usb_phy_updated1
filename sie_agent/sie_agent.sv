class sie_sequencer extends uvm_sequencer #(usb_packet);
  `uvm_component_utils(sie_sequencer)
  function new(string n, uvm_component p); super.new(n,p); endfunction
endclass

class sie_driver extends uvm_driver #(usb_packet);
  `uvm_component_utils(sie_driver)
  virtual usb_if vif;
  uvm_analysis_port #(usb_packet) requested_ap;
  function new(string n, uvm_component p); super.new(n,p); requested_ap=new("requested_ap",this); endfunction
  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if (!uvm_config_db#(virtual usb_if)::get(this,"","vif",vif)) `uvm_fatal("NOVIF","sie driver has no interface")
  endfunction
  task run_phase(uvm_phase phase);
    usb_packet p; int wait_cycles;
    forever begin
      seq_item_port.get_next_item(p);
      requested_ap.write(p);
      if (p.data.size()==0) `uvm_fatal("EMPTY","TX needs at least one byte")
      foreach (p.data[i]) begin
        @(negedge vif.clk);
        if(i>0 && p.gap_clks>0) begin
          vif.sie_valid=0; vif.sie_sop=0; vif.sie_eop=0;
          repeat(p.gap_clks) @(negedge vif.clk);
        end
        if(i==0) p.present_cycle=vif.cycle_count;
        vif.sie_valid=1; vif.sie_data=p.data[i];
        vif.sie_sop=(i==0); vif.sie_eop=(i==p.data.size()-1); vif.sof=p.sof;
        wait_cycles=0;
        do begin
          @(posedge vif.clk); wait_cycles++;
          if(wait_cycles>500000) `uvm_fatal("TX_TIMEOUT","SIE byte was not accepted")
        end while (!(vif.rst_n && vif.sie_clk_en && vif.sie_ready));
      end
      @(negedge vif.clk);
      vif.sie_valid=0; vif.sie_sop=0; vif.sie_eop=0;
      seq_item_port.item_done();
    end
  endtask
endclass

class sie_monitor extends uvm_monitor;
  `uvm_component_utils(sie_monitor)
  virtual usb_if vif;
  uvm_analysis_port #(usb_packet) tx_ap, rx_ap;
  bit fault_mode, saw_error, saw_stuff, saw_align, saw_line, saw_sync, saw_overflow, saw_active, saw_eop;
  int fault_active_rises; bit was_fault_active;
  byte unsigned fault_bytes[$];
  function void clear_fault_observation();
    saw_error=0; saw_stuff=0; saw_align=0; saw_line=0; saw_sync=0; saw_overflow=0; saw_active=0; saw_eop=0;
    fault_active_rises=0; was_fault_active=0; fault_bytes.delete();
  endfunction
  function new(string n, uvm_component p); super.new(n,p); tx_ap=new("tx_ap",this); rx_ap=new("rx_ap",this); endfunction
  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if(!uvm_config_db#(virtual usb_if)::get(this,"","vif",vif)) `uvm_fatal("NOVIF","SIE monitor has no interface")
  endfunction
  task run_phase(uvm_phase phase);
    usb_packet tx,rx; longint unsigned cycle=0;
    forever begin
      @(posedge vif.clk); cycle++;
      if(!vif.rst_n || vif.diag_mode) begin tx=null; rx=null; end
      else if(vif.sie_clk_en) begin
        if(vif.sie_valid && vif.sie_ready) begin
          if(vif.sie_sop) begin
            if(tx!=null) `uvm_error("SIE","SOP before preceding EOP")
            tx=usb_packet::type_id::create("observed_tx"); tx.speed=vif.speed; tx.sof=vif.sof; tx.accept_cycle=cycle;
          end
          if(tx==null) `uvm_error("SIE","accepted TX byte without SOP")
          else begin
            tx.data.push_back(vif.sie_data);
            if(vif.sie_eop) begin tx.last_accept_cycle=cycle; tx_ap.write(tx); tx=null; end
          end
        end
        if(fault_mode) begin
          if(vif.rx_active && !was_fault_active) fault_active_rises++;
          was_fault_active=vif.rx_active;
          if(vif.rx_active) saw_active=1;
          if(vif.rx_valid && vif.rx_eop) saw_eop=1;
          if(vif.rx_valid) fault_bytes.push_back(vif.data_out);
          // Packet status can remain latched after the preceding packet.
          // Attribute it only to the currently active receive transaction.
          if(vif.rx_active) begin
            if(vif.rx_error) saw_error=1;
            if(vif.rx_stuff_err) saw_stuff=1;
            if(vif.rx_align_err) saw_align=1;
            if(vif.rx_line_err) saw_line=1;
          end
          if(vif.rx_sync_err) saw_sync=1;
          if(vif.rx_eb_overflow) saw_overflow=1;
          rx=null;
        end
        else if(vif.rx_valid) begin
          if(vif.rx_sop) begin
            if(rx!=null) `uvm_error("RX","SOP before preceding EOP")
            rx=usb_packet::type_id::create("observed_rx"); rx.speed=vif.speed;
          end
          if(rx==null) `uvm_error("RX","RX byte without SOP")
          else begin
            rx.data.push_back(vif.data_out);
            if(vif.rx_eop) begin rx_ap.write(rx); rx=null; end
          end
        end
        if(vif.rx_error && !fault_mode) `uvm_error("RX_ERROR","unexpected RxError during nominal traffic")
      end
    end
  endtask
endclass

class sie_agent extends uvm_agent;
  `uvm_component_utils(sie_agent)
  sie_sequencer sqr; sie_driver drv; sie_monitor mon;
  function new(string n,uvm_component p); super.new(n,p); endfunction
  function void build_phase(uvm_phase phase);
    super.build_phase(phase); sqr=sie_sequencer::type_id::create("sqr",this);
    drv=sie_driver::type_id::create("drv",this); mon=sie_monitor::type_id::create("mon",this);
  endfunction
  function void connect_phase(uvm_phase phase); drv.seq_item_port.connect(sqr.seq_item_export); endfunction
endclass
