// Focused negative-stimulus extensions. Expected-error observation is separated
// from the normal scoreboard; every fault is followed by a checked clean packet.
class usb_fault_base extends usb_base_test;
  `uvm_component_utils(usb_fault_base)
  covergroup fault_cg with function sample(int speed,int kind,int position);
    option.per_instance=1;
    cp_speed: coverpoint speed {bins ls={0}; bins fs={1}; bins hs={2};}
    cp_kind: coverpoint kind {bins sync_fault={0}; bins se1={1}; bins stuff={2}; bins partial={3}; bins overflow={4};}
    cp_position: coverpoint position {bins early={0}; bins middle={1}; bins late={2};}
    fault_cross: cross cp_speed,cp_kind,cp_position;
  endgroup
  covergroup timing_cg with function sample(int speed,int phase_index,int ppm_bucket);
    option.per_instance=1;
    cp_speed: coverpoint speed {bins ls={0}; bins fs={1}; bins hs={2};}
    cp_phase: coverpoint phase_index {bins phase_bins[]={[0:7]};}
    cp_ppm: coverpoint ppm_bucket {bins negative={-1}; bins zero={0}; bins positive={1};}
    timing_cross: cross cp_speed,cp_phase,cp_ppm;
  endgroup
  function new(string n,uvm_component p); super.new(n,p); fault_cg=new(); timing_cg=new(); endfunction

  task drive_symbols(input logic [1:0] bits[$], input real period_ps, input real jitter_ps=0.0, input real phase_ps=0.0);
    logic [1:0] idle; real dt;
    idle=(vif.speed==HS)?2'b00:usb_model::symbol(vif.speed,1);
    @(negedge vif.clk); #(phase_ps * 1ps);
    foreach(bits[i]) begin
      {vif.analog_dp,vif.analog_dm}=bits[i];
      dt=period_ps + ((i%2==0)?jitter_ps:-jitter_ps);
      if(dt<=0.0) `uvm_fatal("TIMING","nonpositive stimulus bit period")
      #(dt * 1ps);
    end
    {vif.analog_dp,vif.analog_dm}=idle;
  endtask

  task observe_begin();
    env.sie.mon.clear_fault_observation(); env.sie.mon.fault_mode=1;
  endtask
  task observe_end();
    // Give synchronization, elastic buffering and status outputs time to settle.
    repeat(4000) @(negedge vif.clk);
    env.sie.mon.fault_mode=0;
  endtask
  task clean_recovery();
    send_rx(packet(8'h5a,3));
  endtask
  task timed_packet(usb_packet p,real ppm=0.0,real jitter_ps=0.0,real phase_ps=0.0);
    logic [1:0] b[$]; real period_ps;
    period_ps=2083.333333*usb_model::clocks_per_bit(p.speed)*(1.0+ppm/1000000.0);
    usb_model::encode(p,b); env.scb.expected_rx++; env.scb.write_peer_rx(p);
    timing_cg.sample(int'(p.speed),int'(phase_ps/250.0), (ppm<0)?-1:((ppm>0)?1:0));
    drive_symbols(b,period_ps,jitter_ps,phase_ps);
    repeat(4000) @(negedge vif.clk);
  endtask
endclass

class usb_phy_rx_sync_guard_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_rx_sync_guard_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task send_modified_sync(int amount);
    usb_packet p; logic [1:0] bits[$]; real period_ps;
  //  p=packet(8'h96,3); 
  p = packet(8'h00, 3);

    p.data[0] = 8'h3C;
    p.data[1] = 8'h55;
    p.data[2] = 8'hA5;
    usb_model::encode(p,bits);
    period_ps=2083.333333*usb_model::clocks_per_bit(vif.speed);
    if(vif.speed==HS) begin
      // Removing an even number preserves a K at the start of the remainder.
      repeat(amount) bits.delete(0);
    end else begin
      // Extra KJ pairs precede the normal LS/FS SYNC.
      repeat(amount) begin
        bits.push_front(usb_model::symbol(vif.speed,1));
        bits.push_front(usb_model::symbol(vif.speed,0));
      end
    end
    env.scb.expected_rx++; env.scb.write_peer_rx(p);
    drive_symbols(bits,period_ps); repeat(4000) @(negedge vif.clk);
  endtask

  task check_broken_sync(int alternating_symbols, bit expect_sync_error);
    logic [1:0] bits[$]; real period_ps;
    period_ps=2083.333333*usb_model::clocks_per_bit(vif.speed);
    for(int i=0;i<alternating_symbols;i++)
      bits.push_back(usb_model::symbol(vif.speed,(i%2)!=0));
    // SE0 breaks the alternating start before the minimum valid SYNC.
    bits.push_back(2'b00);
    fault_cg.sample(int'(vif.speed),0,0);
    observe_begin(); drive_symbols(bits,period_ps); observe_end();
    if(env.sie.mon.fault_bytes.size()!=0 || env.sie.mon.saw_active)
      `uvm_error("PHY08_GHOST",$sformatf("Broken SYNC of %0d symbols created packet activity",alternating_symbols))
    if(expect_sync_error && !env.sie.mon.saw_sync)
      `uvm_error("PHY08_SYNC_ERR",$sformatf("Missing rx_sync_err after %0d-symbol broken SYNC",alternating_symbols))
    if(!expect_sync_error && env.sie.mon.saw_sync)
      `uvm_error("PHY08_SYNC_ERR",$sformatf("Unexpected rx_sync_err after %0d-symbol broken SYNC",alternating_symbols))
    // Each negative case is followed by a scoreboard-checked clean packet.
    clean_recovery();
  endtask

  task run_phase(uvm_phase phase);
    phase.raise_objection(this); initialize();
    `uvm_info("PHY08_CASE","Checking nominal SYNC and SYNC-like data",UVM_LOW)
    send_rx(packet(8'h80,3));
    if(vif.speed==HS) begin
      `uvm_info("PHY08_CASE","Checking HS SYNC lengths 32 to 12",UVM_LOW)
      for(int drop=0;drop<=20;drop+=4) send_modified_sync(drop);
    end else begin
      `uvm_info("PHY08_CASE","Checking nominal and extended LS/FS SYNC",UVM_LOW)
      for(int pairs=0;pairs<=4;pairs++) send_modified_sync(pairs);
    end
    `uvm_info("PHY08_CASE","Checking broken SYNC qualification and recovery",UVM_LOW)
    check_broken_sync(3,0);
    check_broken_sync(5,1);
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_rx_eop_line_fault_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_rx_eop_line_fault_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task check_normal_eop(int se0_symbols);
    usb_packet p; logic [1:0] bits[$]; real period_ps;
  //  p=packet(8'h3c,3); 
    p = packet(8'h00, 3);

    // Set the bytes you want to send
    p.data[0] = 8'h3C;
    p.data[1] = 8'h55;
    p.data[2] = 8'hA5;
    p.data[3] = 8'h3C;
    
    
    
    usb_model::encode(p,bits);
    period_ps=2083.333333*usb_model::clocks_per_bit(vif.speed);
    if(vif.speed!=HS) begin
      // Replace the nominal SE0, SE0, J with the selected SE0 width and J.
      repeat(3) void'(bits.pop_back());
      repeat(se0_symbols) bits.push_back(2'b00);
      bits.push_back(usb_model::symbol(vif.speed,1));
    end
    `uvm_info("PHY09_EOP",$sformatf("speed=%0d SE0 symbols=%0d",vif.speed,se0_symbols),UVM_LOW)
    env.scb.expected_rx++; env.scb.write_peer_rx(p);
    `uvm_info("RX_TRACE", $sformatf("BEFORE normal EOP: SE0 symbols=%0d, observed=%0d", se0_symbols, env.scb.rx_observed.size()), UVM_LOW)
    drive_symbols(bits,period_ps); repeat(4000) @(negedge vif.clk);
    `uvm_info("RX_TRACE",$sformatf("AFTER normal EOP: SE0 symbols=%0d, observed=%0d", se0_symbols, env.scb.rx_observed.size()),UVM_LOW)
  endtask

  task check_fault(int kind,int pos);
    usb_packet p; logic [1:0] bits[$],hold_state;
    int cpb,sync_len,eop_len,index;
    cpb=usb_model::clocks_per_bit(vif.speed);
    sync_len=(vif.speed==HS)?32:8;
    eop_len=(vif.speed==HS)?8:3;
    p=packet(8'h00,16); usb_model::encode(p,bits);
    case(pos) 0:index=sync_len+4; 1:index=sync_len+60; default:index=sync_len+116; endcase
    case(kind)
      0: bits[index]=2'b11; // SE1 within the data field
      1: repeat(eop_len) void'(bits.pop_back()); // missing EOP
      2: begin // stuck differential symbol; HS may interpret this as EOP
        hold_state=bits[index-1];
        for(int i=index;i<index+20 && i<bits.size()-eop_len;i++) bits[i]=hold_state;
      end
      3: begin // invalid LS/FS SE0-to-K EOP
        bits[bits.size()-1]=usb_model::symbol(vif.speed,0);
      end
      default: `uvm_fatal("PHY09_SETUP","Unknown fault kind")
    endcase
    `uvm_info("PHY09_FAULT",$sformatf("speed=%0d kind=%0d position=%0d",vif.speed,kind,pos),UVM_LOW)
    if(kind==0) fault_cg.sample(int'(vif.speed),1,pos);
    observe_begin(); drive_symbols(bits,2083.333333*cpb); observe_end();
    if(vif.rx_active!==1'b0)
      `uvm_error("PHY09_TIMEOUT","RX remained active after the fault and settling period")
    if(env.sie.mon.fault_active_rises>1)
      `uvm_error("PHY09_GHOST",$sformatf("Observed %0d active intervals after one fault",env.sie.mon.fault_active_rises))
    if((kind==0 || kind==3) && !env.sie.mon.saw_line && !env.sie.mon.saw_error)
      `uvm_error("PHY09_LINE","Expected line or aggregate error was not observed")
    if(kind==2 && vif.speed!=HS && !env.sie.mon.saw_stuff && !env.sie.mon.saw_error)
      `uvm_error("PHY09_STUCK","LS/FS stuck-symbol violation was not reported")
    // A missing EOP or HS same-polarity run can terminate through different
    // mechanisms; require bounded idle and a correctly received next packet.
    `uvm_info("RX_TRACE", $sformatf("BEFORE recovery: fault kind=%0d position=%0d, observed=%0d", kind, pos, env.scb.rx_observed.size()), UVM_LOW)
    if (kind == 1 && vif.speed != HS) begin
  `uvm_info("PHY09_IDLE_WAIT",
    "Waiting 16 bit times at idle before the recovery packet",
    UVM_LOW)

  repeat (16 * cpb) @(negedge vif.clk);
end
    clean_recovery();
    `uvm_info("RX_TRACE", $sformatf("AFTER recovery: fault kind=%0d position=%0d, observed=%0d", kind, pos, env.scb.rx_observed.size()), UVM_LOW)
  endtask

  // Check short drain after SE1 and reject a SYNC-like tail.
  task check_se1_drain_tail();
    usb_packet p;
    logic [1:0] bits[$];
    logic [1:0] j, k, tail[8];
    int cpb, guard, samples, prefix_len;

    if (vif.speed == HS) return;
    cpb = usb_model::clocks_per_bit(vif.speed);
    j = usb_model::symbol(vif.speed, 1);
    k = usb_model::symbol(vif.speed, 0);
    tail[0]=k; tail[1]=j; tail[2]=k; tail[3]=j;
    tail[4]=k; tail[5]=j; tail[6]=k; tail[7]=k;
    p = packet(8'h00, 16);
    usb_model::encode(p, bits);
    prefix_len = 8 + 24;
    if (bits.size() <= prefix_len)
      `uvm_fatal("SE1_DRAIN_SETUP", "Encoded source packet too short")

    observe_begin();
    for (int i=0; i<prefix_len; i++) begin
      @(negedge vif.clk);
      {vif.analog_dp,vif.analog_dm}=bits[i];
      repeat(cpb-1) @(negedge vif.clk);
    end
    @(negedge vif.clk);
    {vif.analog_dp,vif.analog_dm}=2'b11;
    guard=0;
    while (vif.ctrl_drain !== 1'b1 && guard < cpb*8+100) begin
      @(negedge vif.clk);
      guard++;
    end
    if (vif.ctrl_drain !== 1'b1)
      `uvm_fatal("SE1_DRAIN_ENTRY", "SE1 did not cause drain")

    for (int i=0; i<8; i++) begin
      @(negedge vif.clk);
      {vif.analog_dp,vif.analog_dm}=tail[i];
      repeat(cpb-1) begin
        @(negedge vif.clk);
        if (vif.ctrl_drain !== 1'b1 || vif.ctrl_sync_search_en !== 1'b0)
          `uvm_error("SE1_DRAIN_TAIL", $sformatf("Drain/search lost during tail symbol %0d",i))
      end
    end

    @(negedge vif.clk);
    {vif.analog_dp,vif.analog_dm}=j;
    guard=0; samples=0;
    while (vif.ctrl_drain === 1'b1 && guard < cpb*24+100) begin
      @(posedge vif.clk);
      if (vif.cdr_strobe === 1'b1 && vif.ctrl_line_j === 1'b1)
        samples++;
      #1fs;
      if (samples < 8 && vif.ctrl_drain !== 1'b1)
        `uvm_error("SE1_DRAIN_EARLY", $sformatf("Drain cleared after %0d J samples",samples))
      guard++;
    end
    if (vif.ctrl_drain !== 1'b0)
      `uvm_fatal("SE1_DRAIN_TIMEOUT", "Drain failed to clear")
    if (samples != 8)
      `uvm_error("SE1_DRAIN_BOUNDARY", $sformatf("Expected 8 J samples; observed %0d",samples))
    observe_end();
    if (!env.sie.mon.saw_line && !env.sie.mon.saw_error)
      `uvm_error("SE1_DRAIN_STATUS", "Expected RX line or aggregate error")
    if (env.sie.mon.fault_active_rises != 1)
      `uvm_error("SE1_DRAIN_GHOST", $sformatf("Expected one active interval; observed %0d",env.sie.mon.fault_active_rises))
    `uvm_info("SE1_DRAIN_RESULT", $sformatf("speed=%0d J_samples=%0d active_intervals=%0d line_error=%0b",vif.speed,samples,env.sie.mon.fault_active_rises,env.sie.mon.saw_line),UVM_LOW)
    clean_recovery();
  endtask

  task check_bus_reset_during_drain();
    usb_packet p;
    logic [1:0] bits[$];
    logic [1:0] j_state;
    int cpb, prefix_len, guard;
    bit saw_drain_clear, saw_bus_reset;
    if (vif.speed == HS) return;
    cpb = usb_model::clocks_per_bit(vif.speed);
    j_state = usb_model::symbol(vif.speed, 1);
    p = packet(8'h00, 16);
    usb_model::encode(p, bits);
    prefix_len = 8 + 24;
    if (bits.size() <= prefix_len)
      `uvm_fatal("DRAIN_RESET_SETUP", "Encoded packet is too short")
    `uvm_info("DRAIN_RESET_START", $sformatf("Starting bus-reset-during-drain scenario at speed=%0d", vif.speed), UVM_LOW)
    observe_begin();
    for (int i=0; i<prefix_len; i++) begin
      @(negedge vif.clk);
      {vif.analog_dp, vif.analog_dm} = bits[i];
      repeat (cpb-1) @(negedge vif.clk);
    end
    @(negedge vif.clk);
    {vif.analog_dp, vif.analog_dm} = 2'b11;
    guard=0;
    while (vif.ctrl_drain !== 1'b1 && guard < cpb*8+100) begin
      @(negedge vif.clk); guard++;
    end
    if (vif.ctrl_drain !== 1'b1)
      `uvm_fatal("DRAIN_RESET_ENTRY", "SE1 did not cause RX drain")
    if (vif.ctrl_sync_search_en !== 1'b0)
      `uvm_error("DRAIN_RESET_SEARCH", "SYNC search enabled during drain")
    `uvm_info("DRAIN_RESET_ENTRY", "RX drain entered after SE1", UVM_LOW)
    @(negedge vif.clk);
    {vif.analog_dp, vif.analog_dm} = 2'b00;
    guard=0; saw_drain_clear=0; saw_bus_reset=0;
    while (!saw_bus_reset && guard < 480*20) begin
      @(negedge vif.clk);
      if (vif.ctrl_drain === 1'b0) saw_drain_clear=1;
      if (vif.rx_bus_reset === 1'b1) saw_bus_reset=1;
      guard++;
    end
    if (!saw_drain_clear)
      `uvm_error("DRAIN_RESET_CLEAR", "Drain did not clear after SE0")
    else
      `uvm_info("DRAIN_RESET_CLEAR", "Drain cleared after SE0", UVM_LOW)
    if (!saw_bus_reset)
      `uvm_fatal("DRAIN_RESET_ASSERT", "Sustained SE0 did not assert rx_bus_reset")
    `uvm_info("DRAIN_RESET_ASSERT", "Sustained SE0 asserted rx_bus_reset", UVM_LOW)
    @(negedge vif.clk);
    {vif.analog_dp, vif.analog_dm} = j_state;
    guard=0;
    while (vif.rx_bus_reset !== 1'b0 && guard < 480*20) begin
      @(negedge vif.clk); guard++;
    end
    if (vif.rx_bus_reset !== 1'b0)
      `uvm_error("DRAIN_RESET_RELEASE", "rx_bus_reset did not clear after returning to J")
    if (vif.ctrl_drain !== 1'b0)
      `uvm_error("DRAIN_RESET_STUCK", "Drain remained active after reset")
    observe_end();
    if (!env.sie.mon.saw_line && !env.sie.mon.saw_error)
      `uvm_error("DRAIN_RESET_STATUS", "Initial SE1 did not produce a line or aggregate error")
    if (env.sie.mon.fault_active_rises > 1)
      `uvm_error("DRAIN_RESET_GHOST", $sformatf("Observed %0d RX active intervals", env.sie.mon.fault_active_rises))
    `uvm_info("DRAIN_RESET_RESULT", $sformatf("speed=%0d drain_cleared=%0b reset_seen=%0b active_intervals=%0d", vif.speed, saw_drain_clear, saw_bus_reset, env.sie.mon.fault_active_rises), UVM_LOW)
    clean_recovery();
  endtask

  task run_phase(uvm_phase phase);
    phase.raise_objection(this); initialize();
    if(vif.speed==HS) check_normal_eop(0);
    else begin
      check_normal_eop(1); check_normal_eop(2); check_normal_eop(3);
    end
    for(int pos=0;pos<3;pos++) begin
      check_fault(0,pos);
      check_fault(2,pos);
    end
    check_fault(1,0);
    if(vif.speed!=HS) begin
      check_fault(3,0);
      check_se1_drain_tail();
      check_bus_reset_during_drain();
    end
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_rx_stuff_align_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_rx_stuff_align_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task valid_boundary_packets();
    usb_packet p;
    // SYNC/data seam, last-bit stuffing, and repeated stuffing.
    send_rx(packet(8'h1f)); send_rx(packet(8'hfc)); send_rx(packet(8'hff,16));
    for(int trailing=0;trailing<=6;trailing++) begin
      for(int leading=0;leading<=6;leading++) begin
        p=packet(8'h00,2);
        p.data[0]=(trailing==0)?8'h00:byte'(8'hff << (8-trailing));
        p.data[1]=(leading==0)?8'h00:byte'((1<<leading)-1);
        send_rx(p);
      end
    end
  endtask

  // PHY-10 stuffing fault check, aligned to the designer's RX contract.
  // Positive traffic and partial-byte/dribble tasks remain unchanged.
  task inject_stuff_fault(int position);
    usb_packet p;
    logic [1:0] bits[$],previous;
    logic [7:0] actual_bytes[$];
    int candidates[$],candidate_data_bits[$];
    int sync_len,eop_len,ones,choice,slot,data_bits,expected_bytes;
    int sie_cycle,active_rises,active_falls,sop_count,eop_count;
    int sop_byte_index,eop_byte_index,eop_cycle,status_cycle,error_high_cycles;
    bit fault_done,active_prev,last_active_error,last_active_stuff;
    bit saw_hs_error,saw_hs_stuff,saw_align;

    p=packet(8'hff,16); usb_model::encode(p,bits);
    sync_len=(vif.speed==HS)?32:8; eop_len=(vif.speed==HS)?8:3;
    ones=1; previous=bits[sync_len-1]; data_bits=0;
    // Derive the number of complete source bytes before each injected fault.
    for(int i=sync_len;i<bits.size()-eop_len;i++) begin
      if(ones==6) begin
        if(bits[i]===previous)
          `uvm_fatal("PHY10_SETUP","Expected stuffed transition missing in source")
        candidates.push_back(i); candidate_data_bits.push_back(data_bits);
        ones=0; previous=bits[i];
      end else begin
        if(bits[i]===previous) ones++; else ones=0;
        previous=bits[i]; data_bits++;
      end
    end
    if(candidates.size()<3) `uvm_fatal("PHY10_SETUP","Insufficient stuffing positions")
    case(position)
      0:slot=0;
      1:slot=candidates.size()/2;
      default:slot=candidates.size()-1;
    endcase
    choice=candidates[slot]; expected_bytes=candidate_data_bits[slot]/8;
    // Suppress the stuffed-zero transition: the resulting eighth identical
    // line symbol is a stuffing violation in LS/FS and EOP-like in HS.
    bits[choice]=bits[choice-1];
    `uvm_info("PHY10_INJECT",$sformatf("speed=%0d position=%0d symbol=%0d valid_data_bits_before_fault=%0d expected_complete_bytes=%0d",vif.speed,position,choice,candidate_data_bits[slot],expected_bytes),UVM_LOW)
    fault_cg.sample(int'(vif.speed),2,position);

    actual_bytes.delete(); sie_cycle=0; active_rises=0; active_falls=0;
    sop_count=0; eop_count=0; sop_byte_index=-1; eop_byte_index=-1; eop_cycle=-1; status_cycle=-1;
    error_high_cycles=0; fault_done=0; active_prev=0;
    last_active_error=0; last_active_stuff=0;
    saw_hs_error=0; saw_hs_stuff=0; saw_align=0;
    observe_begin();
    fork
      begin
        drive_symbols(bits,2083.333333*usb_model::clocks_per_bit(vif.speed));
        observe_end(); fault_done=1;
      end
      begin
        while(!fault_done) begin
          @(posedge vif.clk);
          // Match the SIE monitor: observe the SIE-facing snapshot at each
          // enabled edge. The following sample shows the preceding update.
          if(vif.rst_n===1'b1 && vif.sie_clk_en===1'b1) begin
            sie_cycle++;
            if(vif.rx_active===1'b1 && !active_prev) active_rises++;
            if(vif.rx_active===1'b0 && active_prev) begin
              active_falls++;
              if(vif.speed!=HS && (!last_active_error || !last_active_stuff))
                `uvm_error("PHY10_END_STATUS","Last active SIE cycle did not carry both RxError and rx_stuff_err")
            end
            if(vif.speed!=HS && active_falls>0 && vif.rx_active===1'b0 && vif.rx_stuff_err!==1'b1)
              `uvm_error("PHY10_STICKY","rx_stuff_err did not remain asserted after the faulted packet")
            if($isunknown({vif.rx_active,vif.rx_valid,vif.rx_error,vif.rx_sop,vif.rx_eop}))
              `uvm_error("PHY10_UNKNOWN","Unknown RX active/valid/error or packet markers")
            if((vif.rx_sop===1'b1 || vif.rx_eop===1'b1) && vif.rx_valid!==1'b1)
              `uvm_error("PHY10_TAG","SOP/EOP tag asserted without RxValid")
            if(vif.rx_valid===1'b1) begin
              if(vif.rx_active!==1'b1) `uvm_error("PHY10_ACTIVE","RxValid asserted outside RxActive")
              if(vif.rx_sop===1'b1) begin sop_count++; sop_byte_index=actual_bytes.size(); end
              if(vif.rx_eop===1'b1) begin
                eop_count++; eop_byte_index=actual_bytes.size(); eop_cycle=sie_cycle;
              end
              actual_bytes.push_back(vif.data_out);
            end
            if(vif.rx_active===1'b1) begin
              if($isunknown({vif.rx_error,vif.rx_stuff_err,vif.rx_align_err}))
                `uvm_error("PHY10_STATUS_X","Unknown RX packet status while active")
              last_active_error=(vif.rx_error===1'b1);
              last_active_stuff=(vif.rx_stuff_err===1'b1);
              if(vif.rx_error===1'b1) begin error_high_cycles++; status_cycle=sie_cycle; end
              if(vif.rx_align_err===1'b1) saw_align=1;
              if(vif.speed==HS) begin
                if(vif.rx_error===1'b1) saw_hs_error=1;
                if(vif.rx_stuff_err===1'b1) saw_hs_stuff=1;
              end
            end
            active_prev=(vif.rx_active===1'b1);
          end
        end
      end
    join

    `uvm_info("PHY10_RESULT",$sformatf("speed=%0d position=%0d expected_bytes=%0d actual_bytes=%0d active_rises=%0d active_falls=%0d SOP=%0d EOP=%0d RxError_cycles=%0d last_active_RxError=%0b last_active_stuff_err=%0b align_seen=%0b",vif.speed,position,expected_bytes,actual_bytes.size(),active_rises,active_falls,sop_count,eop_count,error_high_cycles,last_active_error,last_active_stuff,saw_align),UVM_LOW)
    if(active_rises!=1 || active_falls!=1 || vif.rx_active!==1'b0)
      `uvm_error("PHY10_ACTIVITY",$sformatf("Expected one complete RxActive interval; rises=%0d falls=%0d final=%b",active_rises,active_falls,vif.rx_active))
    if(actual_bytes.size()!=expected_bytes)
      `uvm_error("PHY10_BYTE_COUNT",$sformatf("Expected %0d complete bytes before violation, observed %0d",expected_bytes,actual_bytes.size()))
    foreach(actual_bytes[i]) begin
      if(i<p.data.size()) begin
        `uvm_info("PHY10_BYTE",$sformatf("position=%0d byte=%0d expected=%02x actual=%02x %s",position,i,p.data[i],actual_bytes[i],(actual_bytes[i]===p.data[i])?"MATCH":"MISMATCH"),UVM_LOW)
        if(actual_bytes[i]!==p.data[i])
          `uvm_error("PHY10_PREFIX",$sformatf("byte=%0d expected=%02x actual=%02x",i,p.data[i],actual_bytes[i]))
      end
    end
    if(expected_bytes==0) begin
      if(sop_count!=0 || eop_count!=0 || actual_bytes.size()!=0)
        `uvm_error("PHY10_EMPTY_TAG","No complete byte expected: RxValid/SOP/EOP must not be emitted")
    end else begin
      if(sop_count!=1 || sop_byte_index!=0 || eop_count!=1 || eop_byte_index!=actual_bytes.size()-1)
        `uvm_error("PHY10_MARKERS",$sformatf("Expected SOP on first and EOP on last delivered byte; SOP=%0d SOP_index=%0d EOP=%0d EOP_index=%0d bytes=%0d",sop_count,sop_byte_index,eop_count,eop_byte_index,actual_bytes.size()))
    end
    if(vif.speed==HS) begin
      if(saw_hs_error || saw_hs_stuff || error_high_cycles!=0)
        `uvm_error("PHY10_HS_STATUS","HS EOP-like violation must not set RxError or rx_stuff_err")
      `uvm_info("PHY10_HS_SCOPE","Observed early packet closure; CRC/PID/length rejection belongs to protocol-layer verification and is not checked here",UVM_LOW)
    end else begin
      if(error_high_cycles!=1 || !last_active_error || !last_active_stuff)
        `uvm_error("PHY10_LSFS_STATUS",$sformatf("Expected both errors in last active cycle and one RxError cycle; error_cycles=%0d RxError=%0b stuff=%0b",error_high_cycles,last_active_error,last_active_stuff))
      if(expected_bytes>0 && eop_cycle>=0 && status_cycle!=eop_cycle+1)
        `uvm_error("PHY10_STATUS_ORDER",$sformatf("Expected status one SIE update after rx_eop: EOP=%0d status=%0d",eop_cycle,status_cycle))
      `uvm_info("PHY10_BAD_PACKET","LS/FS: all bytes from this malformed packet are invalid, including complete prefix bytes",UVM_LOW)
    end
    // Faulted bytes stay out of the normal scoreboard; a separate clean
    // packet is committed to it, so missing or corrupted recovery still fails.
    clean_recovery();
  endtask

  task inject_partial_byte(int position);
    usb_packet p; logic [1:0] bits[$]; int sync_len,index;
    p=packet(8'h00,16); usb_model::encode(p,bits);
    sync_len=(vif.speed==HS)?32:8;
    case(position) 0:index=sync_len+7; 1:index=sync_len+63; default:index=sync_len+119; endcase
    bits.delete(index);
    `uvm_info("PHY10_ALIGN",$sformatf("speed=%0d position=%0d",vif.speed,position),UVM_LOW)
    fault_cg.sample(int'(vif.speed),3,position);
    observe_begin(); drive_symbols(bits,2083.333333*usb_model::clocks_per_bit(vif.speed)); observe_end();
    if(!env.sie.mon.saw_align)
      `uvm_error("PHY10_ALIGN","Partial-byte stream did not set alignment status")
    clean_recovery();
  endtask

  task check_fsls_dribble();
    usb_packet p; logic [1:0] bits[$]; int eop;
    p=packet(8'h00); usb_model::encode(p,bits); eop=bits.size()-3;
    bits.insert(eop,bits[eop-1]);
    env.scb.expected_rx++; env.scb.write_peer_rx(p);
    drive_symbols(bits,2083.333333*usb_model::clocks_per_bit(vif.speed));
    repeat(4000) @(negedge vif.clk); clean_recovery();
  endtask

  task run_phase(uvm_phase phase);
    phase.raise_objection(this); initialize();
    `uvm_info("PHY10_CASE","Legal stuffing boundary packets",UVM_LOW)
  //  valid_boundary_packets();
    for(int position=0;position<3;position++) begin
      inject_stuff_fault(position);
      inject_partial_byte(position);
    end
    if(vif.speed!=HS) check_fsls_dribble();
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_rx_elastic_overflow_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_rx_elastic_overflow_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task overflow_case(int length, bit inject_line_error);
    logic [1:0] bits[$]; usb_packet p; int sync_len, fault_index;
    // Zero bytes avoid stuffing, so the injected SE1 location is predictable.
    p=packet(8'h00,length); usb_model::encode(p,bits);
    sync_len=(vif.speed==HS)?32:8;
    if(inject_line_error) begin
      // 20 completed byte times allow the default buffer to fill first.
      fault_index=sync_len+20*8;
      bits[fault_index]=2'b11;
    end
    `uvm_info("PHY13_CASE",$sformatf("speed=%0d bytes=%0d line_error=%0b",vif.speed,length,inject_line_error),UVM_LOW)
    fault_cg.sample(int'(vif.speed),4,1);
    observe_begin(); @(negedge vif.clk); vif.sie_gate=0;
    drive_symbols(bits,2083.333333*usb_model::clocks_per_bit(vif.speed));
    // Let the packet end and its status reach the buffer before releasing SIE.
    repeat(4000) @(negedge vif.clk);
    vif.sie_gate=1; observe_end();
    if(!env.sie.mon.saw_overflow || !env.sie.mon.saw_error)
      `uvm_error("PHY13_OVERFLOW","Expected overflow cause and aggregate RxError")
    if(inject_line_error && !env.sie.mon.saw_line)
      `uvm_error("PHY13_LINE","Expected line error together with overflow")
    if(env.sie.mon.fault_bytes.size()==0 || env.sie.mon.fault_bytes.size()>=p.data.size())
      `uvm_error("PHY13_COUNT",$sformatf("Expected nonempty truncated packet; received=%0d source=%0d",env.sie.mon.fault_bytes.size(),p.data.size()))
    for(int i=0;i<env.sie.mon.fault_bytes.size() && i<p.data.size();i++) begin
      if(env.sie.mon.fault_bytes[i]!==p.data[i])
        `uvm_error("PHY13_ORDER",$sformatf("byte=%0d expected=%02x actual=%02x",i,p.data[i],env.sie.mon.fault_bytes[i]))
    end
    if(vif.rx_active!==1'b0)
      `uvm_error("PHY13_END","RX remained active after overflow was drained")
    // The following packet is compared by the normal RX scoreboard.
    clean_recovery();
    if(vif.rx_eb_overflow!==1'b0)
      `uvm_error("PHY13_STALE","Overflow status did not clear for the next packet")
  endtask

  task run_phase(uvm_phase phase);
    phase.raise_objection(this); initialize();
    // Prime the token pointers with short packets before overflow cases.
    for(int i=0;i<8;i++) send_rx(packet(byte'(i),3));
    overflow_case(32,0);
    for(int i=0;i<4;i++) send_rx(packet(byte'(i+8),3));
    overflow_case(48,0);
    for(int i=0;i<4;i++) send_rx(packet(byte'(i+12),3));
    overflow_case(64,1);
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_cdr_timing_stress_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_cdr_timing_stress_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task characterize_out_of_range(int sign);
    logic [1:0] bits[$]; usb_packet p; real ppm,period_ps; int cpb;
    cpb=usb_model::clocks_per_bit(vif.speed);
    ppm=sign*((vif.speed==LS)?30000.0:((vif.speed==FS)?5000.0:10000.0));
    period_ps=2083.333333*cpb*(1.0+ppm/1000000.0);
    p=packet(8'h55,16); usb_model::encode(p,bits);
    observe_begin(); drive_symbols(bits,period_ps,0.0,700.0); observe_end();
    `uvm_info("PHY06_OUT_OF_RANGE",$sformatf("speed=%0d offset_ppm=%0f rx_bytes=%0d error=%0b; characterization only",vif.speed,ppm,env.sie.mon.fault_bytes.size(),env.sie.mon.saw_error),UVM_LOW)
    // Recovery is a required, normally scored nominal packet.
    clean_recovery();
  endtask

  task run_phase(uvm_phase phase);
    real ppm,jitter_ps,phase_ps; int case_count;
    phase.raise_objection(this); initialize(); case_count=0;
    if(vif.speed==HS) begin
      // The supplied HS path is a phase-aligned retimer, not an asynchronous
      // recovery loop. Score nominal HS packets; do not claim a jitter mask.
      `uvm_warning("PHY06_HS_SCOPE","HS compliant asynchronous phase/frequency tolerance is not established by the supplied retimer interface")
      for(int i=0;i<8;i++) begin
        `uvm_info("PHY06_CASE",$sformatf("HS nominal aligned packet %0d",i),UVM_LOW)
        timed_packet(packet(byte'(i),16,1),0.0,0.0,0.0);
        case_count++;
      end
    end else begin
      // ?250 ppm is within the tighter 500 ppm source accuracy. Alternating
      // +/-20 ps symbol perturbation is stress stimulus, not a USB jitter mask.
      for(int phase_index=0;phase_index<8;phase_index++) begin
        for(int ppm_index=0;ppm_index<3;ppm_index++) begin
          for(int jitter_index=0;jitter_index<2;jitter_index++) begin
            case(ppm_index) 0:ppm=-250.0; 1:ppm=0.0; default:ppm=250.0; endcase
            jitter_ps=(jitter_index==0)?0.0:20.0;
            phase_ps=phase_index*200.0;
            `uvm_info("PHY06_CASE",$sformatf("speed=%0d phase_ps=%0f ppm=%0f jitter_ps=%0f",vif.speed,phase_ps,ppm,jitter_ps),UVM_LOW)
            timed_packet(packet(byte'(phase_index+ppm_index),16,1),ppm,jitter_ps,phase_ps);
            case_count++;
          end
        end
      end
    end
    if(case_count==0) `uvm_error("PHY06_EMPTY","No nominal CDR timing cases executed")
    // Out-of-range response is informational; the next nominal packet must pass.
    characterize_out_of_range(-1);
    characterize_out_of_range(1);
    `uvm_info("PHY06_SUMMARY",$sformatf("speed=%0d scored nominal cases=%0d; out-of-range cases=2",vif.speed,case_count),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_cdr_lock_recovery_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_cdr_lock_recovery_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task check_cadence(int phase_index);
    usb_packet p; int cpb,samples,gap,previous; bit bad_gap;
    cpb=usb_model::clocks_per_bit(vif.speed);
    p=packet(8'h00,16); samples=0; previous=-1; bad_gap=0;
    fork
      timed_packet(p,0.0,0.0,phase_index*200.0);
      begin
        // Skip acquisition before measuring the middle of the packet.
        repeat(20*cpb) @(posedge vif.clk);
        for(int t=0;t<80*cpb;t++) begin
          @(posedge vif.clk);
          if(vif.cdr_strobe===1'b1) begin
            samples++;
            if(previous>=0) begin
              gap=t-previous;
              if(gap<cpb-2 || gap>cpb+2) bad_gap=1;
            end
            previous=t;
          end
        end
      end
    join
    `uvm_info("PHY05_CADENCE",$sformatf("speed=%0d phase=%0d samples=%0d bad_gap=%0b",vif.speed,phase_index,samples,bad_gap),UVM_LOW)
    if(samples<78 || samples>82 || bad_gap)
      `uvm_error("PHY05_CADENCE",$sformatf("phase=%0d samples=%0d bad_gap=%0b",phase_index,samples,bad_gap))
  endtask

  task idle_disturbance(logic [1:0] value, int clocks);
    logic [1:0] idle; int before_rx;
    idle=usb_model::symbol(vif.speed,1);
    before_rx=env.scb.rx_observed.size();
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=value;
    repeat(clocks) @(negedge vif.clk);
    {vif.analog_dp,vif.analog_dm}=idle;
    repeat(4000) @(negedge vif.clk);
    if(env.scb.rx_observed.size()!=before_rx || vif.rx_active!==1'b0)
      `uvm_error("PHY05_GHOST",$sformatf("Unexpected RX packet/activity after idle disturbance %b",value))
    clean_recovery();
  endtask

  task run_phase(uvm_phase phase);
    int cpb;
    phase.raise_objection(this); initialize();
    if(vif.speed==HS)
      `uvm_fatal("PHY05_SCOPE","PHY-05 covers LS/FS acquisition; run with USB_SPEED=0 or 1")
    cpb=usb_model::clocks_per_bit(vif.speed);
    `uvm_info("PHY05_CASE","LS/FS phase sweep and recovered-strobe cadence",UVM_LOW)
    for(int i=0;i<8;i++) check_cadence(i);
    `uvm_info("PHY05_CASE","Idle disturbances followed by scored clean packets",UVM_LOW)
    // The default top has DEGLITCH_CNT=1; no claim is made that a one-clock
    // pulse is filtered. Check for ghost RX and subsequent packet recovery.
    idle_disturbance(usb_model::symbol(vif.speed,0),1);
    idle_disturbance(2'b00,cpb);
    idle_disturbance(2'b11,cpb);
    `uvm_info("PHY05_CASE","Reset and packet reacquisition",UVM_LOW)
    @(negedge vif.clk); vif.rst_n=0; repeat(20) @(negedge vif.clk);
    vif.rst_n=1; repeat(80) @(negedge vif.clk);
    if(vif.rx_active!==1'b0 || vif.rx_valid!==1'b0)
      `uvm_error("PHY05_RESET","Unexpected RX activity after reset")
    clean_recovery();
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_cdr_random_timing_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_cdr_random_timing_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task idle_glitch();
    logic [1:0] idle,k; int cpb;
    cpb=usb_model::clocks_per_bit(vif.speed);
    idle=(vif.speed==HS)?2'b00:usb_model::symbol(vif.speed,1);
    k=usb_model::symbol(vif.speed,0);
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=k;
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=idle;
    repeat(4*cpb+16) @(negedge vif.clk);
  endtask

  task characterize_invalid_rate(int speed, int sign);
    usb_packet p; logic [1:0] bits[$]; real ppm,period_ps; int cpb;
    if(vif.speed != speed_t'(speed) || vif.phy_speed != speed_t'(speed)) configure_speed(speed);
    cpb=usb_model::clocks_per_bit(vif.speed);
    ppm=sign*((speed==0)?30000.0:((speed==1)?5000.0:10000.0));
    period_ps=2083.333333*cpb*(1.0+ppm/1000000.0);
    p=packet(8'h55,16); usb_model::encode(p,bits);
    observe_begin(); drive_symbols(bits,period_ps,0.0,700.0); observe_end();
    `uvm_info("PHY19_INVALID",$sformatf("speed=%0d ppm=%0f bytes=%0d error=%0b; characterization only",speed,ppm,env.sie.mon.fault_bytes.size(),env.sie.mon.saw_error),UVM_LOW)
    clean_recovery();
  endtask

  task run_phase(uvm_phase phase);
    int n=50,choice,phase_index,ppm_choice,jitter_choice,len,pattern;
    int speed_hits[3],phase_hits[3][8],glitch_count;
    real ppm,jitter_ps,phase_ps;
    usb_packet p;
    phase.raise_objection(this); initialize();
    if($value$plusargs("PACKETS=%d",n)) begin end
    if(n<1) `uvm_fatal("PHY19_COUNT","PACKETS must be positive")
    foreach(speed_hits[i]) speed_hits[i]=0;
    foreach(phase_hits[i,j]) phase_hits[i][j]=0;
    glitch_count=0;
    repeat(n) begin
      choice=$urandom_range(2,0);
      if(vif.tx_valid!==1'b0 || vif.rx_active!==1'b0)
        `uvm_error("PHY19_SPEED","Speed changed while a path was active")
      if(vif.speed != speed_t'(choice) || vif.phy_speed != speed_t'(choice)) configure_speed(choice);
      speed_hits[choice]++;
      phase_index=$urandom_range(7,0); phase_hits[choice][phase_index]++;
      ppm_choice=$urandom_range(2,0); jitter_choice=$urandom_range(1,0);
      case(ppm_choice) 0:ppm=-250.0; 1:ppm=0.0; default:ppm=250.0; endcase
      jitter_ps=(jitter_choice==0)?0.0:20.0;
      phase_ps=phase_index*250.0;
      if($urandom_range(3,0)==0) begin idle_glitch(); glitch_count++; end
      len=(choice==0)?$urandom_range(8,1):$urandom_range(64,1);
      pattern=$urandom_range(4,0);
      p=usb_packet_builder::data0(vif.speed,len,pattern);
      `uvm_info("PHY19_CASE",$sformatf("speed=%0d bytes=%0d phase_ps=%0f ppm=%0f jitter_ps=%0f",choice,p.data.size(),phase_ps,ppm,jitter_ps),UVM_MEDIUM)
      // Valid cases are committed to the scoreboard before pin stimulus.
      // Missing RX at any speed, including HS, remains a failure.
      timed_packet(p,ppm,jitter_ps,phase_ps);
    end
    for(int speed=0;speed<3;speed++) begin
      `uvm_info("PHY19_COUNT",$sformatf("speed=%0d packets=%0d",speed,speed_hits[speed]),UVM_LOW)
      for(int k=0;k<8;k++)
        `uvm_info("PHY19_PHASE",$sformatf("speed=%0d phase=%0d count=%0d",speed,k,phase_hits[speed][k]),UVM_LOW)
      if(n>=30 && speed_hits[speed]==0)
        `uvm_error("PHY19_COVER",$sformatf("No nominal packets at speed=%0d",speed))
    end
    `uvm_info("PHY19_GLITCH",$sformatf("idle input glitches=%0d",glitch_count),UVM_LOW)
    for(int speed=0;speed<3;speed++) begin
      characterize_invalid_rate(speed,-1);
      characterize_invalid_rate(speed,1);
    end
    `uvm_warning("PHY19_SCOPE","No external CDR enable or lock indication exists at phy_top; complete jitter-mask and lock/loss coverage remains open")
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_rx_encoding_error_test extends usb_phy_rx_stuff_align_test;
  `uvm_component_utils(usb_phy_rx_encoding_error_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task inject_broken_sync(int position);
    logic [1:0] bits[$]; int alternating;
    // Break at three qualified but incomplete SYNC lengths. The supported
    // minimum is longer in HS than in LS/FS.
    alternating=(vif.speed==HS)?(5+2*position):(5+position);
    for(int i=0;i<alternating;i++)
      bits.push_back(usb_model::symbol(vif.speed,(i%2)!=0));
    bits.push_back(2'b00);
    `uvm_info("PHY26_SYNC",$sformatf("speed=%0d position=%0d alternating symbols=%0d",vif.speed,position,alternating),UVM_LOW)
    fault_cg.sample(int'(vif.speed),0,position);
    observe_begin(); drive_symbols(bits,2083.333333*usb_model::clocks_per_bit(vif.speed)); observe_end();
    if(!env.sie.mon.saw_sync)
      `uvm_error("PHY26_SYNC","Qualified broken SYNC did not report rx_sync_err")
    if(env.sie.mon.saw_active || env.sie.mon.fault_bytes.size()!=0)
      `uvm_error("PHY26_GHOST","Broken SYNC generated RX packet activity")
    clean_recovery();
  endtask

  task run_phase(uvm_phase phase);
    phase.raise_objection(this); initialize();
    `uvm_info("PHY26_CASE","Legal stuffing boundaries",UVM_LOW)
    valid_boundary_packets();
    for(int position=0;position<3;position++) begin
      `uvm_info("PHY26_CASE",$sformatf("Encoding fault position=%0d",position),UVM_LOW)
      inject_broken_sync(position);
      inject_stuff_fault(position);
      inject_partial_byte(position);
    end
    if(vif.speed!=HS) begin
      `uvm_info("PHY26_CASE","LS/FS dribble",UVM_LOW)
      check_fsls_dribble();
    end
    phase.drop_objection(this);
  endtask
endclass
class usb_phy_rx_line_reset_error_test extends usb_phy_rx_eop_line_fault_test;
  `uvm_component_utils(usb_phy_rx_line_reset_error_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task check_reset_or_idle();
    logic [1:0] idle; bit saw_reset; int cpb;
    cpb=usb_model::clocks_per_bit(vif.speed);
    idle=(vif.speed==HS)?2'b00:usb_model::symbol(vif.speed,1);
    saw_reset=0;
    if(vif.speed==HS) begin
      // HS idle SE0 alone is not the LS/FS reset indication.
      @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=2'b00;
      repeat(4000) begin @(negedge vif.clk); if(vif.rx_bus_reset!==1'b0) saw_reset=1; end
      if(saw_reset) `uvm_error("PHY27_HS_IDLE","HS idle asserted or made bus-reset status unknown")
      clean_recovery();
    end else begin
      // Use margin around the detector threshold because CDR and SIE add latency.
      @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=2'b00;
      repeat(800) begin @(negedge vif.clk); if(vif.rx_bus_reset===1'b1) saw_reset=1; end
      {vif.analog_dp,vif.analog_dm}=idle;
      repeat(3*cpb+32) begin @(negedge vif.clk); if(vif.rx_bus_reset===1'b1) saw_reset=1; end
      if(saw_reset || vif.rx_bus_reset!==1'b0) `uvm_error("PHY27_EARLY","Short SE0 asserted reset status")
      clean_recovery(); saw_reset=0;
      @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=2'b00;
      repeat(2400) begin @(negedge vif.clk); if(vif.rx_bus_reset===1'b1) saw_reset=1; end
      if(!saw_reset || vif.rx_bus_reset!==1'b1) `uvm_error("PHY27_RESET","Long SE0 did not assert reset status")
      {vif.analog_dp,vif.analog_dm}=idle;
      repeat(3*cpb+32) @(negedge vif.clk);
      if(vif.rx_bus_reset!==1'b0) `uvm_error("PHY27_CLEAR","Reset status did not clear after idle")
      clean_recovery();
    end
  endtask

  task run_phase(uvm_phase phase);
    phase.raise_objection(this); initialize();
    `uvm_info("PHY27_CASE","Normal EOP, fault positions and recovery",UVM_LOW)
    if(vif.speed==HS) check_normal_eop(0); else check_normal_eop(2);
    // Inherited PHY-09 helper sends the remainder of the packet and checks
    // status, bounded idle and a clean recovery packet after each injection.
    for(int position=0;position<3;position++) begin
      check_fault(0,position); // SE1
      check_fault(2,position); // stuck symbol
    end
    check_fault(1,0); // missing EOP
    if(vif.speed!=HS) check_fault(3,0); // SE0-to-K malformed EOP
    `uvm_info("PHY27_CASE","Reset or HS idle and recovery",UVM_LOW)
    check_reset_or_idle();
    phase.drop_objection(this);
  endtask
endclass
class usb_phy_rx_buffer_error_test extends usb_phy_rx_elastic_overflow_test;
  `uvm_component_utils(usb_phy_rx_buffer_error_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task delayed_overflow(int offset_bytes, int length);
    usb_packet p; logic [1:0] bits[$]; int cpb,sync_len,delay_clks;
    cpb=usb_model::clocks_per_bit(vif.speed); sync_len=(vif.speed==HS)?32:8;
    p=packet(8'h00,length);
    // Distinct deterministic byte values make reordering observable.
    foreach(p.data[i]) p.data[i]=byte'((i*73+29)&8'hff);
    usb_model::encode(p,bits);
    delay_clks=(sync_len+8*offset_bytes)*cpb;
    `uvm_info("PHY28_CASE",$sformatf("speed=%0d bytes=%0d stall_after_approx_bytes=%0d",vif.speed,length,offset_bytes),UVM_LOW)
    fault_cg.sample(int'(vif.speed),4,(offset_bytes<2)?0:((offset_bytes<4)?1:2));
    observe_begin();
    fork
      drive_symbols(bits,2083.333333*cpb);
      begin
        repeat(delay_clks) @(negedge vif.clk);
        vif.sie_gate=0;
      end
    join
    repeat(4000) @(negedge vif.clk);
    vif.sie_gate=1; observe_end();
    if(!env.sie.mon.saw_overflow || !env.sie.mon.saw_error)
      `uvm_error("PHY28_STATUS","Expected overflow cause and aggregate RX error")
    if(env.sie.mon.fault_bytes.size()==0 || env.sie.mon.fault_bytes.size()>=p.data.size())
      `uvm_error("PHY28_DROP",$sformatf("Expected nonempty truncated data: sent=%0d observed=%0d",p.data.size(),env.sie.mon.fault_bytes.size()))
    for(int i=0;i<env.sie.mon.fault_bytes.size() && i<p.data.size();i++)
      if(env.sie.mon.fault_bytes[i]!==p.data[i])
        `uvm_error("PHY28_ORDER",$sformatf("byte=%0d expected=%02x actual=%02x",i,p.data[i],env.sie.mon.fault_bytes[i]))
    if(vif.rx_active!==1'b0)
      `uvm_error("PHY28_END","RX remained active after buffer drain")
    clean_recovery();
    if(vif.rx_eb_overflow!==1'b0)
      `uvm_error("PHY28_STALE","Overflow status did not clear for the next packet")
  endtask

  task run_phase(uvm_phase phase);
    int cases=5,offset,length;
    phase.raise_objection(this); initialize();
    if($value$plusargs("BUFFER_CASES=%d",cases)) begin end
    if(cases<1) `uvm_fatal("PHY28_COUNT","BUFFER_CASES must be positive")
    for(int i=0;i<cases;i++) begin
      // Short packets advance FIFO pointers between fault cases.
      for(int k=0;k<5;k++) send_rx(packet(byte'(i+k),3));
      offset=i%5; length=$urandom_range(64,48);
      repeat($urandom_range(7,0)) @(negedge vif.clk);
      delayed_overflow(offset,length);
    end
    // Reuse the working PHY-13 case for overflow and line error together.
    overflow_case(64,1);
    `uvm_info("PHY28_SUMMARY",$sformatf("speed=%0d delayed-stall cases=%0d plus simultaneous line-error case",vif.speed,cases),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_reset_inflight_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_reset_inflight_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task reset_during_tx(int symbol_offset, byte unsigned value=0, int reset_phase=-1);
    int watchdog, cpb;
    cpb=usb_model::clocks_per_bit(vif.speed); vif.diag_mode=1;
    @(negedge vif.clk); vif.sie_data=value; vif.sie_sop=1; vif.sie_eop=1; vif.sie_valid=1;
    watchdog=0;
    do begin @(posedge vif.clk); watchdog++;
      if(watchdog>500000) `uvm_fatal("HANDSHAKE_TIMEOUT","reset preamble not accepted")
    end while (!(vif.sie_clk_en && vif.sie_ready));
    @(negedge vif.clk); vif.sie_valid=0; vif.sie_sop=0; vif.sie_eop=0;
    watchdog=0;
    while(vif.tx_valid!==1'b1) begin @(negedge vif.clk); watchdog++;
      if(watchdog>500000) `uvm_fatal("TX_TIMEOUT","packet did not start")
    end
    repeat(symbol_offset*cpb) @(negedge vif.clk);
    if(reset_phase>=0) while((vif.cycle_count%8)!=reset_phase) @(negedge vif.clk);
    vif.rst_n=0; repeat(10) @(negedge vif.clk);
    if(vif.tx_valid!==1'b0) `uvm_error("RESET_TX","TX enable failed to clear in reset")
    vif.rst_n=1; repeat(80) @(negedge vif.clk);
    configure_speed(int'(vif.speed));
    send_tx(packet(8'h3c));
  endtask
  task run_phase(uvm_phase phase);
    int sync_len;
    phase.raise_objection(this); initialize(); sync_len=(vif.speed==HS)?32:8;
    reset_during_tx(1); reset_during_tx(sync_len+2); reset_during_tx(sync_len+8);
    reset_during_tx(sync_len+8,8'hfc); // sixth trailing one inserts a stuffed bit
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_tx_sie_contract_violation_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_tx_sie_contract_violation_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task one_violation(int kind);
    int guard, before_count;
    vif.diag_mode=1;
    // Start a one-byte packet so a second SOP will stall while it transmits.
    @(negedge vif.clk); vif.sie_data=8'h00; vif.sie_sop=1; vif.sie_eop=1; vif.sie_valid=1;
    guard=0;
    do begin @(posedge vif.clk); guard++;
      if(guard>500000) `uvm_fatal("HANDSHAKE_TIMEOUT","opening byte not accepted")
    end while(!(vif.sie_clk_en && vif.sie_ready));
    @(negedge vif.clk); vif.sie_valid=0; vif.sie_sop=0; vif.sie_eop=0;
    guard=0;
    while(vif.tx_valid!==1'b1) begin @(negedge vif.clk); guard++;
      if(guard>500000) `uvm_fatal("TX_TIMEOUT","opening packet did not start")
    end
    @(negedge vif.clk); vif.sie_valid=1; vif.sie_data=8'h12; vif.sie_sop=1; vif.sie_eop=1;
    guard=0;
    do begin @(posedge vif.clk); guard++;
      if(guard>500000) `uvm_fatal("STALL_TIMEOUT","no enabled stalled edge observed")
    end while(!(vif.sie_clk_en && !vif.sie_ready));
    before_count=vif.sie_violation_count;
    @(negedge vif.clk);
    case(kind)
      0:vif.sie_valid=0;
      1:vif.sie_data=8'h34;
      2:vif.sie_sop=0;
      3:vif.sie_eop=0;
      4:vif.sie_data=8'hxx;
    endcase
    repeat(4) @(negedge vif.clk);
    if(vif.sie_violation_count<=before_count)
      `uvm_error("SIE_MATRIX",$sformatf("violation case %0d was not detected",kind))
    vif.sie_valid=0; vif.sie_sop=0; vif.sie_eop=0; vif.sie_data=0;
    repeat(100*usb_model::clocks_per_bit(vif.speed)+100) @(negedge vif.clk);
    if(vif.tx_valid!==0) `uvm_error("SIE_HANG","TX remains active after violated handshake")
    vif.rst_n=0; repeat(20) @(negedge vif.clk); vif.rst_n=1;
    repeat(40) @(negedge vif.clk); configure_speed(int'(vif.speed)); send_tx(packet(8'h5a));
  endtask

  task push_raw(byte unsigned value,bit sop,bit eop);
    int guard=0;
    @(negedge vif.clk); vif.sie_valid=1; vif.sie_data=value; vif.sie_sop=sop; vif.sie_eop=eop;
    do begin @(posedge vif.clk); guard++;
      if(guard>500000) `uvm_fatal("DOUBLE_SOP_TIMEOUT","raw SIE byte was not acknowledged")
    end while(!(vif.sie_clk_en && vif.sie_ready));
  endtask

  task check_no_sop();

    bit saw_tx; int cpb;
     vif.diag_mode=1;
    cpb=usb_model::clocks_per_bit(vif.speed); saw_tx=0;
    fork
      begin
        int guard=0;
        @(negedge vif.clk); vif.sie_valid=1; vif.sie_data=8'h33; vif.sie_sop=0; vif.sie_eop=0;
        do begin @(posedge vif.clk); guard++;
          if(guard>500000) `uvm_fatal("NON_SOP_TIMEOUT","non-SOP byte was not acknowledged")
        end while(!(vif.sie_clk_en && vif.sie_ready));
        @(negedge vif.clk); vif.sie_valid=0;
      end
      begin
        repeat(40*cpb+100) begin
          @(negedge vif.clk); if(vif.tx_valid===1'b1) saw_tx=1;
        end
      end
    join
    if(saw_tx) `uvm_error("NON_SOP","non-SOP idle head generated a packet")
    vif.diag_mode=0; send_tx(packet(8'ha5));
    
  endtask

  task check_underrun();

    logic [1:0] samples[$], symbols[$]; bit observed_underrun,finished;
    int cpb, guard, expected_len, eop_start;
     vif.diag_mode=1;
    cpb=usb_model::clocks_per_bit(vif.speed); observed_underrun=0; finished=0;
    fork
      begin
        guard=0;
        while(vif.tx_valid!==1'b1) begin @(negedge vif.clk); guard++;
          if(guard>500000) `uvm_fatal("UNDERRUN_TIMEOUT","TX did not start")
        end
        while(vif.tx_valid===1'b1) begin
          samples.push_back({vif.dp,vif.dm}); @(negedge vif.clk);
          if(samples.size()>500000) `uvm_fatal("UNDERRUN_TIMEOUT","TX failed to end")
        end
        finished=1;
      end
      begin
        @(negedge vif.clk); vif.sie_valid=1; vif.sie_data=0; vif.sie_sop=1; vif.sie_eop=0;
        begin
          int accept_guard=0;
          do begin @(posedge vif.clk); accept_guard++;
            if(accept_guard>500000) `uvm_fatal("UNDERRUN_TIMEOUT","initial byte was not accepted")
          end while(!(vif.sie_clk_en && vif.sie_ready));
        end
        @(negedge vif.clk); vif.sie_valid=0; vif.sie_sop=0;
      end
      begin
        while(!finished) begin @(posedge vif.clk); if(vif.tx_underrun) observed_underrun=1; end
      end
    join
    if(!observed_underrun) `uvm_error("UNDERRUN","internal underrun pulse was not observed")
    if(samples.size()%cpb) `uvm_error("UNDERRUN_WIDTH","partial symbol in abort frame")
    for(int i=0;i+cpb<=samples.size();i+=cpb) begin
      for(int k=1;k<cpb;k++) if(samples[i+k]!==samples[i])
        `uvm_error("UNDERRUN_SYMBOL","symbol changed within bit time")
      symbols.push_back(samples[i]);
    end
    expected_len=(vif.speed==HS)?48:27;
    if(symbols.size()!=expected_len)
      `uvm_error("UNDERRUN_LENGTH",$sformatf("got %0d symbols expected %0d",symbols.size(),expected_len))
    else if(vif.speed==HS) begin
      eop_start=symbols.size()-8;
      if(symbols[eop_start]===symbols[eop_start-1]) `uvm_error("UNDERRUN_HS_EOP","no initial EOP transition")
      for(int i=eop_start+1;i<symbols.size();i++)
        if(symbols[i]!==symbols[eop_start]) `uvm_error("UNDERRUN_HS_EOP","HS EOP not held")
    end else begin
      eop_start=symbols.size()-3;
      if(symbols[eop_start]!==2'b00 || symbols[eop_start+1]!==2'b00 ||
         symbols[eop_start+2]!==usb_model::symbol(vif.speed,1))
        `uvm_error("UNDERRUN_EOP","invalid LS/FS EOP after abort")
      for(int i=eop_start-8;i<eop_start;i++)
        if(symbols[i]!==symbols[eop_start-9]) `uvm_error("UNDERRUN_ABORT","expected eight unstuffed ones")
    end
    repeat(100) @(negedge vif.clk); vif.diag_mode=0; send_tx(packet(8'h5a));
    
  endtask

  task check_unexpected_sop();

    bit done; int underruns,cpb;
     cpb=usb_model::clocks_per_bit(vif.speed);
    vif.diag_mode=1; done=0; underruns=0;
    fork
      begin while(!done) begin @(posedge vif.clk); if(vif.tx_underrun) underruns++; end end
    join_none
    push_raw(8'h00,1,0); // first packet intentionally lacks EOP
    push_raw(8'h55,1,1); // a new SOP interrupts the preceding packet
    @(negedge vif.clk); vif.sie_valid=0; vif.sie_sop=0; vif.sie_eop=0;
    repeat(150*cpb+100) @(negedge vif.clk); done=1;
    if(underruns<1) `uvm_error("DOUBLE_SOP","missing underrun when a new SOP cuts short the packet")
    if(vif.tx_valid!==0) `uvm_error("DOUBLE_SOP","TX remained active beyond watchdog")
    vif.diag_mode=0; send_tx(packet(8'h5a)); 
  endtask

  task characterize_ready_dependent();

    int transfers=0; bit saw_unknown=0;
     vif.diag_mode=1;
    // Illegal source intentionally waits for ready before asserting valid.
    // The architecture warns that this may deadlock; it does not mandate a
    // particular DUT response. Record the outcome and verify reset recovery.
    @(negedge vif.clk); vif.sie_data=8'h55; vif.sie_sop=1; vif.sie_eop=1;
    repeat(400) begin
      @(negedge vif.clk);
      if($isunknown(vif.sie_ready)) begin saw_unknown=1; vif.sie_valid=0; end
      else vif.sie_valid=vif.sie_ready;
      @(posedge vif.clk); if(vif.sie_clk_en && vif.sie_valid && vif.sie_ready) transfers++;
    end
    `uvm_info("READY_DEPENDENT",$sformatf("out-of-contract response: transfers=%0d ready_unknown=%0b",transfers,saw_unknown),UVM_LOW)
    @(negedge vif.clk); vif.sie_valid=0; vif.sie_sop=0; vif.sie_eop=0;
    vif.rst_n=0; repeat(20) @(negedge vif.clk); vif.rst_n=1;
    repeat(40) @(negedge vif.clk); configure_speed(int'(vif.speed));
    send_tx(packet(8'h5a)); 
  endtask

  task characterize_held_valid();

    int transfers,guard,cpb;
     vif.diag_mode=1;
    cpb=usb_model::clocks_per_bit(vif.speed); transfers=0; guard=0;
    @(negedge vif.clk); vif.sie_valid=1; vif.sie_data=8'h55; vif.sie_sop=1; vif.sie_eop=1;
    do begin @(posedge vif.clk); guard++;
      if(guard>500000) `uvm_fatal("HELD_VALID_TIMEOUT","first packet not accepted")
    end while(!(vif.sie_clk_en && vif.sie_ready));
    // Keeping VALID and the same item after a handshake may be interpreted as
    // another item. Characterize acceptance; do not assume deduplication.
    repeat(32) begin @(posedge vif.clk); if(vif.sie_clk_en && vif.sie_ready) transfers++; end
    @(negedge vif.clk); vif.sie_valid=0; vif.sie_sop=0; vif.sie_eop=0;
    repeat(150*cpb+100) @(negedge vif.clk);
    if(vif.tx_valid!==0) `uvm_error("HELD_VALID_HANG","TX did not return to idle")
    `uvm_info("HELD_VALID",$sformatf("extra enabled handshakes while valid held=%0d",transfers),UVM_LOW)
    vif.diag_mode=0; send_tx(packet(8'h5a)); 
  endtask

  task run_phase(uvm_phase phase);
    phase.raise_objection(this); initialize();
    // 0=drop valid, 1=data change, 2=SOP change, 3=EOP change,
    // 4=X data while stalled. The existing SIE monitor counts violations.
    for(int kind=0;kind<5;kind++) begin
      `uvm_info("PHY33_STALL",$sformatf("Stall-violation kind=%0d",kind),UVM_LOW)
      one_violation(kind);
    end
    `uvm_info("PHY33_CASE","Idle non-SOP and unexpected SOP",UVM_LOW)
    check_no_sop(); check_unexpected_sop();
    `uvm_info("PHY33_CASE","Missing EOP / next-byte underrun",UVM_LOW)
    check_underrun();
    `uvm_info("PHY33_CASE","Ready-dependent valid and valid held after EOP",UVM_LOW)
    characterize_ready_dependent(); characterize_held_valid();
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_rx_random_fault_recovery_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_rx_random_fault_recovery_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task run_fault(int kind, int position, int length);
    usb_packet p; logic [1:0] bits[$], previous, held;
    int sync_len,eop_len,index,ones,choice,candidates[$],coverage_kind;
    sync_len=(vif.speed==HS)?32:8;
    eop_len=(vif.speed==HS)?8:3;
    bits.delete(); coverage_kind=-1;
    if(kind==0) begin
      // Five alternating symbols followed by SE0: qualified broken SYNC.
      for(int i=0;i<5;i++) bits.push_back(usb_model::symbol(vif.speed,(i%2)!=0));
      bits.push_back(2'b00); coverage_kind=0;
    end else begin
      p=packet((kind==2)?8'hff:8'h00,length);
      usb_model::encode(p,bits);
      case(position)
        0:index=sync_len+4;
        1:index=sync_len+(length*4);
        default:index=sync_len+(length*8)-8;
      endcase
      case(kind)
        1:begin bits[index]=2'b11; coverage_kind=1; end // SE1
        2:begin // remove a stuffed-zero transition
          ones=1; previous=bits[sync_len-1]; candidates.delete();
          for(int i=sync_len;i<bits.size()-eop_len;i++) begin
            if(ones==6) begin
              if(bits[i]===previous) `uvm_fatal("PHY18_SETUP","Missing nominal stuffed transition")
              candidates.push_back(i); ones=0; previous=bits[i];
            end else begin
              if(bits[i]===previous) ones++; else ones=0;
              previous=bits[i];
            end
          end
          if(candidates.size()<3) `uvm_fatal("PHY18_SETUP","Insufficient stuff positions")
          case(position)
            0:choice=candidates[0];
            1:choice=candidates[candidates.size()/2];
            default:choice=candidates[candidates.size()-1];
          endcase
          bits[choice]=bits[choice-1]; coverage_kind=2;
        end
        3:repeat(eop_len) void'(bits.pop_back()); // missing EOP
        4:begin bits.delete(index); coverage_kind=3; end // partial byte
        5:bits[bits.size()-1]=usb_model::symbol(vif.speed,0); // LS/FS bad EOP
        6:begin // stuck differential symbol
          held=bits[index-1];
          for(int i=index;i<index+20 && i<bits.size()-eop_len;i++) bits[i]=held;
        end
        default:`uvm_fatal("PHY18_SETUP","Invalid fault kind")
      endcase
    end
    `uvm_info("PHY18_CASE",$sformatf("speed=%0d fault=%0d position=%0d bytes=%0d",vif.speed,kind,position,length),UVM_LOW)
    if(coverage_kind>=0) fault_cg.sample(int'(vif.speed),coverage_kind,position);
    observe_begin(); drive_symbols(bits,2083.333333*usb_model::clocks_per_bit(vif.speed)); observe_end();
    if(vif.rx_active!==1'b0 || env.sie.mon.fault_active_rises>1)
      `uvm_error("PHY18_GHOST","Fault produced extra RX activity or did not return to idle")
    if(kind==0 && (!env.sie.mon.saw_sync || env.sie.mon.fault_bytes.size()!=0))
      `uvm_error("PHY18_SYNC","Broken SYNC did not report sync error or generated bytes")
    if((kind==1 || kind==5) && !env.sie.mon.saw_line && !env.sie.mon.saw_error)
      `uvm_error("PHY18_LINE","Expected line or aggregate error missing")
    if((kind==2 || kind==6) && vif.speed!=HS && !env.sie.mon.saw_stuff && !env.sie.mon.saw_error)
      `uvm_error("PHY18_STUFF","Expected LS/FS stuff error missing")
    if(kind==2 && vif.speed==HS && !env.sie.mon.saw_active)
      `uvm_error("PHY18_HS_EOP","HS early-EOP fault did not produce RX activity")
    if(kind==4 && !env.sie.mon.saw_align)
      `uvm_error("PHY18_ALIGN","Partial-byte fault did not report alignment status")
    // No specific error flag is required for missing EOP or HS stuck run;
    // next clean packet is always expected and checked by the scoreboard.
    clean_recovery();
  endtask

  task run_phase(uvm_phase phase);
    int n=20,kind,position,length,choice; int hits[3][7];
    phase.raise_objection(this); initialize();
    if($value$plusargs("FAULTS=%d",n)) begin end
    if(n<1) `uvm_fatal("PHY18_COUNT","FAULTS must be positive")
    foreach(hits[i,j]) hits[i][j]=0;
    repeat(n) begin
      choice=$urandom_range(2,0);
      if(vif.tx_valid!==1'b0 || vif.rx_active!==1'b0)
        `uvm_error("PHY18_SPEED","Speed changed while a path was active")
      if(vif.speed != speed_t'(choice) || vif.phy_speed != speed_t'(choice)) configure_speed(choice);
      kind=$urandom_range(6,0);
      if(choice==2 && kind==5) kind=6; // LS/FS SE0-to-K is not an HS EOP.
      position=$urandom_range(2,0); length=$urandom_range(24,8);
      hits[choice][kind]++;
      run_fault(kind,position,length);
    end
    for(int speed=0;speed<3;speed++)
      for(int kind=0;kind<7;kind++)
        `uvm_info("PHY18_COVER",$sformatf("speed=%0d fault=%0d cases=%0d",speed,kind,hits[speed][kind]),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_elastic_random_stress_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_elastic_random_stress_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task select_idle_speed(int speed);
    if(vif.tx_valid!==1'b0 || vif.rx_active!==1'b0)
      `uvm_error("PHY20_SPEED","Speed changed while a path was active")
    if(vif.speed != speed_t'(speed) || vif.phy_speed != speed_t'(speed)) configure_speed(speed);
  endtask

  task normal_flow(int offset, int delay_clks, int hold_clks, int length, int pattern);
    usb_packet p; int before_n;
    while((vif.cycle_count%8)!=offset) @(negedge vif.clk);
    p=usb_packet_builder::data0(vif.speed,length,pattern);
    before_n=env.scb.rx_observed.size();
    `uvm_info("PHY20_FLOW",$sformatf("speed=%0d payload=%0d phase=%0d stall_delay=%0d stall=%0d",vif.speed,length,offset,delay_clks,hold_clks),UVM_MEDIUM)
    fork
      send_rx(p);
      begin
        repeat(delay_clks) @(negedge vif.clk);
        vif.sie_gate=0;
        repeat(hold_clks) @(negedge vif.clk);
        vif.sie_gate=1;
      end
    join
    if(env.scb.rx_observed.size()!=before_n+1)
      `uvm_error("PHY20_MISSING","Expected nominal RX packet was not observed")
  endtask

  task forced_overflow(int length);
    usb_packet p; logic [1:0] bits[$];
    // Deliberately overlong negative stimulus forces the default buffer full
    // even at LS. This is not classified as a legal LS protocol packet.
    p=packet(8'h00,length); usb_model::encode(p,bits);
    fault_cg.sample(int'(vif.speed),4,1);
    observe_begin(); @(negedge vif.clk); vif.sie_gate=0;
    drive_symbols(bits,2083.333333*usb_model::clocks_per_bit(vif.speed));
    repeat(4000) @(negedge vif.clk); vif.sie_gate=1; observe_end();
    if(!env.sie.mon.saw_overflow || !env.sie.mon.saw_error)
      `uvm_error("PHY20_OVERFLOW","Expected overflow cause and aggregate RxError")
    if(env.sie.mon.fault_bytes.size()==0 || env.sie.mon.fault_bytes.size()>=p.data.size())
      `uvm_error("PHY20_DROP",$sformatf("Expected a nonempty truncated packet; source=%0d received=%0d",p.data.size(),env.sie.mon.fault_bytes.size()))
    for(int i=0;i<env.sie.mon.fault_bytes.size() && i<p.data.size();i++)
      if(env.sie.mon.fault_bytes[i]!==p.data[i])
        `uvm_error("PHY20_ORDER",$sformatf("byte=%0d expected=%02x actual=%02x",i,p.data[i],env.sie.mon.fault_bytes[i]))
    if(vif.rx_active!==1'b0) `uvm_error("PHY20_END","RX remained active after overflow drain")
    clean_recovery();
    if(vif.rx_eb_overflow!==1'b0) `uvm_error("PHY20_STALE","Overflow flag did not clear for next packet")
  endtask

  task run_phase(uvm_phase phase);
    int n=20,choice,offset,delay_clks,hold_clks,length,pattern;
    int normal_hits[3],overflow_hits[3];
    phase.raise_objection(this); initialize();
    if($value$plusargs("PACKETS=%d",n)) begin end
    if(n<1) `uvm_fatal("PHY20_COUNT","PACKETS must be positive")
    foreach(normal_hits[i]) normal_hits[i]=0;
    foreach(overflow_hits[i]) overflow_hits[i]=0;
    // Cover an overflow and normal recovery at each speed at least once.
    for(int speed=0;speed<3;speed++) begin
      select_idle_speed(speed);
      for(int k=0;k<4;k++) send_rx(packet(byte'(k),3));
      forced_overflow($urandom_range(64,32)); overflow_hits[speed]++;
    end
    repeat(n) begin
      choice=$urandom_range(2,0); select_idle_speed(choice);
      if($urandom_range(3,0)==0) begin
        forced_overflow($urandom_range(64,32)); overflow_hits[choice]++;
      end else begin
        offset=$urandom_range(7,0); delay_clks=$urandom_range(100,20);
        hold_clks=$urandom_range(40,8);
        length=(choice==0)?$urandom_range(8,1):$urandom_range(32,1);
        pattern=$urandom_range(4,0);
        normal_flow(offset,delay_clks,hold_clks,length,pattern); normal_hits[choice]++;
      end
    end
    for(int speed=0;speed<3;speed++)
      `uvm_info("PHY20_COUNT",$sformatf("speed=%0d normal=%0d overflow=%0d",speed,normal_hits[speed],overflow_hits[speed]),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_mixed_path_random_regression_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_mixed_path_random_regression_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task inject_rx_fault();
    usb_packet p; logic [1:0] bits[$]; int index;
    p=packet(8'h00,8); usb_model::encode(p,bits);
    index=((vif.speed==HS)?32:8)+20; bits[index]=2'b11;
    observe_begin(); drive_symbols(bits,2083.333333*usb_model::clocks_per_bit(vif.speed)); observe_end();
    if(!env.sie.mon.saw_line && !env.sie.mon.saw_error)
      `uvm_error("PHY21_LINE","Injected SE1 did not report a line or aggregate error")
    if(vif.rx_active!==1'b0 || env.sie.mon.fault_active_rises>1)
      `uvm_error("PHY21_GHOST","Faulted RX did not return cleanly to idle")
    // Demonstrate fault isolation and recovery in both paths.
    send_tx(packet(8'h55,3)); clean_recovery();
  endtask

  task reset_tx_inflight();
    int guard,cpb;
    cpb=usb_model::clocks_per_bit(vif.speed); vif.diag_mode=1;
    @(negedge vif.clk); vif.sie_data=8'h00; vif.sie_sop=1; vif.sie_eop=1; vif.sie_valid=1;
    guard=0;
    do begin
      @(posedge vif.clk); guard++;
      if(guard>500000) `uvm_fatal("PHY21_TX_TIMEOUT","Reset packet was not accepted")
    end while(!(vif.sie_clk_en && vif.sie_ready));
    @(negedge vif.clk); vif.sie_valid=0; vif.sie_sop=0; vif.sie_eop=0;
    guard=0;
    while(vif.tx_valid!==1'b1) begin
      @(negedge vif.clk); guard++;
      if(guard>500000) `uvm_fatal("PHY21_TX_TIMEOUT","TX did not start")
    end
    repeat(2*cpb) @(negedge vif.clk);
    vif.rst_n=0; repeat(20) @(negedge vif.clk);
    if(vif.tx_valid!==1'b0) `uvm_error("PHY21_RESET_TX","TX did not release during reset")
    vif.rst_n=1; repeat(80) @(negedge vif.clk);
    configure_speed(int'(vif.speed));
    send_tx(packet(8'h3c,2));
  endtask

  task reset_rx_inflight();
    usb_packet p; logic [1:0] bits[$],idle; int cpb,sync_len;
    cpb=usb_model::clocks_per_bit(vif.speed); sync_len=(vif.speed==HS)?32:8;
    idle=(vif.speed==HS)?2'b00:usb_model::symbol(vif.speed,1);
    p=packet(8'h55,8); usb_model::encode(p,bits); vif.diag_mode=1;
    @(negedge vif.clk);
    for(int i=0;i<sync_len+24 && i<bits.size();i++) begin
      {vif.analog_dp,vif.analog_dm}=bits[i];
      repeat(cpb) @(negedge vif.clk);
    end
    vif.rst_n=0; {vif.analog_dp,vif.analog_dm}=idle;
    repeat(20) @(negedge vif.clk); vif.rst_n=1;
    repeat(4000) @(negedge vif.clk); vif.diag_mode=0;
    if(vif.rx_active!==1'b0 || vif.rx_valid!==1'b0)
      `uvm_error("PHY21_RESET_RX","RX remained active after reset and idle")
    configure_speed(int'(vif.speed));
    clean_recovery();
  endtask

  task run_phase(uvm_phase phase);
    int n=30,choice,operation,length,pattern; int hits[3][5]; usb_packet p;
    phase.raise_objection(this); initialize();
    if($value$plusargs("PACKETS=%d",n)) begin end
    if(n<1) `uvm_fatal("PHY21_COUNT","PACKETS must be positive")
    foreach(hits[i,j]) hits[i][j]=0;
    repeat(n) begin
      choice=$urandom_range(2,0);
      if(vif.tx_valid!==1'b0 || vif.rx_active!==1'b0)
        `uvm_error("PHY21_SPEED","Speed changed while a path was active")
      if(vif.speed != speed_t'(choice) || vif.phy_speed != speed_t'(choice)) configure_speed(choice);
      operation=$urandom_range(4,0); hits[choice][operation]++;
      length=(choice==0)?$urandom_range(8,1):$urandom_range(32,1);
      pattern=$urandom_range(4,0);
      `uvm_info("PHY21_CASE",$sformatf("speed=%0d operation=%0d length=%0d",choice,operation,length),UVM_MEDIUM)
      case(operation)
        0:begin p=usb_packet_builder::data0(vif.speed,length,pattern); send_tx(p); end
        1:begin p=usb_packet_builder::data0(vif.speed,length,pattern); send_rx(p); end
        2:inject_rx_fault();
        3:reset_tx_inflight();
        4:reset_rx_inflight();
      endcase
    end
    for(int speed=0;speed<3;speed++) begin
      for(int op=0;op<5;op++) begin
        `uvm_info("PHY21_COUNT",$sformatf("speed=%0d operation=%0d count=%0d",speed,op,hits[speed][op]),UVM_LOW)
        if(n>=200 && hits[speed][op]==0)
          `uvm_error("PHY21_COVER",$sformatf("No cases for speed=%0d operation=%0d",speed,op))
      end
    end
    phase.drop_objection(this);
  endtask
endclass

// Missing port-level capability is an explicit failure/blocker, never a pass.
class usb_phy_hs_reset_chirp_gap_test extends uvm_test;
  `uvm_component_utils(usb_phy_hs_reset_chirp_gap_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    `uvm_fatal("BLOCKED_PHY22","chirp, role and termination controls are absent from phy_top")
  endtask
endclass
class usb_phy_suspend_resume_gap_test extends uvm_test;
  `uvm_component_utils(usb_phy_suspend_resume_gap_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    `uvm_fatal("BLOCKED_PHY23","suspend, resume and remote-wakeup controls are absent from phy_top")
  endtask
endclass
class usb_phy_port_detect_gap_test extends uvm_test;
  `uvm_component_utils(usb_phy_port_detect_gap_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    `uvm_fatal("BLOCKED_PHY24","connect, disconnect, role and termination signals are absent from phy_top")
  endtask
endclass
class usb_phy_testmode_hub_gap_test extends uvm_test;
  `uvm_component_utils(usb_phy_testmode_hub_gap_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    `uvm_fatal("BLOCKED_PHY25","test-mode and hub repeater controls are absent from phy_top")
  endtask
endclass

class usb_phy_tx_inter_packet_gap_test extends usb_base_test;
  `uvm_component_utils(usb_phy_tx_inter_packet_gap_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task tx_to_tx(int offset,int delay_bits);
    usb_packet_seq first_seq,next_seq; usb_packet first,next;
    int before_n,cpb; longint gap_clks,spec_gap; string role;
    cpb=usb_model::clocks_per_bit(vif.speed);
    while((vif.cycle_count%8)!=((offset+7)%8)) @(negedge vif.clk);
    before_n=env.scb.tx_observed.size();
    first=packet(8'hfc); next=packet(8'h55);
    first_seq=usb_packet_seq::type_id::create("phy31_first"); first_seq.pkt=first;
    next_seq=usb_packet_seq::type_id::create("phy31_next"); next_seq.pkt=next;
    env.scb.expected_tx+=2;
    first_seq.start(env.sie.sqr);
    repeat(delay_bits*cpb) @(negedge vif.clk);
    next_seq.start(env.sie.sqr);
    repeat(120*cpb+100) @(negedge vif.clk);
    if((first.present_cycle%8)!=offset)
      `uvm_error("PHY31_PHASE",$sformatf("Requested phase=%0d actual=%0d",offset,first.present_cycle%8))
    if(env.scb.tx_observed.size()!=before_n+2)
      `uvm_error("PHY31_MISSING","Expected two TX wire frames")
    else begin
      gap_clks=longint'(env.scb.tx_observed[before_n+1].start_cycle)-longint'(env.scb.tx_observed[before_n].end_cycle)-1;
      `uvm_info("PHY31_TX_GAP",$sformatf("speed=%0d phase=%0d requested_delay_bits=%0d released_gap_clocks=%0d",vif.speed,offset,delay_bits,gap_clks),UVM_LOW)
      if(gap_clks<0) `uvm_error("PHY31_OVERLAP","TX frames overlap")
      if(gap_clks<2*cpb) `uvm_error("PHY31_PROJECT_GAP",$sformatf("Released gap=%0d expected at least %0d clocks",gap_clks,2*cpb))
      // Optional USB role-specific check: LS/FS measure from the EOP J;
      // HS host measures from idle. Role must be explicitly selected.
      spec_gap=gap_clks+((vif.speed==HS)?0:cpb);
      if($test$plusargs("CHECK_USB_IPG")) begin
        if(!$value$plusargs("USB_IPG_ROLE=%s",role))
          `uvm_fatal("PHY31_ROLE","+USB_IPG_ROLE=HOST or DEVICE is required with +CHECK_USB_IPG")
        if(role!="HOST" && role!="DEVICE") `uvm_fatal("PHY31_ROLE","Invalid USB_IPG_ROLE")
        if(vif.speed!=HS) begin
          if(spec_gap<2*cpb) `uvm_error("PHY31_USB_GAP","LS/FS gap below selected USB check")
        end else if(role=="HOST") begin
          if(spec_gap<88) `uvm_error("PHY31_USB_GAP","HS host gap below 88 bit times")
        end else `uvm_fatal("PHY31_ROLE","HS device same-direction limit is not specified by this check")
      end
    end
  endtask

  task wait_tx_release();
    int guard;
    guard=0;
    while(vif.tx_valid!==1'b1) begin
      @(negedge vif.clk); guard++;
      if(guard>500000) `uvm_fatal("PHY31_START","TX did not start")
    end
    while(vif.tx_valid===1'b1) begin
      @(negedge vif.clk); guard++;
      if(guard>1000000) `uvm_fatal("PHY31_END","TX did not release")
    end
    if(vif.tx_valid!==1'b0) `uvm_error("PHY31_END","TX enable unknown on release")
  endtask

  task tx_to_peer(int delay_bits);
    usb_packet_seq tx_seq,rx_seq; bit done; int cpb;
    cpb=usb_model::clocks_per_bit(vif.speed); done=0;
    tx_seq=usb_packet_seq::type_id::create("phy31_tx_peer_tx"); tx_seq.pkt=packet(8'h3c,2);
    rx_seq=usb_packet_seq::type_id::create("phy31_tx_peer_rx"); rx_seq.pkt=packet(8'h5a,2);
    env.scb.expected_tx++; tx_seq.start(env.sie.sqr);
    wait_tx_release(); repeat(delay_bits*cpb) @(negedge vif.clk);
    env.scb.expected_rx++;
    fork
      begin rx_seq.start(env.usb.sqr); done=1; end
      begin
        while(!done) begin
          @(negedge vif.clk);
          if(vif.tx_valid!==1'b0) `uvm_error("PHY31_TX_PEER","DUT drove TX during peer RX stimulus")
        end
      end
    join
    repeat(2000) @(negedge vif.clk);
    `uvm_info("PHY31_TX_PEER",$sformatf("TX-to-peer selected delay=%0d bits",delay_bits),UVM_LOW)
  endtask

  task peer_to_tx(int delay_bits);
    usb_packet_seq rx_seq; int cpb,guard;
    cpb=usb_model::clocks_per_bit(vif.speed);
    rx_seq=usb_packet_seq::type_id::create("phy31_peer_tx_rx"); rx_seq.pkt=packet(8'h96,2);
    if(vif.tx_valid!==1'b0) `uvm_error("PHY31_PEER_TX","DUT TX was active before peer packet")
    env.scb.expected_rx++; rx_seq.start(env.usb.sqr);
    guard=0;
    while(vif.rx_active!==1'b0) begin
      @(negedge vif.clk); guard++;
      if(guard>500000) `uvm_fatal("PHY31_RX_END","RX did not return to idle")
    end
    repeat(delay_bits*cpb) @(negedge vif.clk);
    send_tx(packet(8'h69,2));
    `uvm_info("PHY31_PEER_TX",$sformatf("Peer-to-TX selected delay=%0d bits after peer driver release",delay_bits),UVM_LOW)
  endtask

  task run_phase(uvm_phase phase);
    phase.raise_objection(this); initialize();
    for(int offset=0;offset<8;offset++)
      for(int delay_bits=0;delay_bits<4;delay_bits++) tx_to_tx(offset,delay_bits);
    for(int delay_bits=0;delay_bits<4;delay_bits++) begin
      tx_to_peer(delay_bits); peer_to_tx(delay_bits);
    end
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_tx_latency_phase_test extends usb_base_test;
  `uvm_component_utils(usb_phy_tx_latency_phase_test)
  longint min_present,max_present,min_accept,max_accept,min_last_eop,max_last_eop;
  int measured;
  function new(string n,uvm_component p); super.new(n,p); endfunction

  // Locate EOP in captured output symbols, rather than using a predicted
  // packet length as the observation. Valid data is stuffed before EOP.
  function int observed_eop_index(usb_wire_frame frame, int cpb);
    int sync_len,run; logic [1:0] line,previous;
    sync_len=(frame.speed==HS)?32:8; run=0; previous=2'b00;
    for(int i=sync_len;i*cpb<frame.samples.size();i++) begin
      line=frame.samples[i*cpb];
      if(frame.speed!=HS) begin
        if(line===2'b00) return i*cpb;
      end else begin
        if(line===previous && (line===2'b01 || line===2'b10)) run++;
        else run=1;
        previous=line;
        if(run==8) return (i-7)*cpb;
      end
    end
    return -1;
  endfunction

  task one_phase(int offset, int length, byte unsigned value);
    usb_packet p,accepted; usb_wire_frame frame;
    int before_n,cpb,eop_len,eop_index; bit done,saw_underrun,saw_start,saw_release;
    longint release_cycle,present_to_sync,accept_to_sync,last_to_eop,eop_end,release_delay;
    cpb=usb_model::clocks_per_bit(vif.speed); eop_len=(vif.speed==HS)?8:3;
    while((vif.cycle_count%8)!=((offset+7)%8)) @(negedge vif.clk);
    before_n=env.scb.tx_requested.size(); p=packet(value,length); p.gap_clks=0;
    done=0; saw_underrun=0; saw_start=0; saw_release=0; release_cycle=0;
    fork
      begin send_tx(p); done=1; end
      begin
        while(!done) begin
          @(negedge vif.clk);
          if(vif.tx_underrun===1'b1) saw_underrun=1;
          if(vif.tx_valid===1'b1) saw_start=1;
          else if(saw_start && !saw_release && vif.tx_valid===1'b0) begin
            saw_release=1; release_cycle=longint'(vif.cycle_count);
          end
        end
      end
    join
    if(saw_underrun) `uvm_error("PHY34_UNDERRUN",$sformatf("Unexpected underrun at phase=%0d",offset))
    if(!saw_start || !saw_release) `uvm_error("PHY34_RELEASE","TX start or release was not observed")
    if(env.scb.tx_requested.size()!=before_n+1 || env.scb.tx_expected.size()!=before_n+1 || env.scb.tx_observed.size()!=before_n+1) begin
      `uvm_error("PHY34_PACKET","Requested, accepted or observed packet missing")
      return;
    end
    accepted=env.scb.tx_expected[before_n]; frame=env.scb.tx_observed[before_n];
    if((p.present_cycle%8)!=offset)
      `uvm_error("PHY34_PHASE",$sformatf("Requested phase=%0d actual=%0d",offset,p.present_cycle%8))
    present_to_sync=longint'(frame.start_cycle)-longint'(p.present_cycle);
    // A PISO pop may precede the SIE-enabled observation of ready, so this
    // signed value can be negative; report it without inventing a bound.
    accept_to_sync=longint'(frame.start_cycle)-longint'(accepted.accept_cycle);
    if(present_to_sync<cpb+1 || present_to_sync>2*cpb)
      `uvm_error("PHY34_PRESENT",$sformatf("Presentation-to-SYNC latency=%0d outside rev3 range %0d..%0d",present_to_sync,cpb+1,2*cpb))
    eop_index=observed_eop_index(frame,cpb);
    if(eop_index<0) begin
      `uvm_error("PHY34_EOP","EOP was not located in captured symbols")
      return;
    end
    last_to_eop=longint'(frame.start_cycle)+longint'(eop_index)-longint'(accepted.last_accept_cycle);
    eop_end=longint'(frame.start_cycle)+longint'(eop_index+eop_len*cpb)-1;
    release_delay=release_cycle-eop_end;
    `uvm_info("PHY34_LATENCY",$sformatf("speed=%0d phase=%0d bytes=%0d present_to_sync=%0d accept_to_sync=%0d last_accept_to_eop=%0d eop_end_to_release=%0d clocks",vif.speed,offset,length,present_to_sync,accept_to_sync,last_to_eop,release_delay),UVM_LOW)
    if(eop_end!=longint'(frame.end_cycle))
      `uvm_error("PHY34_EOP_END",$sformatf("EOP end=%0d last active clock=%0d",eop_end,frame.end_cycle))
    if(saw_release && release_delay!=1)
      `uvm_error("PHY34_RELEASE",$sformatf("Expected release on clock following final EOP sample, got %0d",release_delay))
    if(measured==0) begin
      min_present=present_to_sync; max_present=present_to_sync;
      min_accept=accept_to_sync; max_accept=accept_to_sync;
      min_last_eop=last_to_eop; max_last_eop=last_to_eop;
    end else begin
      if(present_to_sync<min_present) min_present=present_to_sync;
      if(present_to_sync>max_present) max_present=present_to_sync;
      if(accept_to_sync<min_accept) min_accept=accept_to_sync;
      if(accept_to_sync>max_accept) max_accept=accept_to_sync;
      if(last_to_eop<min_last_eop) min_last_eop=last_to_eop;
      if(last_to_eop>max_last_eop) max_last_eop=last_to_eop;
    end
    measured++;
  endtask

  task run_phase(uvm_phase phase);
    int long_length;
    phase.raise_objection(this); initialize(); measured=0;
    long_length=(vif.speed==LS)?3:16;
    for(int offset=0;offset<8;offset++) begin
      one_phase(offset,3,8'h5a);
      one_phase(offset,long_length,8'hff);
    end
    if(measured!=16) `uvm_error("PHY34_COUNT",$sformatf("Expected 16 measured packets, got %0d",measured))
    if(measured>0)
      `uvm_info("PHY34_SUMMARY",$sformatf("speed=%0d packets=%0d presentation_to_sync=%0d..%0d accept_to_sync=%0d..%0d last_accept_to_eop=%0d..%0d clocks",vif.speed,measured,min_present,max_present,min_accept,max_accept,min_last_eop,max_last_eop),UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass

// Separate RX interruption tests. The peer continues driving the packet tail;
// after idle and reset recovery no stale buffered output may remain.
class usb_phy_reset_rx_inflight_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_reset_rx_inflight_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task interrupted_rx(bit stall_sie, int symbol_offset, int reset_phase=-1);
    logic [1:0] b[$]; usb_packet p; int cpb,sync_len;
    cpb=usb_model::clocks_per_bit(vif.speed); sync_len=(vif.speed==HS)?32:8;
    p=packet(8'h55,32); usb_model::encode(p,b);
    vif.diag_mode=1; if(stall_sie) vif.sie_gate=0;
    fork
      drive_symbols(b,2083.333333*cpb);
      begin
        repeat(symbol_offset*cpb) @(negedge vif.clk);
        if(reset_phase>=0) while((vif.cycle_count%8)!=reset_phase) @(negedge vif.clk);
        vif.rst_n=0; repeat(20) @(negedge vif.clk); vif.rst_n=1;
      end
    join
    if(stall_sie) vif.sie_gate=1;
    repeat(4000) @(negedge vif.clk);
    if(vif.rx_active!==0 || vif.rx_valid!==0)
      `uvm_error("RESET_RX_STALE","RX output remains active after reset and idle")
    configure_speed(int'(vif.speed));
    clean_recovery();
  endtask
  task run_phase(uvm_phase phase);
    phase.raise_objection(this); initialize();
    begin
      int sync_len=(vif.speed==HS)?32:8;
      interrupted_rx(0,2);                  // RX SYNC acquisition
      interrupted_rx(0,sync_len+40);      // RX data
      interrupted_rx(0,sync_len+256);     // RX EOP start, 32 x 0x55, no stuffing
      interrupted_rx(1,sync_len+40);      // buffered data while SIE stalled
    end
    phase.drop_objection(this);
  endtask
endclass
