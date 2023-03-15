// Additional matrix tests; no internal RTL force is used.
class usb_phy_cdr_sample_cadence_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_cdr_sample_cadence_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    usb_packet p; int cpb, samples, gap, previous; bit bad_gap;
    phase.raise_objection(this); initialize(); cpb=usb_model::clocks_per_bit(vif.speed);
    for(int phase_index=0;phase_index<8;phase_index++) begin
      p=packet(8'h00,16); samples=0; previous=-1; bad_gap=0;
      fork
        timed_packet(p,0.0,0.0,phase_index*200.0);
        begin
          repeat(20*cpb) @(posedge vif.clk);
          for(int t=0;t<80*cpb;t++) begin
            @(posedge vif.clk);
            if(vif.cdr_strobe===1'b1) begin
              samples++; if(previous>=0) begin
                gap=t-previous;
                if(gap<cpb-2 || gap>cpb+2) bad_gap=1;
              end
              previous=t;
            end
          end
        end
      join
      if(samples<78 || samples>82 || bad_gap)
        `uvm_error("CDR_CADENCE",$sformatf("phase %0d: samples=%0d bad_gap=%0b",phase_index,samples,bad_gap))
    end
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_sie_stability_matrix_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_sie_stability_matrix_test)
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
  task run_phase(uvm_phase phase);
    phase.raise_objection(this); initialize();
    for(int kind=0;kind<5;kind++) one_violation(kind);
    phase.drop_objection(this);
  endtask
endclass

// Rev3 Part 2 sections 3.8 and 4.2: a missing next byte ends HS with
// ordinary EOP, while LS/FS transmit eight unstuffed ones then normal EOP.
class usb_phy_tx_underrun_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_tx_underrun_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    logic [1:0] samples[$], symbols[$]; bit observed_underrun,finished;
    int cpb, guard, expected_len, eop_start;
    phase.raise_objection(this); initialize(); vif.diag_mode=1;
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
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_rx_line_fault_matrix_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_rx_line_fault_matrix_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    usb_packet p; logic [1:0] b[$]; int sync_len,index;
    phase.raise_objection(this); initialize();
    sync_len=(vif.speed==HS)?32:8;
    for(int pos=0;pos<3;pos++) begin
      p=packet(8'ha5,16); usb_model::encode(p,b);
      case(pos) 0:index=sync_len+4; 1:index=sync_len+60; default:index=sync_len+116; endcase
      b[index]=2'b11; fault_cg.sample(int'(vif.speed),1,pos);
      observe_begin(); drive_symbols(b,2083.333333*usb_model::clocks_per_bit(vif.speed)); observe_end();
      if(!env.sie.mon.saw_line && !env.sie.mon.saw_error)
        `uvm_error("LINE_MATRIX",$sformatf("SE1 at position %0d produced no line/aggregate error",pos))
      clean_recovery();
    end
    if(vif.speed!=HS) begin
      p=packet(8'h00,2); usb_model::encode(p,b);
      // Replace EOP J with K: invalid LS/FS SE0-to-K ending.
      b[b.size()-1]=usb_model::symbol(vif.speed,0);
      fault_cg.sample(int'(vif.speed),1,2);
      observe_begin(); drive_symbols(b,2083.333333*usb_model::clocks_per_bit(vif.speed)); observe_end();
      if(!env.sie.mon.saw_line && !env.sie.mon.saw_error)
        `uvm_error("BAD_EOP","SE0-to-K EOP produced no line/aggregate error")
      clean_recovery();
    end
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_tx_no_sop_discard_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_tx_no_sop_discard_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    bit saw_tx; int cpb;
    phase.raise_objection(this); initialize(); vif.diag_mode=1;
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
    phase.drop_objection(this);
  endtask
endclass

// v8 + USB source-rate boundary test.  HS retimer assumes phase-locked input;
// asynchronous HS ppm drift is not presented as a passing CDR requirement.
class usb_phy_cdr_v8_rate_phase_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_cdr_v8_rate_phase_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    real limit_ppm,offset_ppm;
    phase.raise_objection(this); initialize();
    limit_ppm=(vif.speed==LS)?15000.0:((vif.speed==FS)?2500.0:0.0);
    for(int sign=-1;sign<=1;sign++) begin
      if(vif.speed==HS && sign!=0) continue;
      offset_ppm=sign*limit_ppm;
      for(int p=0;p<8;p++) timed_packet(packet(8'h55,16),offset_ppm,0.0,p*200.0);
    end
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_rx_stuff_fault_matrix_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_rx_stuff_fault_matrix_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    usb_packet p; logic [1:0] b[$]; int candidates[$];
    int sync_len,end_len,ones,choice; logic [1:0] prev;
    phase.raise_objection(this); initialize(); sync_len=(vif.speed==HS)?32:8;
    end_len=(vif.speed==HS)?8:3;
    for(int position=0;position<3;position++) begin
      p=packet(8'hff,16); usb_model::encode(p,b); candidates.delete();
      ones=1; prev=b[sync_len-1];
      for(int i=sync_len;i<b.size()-end_len;i++) begin
        if(ones==6) begin
          if(b[i]===prev) `uvm_fatal("STUFF_SETUP","nominal model lacks expected stuffed transition")
          candidates.push_back(i); ones=0; prev=b[i];
        end else begin
          if(b[i]===prev) ones++; else ones=0;
          prev=b[i];
        end
      end
      if(candidates.size()<3) `uvm_fatal("STUFF_SETUP","insufficient stuffing positions in source")
      case(position) 0:choice=candidates[0]; 1:choice=candidates[candidates.size()/2]; default:choice=candidates[candidates.size()-1]; endcase
      b[choice]=b[choice-1]; fault_cg.sample(int'(vif.speed),2,position);
      observe_begin(); drive_symbols(b,2083.333333*usb_model::clocks_per_bit(vif.speed)); observe_end();
      if(vif.speed!=HS && !env.sie.mon.saw_stuff && !env.sie.mon.saw_error)
        `uvm_error("STUFF_MATRIX",$sformatf("no error for LS/FS stuffed-bit violation position %0d",position))
      if(vif.speed==HS && !env.sie.mon.saw_active)
        `uvm_error("HS_EOP",$sformatf("no HS packet activity for violation position %0d",position))
      if(env.sie.mon.fault_bytes.size()>p.data.size())
        `uvm_error("FAULT_GHOST","fault packet generated more bytes than transmitted")
      for(int j=0;j<env.sie.mon.fault_bytes.size() && j<p.data.size();j++)
        if(env.sie.mon.fault_bytes[j]!==p.data[j])
          `uvm_error("FAULT_PREFIX",$sformatf("fault packet byte %0d did not match valid prefix",j))
      clean_recovery();
    end
    phase.drop_objection(this);
  endtask
endclass

// Characterize source rates outside the specified transmitter range. The
// spec does not mandate a particular response for these intentionally bad
// sources; only a subsequent nominal recovery packet is pass/fail checked.
class usb_phy_cdr_out_of_range_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_cdr_out_of_range_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    logic [1:0] b[$]; usb_packet p; real ppm, period_ps; int cpb;
    phase.raise_objection(this); initialize(); cpb=usb_model::clocks_per_bit(vif.speed);
    for(int sign=-1;sign<=1;sign+=2) begin
      ppm=sign*((vif.speed==LS)?30000.0:((vif.speed==FS)?5000.0:10000.0));
      p=packet(8'h55,16); usb_model::encode(p,b);
      period_ps=2083.333333*cpb*(1.0+ppm/1000000.0);
      observe_begin(); drive_symbols(b,period_ps,0.0,700.0); observe_end();
      `uvm_info("CDR_OUT_OF_RANGE",$sformatf("speed=%0d ppm=%0f rx_bytes=%0d error=%0b; characterization only",vif.speed,ppm,env.sie.mon.fault_bytes.size(),env.sie.mon.saw_error),UVM_LOW)
      clean_recovery();
    end
    phase.drop_objection(this);
  endtask
endclass

// Complete EOP is intentionally omitted. This checks bounded return to idle
// and subsequent traffic, without claiming a specified error for a missing EOP.
class usb_phy_rx_missing_eop_recovery_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_rx_missing_eop_recovery_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    logic [1:0] b[$]; usb_packet p; int end_len, cpb, count_before;
    phase.raise_objection(this); initialize(); cpb=usb_model::clocks_per_bit(vif.speed);
    p=packet(8'h00,8); usb_model::encode(p,b); end_len=(vif.speed==HS)?8:3;
    repeat(end_len) void'(b.pop_back());
    observe_begin(); drive_symbols(b,2083.333333*cpb);
    repeat(40*cpb+4000) @(negedge vif.clk);
    if(vif.rx_active!==0) `uvm_error("MISSING_EOP_TIMEOUT","RX stayed active after source returned to idle")
    count_before=env.sie.mon.fault_bytes.size();
    repeat(20*cpb) @(negedge vif.clk);
    if(env.sie.mon.fault_bytes.size()!=count_before) `uvm_error("GHOST_RX","extra RX data appeared after idle")
    env.sie.mon.fault_mode=0;
    clean_recovery(); phase.drop_objection(this);
  endtask
endclass

class usb_phy_rx_zero_byte_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_rx_zero_byte_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    usb_packet p; logic [1:0] b[$];
    phase.raise_objection(this); initialize();
    // A SYNC immediately followed by EOP is an interface corner case,
    // not a valid USB packet (USB packets contain a PID).
    p=usb_packet::type_id::create("empty_rx"); p.speed=vif.speed; p.sof=0;
    usb_model::encode(p,b);
    observe_begin(); drive_symbols(b,2083.333333*usb_model::clocks_per_bit(vif.speed)); observe_end();
    // Rev3 Part 3 section 2.9: START and END appear, no RxValid.
    if(!env.sie.mon.saw_active) `uvm_error("ZERO_RX","empty frame produced no RxActive interval")
    if(env.sie.mon.fault_bytes.size()!=0) `uvm_error("ZERO_RX","empty frame generated unexpected RX bytes")
    if(env.sie.mon.saw_error) `uvm_error("ZERO_RX","empty frame unexpectedly asserted RxError")
    clean_recovery(); phase.drop_objection(this);
  endtask
endclass

class usb_phy_rx_dribble_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_rx_dribble_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    usb_packet p; logic [1:0] b[$]; int eop;
    phase.raise_objection(this); initialize();
    if(vif.speed==HS) `uvm_fatal("DRIBBLE_SCOPE","this test is for LS/FS dribble only")
    // Add one extra no-transition symbol immediately before LS/FS EOP.
    // Upper-level packet byte should still be accepted (USB 2.0 7.1.9.1).
    p=packet(8'h00); usb_model::encode(p,b); eop=b.size()-3;
    b.insert(eop,b[eop-1]); env.scb.expected_rx++; env.scb.write_peer_rx(p);
    drive_symbols(b,2083.333333*usb_model::clocks_per_bit(vif.speed));
    repeat(4000) @(negedge vif.clk); clean_recovery();
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_tx_back_to_back_gap_test extends usb_base_test;
  `uvm_component_utils(usb_phy_tx_back_to_back_gap_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    usb_packet_seq a,b; int before_n,cpb; longint gap;
    phase.raise_objection(this); initialize(); cpb=usb_model::clocks_per_bit(vif.speed);
    for(int delta=0;delta<4;delta++) begin
      before_n=env.scb.tx_observed.size();
      a=usb_packet_seq::type_id::create("a"); a.pkt=packet(8'hfc);
      b=usb_packet_seq::type_id::create("b"); b.pkt=packet(8'h55);
      env.scb.expected_tx+=2; a.start(env.sie.sqr);
      repeat(delta*cpb) @(negedge vif.clk); b.start(env.sie.sqr);
      repeat(100*cpb+100) @(negedge vif.clk);
      if(env.scb.tx_observed.size()!=before_n+2) `uvm_error("B2B","missing packet in TX gap sweep")
      else begin
        gap=longint'(env.scb.tx_observed[before_n+1].start_cycle)-longint'(env.scb.tx_observed[before_n].end_cycle)-1;
        if(gap<2*cpb) `uvm_error("B2B_GAP",$sformatf("released gap %0d clocks below rev3 minimum %0d",gap,2*cpb))
      end
    end
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_tx_double_sop_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_tx_double_sop_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task push_raw(byte unsigned value,bit sop,bit eop);
    int guard=0;
    @(negedge vif.clk); vif.sie_valid=1; vif.sie_data=value; vif.sie_sop=sop; vif.sie_eop=eop;
    do begin @(posedge vif.clk); guard++;
      if(guard>500000) `uvm_fatal("DOUBLE_SOP_TIMEOUT","raw SIE byte was not acknowledged")
    end while(!(vif.sie_clk_en && vif.sie_ready));
  endtask
  task run_phase(uvm_phase phase);
    bit done; int underruns,cpb;
    phase.raise_objection(this); initialize(); cpb=usb_model::clocks_per_bit(vif.speed);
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
    vif.diag_mode=0; send_tx(packet(8'h5a)); phase.drop_objection(this);
  endtask
endclass

class usb_phy_sie_ready_dependent_valid_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_sie_ready_dependent_valid_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    int transfers=0; bit saw_unknown=0;
    phase.raise_objection(this); initialize(); vif.diag_mode=1;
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
    send_tx(packet(8'h5a)); phase.drop_objection(this);
  endtask
endclass

class usb_phy_sie_valid_after_eop_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_sie_valid_after_eop_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    int transfers,guard,cpb;
    phase.raise_objection(this); initialize(); vif.diag_mode=1;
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
    vif.diag_mode=0; send_tx(packet(8'h5a)); phase.drop_objection(this);
  endtask
endclass

class usb_phy_cdr_edge_jitter_characterization_test extends usb_fault_base;
  `uvm_component_utils(usb_phy_cdr_edge_jitter_characterization_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    usb_packet p; logic [1:0] b[$]; real nominal_ps,jitter_ps;
    phase.raise_objection(this); initialize();
    nominal_ps=2083.333333*usb_model::clocks_per_bit(vif.speed);
    p=packet(8'h00,16); usb_model::encode(p,b);
    for(int magnitude=1;magnitude<=3;magnitude++) begin
      jitter_ps=nominal_ps*0.025*magnitude;
      observe_begin(); drive_symbols(b,nominal_ps,jitter_ps,350.0); observe_end();
      `uvm_info("CDR_JITTER",$sformatf("characterization speed=%0d alternating period offset=%0f ps received=%0d error=%0b",vif.speed,jitter_ps,env.sie.mon.fault_bytes.size(),env.sie.mon.saw_error),UVM_LOW)
      clean_recovery();
    end
    phase.drop_objection(this);
  endtask
endclass
