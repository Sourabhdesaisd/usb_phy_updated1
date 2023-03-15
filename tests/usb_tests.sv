class usb_packet_seq extends uvm_sequence #(usb_packet);
  `uvm_object_utils(usb_packet_seq)
  usb_packet pkt;
  function new(string n="usb_packet_seq"); super.new(n); endfunction
  task body();
    if(pkt==null) `uvm_fatal("SEQ","packet not supplied")
    start_item(pkt); finish_item(pkt);
  endtask
endclass

class usb_base_test extends uvm_test;
  `uvm_component_utils(usb_base_test)
  virtual usb_if vif; usb_env env; int speed_arg=1;
  function new(string n,uvm_component p); super.new(n,p); endfunction
  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if(!uvm_config_db#(virtual usb_if)::get(this,"","vif",vif)) `uvm_fatal("NOVIF","test has no interface")
    env=usb_env::type_id::create("env",this);
  endfunction
  task initialize();
    if($value$plusargs("USB_SPEED=%d",speed_arg)) begin end
    configure_speed(speed_arg);
  endtask
  // usb_speed is static device capability. A new speed requires reset,
  // reconnection and, for HS, a complete real-time chirp handshake.
  task configure_speed(int requested_speed);
    int guard;
    speed_arg=requested_speed;
    if(speed_arg<0 || speed_arg>2) `uvm_fatal("SPEED","USB_SPEED: 0=LS 1=FS 2=HS")
    @(negedge vif.clk); vif.rst_n=0; vif.sie_gate=1; vif.speed=speed_t'(speed_arg);
    vif.connect_en=0; vif.hs_squelch=1; vif.wakeup_req=0; vif.test_sel=0;
    vif.diag_mode=1; env.sie.mon.fault_mode=1;
    vif.sie_valid=0; vif.sie_sop=0; vif.sie_eop=0; vif.sie_data=0; vif.sof=0;
    {vif.analog_dp,vif.analog_dm}=(speed_arg==0) ? 2'b01 : 2'b10;
    repeat(20) @(negedge vif.clk); vif.rst_n=1;
    repeat(20) @(negedge vif.clk); vif.connect_en=1;
    repeat(80) @(negedge vif.clk);
    if(speed_arg==2) begin
      // HS is a capability: establish HS through a real device/hub chirp.
      @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=2'b00;
      guard=0;
      while(vif.chirp_k_en!==1'b1 && guard<480*20) begin @(negedge vif.clk); guard++; end
      if(vif.chirp_k_en!==1'b1) `uvm_fatal("HS_INIT","Device chirp did not start after reset")
      guard=0;
      while(vif.chirp_k_en===1'b1 && guard<480*1400) begin @(negedge vif.clk); guard++; end
      if(vif.chirp_k_en!==1'b0) `uvm_fatal("HS_INIT","Device chirp did not finish")
      // An invalid line period arms the detector; then send six 40-us hub chirps.
      {vif.analog_dp,vif.analog_dm}=2'b00;
      repeat(480*5) @(negedge vif.clk);
      vif.hs_squelch=0;
      for(int c=0;c<6;c++) begin
        {vif.analog_dp,vif.analog_dm}=(c%2==0)?2'b01:2'b10;
        repeat(480*40) @(negedge vif.clk);
      end
      {vif.analog_dp,vif.analog_dm}=2'b00; vif.hs_squelch=1;
      repeat(100) @(negedge vif.clk);
      if(vif.phy_speed!==HS || vif.hs_term_en!==1'b1 || vif.pu_en!==1'b0)
        `uvm_fatal("HS_INIT","HS negotiation failed: check hub chirp and speed control")
    end else begin
      if(vif.phy_speed!==speed_t'(speed_arg)) `uvm_fatal("SPEED_INIT","Initial operating speed does not match capability")
    end
    repeat(100) @(negedge vif.clk); env.sie.mon.fault_mode=0; vif.diag_mode=0;
  endtask
  task send_tx(usb_packet p);
    usb_packet_seq s=usb_packet_seq::type_id::create("tx_seq");
    s.pkt=p; env.scb.expected_tx++; s.start(env.sie.sqr);
    // Bounded settling time is calculated for the entire packet plus margin.
    repeat((p.data.size()*10+100)*usb_model::clocks_per_bit(p.speed)+100) @(negedge vif.clk);
  endtask
  task send_rx(usb_packet p);
    usb_packet_seq s=usb_packet_seq::type_id::create("rx_seq");
    s.pkt=p; env.scb.expected_rx++; s.start(env.usb.sqr);
    repeat(2000) @(negedge vif.clk);
  endtask
  function usb_packet packet(byte unsigned first, int length=1, bit randomize_data=0, bit is_sof=0);
    usb_packet p=usb_packet::type_id::create("packet");
    p.speed=vif.speed; p.sof=is_sof; p.data.push_back(first);
    for(int i=1;i<length;i++) p.data.push_back(randomize_data ? $urandom_range(255,0) : first);
    return p;
  endfunction
endclass

class usb_phy_tx_test extends usb_base_test;
  `uvm_component_utils(usb_phy_tx_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    phase.raise_objection(this); initialize();
    send_tx(packet(8'h00)); send_tx(packet(8'hff)); send_tx(packet(8'h55));
    send_tx(packet(8'haa)); send_tx(packet(8'hfc));
    if(vif.speed==HS) send_tx(packet(8'ha5,1,0,1));
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_rx_test extends usb_base_test;
  `uvm_component_utils(usb_phy_rx_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    phase.raise_objection(this); initialize();
    send_rx(packet(8'h00)); send_rx(packet(8'hff)); send_rx(packet(8'h55));
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_tx_random_test extends usb_base_test;
  `uvm_component_utils(usb_phy_tx_random_test)
  int count=500;
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    usb_packet p;
    phase.raise_objection(this); initialize();
    if($value$plusargs("PACKETS=%d",count)) begin end
    if(count<1) `uvm_fatal("COUNT","PACKETS must be positive")
    repeat(count) begin
      p=packet($urandom_range(255,0),$urandom_range(256,1),1);
      send_tx(p);
    end
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_rx_random_test extends usb_base_test;
  `uvm_component_utils(usb_phy_rx_random_test)
  int count=500;
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    usb_packet p;
    phase.raise_objection(this); initialize();
    if($value$plusargs("PACKETS=%d",count)) begin end
    if(count<1) `uvm_fatal("COUNT","PACKETS must be positive")
    repeat(count) begin
      p=packet($urandom_range(255,0),$urandom_range(256,1),1);
      send_rx(p);
    end
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_mixed_smoke_test extends usb_base_test;
  `uvm_component_utils(usb_phy_mixed_smoke_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    phase.raise_objection(this); initialize();
    send_tx(packet(8'hc3)); send_rx(packet(8'h3c));
    send_tx(packet(8'hff)); send_rx(packet(8'h00));
    phase.drop_objection(this);
  endtask
endclass

// Directed test-plan entry points. They implement the scenarios stated here;
// see docs/traceability for uncovered subcases. No aliases claim full coverage.
class usb_phy_tx_encoding_test extends usb_base_test;
  `uvm_component_utils(usb_phy_tx_encoding_test)
  int packets_checked, terminal_j, terminal_k;
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task send_checked(usb_packet p);
    int prior, cpb, eop_symbols, data_index;
    logic [1:0] line, jline, kline;
    prior=env.scb.tx_observed.size();
    send_tx(p);
    if(env.scb.tx_observed.size()!=prior+1) begin
      `uvm_error("PHY03_FRAME",$sformatf("Expected one wire frame; before=%0d after=%0d",prior,env.scb.tx_observed.size()))
      return;
    end
    cpb=usb_model::clocks_per_bit(p.speed);
    eop_symbols=(p.speed==HS)?(p.sof?40:8):3;
    data_index=env.scb.tx_observed[prior].samples.size()-eop_symbols*cpb-1;
    if(data_index<0) begin
      `uvm_error("PHY03_FRAME","Frame is too short to contain data before EOP")
      return;
    end
    line=env.scb.tx_observed[prior].samples[data_index];
    jline=usb_model::symbol(p.speed,1); kline=usb_model::symbol(p.speed,0);
    if(line===jline) terminal_j++;
    else if(line===kline) terminal_k++;
    else `uvm_error("PHY03_POLARITY",$sformatf("Invalid final data line state %b",line))
    packets_checked++;
  endtask

  task run_phase(uvm_phase phase);
    usb_packet p;
    phase.raise_objection(this); initialize();
    packets_checked=0; terminal_j=0; terminal_k=0;
    `uvm_info("PHY03_CASE","Directed patterns and terminal stuffing",UVM_LOW)
    send_checked(packet(8'h00,3)); send_checked(packet(8'hff,3));
    send_checked(packet(8'h55,3)); send_checked(packet(8'haa,3));
    // The SYNC ends in one; 0x1f places a stuff event at the seam.
    send_checked(packet(8'h1f));
    // 0xfc ends with six ones and requires a trailing stuffed zero.
    send_checked(packet(8'hfc));
    for(int i=0;i<8;i++) begin
      send_checked(packet(byte'(1<<i)));
      send_checked(packet(byte'(~(1<<i))));
    end
    for(int ones=0;ones<=6;ones++) send_checked(packet(byte'((1<<ones)-1)));
    `uvm_info("PHY03_CASE","All 256 byte values",UVM_LOW)
    for(int value=0;value<256;value++) send_checked(packet(byte'(value)));
    `uvm_info("PHY03_CASE","Cross-byte consecutive-one boundaries",UVM_LOW)
    for(int trailing=0;trailing<=6;trailing++) begin
      for(int leading=0;leading<=6;leading++) begin
        p=packet(8'h00,2);
        p.data[0]=(trailing==0)?8'h00:byte'(8'hff << (8-trailing));
        p.data[1]=(leading==0)?8'h00:byte'((1<<leading)-1);
        send_checked(p);
      end
    end
    p=packet(8'hff,16); send_checked(p);
    p=packet(8'hff,3); p.data[1]=8'h1f; p.data[2]=8'hfc; send_checked(p);
    for(int i=0;i<10;i++) send_checked(packet($urandom_range(255,0),8,1));
    `uvm_info("PHY03_SUMMARY",$sformatf("speed=%0d packets=%0d terminal_J=%0d terminal_K=%0d",vif.speed,packets_checked,terminal_j,terminal_k),UVM_LOW)
    if(packets_checked==0 || terminal_j==0 || terminal_k==0)
      `uvm_error("PHY03_COVER","Expected packets and both terminal data polarities")
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_tx_sie_protocol_test extends usb_base_test;
  `uvm_component_utils(usb_phy_tx_sie_protocol_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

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

  task run_phase(uvm_phase phase);
    int length, before_count, before_accepted;
    int unsigned before_violations;
    usb_packet p;
    phase.raise_objection(this);
    initialize();
    // Exercise each byte count across all eight SIE presentation phases.
    // HS must supply continuously; LS/FS also exercise a legal valid gap.
    for (int offset=0; offset<8; offset++) begin
      for (int size_case=0; size_case<5; size_case++) begin
        case(size_case)
          0:length=1;
          1:length=2;
          2:length=3;
          3:length=16;
          default:length=64;
        endcase
        while((vif.cycle_count%8)!=((offset+7)%8)) @(negedge vif.clk);
        p=packet(8'h55,length);
        p.gap_clks=(vif.speed==HS || (offset%2)==0)?0:16;
        before_count=env.scb.tx_requested.size();
        before_accepted=env.scb.tx_expected.size();
        before_violations=vif.sie_violation_count;
        `uvm_info("PHY02_CASE",$sformatf("speed=%0d length=%0d phase=%0d gap=%0d",vif.speed,length,offset,p.gap_clks),UVM_LOW)
        send_tx(p);
        if (env.scb.tx_expected.size() != before_accepted+1)
          `uvm_error("PHY02_ACCEPT_COUNT", $sformatf("Expected one accepted SIE packet; before=%0d after=%0d", before_accepted, env.scb.tx_expected.size()))
        if (vif.sie_violation_count != before_violations)
          `uvm_error("PHY02_SIE_STABILITY", $sformatf("Legal case generated stability violations: before=%0d after=%0d", before_violations, vif.sie_violation_count))
        if(env.scb.tx_requested.size()!=before_count+1)
          `uvm_error("PHY02_REQUEST","SIE request not recorded")
        else if((env.scb.tx_requested[before_count].present_cycle%8)!=offset)
          `uvm_error("PHY02_PHASE",$sformatf("requested phase=%0d actual=%0d",offset,env.scb.tx_requested[before_count].present_cycle%8))
      end
    end
    `uvm_info("PHY02_CASE","Checking idle non-SOP discard",UVM_LOW)
    check_no_sop();
    `uvm_info("PHY02_CASE","Checking missing-next-byte underrun",UVM_LOW)
    check_underrun();
    `uvm_info("PHY02_CASE","Checking unexpected SOP",UVM_LOW)
    check_unexpected_sop();
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_tx_eop_packet_test extends usb_base_test;
  `uvm_component_utils(usb_phy_tx_eop_packet_test)
  int hs_j[2], hs_k[2];
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task send_eop_case(usb_packet p);
    int before_n, cpb, eop_symbols, index, sof_index;
    logic [1:0] idle, final_symbol;
    before_n=env.scb.tx_observed.size();
    send_tx(p);
    if(env.scb.tx_observed.size()!=before_n+1) begin
      `uvm_error("PHY04_FRAME","Expected one complete wire frame")
      return;
    end
    // The scoreboard independently decodes each frame and compares the full
    // per-clock waveform against the expected SYNC/data/stuff/EOP symbols.
    cpb=usb_model::clocks_per_bit(p.speed);
    eop_symbols=(p.speed==HS)?(p.sof?40:8):3;
    index=env.scb.tx_observed[before_n].samples.size()-eop_symbols*cpb-1;
    if(index<0) `uvm_error("PHY04_LENGTH","Frame too short to contain data and EOP")
    else if(p.speed==HS) begin
      final_symbol=env.scb.tx_observed[before_n].samples[index];
      sof_index=p.sof?1:0;
      if(final_symbol===usb_model::symbol(HS,1)) hs_j[sof_index]++;
      else if(final_symbol===usb_model::symbol(HS,0)) hs_k[sof_index]++;
      else `uvm_error("PHY04_LAST","Invalid final data symbol before HS EOP")
    end
    idle=(p.speed==HS)?2'b00:usb_model::symbol(p.speed,1);
    if(vif.tx_valid!==1'b0 || {vif.dp,vif.dm}!==idle)
      `uvm_error("PHY04_IDLE",$sformatf("Expected released idle %b, actual valid=%b pins=%b",idle,vif.tx_valid,{vif.dp,vif.dm}))
  endtask

  task send_back_to_back(int delay_bits);
    usb_packet_seq first_seq, next_seq;
    int before_n,cpb;
    longint gap;
    cpb=usb_model::clocks_per_bit(vif.speed);
    before_n=env.scb.tx_observed.size();
    first_seq=usb_packet_seq::type_id::create("first_seq"); first_seq.pkt=packet(8'hfc);
    next_seq=usb_packet_seq::type_id::create("next_seq"); next_seq.pkt=packet(8'h55);
    env.scb.expected_tx+=2;
    first_seq.start(env.sie.sqr);
    repeat(delay_bits*cpb) @(negedge vif.clk);
    next_seq.start(env.sie.sqr);
    repeat(100*cpb+100) @(negedge vif.clk);
    if(env.scb.tx_observed.size()!=before_n+2)
      `uvm_error("PHY04_B2B","Expected two complete wire frames")
    else begin
      gap=longint'(env.scb.tx_observed[before_n+1].start_cycle)-longint'(env.scb.tx_observed[before_n].end_cycle)-1;
      if(gap<0) `uvm_error("PHY04_B2B","Wire frames overlap")
      `uvm_info("PHY04_GAP",$sformatf("requested delay=%0d bits; observed released gap=%0d PHY clocks",delay_bits,gap),UVM_LOW)
    end
  endtask

  task run_phase(uvm_phase phase);
    usb_packet p;
    phase.raise_objection(this); initialize();
    hs_j[0]=0; hs_j[1]=0; hs_k[0]=0; hs_k[1]=0;
    `uvm_info("PHY04_CASE","Single and multibyte packets, including final stuffing",UVM_LOW)
    send_eop_case(packet(8'h00)); send_eop_case(packet(8'h01));
    send_eop_case(packet(8'hfc)); send_eop_case(packet(8'hff,3));
    send_eop_case(packet(8'h55,2)); send_eop_case(packet(8'haa,16));
    // sof_packet is also set in LS/FS to check that the hint is ignored.
    send_eop_case(packet(8'h00,1,0,1)); send_eop_case(packet(8'h01,1,0,1));
    send_eop_case(packet(8'hfc,1,0,1)); send_eop_case(packet(8'hff,2,0,1));
    if(vif.speed==HS) begin
      for(int sof=0;sof<2;sof++) begin
        `uvm_info("PHY04_HS_POLARITY",$sformatf("SOF=%0d final J=%0d final K=%0d",sof,hs_j[sof],hs_k[sof]),UVM_LOW)
        if(hs_j[sof]==0 || hs_k[sof]==0)
          `uvm_error("PHY04_HS_POLARITY","Both final data polarities must be exercised for each HS EOP format")
      end
    end
    for(int delay_bits=0;delay_bits<4;delay_bits++) send_back_to_back(delay_bits);
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_rx_valid_packet_test extends usb_base_test;
  `uvm_component_utils(usb_phy_rx_valid_packet_test)
  function new(string name, uvm_component parent); super.new(name, parent); endfunction
  function usb_packet make_pattern_packet(int length, int pattern);
    usb_packet p; byte unsigned value;
    p=usb_packet::type_id::create("rx_pattern_packet"); p.speed=vif.speed; p.sof=0;
    for(int i=0;i<length;i++) begin
      case(pattern)
        0:value=8'h00;
        1:value=8'hff;
        2:value=((i%2)==0)?8'h55:8'haa;
        3:value=byte'(8'h01 << (i%8));
        4:value=byte'(~(8'h01 << (i%8)));
        default:value=byte'($urandom_range(255,0));
      endcase
      p.data.push_back(value);
    end
    return p;
  endfunction
  task run_phase(uvm_phase phase);
    usb_packet p; int length, packets_sent;
    phase.raise_objection(this); initialize(); packets_sent=0;
    for(int size_case=0;size_case<5;size_case++) begin
      case(size_case) 0:length=1; 1:length=2; 2:length=3; 3:length=16; default:length=64; endcase
      for(int pattern=0;pattern<6;pattern++) begin
        p=make_pattern_packet(length,pattern);
        `uvm_info("PHY07_CASE",$sformatf("speed=%0d length=%0d pattern=%0d",vif.speed,length,pattern),UVM_LOW)
        send_rx(p); packets_sent++;
      end
    end
    for(int value=0;value<256;value++) begin
      p=packet(byte'(value),1); send_rx(p); packets_sent++;
    end
    p=packet(8'h1f,1); send_rx(p); packets_sent++;
    p=packet(8'hfc,1); send_rx(p); packets_sent++;
    p=packet(8'hff,16); send_rx(p); packets_sent++;
    p=packet(8'h00,2); p.data[0]=8'hf0; p.data[1]=8'h0f; send_rx(p); packets_sent++;
    `uvm_info("PHY07_SUMMARY",$sformatf("speed=%0d packets sent=%0d",vif.speed,packets_sent),UVM_LOW)
    if(packets_sent==0) `uvm_error("PHY07_NO_TRAFFIC","No RX packets were sent")
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_tx_max_length_test extends usb_base_test;
  `uvm_component_utils(usb_phy_tx_max_length_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  // SYNC ends in one, so stuffing count continues from that one into data.
  function int count_stuffed_bits(usb_packet p);
    int ones,inserted;
    ones=1; inserted=0;
    foreach(p.data[i]) begin
      for(int bit_index=0;bit_index<8;bit_index++) begin
        if(p.data[i][bit_index]) ones++; else ones=0;
        if(ones==6) begin inserted++; ones=0; end
      end
    end
    return inserted;
  endfunction

  task check_packet(usb_packet p, string label);
    usb_wire_frame frame; logic [1:0] idle,jline,kline,last_symbol,expected_eop;
    bit done,saw_underrun; int before_n,cpb,sync_len,eop_len,stuff_count;
    int expected_symbols,eop_index;
    longint unsigned expected_clocks,observed_clocks;
    cpb=usb_model::clocks_per_bit(p.speed);
    sync_len=(p.speed==HS)?32:8; eop_len=(p.speed==HS)?8:3;
    stuff_count=count_stuffed_bits(p);
    expected_symbols=sync_len+8*p.data.size()+stuff_count+eop_len;
    expected_clocks=expected_symbols*cpb;
    before_n=env.scb.tx_observed.size(); done=0; saw_underrun=0;
    // No intentional HS inter-byte gap. LS/FS also exercise a slow supply.
    p.gap_clks=(p.speed==HS)?0:16;
    fork
      begin send_tx(p); done=1; end
      begin
        while(!done) begin
          @(negedge vif.clk);
          if(vif.tx_underrun===1'b1) saw_underrun=1;
        end
      end
    join
    if(saw_underrun) `uvm_error("PHY32_UNDERRUN",$sformatf("Unexpected underrun: %s",label))
    if(env.scb.tx_observed.size()!=before_n+1) begin
      `uvm_error("PHY32_FRAME",$sformatf("Missing wire frame: %s",label))
      return;
    end
    frame=env.scb.tx_observed[before_n];
    observed_clocks=frame.end_cycle-frame.start_cycle+1;
    `uvm_info("PHY32_FRAME",$sformatf("%s speed=%0d bytes=%0d stuffed_bits=%0d expected_symbols=%0d expected_clocks=%0d observed_clocks=%0d",label,p.speed,p.data.size(),stuff_count,expected_symbols,expected_clocks,observed_clocks),UVM_LOW)
    if(frame.samples.size()!=expected_clocks || observed_clocks!=expected_clocks) begin
      `uvm_error("PHY32_DURATION",$sformatf("%s expected=%0d clocks actual_samples=%0d frame_clocks=%0d",label,expected_clocks,frame.samples.size(),observed_clocks))
    end else begin
      eop_index=(expected_symbols-eop_len)*cpb;
      jline=usb_model::symbol(p.speed,1); kline=usb_model::symbol(p.speed,0);
      if(p.speed==HS) begin
        last_symbol=frame.samples[eop_index-1];
        if(last_symbol===jline) expected_eop=kline;
        else if(last_symbol===kline) expected_eop=jline;
        else begin expected_eop=2'b11; `uvm_error("PHY32_LAST","Invalid final data symbol") end
        for(int i=0;i<eop_len*cpb;i++)
          if(frame.samples[eop_index+i]!==expected_eop)
            `uvm_error("PHY32_HS_EOP",$sformatf("EOP mismatch at clock %0d",i))
      end else begin
        for(int i=0;i<2*cpb;i++)
          if(frame.samples[eop_index+i]!==2'b00)
            `uvm_error("PHY32_FSLS_EOP",$sformatf("SE0 mismatch at clock %0d",i))
        for(int i=2*cpb;i<3*cpb;i++)
          if(frame.samples[eop_index+i]!==jline)
            `uvm_error("PHY32_FSLS_EOP",$sformatf("EOP J mismatch at clock %0d",i))
      end
    end
    idle=(p.speed==HS)?2'b00:usb_model::symbol(p.speed,1);
    if(vif.tx_valid!==1'b0 || {vif.dp,vif.dm}!==idle)
      `uvm_error("PHY32_IDLE",$sformatf("TX did not return to idle after %s",label))
  endtask

  task run_phase(uvm_phase phase);
    int max_payload; usb_packet p;
    phase.raise_objection(this); initialize();
    // LS control/interrupt maximum payload 8; FS isochronous 1023; HS 1024.
    // The generated DATA0 packet includes one PID byte and two CRC16 bytes.
    max_payload=(vif.speed==LS)?8:((vif.speed==HS)?1024:1023);
    for(int pattern=0;pattern<5;pattern++) begin
      p=usb_packet_builder::data0(vif.speed,max_payload,pattern);
      check_packet(p,$sformatf("max_pattern_%0d",pattern));
    end
    // Single-byte ACK PID checks the short-packet boundary.
    check_packet(packet(8'hd2),"single_byte_ack");
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_tx_data_rate_clk_test extends usb_base_test;
  `uvm_component_utils(usb_phy_tx_data_rate_clk_test)
  real measured_clock_ps;
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task check_frame(usb_packet p, string label);
    logic [1:0] expected_symbols[$]; usb_wire_frame observed;
    int before_n,cpb,expected_clks; longint unsigned observed_clks;
    before_n=env.scb.tx_observed.size(); send_tx(p);
    if(env.scb.tx_observed.size()!=before_n+1) begin
      `uvm_error("PHY29_FRAME",$sformatf("%s: missing wire frame",label))
      return;
    end
    observed=env.scb.tx_observed[before_n];
    usb_model::encode(p,expected_symbols);
    cpb=usb_model::clocks_per_bit(p.speed);
    expected_clks=expected_symbols.size()*cpb;
    observed_clks=observed.end_cycle-observed.start_cycle+1;
    `uvm_info("PHY29_DURATION",$sformatf("%s speed=%0d bytes=%0d symbols=%0d expected_clocks=%0d observed_clocks=%0d observed_time_ps=%0f",label,p.speed,p.data.size(),expected_symbols.size(),expected_clks,observed_clks,real'(observed_clks)*measured_clock_ps),UVM_LOW)
    if(observed.samples.size()!=expected_clks || observed_clks!=expected_clks)
      `uvm_error("PHY29_DURATION",$sformatf("%s duration mismatch: samples=%0d clocks=%0d expected=%0d",label,observed.samples.size(),observed_clks,expected_clks))
    // Check each expected symbol slot against the actual captured pins.
    // The independent wire decoder in the scoreboard also checks decoding.
    if(observed.samples.size()==expected_clks) begin
      for(int i=0;i<expected_clks;i++) begin
        if(observed.samples[i]!==expected_symbols[i/cpb]) begin
          `uvm_error("PHY29_SYMBOL",$sformatf("%s clock=%0d expected=%b actual=%b",label,i,expected_symbols[i/cpb],observed.samples[i]))
          break;
        end
      end
    end
  endtask

  task run_phase(uvm_phase phase);
    realtime first_edge,last_edge; real actual_rate,nominal_rate,ppm,limit_ppm;
    string device_class; int cpb,max_payload;
    phase.raise_objection(this); initialize();
    cpb=usb_model::clocks_per_bit(vif.speed);
    @(posedge vif.clk); first_edge=$realtime;
    repeat(100) @(posedge vif.clk); last_edge=$realtime;
    measured_clock_ps=(last_edge-first_edge)/100.0;
    nominal_rate=(vif.speed==LS)?1500000.0:((vif.speed==FS)?12000000.0:480000000.0);
    actual_rate=1.0e12/(measured_clock_ps*cpb);
    ppm=(actual_rate/nominal_rate-1.0)*1.0e6; if(ppm<0) ppm=-ppm;
    // Default assumes a high-speed-capable function: 500 ppm at all speeds.
    // Select LS_ONLY or FS_ONLY only when that is the actual port role.
    device_class="HS_CAPABLE";
    if($value$plusargs("USB_DEVICE_CLASS=%s",device_class)) begin end
    case(device_class)
      "HS_CAPABLE", "HOST", "HUB": limit_ppm=500.0;
      "LS_ONLY": begin
        if(vif.speed!=LS) `uvm_fatal("PHY29_ROLE","LS_ONLY requires LS speed")
        limit_ppm=15000.0;
      end
      "FS_ONLY": begin
        if(vif.speed!=FS) `uvm_fatal("PHY29_ROLE","FS_ONLY requires FS speed")
        limit_ppm=2500.0;
      end
      default: `uvm_fatal("PHY29_ROLE","USB_DEVICE_CLASS must be HS_CAPABLE, HOST, HUB, LS_ONLY or FS_ONLY")
    endcase
    `uvm_info("PHY29_RATE",$sformatf("clock_period_ps=%0f clocks_per_bit=%0d rate=%0f nominal=%0f ppm=%0f limit=%0f role=%s",measured_clock_ps,cpb,actual_rate,nominal_rate,ppm,limit_ppm,device_class),UVM_LOW)
    if(ppm>limit_ppm) `uvm_error("PHY29_RATE",$sformatf("Rate error %0f ppm exceeds %0f ppm",ppm,limit_ppm))
    check_frame(usb_packet_builder::data0(vif.speed,1,0),"short_zero");
    check_frame(usb_packet_builder::data0(vif.speed,(vif.speed==LS)?8:16,3),"alternating");
    check_frame(usb_packet_builder::data0(vif.speed,(vif.speed==LS)?8:64,1),"ones");
    max_payload=(vif.speed==LS)?8:((vif.speed==FS)?1023:1024);
    check_frame(usb_packet_builder::data0(vif.speed,max_payload,1),"maximum_payload");
    `uvm_info("PHY29_SCOPE","CLK_HZ sweep is not performed by this test: current top and model use 480 MHz",UVM_LOW)
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_tx_line_integrity_test extends usb_base_test;
  `uvm_component_utils(usb_phy_tx_line_integrity_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task send_integrity(usb_packet p);
    logic [1:0] idle,first_k; int guard;
    idle=(p.speed==HS)?2'b00:usb_model::symbol(p.speed,1);
    first_k=usb_model::symbol(p.speed,0);
    fork
      send_tx(p);
      begin
        guard=0;
        while(vif.tx_valid!==1'b1) begin
          @(negedge vif.clk); guard++;
          if(guard>500000) `uvm_fatal("PHY30_START","TX did not begin")
        end
        if({vif.dp,vif.dm}!==first_k)
          `uvm_error("PHY30_SOP",$sformatf("First active symbol expected K=%b actual=%b",first_k,{vif.dp,vif.dm}))
        guard=0;
        while(vif.tx_valid===1'b1) begin
          if($isunknown({vif.dp,vif.dm}) || {vif.dp,vif.dm}===2'b11)
            `uvm_error("PHY30_LINE","Unknown or SE1 on active TX pins")
          if(p.speed==HS && {vif.dp,vif.dm}===2'b00)
            `uvm_error("PHY30_HS_SE0","HS transmitted SE0 while tx_valid was high")
          @(negedge vif.clk); guard++;
          if(guard>1000000) `uvm_fatal("PHY30_TIMEOUT","TX did not finish")
        end
        if(vif.tx_valid!==1'b0 || {vif.dp,vif.dm}!==idle)
          `uvm_error("PHY30_RELEASE",$sformatf("Expected released idle=%b got valid=%b pins=%b",idle,vif.tx_valid,{vif.dp,vif.dm}))
        @(negedge vif.clk);
        if(vif.tx_valid!==1'b0 || {vif.dp,vif.dm}!==idle)
          `uvm_error("PHY30_IDLE","TX did not hold idle in the clock after release")
      end
    join
  endtask

  task reset_during_tx(int symbol_offset);
    int guard,cpb; logic [1:0] idle;
    cpb=usb_model::clocks_per_bit(vif.speed);
    idle=(vif.speed==HS)?2'b00:usb_model::symbol(vif.speed,1);
    vif.diag_mode=1;
    @(negedge vif.clk); vif.sie_data=8'h00; vif.sie_sop=1; vif.sie_eop=1; vif.sie_valid=1;
    guard=0;
    do begin
      @(posedge vif.clk); guard++;
      if(guard>500000) `uvm_fatal("PHY30_HANDSHAKE","Reset packet was not accepted")
    end while(!(vif.sie_clk_en && vif.sie_ready));
    @(negedge vif.clk); vif.sie_valid=0; vif.sie_sop=0; vif.sie_eop=0;
    guard=0;
    while(vif.tx_valid!==1'b1) begin
      @(negedge vif.clk); guard++;
      if(guard>500000) `uvm_fatal("PHY30_START","Reset packet did not start")
    end
    repeat(symbol_offset*cpb) @(negedge vif.clk);
    vif.rst_n=0; repeat(10) @(negedge vif.clk);
    if(vif.tx_valid!==1'b0 || {vif.dp,vif.dm}!==2'b10)
      `uvm_error("PHY30_RESET",$sformatf("Expected reset FS idle=10, actual valid=%b pins=%b",vif.tx_valid,{vif.dp,vif.dm}))
    vif.rst_n=1; repeat(80) @(negedge vif.clk);
    configure_speed(int'(vif.speed));
    send_integrity(packet(8'h3c,2));
  endtask

  task run_phase(uvm_phase phase);
    int sync_len;
    phase.raise_objection(this); initialize();
    sync_len=(vif.speed==HS)?32:8;
    `uvm_info("PHY30_CASE","Checking active symbols and release",UVM_LOW)
    send_integrity(packet(8'h00)); send_integrity(packet(8'h01));
    send_integrity(packet(8'hfc)); send_integrity(packet(8'hff,3));
    send_integrity(packet(8'h55,2)); send_integrity(packet(8'haa,16));
    send_integrity(packet(8'h00,1,0,1)); send_integrity(packet(8'h01,1,0,1));
    `uvm_info("PHY30_CASE","Reset during selected TX intervals",UVM_LOW)
    reset_during_tx(1);              // SYNC
    reset_during_tx(sync_len+3);     // data
    reset_during_tx(sync_len+9);     // approximately EOP
    phase.drop_objection(this);
  endtask
endclass

// Random test-plan variants: balanced speed selection gives exactly PACKETS
// packets at each speed while randomizing order. Only change speed after the
// previous driver's idle/settle period has ended.
class usb_phy_tx_random_traffic_test extends usb_base_test;
  `uvm_component_utils(usb_phy_tx_random_traffic_test)
  int count=500;
  function new(string n,uvm_component p); super.new(n,p); endfunction

  // DATA0 PID, randomized payload and USB CRC16. LS payload is limited to
  // eight bytes; FS/HS payload is 1..256 bytes for this test-plan entry.
  function usb_packet make_data(int length, int pattern);
    usb_packet p; byte unsigned payload[$]; byte unsigned value; bit [15:0] crc;
    p=usb_packet::type_id::create("phy16_data"); p.speed=vif.speed; p.sof=0;
    for(int i=0;i<length;i++) begin
      case(pattern)
        0:value=8'h00;
        1:value=8'hff;
        2:value=(i%2)?8'haa:8'h55;
        3:value=byte'(8'h01 << (i%8));
        4:value=8'h7f;
        default:value=byte'($urandom_range(255,0));
      endcase
      payload.push_back(value);
    end
    crc=usb_packet_builder::crc16(payload);
    p.data.push_back(8'hc3); // DATA0 PID
    foreach(payload[i]) p.data.push_back(payload[i]);
    p.data.push_back(crc[7:0]); p.data.push_back(crc[15:8]);
    return p;
  endfunction

  // HS SOF packet: PID 0xa5, 11-bit frame number and CRC5.
  function usb_packet make_hs_sof();
    usb_packet p; bit [10:0] frame; bit [4:0] crc; bit mix;
    frame=$urandom_range(2047,0); crc=5'h1f;
    for(int i=0;i<11;i++) begin
      mix=crc[0]^frame[i]; crc=crc>>1;
      if(mix) crc=crc^5'h14;
    end
    crc=~crc;
    p=usb_packet::type_id::create("phy16_sof"); p.speed=HS; p.sof=1;
    p.data.push_back(8'ha5);
    p.data.push_back(frame[7:0]);
    p.data.push_back({crc,frame[10:8]});
    return p;
  endfunction

  task run_phase(uvm_phase phase);
    int left[3],sent[3],pattern_hits[3][6],transitions[3][3];
    int choice,kind,len,offset,previous,hs_sof_count;
    usb_packet p;
    phase.raise_objection(this); initialize();
    if($value$plusargs("PACKETS=%d",count)) begin end
    if(count<1) `uvm_fatal("PHY16_COUNT","PACKETS must be positive")
    foreach(left[i]) begin left[i]=count; sent[i]=0; end
    foreach(pattern_hits[i,j]) pattern_hits[i][j]=0;
    foreach(transitions[i,j]) transitions[i][j]=0;
    previous=-1; hs_sof_count=0;
    while(left[0]+left[1]+left[2]>0) begin
      choice=$urandom_range(2,0);
      if(left[choice]==0) continue;
      // send_tx() completes and waits for packet release before returning.
      if(vif.tx_valid!==1'b0 || vif.rx_active!==1'b0)
        `uvm_error("PHY16_SPEED_CHANGE","Speed change attempted while a path is active")
      if(vif.speed != speed_t'(choice) || vif.phy_speed != speed_t'(choice)) configure_speed(choice);
      if(previous>=0 && previous!=choice) transitions[previous][choice]++;
      previous=choice; left[choice]--; sent[choice]++;
      kind=$urandom_range(5,0);
      len=(choice==0)?$urandom_range(8,1):$urandom_range(256,1);
      if(choice==2 && $urandom_range(7,0)==0) begin
        p=make_hs_sof(); hs_sof_count++;
      end else begin
        p=make_data(len,kind); pattern_hits[choice][kind]++;
      end
      // HS continuous supply; selected LS/FS packets have a short valid gap.
      p.gap_clks=(choice==2)?0:(($urandom_range(1,0)==0)?0:16);
      offset=$urandom_range(7,0);
      while((vif.cycle_count%8)!=((offset+7)%8)) @(negedge vif.clk);
      send_tx(p);
    end
    for(int speed=0;speed<3;speed++) begin
      `uvm_info("PHY16_COUNT",$sformatf("speed=%0d expected=%0d sent=%0d",speed,count,sent[speed]),UVM_LOW)
      if(sent[speed]!=count) `uvm_error("PHY16_COUNT","Incorrect packet count for a speed")
      if(count>=100) begin
        for(int pattern=0;pattern<6;pattern++)
          if(pattern_hits[speed][pattern]==0)
            `uvm_error("PHY16_PATTERN",$sformatf("No packet for speed=%0d pattern=%0d",speed,pattern))
      end
      for(int next_speed=0;next_speed<3;next_speed++) begin
        if(speed!=next_speed) begin
          `uvm_info("PHY16_TRANSITION",$sformatf("%0d -> %0d count=%0d",speed,next_speed,transitions[speed][next_speed]),UVM_LOW)
          if(count>=100 && transitions[speed][next_speed]==0)
            `uvm_error("PHY16_TRANSITION","Required speed transition was not exercised")
        end
      end
    end
    `uvm_info("PHY16_SOF",$sformatf("HS SOF packets=%0d",hs_sof_count),UVM_LOW)
    if(count>=100 && hs_sof_count==0) `uvm_error("PHY16_SOF","No HS SOF packet sent")
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_rx_random_packet_test extends usb_base_test;
  `uvm_component_utils(usb_phy_rx_random_packet_test)
  int count=500;
  function new(string n,uvm_component p); super.new(n,p); endfunction

  function usb_packet make_rx_data(int length, int pattern);
    usb_packet p; byte unsigned payload[$], value; bit [15:0] crc;
    p=usb_packet::type_id::create("phy17_data"); p.speed=vif.speed; p.sof=0;
    for(int i=0;i<length;i++) begin
      case(pattern)
        0:value=8'h00;
        1:value=8'hff;
        2:value=(i%2)?8'haa:8'h55;
        3:value=byte'(8'h01 << (i%8));
        4:value=8'h7f;
        default:value=byte'($urandom_range(255,0));
      endcase
      payload.push_back(value);
    end
    crc=usb_packet_builder::crc16(payload);
    p.data.push_back(8'hc3); // DATA0 PID
    foreach(payload[i]) p.data.push_back(payload[i]);
    p.data.push_back(crc[7:0]); p.data.push_back(crc[15:8]);
    return p;
  endfunction

  function usb_packet make_rx_hs_sof();
    usb_packet p; bit [10:0] frame; bit [4:0] crc; bit mix;
    frame=$urandom_range(2047,0); crc=5'h1f;
    for(int i=0;i<11;i++) begin
      mix=crc[0]^frame[i]; crc=crc>>1;
      if(mix) crc=crc^5'h14;
    end
    crc=~crc;
    p=usb_packet::type_id::create("phy17_sof"); p.speed=HS; p.sof=1;
    p.data.push_back(8'ha5); p.data.push_back(frame[7:0]);
    p.data.push_back({crc,frame[10:8]});
    return p;
  endfunction

  // Send on the actual RX input pins. Publish expected bytes before driving
  // through the same analysis port used by the USB peer and coverage.
  task drive_phase_packet(usb_packet p, int phase_index, int sync_drop);
    logic [1:0] bits[$], idle; int cpb; real period_ps,phase_ps;
    cpb=usb_model::clocks_per_bit(p.speed);
    period_ps=2083.333333*cpb; phase_ps=phase_index*250.0;
    idle=(p.speed==HS)?2'b00:usb_model::symbol(p.speed,1);
    usb_model::encode(p,bits);
    repeat(sync_drop) bits.delete(0);
    env.scb.expected_rx++;
    env.usb.peer.sent_ap.write(p);
    @(negedge vif.clk); #(phase_ps * 1ps);
    foreach(bits[i]) begin
      {vif.analog_dp,vif.analog_dm}=bits[i];
      #(period_ps * 1ps);
    end
    {vif.analog_dp,vif.analog_dm}=idle;
    repeat(4000) @(negedge vif.clk);
  endtask

  task run_phase(uvm_phase phase);
    int left[3],sent[3],phase_hits[3][8],pattern_hits[3][6];
    int choice,kind,len,phase_index,sync_drop,hs_sof_count;
    usb_packet p;
    phase.raise_objection(this); initialize();
    if($value$plusargs("PACKETS=%d",count)) begin end
    if(count<1) `uvm_fatal("PHY17_COUNT","PACKETS must be positive")
    foreach(left[i]) begin left[i]=count; sent[i]=0; end
    foreach(phase_hits[i,j]) phase_hits[i][j]=0;
    foreach(pattern_hits[i,j]) pattern_hits[i][j]=0;
    hs_sof_count=0;
    while(left[0]+left[1]+left[2]>0) begin
      choice=$urandom_range(2,0);
      if(left[choice]==0) continue;
      if(vif.tx_valid!==1'b0 || vif.rx_active!==1'b0)
        `uvm_error("PHY17_SPEED_CHANGE","Speed change attempted while a path is active")
      if(vif.speed != speed_t'(choice) || vif.phy_speed != speed_t'(choice)) configure_speed(choice);
      left[choice]--; sent[choice]++;
      kind=$urandom_range(5,0);
      len=(choice==0)?$urandom_range(8,1):$urandom_range(256,1);
      if(choice==2 && $urandom_range(7,0)==0) begin
        p=make_rx_hs_sof(); hs_sof_count++;
      end else begin
        p=make_rx_data(len,kind); pattern_hits[choice][kind]++;
      end
      phase_index=$urandom_range(7,0); phase_hits[choice][phase_index]++;
      // Supported HS hub truncation: 0,4,...,20 SYNC symbols removed.
      sync_drop=(choice==2)?4*$urandom_range(5,0):0;
      `uvm_info("PHY17_CASE",$sformatf("speed=%0d bytes=%0d phase=%0d sync_drop=%0d sof=%0b",choice,p.data.size(),phase_index,sync_drop,p.sof),UVM_MEDIUM)
      drive_phase_packet(p,phase_index,sync_drop);
    end
    for(int speed=0;speed<3;speed++) begin
      `uvm_info("PHY17_COUNT",$sformatf("speed=%0d expected=%0d sent=%0d",speed,count,sent[speed]),UVM_LOW)
      if(sent[speed]!=count) `uvm_error("PHY17_COUNT","Incorrect packet count for a speed")
      if(count>=100) begin
        for(int k=0;k<8;k++)
          if(phase_hits[speed][k]==0) `uvm_error("PHY17_PHASE",$sformatf("No packet for speed=%0d phase=%0d",speed,k))
        for(int k=0;k<6;k++)
          if(pattern_hits[speed][k]==0) `uvm_error("PHY17_PATTERN",$sformatf("No packet for speed=%0d pattern=%0d",speed,k))
      end
    end
    `uvm_info("PHY17_SOF",$sformatf("HS SOF packets=%0d",hs_sof_count),UVM_LOW)
    if(count>=100 && hs_sof_count==0) `uvm_error("PHY17_SOF","No HS SOF packet sent")
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_full_path_speed_test extends usb_base_test;
  `uvm_component_utils(usb_phy_full_path_speed_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task scored_tx(usb_packet p);
    bit done; logic [1:0] idle;
    done=0; idle=(vif.speed==HS)?2'b00:usb_model::symbol(vif.speed,1);
    if(vif.rx_active!==1'b0) `uvm_error("PHY14_TURN","RX is active before TX")
    fork
      begin send_tx(p); done=1; end
      begin
        while(!done) begin
          @(negedge vif.clk);
          if({vif.analog_dp,vif.analog_dm}!==idle)
            `uvm_error("PHY14_PEER_IDLE","Peer RX input changed during DUT TX")
        end
      end
    join
  endtask

  task scored_rx(usb_packet p);
    bit done;
    done=0;
    if(vif.tx_valid!==1'b0) `uvm_error("PHY14_TURN","TX is active before peer RX")
    fork
      begin send_rx(p); done=1; end
      begin
        while(!done) begin
          @(negedge vif.clk);
          if(vif.tx_valid!==1'b0)
            `uvm_error("PHY14_OWNERSHIP","DUT TX enabled during peer RX")
        end
      end
    join
  endtask

  task inject_rx_line_error();
    usb_packet p; logic [1:0] bits[$],idle; int cpb,index;
    cpb=usb_model::clocks_per_bit(vif.speed);
    idle=(vif.speed==HS)?2'b00:usb_model::symbol(vif.speed,1);
    p=packet(8'h00,8); usb_model::encode(p,bits);
    index=((vif.speed==HS)?32:8)+20;
    bits[index]=2'b11;
    env.sie.mon.clear_fault_observation(); env.sie.mon.fault_mode=1;
    @(negedge vif.clk);
    foreach(bits[i]) begin
      {vif.analog_dp,vif.analog_dm}=bits[i];
      repeat(cpb) begin
        @(negedge vif.clk);
        if(vif.tx_valid!==1'b0)
          `uvm_error("PHY14_OWNERSHIP","DUT TX enabled during faulted peer RX")
      end
    end
    {vif.analog_dp,vif.analog_dm}=idle;
    repeat(4000) @(negedge vif.clk);
    env.sie.mon.fault_mode=0;
    if(!env.sie.mon.saw_line && !env.sie.mon.saw_error)
      `uvm_error("PHY14_LINE","Injected SE1 did not report an RX line or aggregate error")
    if(env.sie.mon.fault_active_rises>1 || vif.rx_active!==1'b0)
      `uvm_error("PHY14_RECOVERY","Faulted RX produced a ghost packet or remained active")
  endtask

  task run_phase(uvm_phase phase);
    usb_packet p;
    phase.raise_objection(this); initialize();
    `uvm_info("PHY14_CASE",$sformatf("Alternating TX and RX at speed=%0d",vif.speed),UVM_LOW)
    for(int i=0;i<4;i++) begin
      p=packet(byte'(8'h10+i),i+1,1); scored_tx(p);
      p=packet(byte'(8'h80+i),i+1,1); scored_rx(p);
    end
    `uvm_info("PHY14_CASE","Inject RX SE1 and check both paths recover",UVM_LOW)
    inject_rx_line_error();
    scored_tx(packet(8'h55,3));
    scored_rx(packet(8'h5a,3));
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_rx_bus_reset_test extends usb_base_test;
  `uvm_component_utils(usb_phy_rx_bus_reset_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task lsfs_short_se0();
    logic [1:0] idle; bit saw_reset; int cpb;
    cpb=usb_model::clocks_per_bit(vif.speed); idle=usb_model::symbol(vif.speed,1); saw_reset=0;
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=2'b00;
    // Leave margin for the CDR sampling latency around the 1200-clock threshold.
    repeat(800) begin @(negedge vif.clk); if(vif.rx_bus_reset===1'b1) saw_reset=1; end
    {vif.analog_dp,vif.analog_dm}=idle;
    repeat(3*cpb+32) begin @(negedge vif.clk); if(vif.rx_bus_reset===1'b1) saw_reset=1; end
    if(saw_reset || vif.rx_bus_reset!==1'b0)
      `uvm_error("PHY11_EARLY","Short SE0 asserted rx_bus_reset")
    send_rx(packet(8'h31,2));
  endtask

  task lsfs_interrupted_se0();
    logic [1:0] idle; bit saw_reset; int cpb;
    cpb=usb_model::clocks_per_bit(vif.speed); idle=usb_model::symbol(vif.speed,1); saw_reset=0;
    repeat(2) begin
      @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=2'b00;
      repeat(700) begin @(negedge vif.clk); if(vif.rx_bus_reset===1'b1) saw_reset=1; end
      {vif.analog_dp,vif.analog_dm}=idle;
      repeat(3*cpb+32) begin @(negedge vif.clk); if(vif.rx_bus_reset===1'b1) saw_reset=1; end
    end
    if(saw_reset || vif.rx_bus_reset!==1'b0)
      `uvm_error("PHY11_INTERRUPTED","Separated SE0 intervals asserted rx_bus_reset")
    send_rx(packet(8'h42,2));
  endtask

  task lsfs_long_se0();
    logic [1:0] idle; bit saw_reset; int cpb;
    cpb=usb_model::clocks_per_bit(vif.speed); idle=usb_model::symbol(vif.speed,1); saw_reset=0;
    @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=2'b00;
    repeat(2400) begin @(negedge vif.clk); if(vif.rx_bus_reset===1'b1) saw_reset=1; end
    if(!saw_reset || vif.rx_bus_reset!==1'b1)
      `uvm_error("PHY11_LONG","Long SE0 did not assert rx_bus_reset")
    {vif.analog_dp,vif.analog_dm}=idle;
    repeat(3*cpb+32) @(negedge vif.clk);
    if(vif.rx_bus_reset!==1'b0)
      `uvm_error("PHY11_CLEAR","rx_bus_reset did not clear after idle J")
    send_rx(packet(8'h5a,3));
  endtask

  task hs_idle_case();
    bit saw_reset;
    // HS idle is SE0; it must not trigger the LS/FS bus-reset indication.
    saw_reset=0; @(negedge vif.clk); {vif.analog_dp,vif.analog_dm}=2'b00;
    repeat(4000) begin @(negedge vif.clk); if(vif.rx_bus_reset!==1'b0) saw_reset=1; end
    if(saw_reset) `uvm_error("PHY11_HS_IDLE","HS idle asserted or made rx_bus_reset unknown")
    send_rx(packet(8'hc3,3));
  endtask

  task run_phase(uvm_phase phase);
    phase.raise_objection(this); initialize();
    if(vif.speed==HS) begin
      `uvm_info("PHY11_CASE","HS idle does not assert LS/FS reset",UVM_LOW)
      hs_idle_case();
    end else begin
      `uvm_info("PHY11_CASE","Short, interrupted and long LS/FS SE0",UVM_LOW)
      lsfs_short_se0(); lsfs_interrupted_se0(); lsfs_long_se0();
    end
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_reset_clock_mode_test extends usb_base_test;
  `uvm_component_utils(usb_phy_reset_clock_mode_test)

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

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
  task check_sie_enable();
    int last_cycle, seen;
    last_cycle = -1; seen = 0;
    for (int cycle = 0; cycle < 96; cycle++) begin
      @(posedge vif.clk);
      if (vif.sie_clk_en === 1'b1) begin
        if (last_cycle >= 0 && cycle - last_cycle != 8)
          `uvm_error("PHY01_SIE_CLK", $sformatf("Expected 8 PHY clocks between SIE enables; got %0d", cycle-last_cycle))
        last_cycle = cycle; seen++;
      end else if (vif.sie_clk_en !== 1'b0)
        `uvm_error("PHY01_SIE_CLK", "sie_clk_en is unknown")
    end
    if (seen < 11) `uvm_error("PHY01_SIE_CLK", $sformatf("Only %0d SIE enables observed", seen))
    `uvm_info("PHY01_SIE_CLK", $sformatf("Observed %0d SIE enables", seen), UVM_LOW)
  endtask

  task check_reset_values();
    if (vif.tx_valid !== 1'b0)
      `uvm_error("PHY01_RESET", "tx_valid must be low during reset")
    if ({vif.rx_valid,vif.rx_active,vif.rx_error,vif.rx_sop,vif.rx_eop} !== 5'b0)
      `uvm_error("PHY01_RESET", "RX valid/active/error or markers not cleared during reset")
    if ({vif.rx_stuff_err,vif.rx_align_err,vif.rx_line_err,vif.rx_sync_err,vif.rx_bus_reset,vif.rx_eb_overflow} !== 6'b0)
      `uvm_error("PHY01_RESET", "RX status flags not cleared during reset")
  endtask

  // Drive a packet for a chosen number of symbols, then assert reset. The
  // source returns to idle immediately; it does not send the packet tail.
  task reset_during_rx(int symbol_offset, bit stall_sie);
    usb_packet p; logic [1:0] bits[$], idle; int cpb;
    cpb = usb_model::clocks_per_bit(vif.speed);
    p = packet(8'h55, 32); usb_model::encode(p, bits);
    idle = (vif.speed == HS) ? 2'b00 : usb_model::symbol(vif.speed, 1);
    vif.diag_mode = 1;
    if (stall_sie) vif.sie_gate = 0;
    @(negedge vif.clk);
    for (int s = 0; s < symbol_offset && s < bits.size(); s++) begin
      {vif.analog_dp,vif.analog_dm} = bits[s];
      repeat(cpb) @(negedge vif.clk);
    end
    if (stall_sie && vif.phy01_eb_level == 0)
      `uvm_error("PHY01_QUEUED", "No elastic-buffer token was queued before reset")
    vif.rst_n = 0;
    {vif.analog_dp,vif.analog_dm} = idle;
    repeat(20) @(negedge vif.clk);
    check_reset_values();
    vif.rst_n = 1; vif.sie_gate = 1;
    repeat(4000) @(negedge vif.clk);
    if (vif.rx_active !== 1'b0 || vif.rx_valid !== 1'b0 || vif.rx_error !== 1'b0)
      `uvm_error("PHY01_RX_STALE", "RX output remained active after reset and idle")
    configure_speed(int'(vif.speed));
    send_rx(packet(8'h5a, 3));
  endtask

  task check_idle_speed_changes();
    for (int s = 0; s < 3; s++) begin
      configure_speed(s);
      if (vif.tx_valid !== 1'b0 || vif.rx_active !== 1'b0)
        `uvm_error("PHY01_SPEED", $sformatf("PHY not idle before speed %0d packet", s))
      send_tx(packet(8'h3c));
      send_rx(packet(8'hc3, 2));
    end
    // Reserved input encoding: inspect the top-level selected speed.
    @(negedge vif.clk); vif.rst_n=0; vif.connect_en=0; vif.speed = speed_t'(2'b11);
    {vif.analog_dp,vif.analog_dm} = 2'b10;
    repeat(20) @(negedge vif.clk); vif.rst_n=1; vif.connect_en=1; repeat(80) @(negedge vif.clk);
    if (vif.phy01_selected_speed !== FS)
      `uvm_error("PHY01_RESERVED", "Reserved usb_speed did not select FS internally")
    `uvm_info("PHY01_RESERVED", "Checked reserved-speed mapping to FS", UVM_LOW)
    configure_speed(1);
    send_tx(packet(8'h69));
    send_rx(packet(8'h96, 2));
  endtask

  task run_phase(uvm_phase phase);
    int sync_len;
    phase.raise_objection(this);
    initialize();
    sync_len = (vif.speed == HS) ? 32 : 8;
    check_sie_enable();
    @(negedge vif.clk); vif.rst_n = 0;
    repeat(20) @(negedge vif.clk); check_reset_values();
    vif.rst_n = 1; repeat(80) @(negedge vif.clk);
    configure_speed(int'(vif.speed));
    send_tx(packet(8'h55)); send_rx(packet(8'h33, 2));

    // Helper drives an intentionally interrupted packet in diag mode
    // and sends a normally scored clean TX packet after each reset.
    reset_during_tx(1, 8'h00);                   // early SYNC
    reset_during_tx(sync_len+3, 8'h00);          // data
    reset_during_tx(sync_len+8, 8'hfc);          // near trailing stuff
    reset_during_tx(sync_len+10, 8'h00);         // near EOP

    reset_during_rx(2, 0);                      // early SYNC
    reset_during_rx(sync_len+40, 0);            // data
    reset_during_rx(sync_len+256, 0);           // near EOP
    reset_during_rx(sync_len+80, 1);             // queued EB tokens
    check_idle_speed_changes();
    phase.drop_objection(this);
  endtask
endclass

class usb_phy_rx_elastic_flow_test extends usb_base_test;
  `uvm_component_utils(usb_phy_rx_elastic_flow_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task run_flow_packet(int length, int phase_offset, int stall_clks);
    usb_packet p; int before_n;
    while((vif.cycle_count%8)!=phase_offset) @(negedge vif.clk);
    p=packet(byte'(length+phase_offset),length,1);
    before_n=env.scb.rx_observed.size();
    `uvm_info("PHY12_CASE",$sformatf("speed=%0d length=%0d phase=%0d SIE_stall=%0d clocks",vif.speed,length,phase_offset,stall_clks),UVM_LOW)
    fork
      send_rx(p);
      begin
        // Keep the gate changes away from the active clock edge.
        repeat(40) @(negedge vif.clk);
        if(stall_clks>0) begin
          vif.sie_gate=0;
          repeat(stall_clks) @(negedge vif.clk);
          vif.sie_gate=1;
        end
      end
    join
    if(env.scb.rx_observed.size()!=before_n+1)
      `uvm_error("PHY12_PACKET",$sformatf("Expected one received packet: before=%0d after=%0d",before_n,env.scb.rx_observed.size()))
  endtask

  task run_phase(uvm_phase phase);
    int length, stall_clks, executed;
    phase.raise_objection(this); initialize(); executed=0;
    // Short, medium and long packets over all eight starting phases.
    // The short gate interruptions exercise output holding without intending
    // to overflow the default elastic buffer.
    for(int offset=0;offset<8;offset++) begin
      for(int size_case=0;size_case<5;size_case++) begin
        case(size_case)
          0:length=1;
          1:length=2;
          2:length=3;
          3:length=16;
          default:length=64;
        endcase
        stall_clks=(offset%2==0)?0:24;
        run_flow_packet(length,offset,stall_clks); executed++;
      end
    end
    // Extra packets exercise repeated token FIFO pointer wrap.
    for(int i=0;i<12;i++) begin
      run_flow_packet(3,i%8,0); executed++;
    end
    send_rx(packet(8'h42,2)); executed++;
    `uvm_info("PHY12_SUMMARY",$sformatf("speed=%0d planned packets=%0d",vif.speed,executed),UVM_LOW)
    if(executed==0) `uvm_error("PHY12_EMPTY","No RX packets executed")
    phase.drop_objection(this);
  endtask
endclass
