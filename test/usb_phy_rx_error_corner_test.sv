// FS/LS malformed SYNC at both limits, SE1 in the middle of a packet,
// followed by scored clean traffic to prove receiver recovery.
class usb_phy_rx_error_corner_test extends usb_phy_base_test;
  `uvm_component_utils(usb_phy_rx_error_corner_test)
  int period, clean_packets, clean_bytes;

  function new(string name="usb_phy_rx_error_corner_test",uvm_component parent=null);
    super.new(name,parent);
  endfunction

  task clean_recovery(string label);
    byte unsigned data[$];
    int old_error, old_line, old_stuff;
    virtual usb_phy_if #(8) vif=env_cfg.phy_cfg.vif;
    data.push_back(8'h2d); data.push_back(8'h00); data.push_back(8'h55);
    clean_packets++;
    clean_bytes+=data.size();
    old_error=env.scoreboard.rx_error_count;
    old_line=env.scoreboard.rx_line_error_count;
    old_stuff=env.scoreboard.rx_stuff_error_count;
    env.scoreboard.require_expected_rx=1;
    env.usb_ag.send_packet(data);
    for(int t=0;t<period*25 &&
        env.scoreboard.rx_eop_count<clean_packets;t++) @(posedge vif.clk);
    if(env.scoreboard.rx_eop_count!=clean_packets ||
       env.scoreboard.rx_byte_count!=clean_bytes)
      `uvm_error("RX_CORNER",$sformatf("%s recovery: EOP %0d/%0d bytes %0d/%0d",
        label,env.scoreboard.rx_eop_count,clean_packets,
        env.scoreboard.rx_byte_count,clean_bytes))
    repeat(period*10) @(posedge vif.clk);
    if(vif.RxActive!==1'b0 || vif.RxError!==1'b0 ||
       env.scoreboard.rx_error_count!=old_error ||
       env.scoreboard.rx_line_error_count!=old_line ||
       env.scoreboard.rx_stuff_error_count!=old_stuff)
      `uvm_error("RX_CORNER",$sformatf("%s failed clean recovery or retained error",label))
    env.scoreboard.require_expected_rx=0;
  endtask

  task bad_sync(string label,int alt_symbols);
    usb_slave_packet_seq seq;
    int old_sync,old_sop;
    virtual usb_phy_if #(8) vif=env_cfg.phy_cfg.vif;
    seq=usb_slave_packet_seq::type_id::create("bad_sync_packet");
    seq.packet_speed=env_cfg.speed;
    seq.sync_alt_symbols=alt_symbols;
    seq.score_packet=0;
    seq.payload.push_back(8'hff);
    old_sync=env.scoreboard.rx_sync_error_count;
    old_sop=env.scoreboard.rx_sop_count;
    seq.start(env.usb_ag.sequencer);
    for(int t=0;t<period*8 && env.scoreboard.rx_sync_error_count==old_sync;t++)
      @(posedge vif.clk);
    if(env.scoreboard.rx_sync_error_count!=old_sync+1 ||
       env.scoreboard.rx_sop_count!=old_sop)
      `uvm_error("RX_CORNER",$sformatf("%s: sync errors=%0d expected=%0d SOP=%0d expected=%0d",
        label,env.scoreboard.rx_sync_error_count,old_sync+1,
        env.scoreboard.rx_sop_count,old_sop))
    repeat(period*10) @(posedge vif.clk);
    clean_recovery(label);
  endtask

  virtual task run_phase(uvm_phase phase);
    usb_slave_packet_seq seq;
    int old_line,old_error;
    virtual usb_phy_if #(8) vif=env_cfg.phy_cfg.vif;
    phase.raise_objection(this);
    wait(vif.rst_n===1'b1);
    if(env_cfg.speed==HS)
      `uvm_fatal("RX_CORNER","Supplied CDR does not implement HS receive")
    period=env_cfg.usb_bfm_cfg.default_bit_time_cycles;
    env.scoreboard.expect_sync_err=1;
    env.scoreboard.expect_line_err=1;
    env.scoreboard.expect_rx_error=1;
    clean_packets=env.scoreboard.rx_eop_count;
    clean_bytes=env.scoreboard.rx_byte_count;
    repeat(period*10) @(posedge vif.clk);
    bad_sync("five-symbol truncated SYNC",5);
    bad_sync("seventeen-symbol overlong SYNC",17);
    seq=usb_slave_packet_seq::type_id::create("middle_byte_se1");
    seq.packet_speed=env_cfg.speed;
    seq.score_packet=0;
    seq.inject_se1=1;
    seq.inject_se1_after_byte=1;
    seq.payload.push_back(8'h2d); seq.payload.push_back(8'h00);
    seq.payload.push_back(8'h55); seq.payload.push_back(8'ha5);
    old_line=env.scoreboard.rx_line_error_count;
    old_error=env.scoreboard.rx_error_count;
    seq.start(env.usb_ag.sequencer);
    for(int t=0;t<period*20 &&
        env.scoreboard.rx_line_error_count==old_line;t++) @(posedge vif.clk);
    if(env.scoreboard.rx_line_error_count!=old_line+1 ||
       env.scoreboard.rx_error_count!=old_error+1)
      `uvm_error("RX_CORNER",$sformatf(
        "SE1 after byte 1: line errors %0d/%0d RxError %0d/%0d",
        env.scoreboard.rx_line_error_count,old_line+1,
        env.scoreboard.rx_error_count,old_error+1))
    repeat(period*10) @(posedge vif.clk);
    // The malformed packet can close with a prefix byte. Take its observed
    // totals as the new baseline before checking the subsequent clean packet.
    clean_packets=env.scoreboard.rx_eop_count;
    clean_bytes=env.scoreboard.rx_byte_count;
    clean_recovery("SE1 mid-packet");
    phase.drop_objection(this);
  endtask
endclass
