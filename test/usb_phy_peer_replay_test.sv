// External-peer replay: decode a DUT TX packet at the pins, then send those
// observed bytes back as a NEW peer-owned packet. This is not simultaneous
// DUT self-loopback; top_tb suppresses the local CDR while DUT TX is active.
class usb_phy_peer_replay_test extends usb_phy_base_test;
  `uvm_component_utils(usb_phy_peer_replay_test)

  uvm_tlm_analysis_fifo #(phy_transaction) wire_bytes;

  function new(string name="usb_phy_peer_replay_test",uvm_component parent=null);
    super.new(name,parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    wire_bytes=new("wire_bytes",this);
  endfunction

  function void connect_phase(uvm_phase phase);
    super.connect_phase(phase);
    if (env == null || env.usb_ag == null || env.usb_ag.tx_wire_checker == null)
      `uvm_fatal("PEER_REPLAY","External TX wire checker is required")
    env.usb_ag.tx_wire_checker.txd_rcvd_ap.connect(wire_bytes.analysis_export);
  endfunction

  task replay(input byte unsigned source[$],input int unsigned packet_index);
    usb_directed_tx_seq tx;
    byte unsigned observed[$];
    phy_transaction got;
    int unsigned before_tx, before_rx;
    int unsigned timeout;
    int unsigned rx_timeout;

    before_tx=env.tx_wire_checker.packets_checked;
    before_rx=env.scoreboard.rx_eop_count;
    tx=usb_directed_tx_seq::type_id::create($sformatf("replay_tx_%0d",packet_index));
    tx.packet_speed=env_cfg.speed;
    foreach(source[i]) tx.bytes.push_back(source[i]);
    tx.start(env.phy_ag.sequencer);

    // The SIE byte sequence can finish before the pad checker and scoreboard.
    for (timeout=0;timeout<200_000 &&
         (env.tx_wire_checker.packets_checked==before_tx ||
          env.scoreboard.serial_tx_bytes_checked < source.size());timeout++)
      @(posedge env_cfg.phy_cfg.vif.clk);
    if (env.tx_wire_checker.packets_checked != before_tx+1)
      `uvm_fatal("PEER_REPLAY","DUT TX wire packet did not complete")

    foreach(source[i]) begin
      if (!wire_bytes.try_get(got))
        `uvm_fatal("PEER_REPLAY","No observed DUT TX byte available for replay")
      if (got.speed!=env_cfg.speed || got.sop!=(i==0) ||
          got.eop!=(i==source.size()-1))
        `uvm_error("PEER_REPLAY",$sformatf(
          "TX byte[%0d] marker/speed mismatch before replay",i))
      observed.push_back(got.data); // Replay ACTUAL wire byte, not source[i].
    end

    // Allow the LS/FS CDR to observe stable idle J after local TX squelch.
    repeat(env_cfg.usb_bfm_cfg.default_bit_time_cycles*12)
      @(posedge env_cfg.phy_cfg.vif.clk);
    env.usb_ag.send_packet(observed);
    rx_timeout = (env_cfg.speed==HS) ? 2000 : 200_000;
    for (timeout=0;timeout<rx_timeout &&
         env.scoreboard.rx_eop_count==before_rx;timeout++)
      @(posedge env_cfg.phy_cfg.vif.clk);
    if (env.scoreboard.rx_eop_count != before_rx+1)
      `uvm_error("PEER_REPLAY",$sformatf(
        "Replay packet %0d did not complete at DUT RX",packet_index))
    `uvm_info("PEER_REPLAY",$sformatf(
      "packet=%0d speed=%s observed TX bytes=%0d replayed peer bytes=%0d RX EOP=%0d",
      packet_index,env_cfg.speed.name(),source.size(),observed.size(),
      env.scoreboard.rx_eop_count),UVM_LOW)
  endtask

  virtual task run_phase(uvm_phase phase);
    byte unsigned data[$];
    phase.raise_objection(this);
    wait(env_cfg.phy_cfg.vif.rst_n===1'b1);
    // HS is intentionally included. The peer replay is scored at the DUT
    // RX boundary and must fail if HS receive samples/bytes are absent.
    if (env.scoreboard==null || env.phy_ag.sequencer==null ||
        env.usb_ag.sequencer==null)
      `uvm_fatal("PEER_REPLAY","Active agents and scoreboard required")
    env.scoreboard.require_expected_rx=1;

    data.push_back(8'h00); replay(data,0);
    data.delete(); data.push_back(8'hff); data.push_back(8'hff);
    data.push_back(8'h7e); replay(data,1);
    data.delete(); data.push_back(8'ha5); data.push_back(8'h5a);
    replay(data,2);
    data.delete(); repeat(20) data.push_back(8'hff);
    replay(data,3); // Long, stuffing-heavy packet beyond 16-byte FIFO depth.
    if (env.scoreboard.serial_tx_bytes_checked!=26 ||
        env.scoreboard.rx_byte_count!=26)
      `uvm_error("PEER_REPLAY","Expected 26 checked bytes in each direction")
    phase.drop_objection(this);
  endtask
endclass
