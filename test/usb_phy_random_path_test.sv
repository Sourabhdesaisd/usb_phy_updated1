// Reproducible with xrun -seed. Randomize legal packet lengths and data
// patterns, then wait for the physical wire checker and RX scoreboard.
class usb_phy_random_path_test extends usb_phy_base_test;
  `uvm_component_utils(usb_phy_random_path_test)
  int unsigned packet_count=8;

  function new(string name="usb_phy_random_path_test",uvm_component parent=null);
    super.new(name,parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    usb_directed_tx_seq tx;
    byte unsigned bytes[$];
    int unsigned length,pattern;
    int unsigned before_tx,before_rx;
    int unsigned timeout;
    int unsigned rx_timeout;
    phase.raise_objection(this);
    wait(env_cfg.phy_cfg.vif.rst_n===1'b1);
    if (env.scoreboard==null || env.tx_wire_checker==null ||
        env.phy_ag.sequencer==null || env.usb_ag.sequencer==null)
      `uvm_fatal("RANDOM_PATH","Scoreboard and both active agents are required")
    env.scoreboard.require_expected_rx=1'b1;
    rx_timeout=(env_cfg.speed==HS) ? 2000 : 1_000_000;

    for(int n=0;n<packet_count;n++) begin
      if (!std::randomize(length,pattern) with {
            length inside {[1:24]}; pattern inside {[0:3]}; })
        `uvm_fatal("RANDOM_PATH","Packet constraint randomization failed")
      bytes.delete();
      for(int i=0;i<length;i++) begin
        case(pattern)
          0: bytes.push_back(8'h00);
          1: bytes.push_back(8'hff);
          2: bytes.push_back(i[0] ? 8'h55 : 8'haa);
          3: bytes.push_back(byte'($urandom_range(0,255)));
        endcase
      end
      before_tx=env.tx_wire_checker.packets_checked;
      tx=usb_directed_tx_seq::type_id::create($sformatf("random_tx_%0d",n));
      tx.packet_speed=env_cfg.speed;
      tx.is_sof=(env_cfg.speed==HS && n==packet_count-1);
      foreach(bytes[i]) tx.bytes.push_back(bytes[i]);
      tx.start(env.phy_ag.sequencer);
      for(timeout=0;timeout<1_000_000 &&
          env.tx_wire_checker.packets_checked==before_tx;timeout++)
        @(posedge env_cfg.phy_cfg.vif.clk);
      if(env.tx_wire_checker.packets_checked!=before_tx+1)
        `uvm_fatal("RANDOM_PATH",$sformatf("TX packet %0d did not reach pins",n))

      // Separate peer TX after the local TX receiver is re-enabled. This
      // includes HS; missing HS RX decode is a functional failure, not a skip.
      repeat(env_cfg.usb_bfm_cfg.default_bit_time_cycles*12)
        @(posedge env_cfg.phy_cfg.vif.clk);
      before_rx=env.scoreboard.rx_eop_count;
      env.usb_ag.send_packet(bytes);
      for(timeout=0;timeout<rx_timeout &&
          env.scoreboard.rx_eop_count==before_rx;timeout++)
        @(posedge env_cfg.phy_cfg.vif.clk);
      if(env.scoreboard.rx_eop_count!=before_rx+1)
        `uvm_error("RANDOM_PATH",$sformatf(
          "RX packet %0d did not complete at %s",n,env_cfg.speed.name()))
      `uvm_info("RANDOM_PATH",$sformatf(
        "packet=%0d speed=%s length=%0d pattern=%0d TX checked=%0d RX EOP=%0d",
        n,env_cfg.speed.name(),length,pattern,
        env.tx_wire_checker.packets_checked,env.scoreboard.rx_eop_count),UVM_LOW)
    end
    // Let the scoreboard drain its last observed byte before ending.
    repeat(5) @(posedge env_cfg.phy_cfg.vif.clk);
    phase.drop_objection(this);
  endtask
endclass
