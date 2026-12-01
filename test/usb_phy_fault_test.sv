// USB_FAULT: 1=SE1, 2=missing stuffed zero, 3=long SE0, 4=broken SYNC.
class usb_phy_fault_test extends usb_phy_base_test;
  `uvm_component_utils(usb_phy_fault_test)
  function new(string name="usb_phy_fault_test",uvm_component parent=null);
    super.new(name,parent);
  endfunction
  virtual task run_phase(uvm_phase phase);
    usb_slave_packet_seq packet;
    int mode;
    int period;
    int before_eop;
    int before_rx_error;
    phase.raise_objection(this);
    wait (env_cfg.phy_cfg.vif.rst_n === 1'b1);
    // All fault modes are executed at LS, FS and HS. HS RX status is expected
    // from the DUT; the disabled HS CDR must not be hidden by a speed skip.
    if (!$value$plusargs("USB_FAULT=%d",mode)) mode=1;
    if (!(mode inside {1,2,3,4}))
      `uvm_fatal("FAULT","USB_FAULT must be 1, 2, 3 or 4")
    env.scoreboard.expect_rx_error=(mode==1 || mode==2 ||
                                    (mode==3 && env_cfg.speed==HS));
    env.scoreboard.expect_line_err=(mode==1);
    env.scoreboard.expect_stuff_err=(mode==2);
    env.scoreboard.expect_sync_err=(mode==4);
    period=env_cfg.usb_bfm_cfg.default_bit_time_cycles;
    repeat (env_cfg.usb_bfm_cfg.default_bit_time_cycles*10)
      @(posedge env_cfg.phy_cfg.vif.clk);
    if (mode==2) begin
      run_multibyte_multipacket_stuff(period);
      phase.drop_objection(this);
      return;
    end
    packet=usb_slave_packet_seq::type_id::create("malformed_packet");
    packet.packet_speed=env_cfg.speed;
    packet.score_packet=0; // Payload may be discarded on an abort.
    packet.payload.push_back(8'hff);
    packet.payload.push_back(8'hff);
    packet.payload.push_back(8'h2d);
    packet.inject_se1=(mode==1);
    packet.omit_stuffed_zero=(mode==2);
    packet.eop_se0_bits=(mode==3) ? 4 : 2;
    // LS/FS mode 3 is an extended SE0 EOP. HS has no SE0 EOP; exercise a
    // malformed shortened HS EOP run instead (4 symbols rather than 8).
    packet.hs_eop_symbols=(mode==3 && env_cfg.speed==HS) ? 4 : 0;
    packet.break_sync=(mode==4);
    before_eop=env.scoreboard.rx_eop_count;
    before_rx_error=env.scoreboard.rx_error_count;
    packet.start(env.usb_ag.sequencer);
    for (int t=0;t<env_cfg.usb_bfm_cfg.default_bit_time_cycles*40;t++) begin
      if ((mode==1 && env.scoreboard.rx_line_error_count!=0) ||
          (mode==2 && env.scoreboard.rx_stuff_error_count!=0) ||
          (mode==3 && env.scoreboard.rx_eop_count!=0) ||
          (mode==4 && env.scoreboard.rx_sync_error_count!=0)) break;
      @(posedge env_cfg.phy_cfg.vif.clk);
    end
    if (mode==1 && env.scoreboard.rx_line_error_count==0)
      `uvm_error("FAULT","SE1 did not raise rx_line_err")
    if (mode==2 && env.scoreboard.rx_stuff_error_count==0)
      `uvm_error("FAULT","Missing stuffed zero did not raise rx_stuff_err")
    if (mode==3 && env_cfg.speed!=HS &&
        (env.scoreboard.rx_eop_count==before_eop ||
         env.scoreboard.rx_line_error_count!=0))
      `uvm_error("FAULT","Long SE0 must abort/close without a line error")
    if (mode==3 && env_cfg.speed==HS &&
        env.scoreboard.rx_eop_count==before_eop &&
        env.scoreboard.rx_error_count==before_rx_error)
      `uvm_error("FAULT","Short HS EOP was neither closed nor reported as an RX error")
    if (mode==4 && env.scoreboard.rx_sync_error_count==0)
      `uvm_error("FAULT","Broken SYNC did not raise rx_sync_err")
    repeat (env_cfg.usb_bfm_cfg.default_bit_time_cycles*8)
      @(posedge env_cfg.phy_cfg.vif.clk);
    phase.drop_objection(this);
  endtask

  // FAULT=2: clean, faulty, clean, faulty, clean packets.
  // Keep the packet checker empty for these: a malformed packet may abort
  // before its last byte, so this test checks the exact public RX bytes itself.
  task run_multibyte_multipacket_stuff(int period);
    usb_slave_packet_seq first_pkt, bad_pkt, last_pkt, bad_again, last_again;
    byte unsigned first_bytes[$], prefix_bytes[$], last_bytes[$];
    byte unsigned expected_byte;
    int pkt_idx, byte_idx, stuff_edges, mismatches;
    int monitor_cycles;
    bit previous_stuff;

    first_bytes.push_back(8'h2d);
    first_bytes.push_back(8'h00);
    first_bytes.push_back(8'h55);
    prefix_bytes.push_back(8'h2d);
    prefix_bytes.push_back(8'h00);
    prefix_bytes.push_back(8'h55);
    prefix_bytes.push_back(8'h00); // Ends in zero; FF starts a fresh run.
    last_bytes.push_back(8'ha5);
    last_bytes.push_back(8'h5a);
    last_bytes.push_back(8'h00);

    first_pkt=usb_slave_packet_seq::type_id::create("before_stuff_fault");
    bad_pkt=usb_slave_packet_seq::type_id::create("multi_byte_stuff_fault");
    last_pkt=usb_slave_packet_seq::type_id::create("after_stuff_fault");
    bad_again=usb_slave_packet_seq::type_id::create("second_multi_byte_stuff_fault");
    last_again=usb_slave_packet_seq::type_id::create("after_second_stuff_fault");
    first_pkt.packet_speed=env_cfg.speed;
    bad_pkt.packet_speed=env_cfg.speed;
    last_pkt.packet_speed=env_cfg.speed;
    bad_again.packet_speed=env_cfg.speed;
    last_again.packet_speed=env_cfg.speed;
    first_pkt.score_packet=0;
    bad_pkt.score_packet=0;
    last_pkt.score_packet=0;
    bad_again.score_packet=0;
    last_again.score_packet=0;
    foreach (first_bytes[i]) first_pkt.payload.push_back(first_bytes[i]);
    foreach (prefix_bytes[i]) begin
      bad_pkt.payload.push_back(prefix_bytes[i]);
      bad_again.payload.push_back(prefix_bytes[i]);
    end
    bad_pkt.payload.push_back(8'hff); // Required stuffed zero is omitted.
    bad_pkt.payload.push_back(8'hff); // Tail must be ignored after abort.
    bad_pkt.payload.push_back(8'h2d);
    // Fault is in the middle: drive three valid-looking bytes after FF.
    // The test rejects any RX output from this tail until the next SYNC.
    bad_again.payload.push_back(8'hff);
    bad_again.payload.push_back(8'hc3);
    bad_again.payload.push_back(8'h5a);
    bad_again.payload.push_back(8'h00);
    bad_pkt.omit_stuffed_zero=1;
    bad_again.omit_stuffed_zero=1;
    foreach (last_bytes[i]) begin
      last_pkt.payload.push_back(last_bytes[i]);
      last_again.payload.push_back(last_bytes[i]);
    end

    pkt_idx=0;
    byte_idx=0;
    monitor_cycles=(env_cfg.speed==HS) ? 2000 : period*400;
    stuff_edges=0;
    mismatches=0;
    previous_stuff=0;
    fork
      begin
        first_pkt.start(env.usb_ag.sequencer);
        repeat(period*3) @(posedge env_cfg.phy_cfg.vif.clk);
        bad_pkt.start(env.usb_ag.sequencer);
        repeat(period*12) @(posedge env_cfg.phy_cfg.vif.clk);
        last_pkt.start(env.usb_ag.sequencer);
        repeat(period*3) @(posedge env_cfg.phy_cfg.vif.clk);
        bad_again.start(env.usb_ag.sequencer);
        repeat(period*12) @(posedge env_cfg.phy_cfg.vif.clk);
        last_again.start(env.usb_ag.sequencer);
      end
      begin
        for (int t=0; t<monitor_cycles; t++) begin
          @(env_cfg.phy_cfg.vif.cb_mon);
          if (env_cfg.phy_cfg.vif.cb_mon.sie_clk_en !== 1'b1)
            continue;
          if (env_cfg.phy_cfg.vif.cb_mon.rx_stuff_err === 1'b1 &&
              !previous_stuff) begin
            stuff_edges++;
            // T_END updates the status after the faulty packet's last byte.
            if (pkt_idx != 2 && pkt_idx != 4) begin
              mismatches++;
              `uvm_error("FAULT_MULTI",$sformatf(
                  "rx_stuff_err rose outside faulty packet end: next packet index %0d",pkt_idx))
            end else
              `uvm_info("FAULT_MULTI",$sformatf(
                "MATCH: rx_stuff_err rose during faulty packet %0d",pkt_idx),UVM_LOW)
          end
          previous_stuff=(env_cfg.phy_cfg.vif.cb_mon.rx_stuff_err === 1'b1);

          if (env_cfg.phy_cfg.vif.cb_mon.RxValid === 1'b1) begin
            if (pkt_idx >= 5) begin
              mismatches++;
              `uvm_error("FAULT_MULTI","Unexpected sixth RX packet")
            end else begin
              case (pkt_idx)
                0: if (byte_idx < first_bytes.size()) expected_byte=first_bytes[byte_idx];
                1: if (byte_idx < prefix_bytes.size()) expected_byte=prefix_bytes[byte_idx];
                2: if (byte_idx < last_bytes.size()) expected_byte=last_bytes[byte_idx];
                3: if (byte_idx < prefix_bytes.size()) expected_byte=prefix_bytes[byte_idx];
                4: if (byte_idx < last_bytes.size()) expected_byte=last_bytes[byte_idx];
              endcase
              if ((pkt_idx==0 && byte_idx>=first_bytes.size()) ||
                  ((pkt_idx==1 || pkt_idx==3) && byte_idx>=prefix_bytes.size()) ||
                  ((pkt_idx==2 || pkt_idx==4) && byte_idx>=last_bytes.size())) begin
                mismatches++;
                `uvm_error("FAULT_MULTI",$sformatf(
                  "Extra RX byte packet=%0d index=%0d actual=0x%02h",
                  pkt_idx,byte_idx,env_cfg.phy_cfg.vif.cb_mon.DataOut))
              end else if (env_cfg.phy_cfg.vif.cb_mon.DataOut !== expected_byte ||
                           env_cfg.phy_cfg.vif.cb_mon.rx_sop !== (byte_idx==0)) begin
                mismatches++;
                `uvm_error("FAULT_MULTI",$sformatf(
                  "MISMATCH packet=%0d byte=%0d expected=0x%02h actual=0x%02h SOP=%0b",
                  pkt_idx,byte_idx,expected_byte,
                  env_cfg.phy_cfg.vif.cb_mon.DataOut,env_cfg.phy_cfg.vif.cb_mon.rx_sop))
              end else
                `uvm_info("FAULT_MULTI",$sformatf(
                  "MATCH packet=%0d byte=%0d expected=0x%02h actual=0x%02h",
                  pkt_idx,byte_idx,expected_byte,env_cfg.phy_cfg.vif.cb_mon.DataOut),UVM_LOW)

              if (pkt_idx!=1 && pkt_idx!=3 &&
                  (env_cfg.phy_cfg.vif.cb_mon.RxError === 1'b1 ||
                   env_cfg.phy_cfg.vif.cb_mon.rx_stuff_err === 1'b1)) begin
                mismatches++;
                `uvm_error("FAULT_MULTI",$sformatf(
                  "Error status persisted into clean packet %0d",pkt_idx))
              end
              byte_idx++;
              if (env_cfg.phy_cfg.vif.cb_mon.rx_eop === 1'b1) begin
                if ((pkt_idx==0 && byte_idx!=first_bytes.size()) ||
                    ((pkt_idx==1 || pkt_idx==3) && byte_idx!=prefix_bytes.size()) ||
                    ((pkt_idx==2 || pkt_idx==4) && byte_idx!=last_bytes.size())) begin
                  mismatches++;
                  `uvm_error("FAULT_MULTI",$sformatf(
                    "EOP at wrong byte packet=%0d count=%0d",pkt_idx,byte_idx))
                end
                pkt_idx++;
                byte_idx=0;
              end
            end
          end
          if (pkt_idx==5) break;
        end
      end
    join
    repeat(period*3) @(posedge env_cfg.phy_cfg.vif.clk);
    if (pkt_idx!=5 || stuff_edges!=2 || mismatches!=0 ||
        env.scoreboard.rx_stuff_error_count!=2 ||
        env.scoreboard.rx_error_count!=2)
      `uvm_error("FAULT_MULTI",$sformatf(
        "Expected five packets and two stuffing errors: packets=%0d stuff_edges=%0d scoreboard_stuff=%0d scoreboard_RxError=%0d mismatches=%0d",
        pkt_idx,stuff_edges,env.scoreboard.rx_stuff_error_count,
        env.scoreboard.rx_error_count,mismatches))
  endtask
endclass
