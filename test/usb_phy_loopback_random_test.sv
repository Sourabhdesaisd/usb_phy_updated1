// New standalone constrained-random external-peer loopback test.
// Every packet independently randomizes speed and payload.
// Existing directed/full-path/replay tests are not modified.
//
// Loopback method:
//   1. Random packet is sent from SIE through DUT TX.
//   2. usb_tx_wire_checker independently decodes the actual DUT D+/D- pins.
//   3. The test captures those decoded wire bytes.
//   4. The external USB BFM sends the captured bytes back into DUT RX.
//   5. The scoreboard checks the received bytes and packet EOP.
//
// This is external-peer replay loopback, not simultaneous electrical self-loopback.

class usb_phy_loopback_random_test extends usb_phy_base_test;
  `uvm_component_utils(usb_phy_loopback_random_test)

  uvm_tlm_analysis_fifo #(phy_transaction) wire_bytes;
  int unsigned num_packets;
  int unsigned total_tx_bytes;
  int unsigned total_rx_bytes;
  int unsigned loopback_rx_pass;
  int unsigned loopback_rx_fail;
  speed_t previous_packet_speed;
  bit have_previous_packet_speed;
  int unsigned ls_packet_count;
  int unsigned fs_packet_count;
  int unsigned hs_packet_count;

  // Speed may change only after DUT TX and external peer RX have both
  // completed and the shared bus has returned to idle.
  task automatic select_packet_speed(speed_t next_speed);
    virtual usb_phy_if #(8) vif;
    int unsigned idle_wait;
    vif = env_cfg.phy_cfg.vif;

    // Allow the previous packet/peer response to release the bus before
    // changing the PHY operating mode. Never switch speed mid-packet.
    idle_wait = 0;
    while ((vif.tx_valid === 1'b1 || vif.RxActive === 1'b1 ||
            env_cfg.usb_bfm_cfg.bus_vif.device_oe === 1'b1) &&
           idle_wait < 100000) begin
      @(posedge vif.clk);
      idle_wait++;
    end

    if (vif.tx_valid === 1'b1 || vif.RxActive === 1'b1 ||
        env_cfg.usb_bfm_cfg.bus_vif.device_oe === 1'b1)
      `uvm_fatal("LOOPBACK_RANDOM_SPEED", "Bus did not return to idle; refusing to change speed")

    @(negedge vif.clk);
    env_cfg.set_speed(next_speed);
    vif.usb_speed = next_speed;
    repeat (8) @(posedge vif.clk);

    `uvm_info("LOOPBACK_RANDOM_SPEED", $sformatf(
      "Selected packet speed=%s (%0d) after %0d idle clocks",
      next_speed.name(), next_speed, idle_wait), UVM_LOW)
  endtask

  function new(string name = "usb_phy_loopback_random_test",
               uvm_component parent = null);
    super.new(name, parent);
    num_packets = 25;
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    wire_bytes = new("wire_bytes", this);
  endfunction

  function void connect_phase(uvm_phase phase);
    super.connect_phase(phase);
    if (env == null || env.usb_ag == null || env.usb_ag.tx_wire_checker == null)
      `uvm_fatal("LOOPBACK_RANDOM", "External USB peer TX wire checker is required")
    env.usb_ag.tx_wire_checker.txd_rcvd_ap.connect(wire_bytes.analysis_export);
  endfunction

  virtual task run_phase(uvm_phase phase);
    usb_phy_tx_rand_packet_cfg rand_cfg;
    usb_phy_random_tx_seq tx_seq;
    phy_transaction observed_tr;
    phy_transaction stale_tr;
    byte unsigned observed_bytes[$];
    int unsigned before_tx_packets;
    int unsigned before_tx_bytes;
    int unsigned before_rx_eop;
    int unsigned before_rx_bytes;
    int unsigned timeout;
    int unsigned timeout_limit;
    bit capture_ok;

    phase.raise_objection(this);
    wait (env_cfg.phy_cfg.vif.rst_n === 1'b1);

    if (env == null || env_cfg == null || env.phy_ag == null ||
        env.phy_ag.sequencer == null || env.usb_ag == null ||
        env.usb_ag.sequencer == null || env.tx_wire_checker == null ||
        env.scoreboard == null)
      `uvm_fatal("LOOPBACK_RANDOM", "Both active agents, TX wire checker and scoreboard are required")

    if (!$value$plusargs("LOOPBACK_RANDOM_PACKETS=%d", num_packets))
      num_packets = 25;
    if (num_packets == 0)
      `uvm_fatal("LOOPBACK_RANDOM", "LOOPBACK_RANDOM_PACKETS must be greater than zero")

    // Require comparison for every speed. score_hs_rx allows the expected
    // peer packet to enter the scoreboard at HS as well. If the DUT has no
    // HS RX path, the missing RX EOP is deliberately reported below.
    env.scoreboard.require_expected_rx = 1'b1;
    env.usb_ag.score_hs_rx = 1'b1;

    total_tx_bytes = 0;
    total_rx_bytes = 0;
    loopback_rx_pass = 0;
    loopback_rx_fail = 0;
    have_previous_packet_speed = 1'b0;
    previous_packet_speed = FS;
    ls_packet_count = 0;
    fs_packet_count = 0;
    hs_packet_count = 0;

    `uvm_info("LOOPBACK_RANDOM", $sformatf(
      "Starting per-packet speed/payload constrained-random TX-to-peer-to-RX loopback: packets=%0d",
      num_packets), UVM_LOW)

    for (int unsigned packet_index = 0; packet_index < num_packets; packet_index++) begin
      rand_cfg = usb_phy_tx_rand_packet_cfg::type_id::create(
                   $sformatf("loopback_rand_cfg_%0d", packet_index));
      if (!rand_cfg.randomize() with {
            speed inside {LS, FS, HS};
            if (have_previous_packet_speed) speed != previous_packet_speed;
          })
        `uvm_fatal("LOOPBACK_RANDOM", $sformatf("Packet randomization failed at packet %0d", packet_index))

      select_packet_speed(rand_cfg.speed);
      previous_packet_speed = rand_cfg.speed;
      have_previous_packet_speed = 1'b1;
      case (rand_cfg.speed)
        LS: ls_packet_count++;
        FS: fs_packet_count++;
        HS: hs_packet_count++;
        default: `uvm_fatal("LOOPBACK_RANDOM", "Randomizer produced unsupported speed")
      endcase

      // Remove any stale bytes before starting the next independent TX packet.
      while (wire_bytes.try_get(stale_tr)) begin end
      observed_bytes.delete();
      capture_ok = 1'b1;

      tx_seq = usb_phy_random_tx_seq::type_id::create(
                 $sformatf("loopback_tx_seq_%0d", packet_index));
      tx_seq.packet_speed          = rand_cfg.speed;
      tx_seq.packet_sof            = rand_cfg.sof_packet;
      tx_seq.first_delay_cycles    = rand_cfg.first_delay_cycles;
      tx_seq.inter_byte_gap_cycles = rand_cfg.inter_byte_gap_cycles;
      tx_seq.transaction_id_base   = packet_index * 64;
      foreach (rand_cfg.payload[i])
        tx_seq.payload.push_back(rand_cfg.payload[i]);

      before_tx_packets = env.tx_wire_checker.packets_checked;
      before_tx_bytes   = env.scoreboard.serial_tx_bytes_checked;

      `uvm_info("LOOPBACK_RANDOM_PACKET", $sformatf(
        "packet=%0d/%0d speed=%s length=%0d first_delay=%0d inter_byte_gap=%0d SOF=%0b EOP_SE0=%0d",
        packet_index+1, num_packets, rand_cfg.speed.name(),
        rand_cfg.payload.size(), rand_cfg.first_delay_cycles,
        rand_cfg.inter_byte_gap_cycles, rand_cfg.sof_packet,
        rand_cfg.eop_se0_bits), UVM_MEDIUM)

      // DUT -> physical bus TX.
      tx_seq.start(env.phy_ag.sequencer);
      total_tx_bytes += rand_cfg.payload.size();

      timeout = 0;
      while (timeout < 10000 &&
             (env.tx_wire_checker.packets_checked != before_tx_packets + 1 ||
              env.scoreboard.serial_tx_bytes_checked < before_tx_bytes + rand_cfg.payload.size())) begin
        @(posedge env_cfg.phy_cfg.vif.clk);
        timeout++;
      end

      if (env.tx_wire_checker.packets_checked != before_tx_packets + 1) begin
        `uvm_error("LOOPBACK_RANDOM", $sformatf(
          "DUT TX packet %0d did not complete at the physical pins", packet_index))
        capture_ok = 1'b0;
      end

      // Capture bytes decoded from the actual DUT pins, not the original
      // randomized SIE payload. This makes the replay independent.
      if (capture_ok) begin
        for (int unsigned i = 0; i < rand_cfg.payload.size(); i++) begin
          bit got_byte;
          timeout = 0;
          got_byte = 1'b0;
          while (!got_byte && timeout < 10000) begin
            got_byte = wire_bytes.try_get(observed_tr);
            if (!got_byte) begin
              @(posedge env_cfg.phy_cfg.vif.clk);
              timeout++;
            end
          end

          if (!got_byte) begin
            `uvm_error("LOOPBACK_RANDOM", $sformatf(
              "No decoded DUT TX byte available for packet=%0d byte=%0d",
              packet_index, i))
            capture_ok = 1'b0;
            break;
          end

          if (observed_tr.speed != rand_cfg.speed ||
              observed_tr.sop != (i == 0) ||
              observed_tr.eop != (i == rand_cfg.payload.size()-1)) begin
            `uvm_error("LOOPBACK_RANDOM", $sformatf(
              "Wire decode marker/speed mismatch packet=%0d byte=%0d",
              packet_index, i))
            capture_ok = 1'b0;
          end

          if (observed_tr.data !== rand_cfg.payload[i]) begin
            `uvm_error("LOOPBACK_RANDOM", $sformatf(
              "DUT TX wire byte mismatch packet=%0d byte=%0d expected=%02h actual=%02h",
              packet_index, i, rand_cfg.payload[i], observed_tr.data))
          end

          observed_bytes.push_back(observed_tr.data);
        end
      end

      if (capture_ok && observed_bytes.size() == rand_cfg.payload.size()) begin
        // Allow the local receive path to reacquire stable idle before the
        // external peer starts the replay packet.
        repeat ((12 + rand_cfg.idle_extra_bit_times) *
                env_cfg.usb_bfm_cfg.default_bit_time_cycles)
          @(posedge env_cfg.phy_cfg.vif.clk);

        before_rx_eop  = env.scoreboard.rx_eop_count;
        before_rx_bytes = env.scoreboard.rx_byte_count;

        // Peer -> DUT RX. The peer transmits the byte stream decoded from the
        // DUT's pins, rather than copying the original source payload.
        env.usb_ag.send_packet(observed_bytes,
                               rand_cfg.eop_se0_bits,
                               rand_cfg.sof_packet);

        case (env_cfg.speed)
          LS: timeout_limit = 500000;
          FS: timeout_limit = 80000;
          HS: timeout_limit = 10000;
          default: timeout_limit = 500000;
        endcase

        timeout = 0;
        while (timeout < timeout_limit &&
               (env.scoreboard.rx_eop_count != before_rx_eop + 1 ||
                env.scoreboard.rx_byte_count < before_rx_bytes + rand_cfg.payload.size())) begin
          @(posedge env_cfg.phy_cfg.vif.clk);
          timeout++;
        end

        if (env.scoreboard.rx_eop_count == before_rx_eop + 1 &&
            env.scoreboard.rx_byte_count == before_rx_bytes + rand_cfg.payload.size()) begin
          loopback_rx_pass++;
          total_rx_bytes += rand_cfg.payload.size();
          `uvm_info("LOOPBACK_RANDOM_PACKET", $sformatf(
            "packet=%0d RX PASS speed=%s bytes=%0d",
            packet_index, rand_cfg.speed.name(), rand_cfg.payload.size()), UVM_LOW)
        end
        else begin
          loopback_rx_fail++;
          `uvm_error("LOOPBACK_RANDOM", $sformatf(
            "Peer replay did not complete at DUT RX: packet=%0d speed=%s expected_bytes=%0d observed_byte_delta=%0d RX_EOP_delta=%0d timeout=%0d",
            packet_index, rand_cfg.speed.name(), rand_cfg.payload.size(),
            env.scoreboard.rx_byte_count-before_rx_bytes,
            env.scoreboard.rx_eop_count-before_rx_eop, timeout))
        end
      end
      else begin
        loopback_rx_fail++;
        `uvm_error("LOOPBACK_RANDOM", $sformatf(
          "Skipping peer replay because DUT TX wire capture was incomplete for packet=%0d",
          packet_index))
      end
    end

    repeat (5) @(posedge env_cfg.phy_cfg.vif.clk);

    `uvm_info("LOOPBACK_RANDOM_SUMMARY", $sformatf(
      "packets=%0d LS_packets=%0d FS_packets=%0d HS_packets=%0d RX_pass=%0d RX_fail=%0d TX_payload_bytes=%0d RX_payload_bytes=%0d",
      num_packets, ls_packet_count, fs_packet_count, hs_packet_count,
      loopback_rx_pass, loopback_rx_fail, total_tx_bytes, total_rx_bytes), UVM_LOW)

    phase.drop_objection(this);
  endtask
endclass

