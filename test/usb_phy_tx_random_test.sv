// New standalone constrained-random TX test.
// Existing directed tests are not modified.

class usb_phy_tx_rand_packet_cfg extends uvm_object;
  `uvm_object_utils(usb_phy_tx_rand_packet_cfg)

  // Speed is randomized independently for each packet. The test changes
  // speed only after the previous packet and bus activity have completed.
  rand speed_t speed;

  // Every payload byte is randomized independently.
  rand byte unsigned payload[];
  rand int unsigned first_delay_cycles;
  rand int unsigned inter_byte_gap_cycles;
  rand bit sof_packet;
  rand int unsigned eop_se0_bits;
  rand int unsigned idle_extra_bit_times;

  constraint c_speed {
    speed inside {LS, FS, HS};
  }

  constraint c_payload_size {
    payload.size() inside {[1:64]};
  }

  constraint c_first_delay {
    first_delay_cycles inside {[0:20]};
  }

  // The PHY has a direct SIE-to-PISO path and no TX byte FIFO.
  // At HS, the 60 MHz SIE must provide one byte every 8 clocks.
  // Any additional randomized inter-byte gap can starve the PISO and
  // create an unintended mid-packet underrun. Keep the HS gap at zero.
  // LS/FS have slower bit rates, so their legal idle gaps remain randomized.
  constraint c_inter_byte_gap {
    if (speed == HS)
      inter_byte_gap_cycles == 0;
    else
      inter_byte_gap_cycles inside {[0:10]};
  }

  constraint c_eop_se0_bits {
    eop_se0_bits inside {[1:3]};
  }

  constraint c_idle_extra_bit_times {
    idle_extra_bit_times inside {[0:8]};
  }

  // This PHY uses the longer HS EOP when sof_packet is asserted.
  constraint c_sof_speed {
    if (speed != HS)
      sof_packet == 1'b0;
    else
      sof_packet dist {1'b0 := 9, 1'b1 := 1};
  }

  function new(string name = "usb_phy_tx_rand_packet_cfg");
    super.new(name);
  endfunction
endclass


// New sequence used only by the new random TX and loopback tests.
// It drives each randomized payload byte through the existing PHY sequencer.
class usb_phy_random_tx_seq extends uvm_sequence #(phy_transaction);
  `uvm_object_utils(usb_phy_random_tx_seq)

  byte unsigned payload[$];
  speed_t packet_speed = FS;
  bit packet_sof = 1'b0;
  int unsigned first_delay_cycles = 0;
  int unsigned inter_byte_gap_cycles = 0;
  int unsigned transaction_id_base = 0;

  function new(string name = "usb_phy_random_tx_seq");
    super.new(name);
  endfunction

  virtual task body();
    phy_transaction req;

    if (payload.size() == 0)
      `uvm_fatal("TX_RAND_SEQ", "Random TX sequence received an empty payload")

    if (!(packet_speed inside {LS, FS, HS}))
      `uvm_fatal("TX_RAND_SEQ", $sformatf("Invalid speed=%0d", packet_speed))

    if (packet_speed != HS && packet_sof)
      `uvm_fatal("TX_RAND_SEQ", "SOF EOP mode is supported only at HS")

    foreach (payload[i]) begin
      req = phy_transaction::type_id::create($sformatf("rand_tx_req_%0d", i));
      start_item(req);

      // Initialize every transaction field explicitly.
      req.speed            = packet_speed;
      req.data             = payload[i];
      req.valid            = 1'b1;
      req.ready            = 1'b0;
      req.sop              = (i == 0);
      req.eop              = (i == payload.size()-1);
      req.sof_packet       = (i == 0) ? packet_sof : 1'b0;
      req.delay_cycles     = (i == 0) ? first_delay_cycles : 0;
      req.valid_gap_cycles = (i == payload.size()-1) ? 0 : inter_byte_gap_cycles;
      req.transaction_id   = transaction_id_base + i;
      req.rx_error         = 1'b0;
      req.rx_stuff_err     = 1'b0;
      req.rx_align_err     = 1'b0;
      req.rx_line_err      = 1'b0;
      req.rx_sync_err      = 1'b0;
      req.rx_bus_reset     = 1'b0;
      req.rx_eb_overflow   = 1'b0;

      finish_item(req);
    end
  endtask
endclass


class usb_phy_tx_random_test extends usb_phy_base_test;
  `uvm_component_utils(usb_phy_tx_random_test)

  int unsigned num_packets;
  int unsigned total_payload_bytes;
  int unsigned start_tx_packets;
  int unsigned start_tx_bytes;
  speed_t previous_packet_speed;
  bit have_previous_packet_speed;
  int unsigned ls_packet_count;
  int unsigned fs_packet_count;
  int unsigned hs_packet_count;

  // Change PHY/BFM operating speed only between packets, while the bus is idle.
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
      `uvm_fatal("TX_RANDOM_SPEED", "Bus did not return to idle; refusing to change speed")

    @(negedge vif.clk);
    env_cfg.set_speed(next_speed);
    vif.usb_speed = next_speed;
    repeat (8) @(posedge vif.clk);

    `uvm_info("TX_RANDOM_SPEED", $sformatf(
      "Selected packet speed=%s (%0d) after %0d idle clocks",
      next_speed.name(), next_speed, idle_wait), UVM_LOW)
  endtask

  function new(string name = "usb_phy_tx_random_test",
               uvm_component parent = null);
    super.new(name, parent);
    num_packets = 100;
  endfunction

  virtual task run_phase(uvm_phase phase);
    usb_phy_tx_rand_packet_cfg rand_cfg;
    usb_phy_random_tx_seq tx_seq;
    int unsigned before_packets;
    int unsigned before_bytes;
    int unsigned timeout;

    phase.raise_objection(this);
    wait (env_cfg.phy_cfg.vif.rst_n === 1'b1);

    if (env == null || env_cfg == null || env.phy_ag == null ||
        env.phy_ag.sequencer == null || env.tx_wire_checker == null ||
        env.scoreboard == null)
      `uvm_fatal("TX_RANDOM", "PHY sequencer, TX wire checker and scoreboard are required")

    if (!$value$plusargs("TX_RANDOM_PACKETS=%d", num_packets))
      num_packets = 100;
    if (num_packets == 0)
      `uvm_fatal("TX_RANDOM", "TX_RANDOM_PACKETS must be greater than zero")

    start_tx_packets    = env.tx_wire_checker.packets_checked;
    start_tx_bytes      = env.scoreboard.serial_tx_bytes_checked;
    total_payload_bytes = 0;
    have_previous_packet_speed = 1'b0;
    previous_packet_speed = FS;
    ls_packet_count = 0;
    fs_packet_count = 0;
    hs_packet_count = 0;

    `uvm_info("TX_RANDOM", $sformatf(
      "Starting per-packet speed/payload constrained-random TX: packets=%0d",
      num_packets), UVM_LOW)

    for (int unsigned packet_index = 0; packet_index < num_packets; packet_index++) begin
      rand_cfg = usb_phy_tx_rand_packet_cfg::type_id::create(
                   $sformatf("tx_rand_cfg_%0d", packet_index));
      if (!rand_cfg.randomize() with {
            speed inside {LS, FS, HS};
            if (have_previous_packet_speed) speed != previous_packet_speed;
          })
        `uvm_fatal("TX_RANDOM", $sformatf("Packet configuration randomization failed at packet %0d", packet_index))

      select_packet_speed(rand_cfg.speed);
      previous_packet_speed = rand_cfg.speed;
      have_previous_packet_speed = 1'b1;
      case (rand_cfg.speed)
        LS: ls_packet_count++;
        FS: fs_packet_count++;
        HS: hs_packet_count++;
        default: `uvm_fatal("TX_RANDOM", "Randomizer produced unsupported speed")
      endcase

      tx_seq = usb_phy_random_tx_seq::type_id::create(
                 $sformatf("tx_random_seq_%0d", packet_index));
      tx_seq.packet_speed           = rand_cfg.speed;
      tx_seq.packet_sof             = rand_cfg.sof_packet;
      tx_seq.first_delay_cycles     = rand_cfg.first_delay_cycles;
      tx_seq.inter_byte_gap_cycles  = rand_cfg.inter_byte_gap_cycles;
      tx_seq.transaction_id_base    = packet_index * 64;
      foreach (rand_cfg.payload[i])
        tx_seq.payload.push_back(rand_cfg.payload[i]);

      before_packets = env.tx_wire_checker.packets_checked;
      before_bytes   = env.scoreboard.serial_tx_bytes_checked;

      `uvm_info("TX_RANDOM_PACKET", $sformatf(
        "packet=%0d/%0d speed=%s length=%0d first_delay=%0d inter_byte_gap=%0d SOF=%0b",
        packet_index+1, num_packets, rand_cfg.speed.name(),
        rand_cfg.payload.size(), rand_cfg.first_delay_cycles,
        rand_cfg.inter_byte_gap_cycles, rand_cfg.sof_packet), UVM_MEDIUM)

      tx_seq.start(env.phy_ag.sequencer);
      total_payload_bytes += rand_cfg.payload.size();

      // Wait until the independent pin-level checker and scoreboard consume
      // the packet reconstructed from the DUT's actual D+/D- output.
      timeout = 0;
      while (timeout < 10000 &&
             (env.tx_wire_checker.packets_checked != before_packets + 1 ||
              env.scoreboard.serial_tx_bytes_checked < before_bytes + rand_cfg.payload.size())) begin
        @(posedge env_cfg.phy_cfg.vif.clk);
        timeout++;
      end

      if (env.tx_wire_checker.packets_checked != before_packets + 1)
        `uvm_error("TX_RANDOM", $sformatf(
          "TX packet %0d was not checked at the pins", packet_index))

      if (env.scoreboard.serial_tx_bytes_checked != before_bytes + rand_cfg.payload.size())
        `uvm_error("TX_RANDOM", $sformatf(
          "TX packet %0d byte count mismatch: expected=%0d actual_delta=%0d",
          packet_index, rand_cfg.payload.size(),
          env.scoreboard.serial_tx_bytes_checked-before_bytes))
    end

    repeat (5) @(posedge env_cfg.phy_cfg.vif.clk);

    `uvm_info("TX_RANDOM_SUMMARY", $sformatf(
      "packets_requested=%0d packets_checked=%0d LS_packets=%0d FS_packets=%0d HS_packets=%0d payload_bytes=%0d bytes_checked=%0d",
      num_packets,
      env.tx_wire_checker.packets_checked-start_tx_packets,
      ls_packet_count, fs_packet_count, hs_packet_count,
      total_payload_bytes,
      env.scoreboard.serial_tx_bytes_checked-start_tx_bytes), UVM_LOW)

    phase.drop_objection(this);
  endtask
endclass

