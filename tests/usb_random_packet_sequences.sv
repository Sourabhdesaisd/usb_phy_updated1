// Random USB 2.0 packet-format and transaction sequences.
//
// This file is included in usb_tb_pkg.sv after usb_tests.sv so that
// usb_base_test, usb_env, usb_scoreboard and both agent sequencers exist.
//
// The PHY SIE interface carries packet bytes. Therefore each usb_packet.data
// queue contains the complete packet bytes after SYNC and before EOP:
//   Token:     PID + token field + CRC5
//   SOF:       PID + frame field + CRC5
//   Data:      PID + payload + CRC16
//   Handshake: PID only
// The existing usb_model adds SYNC, bit stuffing, NRZI and EOP.

// -----------------------------------------------------------------------------
// Packet and transaction kinds
// -----------------------------------------------------------------------------
typedef enum int unsigned {
  USB_PKT_OUT_TOKEN,
  USB_PKT_IN_TOKEN,
  USB_PKT_SETUP_TOKEN,
  USB_PKT_SOF,
  USB_PKT_DATA0,
  USB_PKT_DATA1,
  USB_PKT_SETUP_DATA,
  USB_PKT_ACK,
  USB_PKT_NAK,
  USB_PKT_STALL,
  USB_PKT_PING,
  USB_PKT_NYET
} usb_pkt_kind_e;

typedef enum int unsigned {
  USB_TXN_OUT,
  USB_TXN_IN,
  USB_TXN_SETUP,
  USB_TXN_SOF,
  USB_TXN_PING
} usb_txn_kind_e;

// PID values are package-scope constants so they are usable by all sequences.
localparam byte unsigned USB_PID_OUT   = 8'hE1;
localparam byte unsigned USB_PID_IN    = 8'h69;
localparam byte unsigned USB_PID_SETUP = 8'h2D;
localparam byte unsigned USB_PID_SOF   = 8'hA5;
localparam byte unsigned USB_PID_DATA0 = 8'hC3;
localparam byte unsigned USB_PID_DATA1 = 8'h4B;
localparam byte unsigned USB_PID_ACK   = 8'hD2;
localparam byte unsigned USB_PID_NAK   = 8'h5A;
localparam byte unsigned USB_PID_STALL = 8'h1E;
localparam byte unsigned USB_PID_NYET  = 8'h96;
localparam byte unsigned USB_PID_PING  = 8'hB4;

// -----------------------------------------------------------------------------
// Packet factory. Uses the project's existing USB DATA CRC16 implementation.
// -----------------------------------------------------------------------------
class usb_random_packet_factory;

  // USB CRC5: reflected polynomial representation 5'h14, init 5'h1F,
  // complemented result. protected_field[0] is transmitted first.
  static function bit [4:0] crc5_usb(input bit [10:0] protected_field);
    bit [4:0] crc;
    bit mix;

    crc = 5'h1F;
    for (int i = 0; i < 11; i++) begin
      mix = crc[0] ^ protected_field[i];
      crc = crc >> 1;
      if (mix)
        crc = crc ^ 5'h14;
    end
    return ~crc;
  endfunction

  static function void fill_random_payload(
      ref byte unsigned payload[$],
      input int unsigned length
  );
    payload.delete();
    for (int i = 0; i < length; i++)
      payload.push_back(byte'($urandom_range(255, 0)));
  endfunction

  // OUT, IN, SETUP and PING token format:
  // PID + ADDR[6:0]/ENDP[0] + ENDP[3:1]/CRC5[4:0].
  static function usb_packet make_token(
      input speed_t speed,
      input byte unsigned pid,
      input bit [6:0] address,
      input bit [3:0] endpoint
  );
    usb_packet p;
    bit [10:0] token_field;
    bit [4:0] crc;

    if ((pid != USB_PID_OUT) && (pid != USB_PID_IN) &&
        (pid != USB_PID_SETUP) && (pid != USB_PID_PING))
      $fatal(1, "make_token: unsupported token PID 0x%02x", pid);

    if ((pid == USB_PID_SETUP) && (endpoint != 4'd0))
      $fatal(1, "make_token: SETUP token must use endpoint zero");

    if ((pid == USB_PID_PING) && (speed != HS))
      $fatal(1, "make_token: PING is high-speed only");

    p = usb_packet::type_id::create("random_token_packet");
    p.speed = speed;
    p.sof = 1'b0;
    p.gap_clks = 0;

    token_field = {endpoint, address};
    crc = crc5_usb(token_field);

    p.data.push_back(pid);
    p.data.push_back(token_field[7:0]);
    p.data.push_back({crc, token_field[10:8]});
    return p;
  endfunction

  static function usb_packet make_sof(
      input speed_t speed,
      input bit [10:0] frame_number
  );
    usb_packet p;
    bit [4:0] crc;

    if (speed == LS)
      $fatal(1, "make_sof: SOF is not supported at low speed");

    p = usb_packet::type_id::create("random_sof_packet");
    p.speed = speed;
    p.sof = 1'b1;
    p.gap_clks = 0;

    crc = crc5_usb(frame_number);
    p.data.push_back(USB_PID_SOF);
    p.data.push_back(frame_number[7:0]);
    p.data.push_back({crc, frame_number[10:8]});
    return p;
  endfunction

  static function usb_packet make_data_packet(
      input speed_t speed,
      input byte unsigned data_pid,
      input byte unsigned payload[$]
  );
    usb_packet p;
    bit [15:0] crc;

    if ((data_pid != USB_PID_DATA0) && (data_pid != USB_PID_DATA1))
      $fatal(1, "make_data_packet: PID must be DATA0 or DATA1");

    p = usb_packet::type_id::create("random_data_packet");
    p.speed = speed;
    p.sof = 1'b0;
    p.gap_clks = 0;

    crc = usb_packet_builder::crc16(payload);
    p.data.push_back(data_pid);
    foreach (payload[i])
      p.data.push_back(payload[i]);
    p.data.push_back(crc[7:0]);
    p.data.push_back(crc[15:8]);
    return p;
  endfunction

  // A SETUP data stage is DATA0 with exactly eight setup-request bytes.
  static function usb_packet make_setup_data(
      input speed_t speed,
      input byte unsigned bm_request_type,
      input byte unsigned b_request,
      input bit [15:0] w_value,
      input bit [15:0] w_index,
      input bit [15:0] w_length
  );
    byte unsigned setup_payload[$];

    setup_payload.push_back(bm_request_type);
    setup_payload.push_back(b_request);
    setup_payload.push_back(w_value[7:0]);
    setup_payload.push_back(w_value[15:8]);
    setup_payload.push_back(w_index[7:0]);
    setup_payload.push_back(w_index[15:8]);
    setup_payload.push_back(w_length[7:0]);
    setup_payload.push_back(w_length[15:8]);

    return make_data_packet(speed, USB_PID_DATA0, setup_payload);
  endfunction

  static function usb_packet make_handshake(
      input speed_t speed,
      input byte unsigned pid
  );
    usb_packet p;

    if ((pid != USB_PID_ACK) && (pid != USB_PID_NAK) &&
        (pid != USB_PID_STALL) && (pid != USB_PID_NYET))
      $fatal(1, "make_handshake: unsupported handshake PID 0x%02x", pid);

    if ((pid == USB_PID_NYET) && (speed != HS))
      $fatal(1, "make_handshake: NYET is high-speed only");

    p = usb_packet::type_id::create("random_handshake_packet");
    p.speed = speed;
    p.sof = 1'b0;
    p.gap_clks = 0;
    p.data.push_back(pid);
    return p;
  endfunction

  static function void get_supported_packet_kinds(
      input speed_t speed,
      ref usb_pkt_kind_e kinds[$]
  );
    kinds.delete();
    kinds.push_back(USB_PKT_OUT_TOKEN);
    kinds.push_back(USB_PKT_IN_TOKEN);
    kinds.push_back(USB_PKT_SETUP_TOKEN);
    kinds.push_back(USB_PKT_DATA0);
    kinds.push_back(USB_PKT_DATA1);
    kinds.push_back(USB_PKT_SETUP_DATA);
    kinds.push_back(USB_PKT_ACK);
    kinds.push_back(USB_PKT_NAK);
    kinds.push_back(USB_PKT_STALL);

    if (speed != LS)
      kinds.push_back(USB_PKT_SOF);

    if (speed == HS) begin
      kinds.push_back(USB_PKT_PING);
      kinds.push_back(USB_PKT_NYET);
    end
  endfunction

  static function usb_packet make_random_packet(
      input speed_t speed,
      input usb_pkt_kind_e kind
  );
    usb_packet p;
    byte unsigned payload[$];
    bit [6:0] address;
    bit [3:0] endpoint;
    bit [10:0] frame_number;
    int unsigned payload_length;

    address = $urandom_range(127, 1);
    endpoint = (speed == LS) ?
               $urandom_range(2, 0) :
               $urandom_range(15, 0);
    payload_length = $urandom_range(8, 0);
    fill_random_payload(payload, payload_length);

    case (kind)
      USB_PKT_OUT_TOKEN:
        p = make_token(speed, USB_PID_OUT, address, endpoint);

      USB_PKT_IN_TOKEN:
        p = make_token(speed, USB_PID_IN, address, endpoint);

      USB_PKT_SETUP_TOKEN:
        p = make_token(speed, USB_PID_SETUP, address, 4'd0);

      USB_PKT_SOF: begin
        frame_number = $urandom_range(2047, 0);
        p = make_sof(speed, frame_number);
      end

      USB_PKT_DATA0:
        p = make_data_packet(speed, USB_PID_DATA0, payload);

      USB_PKT_DATA1:
        p = make_data_packet(speed, USB_PID_DATA1, payload);

      USB_PKT_SETUP_DATA:
        p = make_setup_data(
              speed,
              8'h80,                         // device-to-host, standard, device
              8'h06,                         // GET_DESCRIPTOR
              {8'h01, byte'($urandom_range(3, 0))}, // DEVICE descriptor, index
              16'h0000,
              16'd18
            );

      USB_PKT_ACK:
        p = make_handshake(speed, USB_PID_ACK);

      USB_PKT_NAK:
        p = make_handshake(speed, USB_PID_NAK);

      USB_PKT_STALL:
        p = make_handshake(speed, USB_PID_STALL);

      USB_PKT_PING:
        p = make_token(speed, USB_PID_PING, address, endpoint);

      USB_PKT_NYET:
        p = make_handshake(speed, USB_PID_NYET);

      default:
        $fatal(1, "make_random_packet: unsupported kind %0d", kind);
    endcase

    return p;
  endfunction

  static function void get_supported_transaction_kinds(
      input speed_t speed,
      ref usb_txn_kind_e kinds[$]
  );
    kinds.delete();
    kinds.push_back(USB_TXN_OUT);
    kinds.push_back(USB_TXN_IN);
    kinds.push_back(USB_TXN_SETUP);
    if (speed != LS)
      kinds.push_back(USB_TXN_SOF);
    if (speed == HS)
      kinds.push_back(USB_TXN_PING);
  endfunction

endclass

// -----------------------------------------------------------------------------
// One sequence item transfer. Can run on either sie_sequencer or usb_sequencer.
// -----------------------------------------------------------------------------
class usb_packet_item_seq extends uvm_sequence #(usb_packet);
  `uvm_object_utils(usb_packet_item_seq)

  usb_packet pkt;

  function new(string name = "usb_packet_item_seq");
    super.new(name);
  endfunction

  task body();
    if (pkt == null)
      `uvm_fatal("USB_PKT_SEQ", "pkt was not assigned before starting sequence")
    start_item(pkt);
    finish_item(pkt);
  endtask
endclass

// -----------------------------------------------------------------------------
// Random individual packet-format sequence.
// Start on env.sie.sqr for DUT TX or env.usb.sqr for external-peer RX stimulus.
// It guarantees one packet of every packet kind supported at the selected speed
// before selecting additional packet kinds randomly.
// -----------------------------------------------------------------------------
class usb_random_packet_seq extends uvm_sequence #(usb_packet);
  `uvm_object_utils(usb_random_packet_seq)

  speed_t speed = FS;
  int unsigned packet_count = 50;
  bit drive_external_peer = 1'b0;
  bit random_speed_each_packet = 1'b0;
  virtual usb_if vif;
  int unsigned packet_kind_count[12];
  int unsigned packet_speed_kind_count[3][12];

  function new(string name = "usb_random_packet_seq");
    super.new(name);
  endfunction

  // This project has a 480 MHz PHY clock. Change speed only after all TX/RX
  // activity has drained. HS idle is represented by SE0 at this digital CDR
  // boundary; FS J=10 and LS J=01.
  task set_speed_when_bus_idle(input speed_t next_speed);
    int unsigned watchdog;
    int unsigned settle_clks;

    watchdog = 0;
    while (!((vif.tx_valid   === 1'b0) &&
             (vif.sie_valid  === 1'b0) &&
             (vif.rx_active  === 1'b0) &&
             (vif.rx_valid   === 1'b0))) begin
      @(negedge vif.clk);
      watchdog++;
      if (watchdog > 1000000)
        `uvm_fatal("USB_RAND_SPEED_IDLE",
          $sformatf("Bus did not become idle before speed change to %0d",next_speed))
    end

    repeat (8) @(negedge vif.clk);
    if (!((vif.tx_valid  === 1'b0) &&
          (vif.sie_valid === 1'b0) &&
          (vif.rx_active === 1'b0) &&
          (vif.rx_valid  === 1'b0)))
      `uvm_fatal("USB_RAND_SPEED_RACE","TX/RX became active at speed-change boundary")

    vif.speed = next_speed;
    case (next_speed)
      HS: {vif.analog_dp,vif.analog_dm} = 2'b00;
      FS: {vif.analog_dp,vif.analog_dm} = 2'b10;
      LS: {vif.analog_dp,vif.analog_dm} = 2'b01;
      default: `uvm_fatal("USB_RAND_SPEED","Invalid speed enum")
    endcase
    // Give the CDR/RX line-state logic a full eight bit-times at the new
    // selected rate with the new idle polarity before the next packet starts.
    settle_clks = usb_model::clocks_per_bit(next_speed) * 8;
    repeat (settle_clks) @(negedge vif.clk);
    if (!((vif.tx_valid  === 1'b0) &&
          (vif.sie_valid === 1'b0)))
      `uvm_fatal("USB_RAND_SPEED_SETTLE", "TX became active during speed settle interval")
    speed = next_speed;
  endtask

  task send_packet_kind(input speed_t packet_speed,
                        input usb_pkt_kind_e selected_kind,
                        input int unsigned packet_index);
    usb_packet p;
    int unsigned cpb;

    if (random_speed_each_packet)
      set_speed_when_bus_idle(packet_speed);
    else begin
      if (vif.speed !== packet_speed)
        `uvm_fatal("USB_RAND_SPEED_FIXED","Fixed-speed sequence and interface speed differ")
      speed = packet_speed;
    end

    p = usb_random_packet_factory::make_random_packet(packet_speed,selected_kind);
    start_item(p);
    finish_item(p);

    packet_kind_count[selected_kind]++;
    packet_speed_kind_count[int'(packet_speed)][int'(selected_kind)]++;

    // The SIE driver completes on final-byte acceptance, not wire EOP. Allow
    // TX to finish; the USB peer already drives the entire RX waveform before
    // item_done, and this additional settling interval drains RX status.
    cpb = usb_model::clocks_per_bit(packet_speed);
    if (drive_external_peer)
      repeat (2000) @(negedge vif.clk);
    else
      repeat ((p.data.size()*10 + 100)*cpb + 100) @(negedge vif.clk);

    `uvm_info("USB_RAND_PKT",
      $sformatf("packet=%0d kind=%0d bytes=%0d speed=%0d direction=%s",
                packet_index,selected_kind,p.data.size(),packet_speed,
                drive_external_peer ? "PEER_TO_DUT_RX" : "DUT_TX"),
      UVM_MEDIUM)
  endtask

  task body();
    usb_pkt_kind_e supported[$];
    usb_pkt_kind_e selected_kind;
    usb_pkt_kind_e plan_kind[$], swap_kind;
    speed_t selected_speed;
    speed_t plan_speed[$], swap_speed;
    int unsigned required_count;
    int unsigned packet_index;
    int unsigned s;
    int i, j;

    if (vif == null)
      `uvm_fatal("USB_RAND_SEQ", "virtual usb_if was not assigned")
    if (packet_count == 0)
      `uvm_fatal("USB_RAND_SEQ", "packet_count must be greater than zero")

    foreach (packet_kind_count[i]) packet_kind_count[i] = 0;
    foreach (packet_speed_kind_count[i,j]) packet_speed_kind_count[i][j] = 0;

    packet_index = 0;

    if (random_speed_each_packet) begin
      // Mandatory coverage: one of every packet kind legal at each speed.
      // LS has 9 kinds, FS 10 and HS 12: minimum 31 packets.
      required_count = 0;
      for (s=0;s<3;s++) begin
        selected_speed = speed_t'(s);
        usb_random_packet_factory::get_supported_packet_kinds(selected_speed,supported);
        required_count += supported.size();
      end
      if (packet_count < required_count)
        `uvm_fatal("USB_RAND_SEQ_COVERAGE",
          $sformatf("PACKETS=%0d; random-speed packet test needs at least %0d for LS/FS/HS packet-kind coverage",packet_count,required_count))

      // Build the complete legal speed/kind matrix, then shuffle it so the
      // mandatory coverage packets also exercise randomized speed transitions.
      plan_speed.delete();
      plan_kind.delete();
      for (s=0;s<3;s++) begin
        selected_speed = speed_t'(s);
        usb_random_packet_factory::get_supported_packet_kinds(selected_speed,supported);
        foreach (supported[k]) begin
          plan_speed.push_back(selected_speed);
          plan_kind.push_back(supported[k]);
        end
      end
      for (i=int'(plan_speed.size())-1;i>0;i--) begin
        j=$urandom_range(i,0);
        swap_speed=plan_speed[i];
        plan_speed[i]=plan_speed[j];
        plan_speed[j]=swap_speed;
        swap_kind=plan_kind[i];
        plan_kind[i]=plan_kind[j];
        plan_kind[j]=swap_kind;
      end
      foreach (plan_speed[k]) begin
        send_packet_kind(plan_speed[k],plan_kind[k],packet_index);
        packet_index++;
      end

      // Remaining packets choose speed and legal packet kind independently.
      while (packet_index < packet_count) begin
        selected_speed = speed_t'($urandom_range(2,0));
        usb_random_packet_factory::get_supported_packet_kinds(selected_speed,supported);
        selected_kind = supported[$urandom_range(supported.size()-1,0)];
        send_packet_kind(selected_speed,selected_kind,packet_index);
        packet_index++;
      end
    end
    else begin
      speed = vif.speed;
      usb_random_packet_factory::get_supported_packet_kinds(speed,supported);
      if (packet_count < supported.size())
        `uvm_fatal("USB_RAND_SEQ_COVERAGE",
          $sformatf("PACKETS=%0d is too small; need at least %0d to cover all packet kinds at speed=%0d",packet_count,supported.size(),speed))

      for (int unsigned i=0;i<packet_count;i++) begin
        if (i < supported.size())
          selected_kind = supported[i];
        else
          selected_kind = supported[$urandom_range(supported.size()-1,0)];
        send_packet_kind(speed,selected_kind,i);
      end
    end
  endtask
endclass

// -----------------------------------------------------------------------------
// Virtual transaction sequence. The external USB peer behaves as the host;
// the DUT SIE TX interface behaves as the device response path.
// It sends packet exchanges in legal packet order for the selected scenario.
// Endpoint readiness/configuration is an abstract testbench assumption because
// this DUT is a PHY, not a USB protocol controller.
// -----------------------------------------------------------------------------
class usb_random_transaction_vseq extends uvm_sequence #(uvm_sequence_item);
  `uvm_object_utils(usb_random_transaction_vseq)

  sie_sequencer sie_sqr;
  usb_sequencer usb_sqr;
  usb_scoreboard scb;
  virtual usb_if vif;

  speed_t speed = FS;
  int unsigned transaction_count = 50;
  bit random_speed_each_transaction = 1'b0;
  bit [10:0] next_frame_number = 11'd1;

  // Endpoint data-toggle state for generated OUT and IN transactions.
  // Zero means DATA0 is expected next; one means DATA1.
  bit out_toggle[128][16];
  bit in_toggle[128][16];

  function new(string name = "usb_random_transaction_vseq");
    super.new(name);
  endfunction

  task send_peer_packet(usb_packet p);
    usb_packet_item_seq seq;

    if (usb_sqr == null || scb == null || vif == null)
      `uvm_fatal("USB_VSEQ", "usb_sqr/scb/vif handle missing")

    scb.expected_rx++;
    seq = usb_packet_item_seq::type_id::create("peer_packet_seq");
    seq.pkt = p;
    seq.start(usb_sqr);

    // Allow RX control and elastic-buffer output to settle before next packet.
    repeat (2000) @(negedge vif.clk);
  endtask

  task send_device_packet(usb_packet p);
    usb_packet_item_seq seq;
    int unsigned cpb;

    if (sie_sqr == null || scb == null || vif == null)
      `uvm_fatal("USB_VSEQ", "sie_sqr/scb/vif handle missing")

    scb.expected_tx++;
    seq = usb_packet_item_seq::type_id::create("device_packet_seq");
    seq.pkt = p;
    seq.start(sie_sqr);

    // Match the project's send_tx() settling calculation.
    cpb = usb_model::clocks_per_bit(p.speed);
    repeat ((p.data.size()*10 + 100)*cpb + 100) @(negedge vif.clk);
  endtask

  task send_random_payload_packet(
      input byte unsigned pid,
      input int unsigned max_length
  );
    byte unsigned payload[$];
    usb_packet p;
    int unsigned length;

    length = $urandom_range(max_length, 0);
    usb_random_packet_factory::fill_random_payload(payload, length);
    p = usb_random_packet_factory::make_data_packet(speed, pid, payload);
    send_peer_packet(p);
  endtask

  task do_out_transaction();
    usb_packet p;
    byte unsigned response_pid;
    bit [6:0] address;
    bit [3:0] endpoint;
    byte unsigned data_pid;

    address = $urandom_range(127, 1);
    endpoint = (speed == LS) ? $urandom_range(2, 0) : $urandom_range(15, 1);

    p = usb_random_packet_factory::make_token(speed, 8'hE1, address, endpoint);
    send_peer_packet(p);

    data_pid = out_toggle[address][endpoint] ? USB_PID_DATA1 : USB_PID_DATA0;
    send_random_payload_packet(data_pid, 8);

    // ACK is the normal accepted response. NAK/STALL model endpoint states;
    // NYET is included only for HS OUT flow-control response testing.
    case ($urandom_range((speed == HS) ? 3 : 2, 0))
      0: response_pid = 8'hD2; // ACK
      1: response_pid = 8'h5A; // NAK
      2: response_pid = 8'h1E; // STALL
      default: response_pid = 8'h96; // NYET, HS only
    endcase

    p = usb_random_packet_factory::make_handshake(speed, response_pid);
    send_device_packet(p);

    // Accepted OUT data toggles on ACK; HS NYET also indicates the OUT
    // packet was accepted but the endpoint is not ready for another packet.
    if ((response_pid == USB_PID_ACK) || (response_pid == USB_PID_NYET))
      out_toggle[address][endpoint] = ~out_toggle[address][endpoint];
  endtask

  task do_in_transaction();
    usb_packet p;
    byte unsigned response_pid;
    bit [6:0] address;
    bit [3:0] endpoint;
    int unsigned response_choice;
    byte unsigned data_pid;

    address = $urandom_range(127, 1);
    endpoint = (speed == LS) ? $urandom_range(2, 0) : $urandom_range(15, 1);

    p = usb_random_packet_factory::make_token(speed, 8'h69, address, endpoint);
    send_peer_packet(p);

    response_choice = $urandom_range(3, 0);
    if (response_choice <= 1) begin
      data_pid = in_toggle[address][endpoint] ? USB_PID_DATA1 : USB_PID_DATA0;
      // Device returns the current DATA toggle; host ACK advances the toggle.
      begin
        byte unsigned payload[$];
        int unsigned length;
        length = $urandom_range(8, 0);
        usb_random_packet_factory::fill_random_payload(payload, length);
        p = usb_random_packet_factory::make_data_packet(speed, data_pid, payload);
      end
      send_device_packet(p);
      p = usb_random_packet_factory::make_handshake(speed, USB_PID_ACK);
      send_peer_packet(p);
      in_toggle[address][endpoint] = ~in_toggle[address][endpoint];
    end
    else begin
      response_pid = (response_choice == 2) ? 8'h5A : 8'h1E;
      p = usb_random_packet_factory::make_handshake(speed, response_pid);
      send_device_packet(p);
    end
  endtask

  task do_setup_transaction();
    usb_packet p;
    bit [6:0] address;
    bit [15:0] descriptor_value;
    bit [15:0] requested_length;

    address = $urandom_range(127, 1);

    p = usb_random_packet_factory::make_token(speed, 8'h2D, address, 4'd0);
    send_peer_packet(p);

    // Standard GET_DESCRIPTOR setup packet. It is always exactly 8 bytes
    // before the generated CRC16.
    descriptor_value = {8'h01, byte'($urandom_range(3, 0))};
    requested_length = 16'd18;
    p = usb_random_packet_factory::make_setup_data(
          speed, 8'h80, 8'h06, descriptor_value,
          16'h0000, requested_length
        );
    send_peer_packet(p);

    p = usb_random_packet_factory::make_handshake(speed, USB_PID_ACK);
    send_device_packet(p);

    // A successful SETUP stage initializes both EP0 data directions to DATA1.
    out_toggle[address][0] = 1'b1;
    in_toggle[address][0]  = 1'b1;
  endtask

  task do_sof_packet();
    usb_packet p;

    p = usb_random_packet_factory::make_sof(speed, next_frame_number);
    next_frame_number = next_frame_number + 11'd1;
    send_peer_packet(p);
  endtask

  task do_ping_transaction();
    usb_packet p;
    byte unsigned response_pid;
    bit [6:0] address;
    bit [3:0] endpoint;

    address = $urandom_range(127, 1);
    endpoint = $urandom_range(15, 1);

    p = usb_random_packet_factory::make_token(speed, 8'hB4, address, endpoint);
    send_peer_packet(p);

    case ($urandom_range(2, 0))
      0: response_pid = 8'hD2; // ACK
      1: response_pid = 8'h5A; // NAK
      default: response_pid = 8'h1E; // STALL
    endcase

    p = usb_random_packet_factory::make_handshake(speed, response_pid);
    send_device_packet(p);
  endtask

  // Change speed only between complete USB transactions after peer RX and
  // device TX have both returned to idle. The peer input idle levels match the
  // project's digital CDR convention (HS SE0, FS J=10, LS J=01).
  task set_speed_when_bus_idle(input speed_t next_speed);
    int unsigned watchdog;
    int unsigned settle_clks;

    watchdog=0;
    while (!((vif.tx_valid  === 1'b0) &&
             (vif.sie_valid === 1'b0) &&
             (vif.rx_active === 1'b0) &&
             (vif.rx_valid  === 1'b0))) begin
      @(negedge vif.clk);
      watchdog++;
      if(watchdog>1000000)
        `uvm_fatal("USB_VSEQ_SPEED_IDLE",
          $sformatf("Bus did not become idle before transaction speed change to %0d",next_speed))
    end

    repeat(8) @(negedge vif.clk);
    if(!((vif.tx_valid  === 1'b0) &&
         (vif.sie_valid === 1'b0) &&
         (vif.rx_active === 1'b0) &&
         (vif.rx_valid  === 1'b0)))
      `uvm_fatal("USB_VSEQ_SPEED_RACE","TX/RX became active at transaction speed-change boundary")

    vif.speed=next_speed;
    case(next_speed)
      HS: {vif.analog_dp,vif.analog_dm}=2'b00;
      FS: {vif.analog_dp,vif.analog_dm}=2'b10;
      LS: {vif.analog_dp,vif.analog_dm}=2'b01;
      default: `uvm_fatal("USB_VSEQ_SPEED","Invalid speed enum")
    endcase
    // Allow the PHY CDR and RX line-state logic to settle for eight
    // complete bit-times at the newly selected speed while the bus is idle.
    settle_clks=usb_model::clocks_per_bit(next_speed)*8;
    repeat(settle_clks) @(negedge vif.clk);
    if(!((vif.tx_valid===1'b0) && (vif.sie_valid===1'b0)))
      `uvm_fatal("USB_VSEQ_SPEED_SETTLE","TX became active during speed settle interval")
    speed=next_speed;
  endtask

  task execute_transaction(input usb_txn_kind_e selected_kind);
    case(selected_kind)
      USB_TXN_OUT:   do_out_transaction();
      USB_TXN_IN:    do_in_transaction();
      USB_TXN_SETUP: do_setup_transaction();
      USB_TXN_SOF:   do_sof_packet();
      USB_TXN_PING:  do_ping_transaction();
      default:       `uvm_fatal("USB_VSEQ","Unsupported transaction kind")
    endcase
  endtask

  task body();
    usb_txn_kind_e supported[$];
    usb_txn_kind_e selected_kind;
    usb_txn_kind_e plan_kind[$], swap_kind;
    speed_t selected_speed;
    speed_t plan_speed[$], swap_speed;
    int unsigned required_count;
    int unsigned txn_index;
    int unsigned s;
    int i, j;

    if (sie_sqr == null || usb_sqr == null || scb == null || vif == null)
      `uvm_fatal("USB_VSEQ", "Assign sie_sqr, usb_sqr, scb and vif before start(null)")

    if (transaction_count == 0)
      `uvm_fatal("USB_VSEQ", "transaction_count must be greater than zero")

    speed = vif.speed;

    next_frame_number = $urandom_range(2047,0);
    for(int a=0;a<128;a++) begin
      for(int ep=0;ep<16;ep++) begin
        out_toggle[a][ep]=1'b0;
        in_toggle[a][ep]=1'b0;
      end
    end

    txn_index=0;
    if(random_speed_each_transaction) begin
      // Guaranteed packet-exchange coverage at every speed:
      // LS: OUT/IN/SETUP (3), FS adds SOF (4), HS adds PING (5) = 12.
      required_count=0;
      for(s=0;s<3;s++) begin
        selected_speed=speed_t'(s);
        usb_random_packet_factory::get_supported_transaction_kinds(selected_speed,supported);
        required_count+=supported.size();
      end
      if(transaction_count<required_count)
        `uvm_fatal("USB_VSEQ_COVERAGE",
          $sformatf("PACKETS=%0d; random-speed transaction test needs at least %0d for LS/FS/HS transaction-kind coverage",transaction_count,required_count))

      // Build and shuffle all required legal transaction-kind/speed pairs.
      plan_speed.delete();
      plan_kind.delete();
      for(s=0;s<3;s++) begin
        selected_speed=speed_t'(s);
        usb_random_packet_factory::get_supported_transaction_kinds(selected_speed,supported);
        foreach(supported[k]) begin
          plan_speed.push_back(selected_speed);
          plan_kind.push_back(supported[k]);
        end
      end
      for(i=int'(plan_speed.size())-1;i>0;i--) begin
        j=$urandom_range(i,0);
        swap_speed=plan_speed[i];
        plan_speed[i]=plan_speed[j];
        plan_speed[j]=swap_speed;
        swap_kind=plan_kind[i];
        plan_kind[i]=plan_kind[j];
        plan_kind[j]=swap_kind;
      end
      foreach(plan_speed[k]) begin
        selected_speed=plan_speed[k];
        selected_kind=plan_kind[k];
        set_speed_when_bus_idle(selected_speed);
        `uvm_info("USB_RANDOM_TXN",
          $sformatf("transaction=%0d kind=%0d speed=%0d",txn_index,selected_kind,speed),
          UVM_LOW)
        execute_transaction(selected_kind);
        txn_index++;
      end

      // Additional transaction types and speeds are independently randomized.
      while(txn_index<transaction_count) begin
        selected_speed=speed_t'($urandom_range(2,0));
        set_speed_when_bus_idle(selected_speed);
        usb_random_packet_factory::get_supported_transaction_kinds(speed,supported);
        selected_kind=supported[$urandom_range(supported.size()-1,0)];
        `uvm_info("USB_RANDOM_TXN",
          $sformatf("transaction=%0d kind=%0d speed=%0d",txn_index,selected_kind,speed),
          UVM_LOW)
        execute_transaction(selected_kind);
        txn_index++;
      end
    end
    else begin
      usb_random_packet_factory::get_supported_transaction_kinds(speed,supported);
      if(transaction_count<supported.size())
        `uvm_fatal("USB_VSEQ_COVERAGE",
          $sformatf("transaction_count=%0d; need at least %0d to cover transaction kinds at speed=%0d",transaction_count,supported.size(),speed))

      for(int unsigned i=0;i<transaction_count;i++) begin
        if(i<supported.size())
          selected_kind=supported[i];
        else
          selected_kind=supported[$urandom_range(supported.size()-1,0)];

        `uvm_info("USB_RANDOM_TXN",
          $sformatf("transaction=%0d kind=%0d speed=%0d",i,selected_kind,speed),
          UVM_LOW)
        execute_transaction(selected_kind);
      end
    end
  endtask
endclass

// -----------------------------------------------------------------------------
// Tests that run the sequences above using the existing project's agents.
// -----------------------------------------------------------------------------
class usb_phy_random_packet_format_tx_test extends usb_base_test;
  `uvm_component_utils(usb_phy_random_packet_format_tx_test)
  int unsigned packet_count = 50;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  task run_phase(uvm_phase phase);
    usb_random_packet_seq seq;

    phase.raise_objection(this);
    initialize();
    if ($value$plusargs("PACKETS=%d", packet_count)) begin end

    env.scb.expected_tx += packet_count;
    seq = usb_random_packet_seq::type_id::create("random_tx_packet_seq");
    seq.speed = vif.speed;
    seq.packet_count = packet_count;
    seq.drive_external_peer = 1'b0;
    seq.random_speed_each_packet = 1'b1;
    seq.vif = vif;
    seq.start(env.sie.sqr);

    phase.drop_objection(this);
  endtask
endclass

class usb_phy_random_packet_format_rx_test extends usb_base_test;
  `uvm_component_utils(usb_phy_random_packet_format_rx_test)
  int unsigned packet_count = 50;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  task run_phase(uvm_phase phase);
    usb_random_packet_seq seq;

    phase.raise_objection(this);
    initialize();
    if ($value$plusargs("PACKETS=%d", packet_count)) begin end

    env.scb.expected_rx += packet_count;
    seq = usb_random_packet_seq::type_id::create("random_rx_packet_seq");
    seq.speed = vif.speed;
    seq.packet_count = packet_count;
    seq.drive_external_peer = 1'b1;
    seq.random_speed_each_packet = 1'b1;
    seq.vif = vif;
    seq.start(env.usb.sqr);

    phase.drop_objection(this);
  endtask
endclass

class usb_phy_random_transaction_test extends usb_base_test;
  `uvm_component_utils(usb_phy_random_transaction_test)
  int unsigned transaction_count = 50;

  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction

  task run_phase(uvm_phase phase);
    usb_random_transaction_vseq vseq;

    phase.raise_objection(this);
    initialize();
    if ($value$plusargs("PACKETS=%d", transaction_count)) begin end

    vseq = usb_random_transaction_vseq::type_id::create("random_transaction_vseq");
    vseq.sie_sqr = env.sie.sqr;
    vseq.usb_sqr = env.usb.sqr;
    vseq.scb = env.scb;
    vseq.vif = vif;
    vseq.speed = vif.speed;
    vseq.transaction_count = transaction_count;
    vseq.random_speed_each_transaction = 1'b1;
    vseq.start(null);

    phase.drop_objection(this);
  endtask
endclass


