

class usb_model;

  localparam int LS_CLOCKS_PER_BIT = 320;
  localparam int FS_CLOCKS_PER_BIT = 40;
  localparam int HS_CLOCKS_PER_BIT = 1;

  static function bit valid_speed(input speed_t speed);
    return (speed == LS) || (speed == FS) || (speed == HS);
  endfunction

  // Returns the electrical line pair as {DP, DM}.
  // j=1 selects J and j=0 selects K.
  static function logic [1:0] symbol(input speed_t speed, input bit j);
    case (speed)
      LS: return j ? 2'b01 : 2'b10;
      FS, HS: return j ? 2'b10 : 2'b01;
      default: return 2'bxx;
    endcase
  endfunction

  static function int clocks_per_bit(input speed_t speed);
    case (speed)
      LS: return LS_CLOCKS_PER_BIT;
      FS: return FS_CLOCKS_PER_BIT;
      HS: return HS_CLOCKS_PER_BIT;
      default: return 0;
    endcase
  endfunction

  static function int sync_length_bits(input speed_t speed);
    case (speed)
      LS, FS: return 8;
      HS:     return 32;
      default:return 0;
    endcase
  endfunction

  static function int eop_length_bits(input speed_t speed, input bit sof);
    case (speed)
      LS, FS: return 3; // SE0, SE0, J
      HS:     return sof ? 40 : 8;
      default:return 0;
    endcase
  endfunction

  // Encode one complete packet as one D+/D- pair per USB bit time.
  // The packet byte queue is serialized least-significant bit first.
  static function void encode(
      input usb_packet p,
      ref logic [1:0] wire_bits[$]
  );
    bit raw_bits[$];
    bit j_state;
    bit data_bit;
    int ones_count;
    int sync_bits;
    int eop_bits;

    wire_bits.delete();
    raw_bits.delete();

    // A null packet or unsupported enum value must not silently become FS.
    // An empty output queue makes an invalid reference request visible to
    // the scoreboard's length/count checks.
    if (p == null)
      return;
    if (!valid_speed(p.speed))
      return;

    sync_bits = sync_length_bits(p.speed);
    eop_bits  = eop_length_bits(p.speed, p.sof);

    // SYNC is 00000001 at LS/FS and 31 zeroes followed by one at HS.
    for (int i = 0; i < sync_bits - 1; i++)
      raw_bits.push_back(1'b0);
    raw_bits.push_back(1'b1);

    // USB transmits each byte LSB first.  Keep SYNC and packet bits in one
    // stream because the consecutive-one/bit-stuffing history spans the
    // SYNC-to-PID boundary.
    foreach (p.data[byte_index]) begin
      for (int bit_index = 0; bit_index < 8; bit_index++)
        raw_bits.push_back(p.data[byte_index][bit_index]);
    end

    // NRZI starts from the bus J state before the first SYNC bit.
    // A zero toggles the line state; a one leaves it unchanged.
    j_state   = 1'b1;
    ones_count = 0;

    foreach (raw_bits[bit_index]) begin
      data_bit = raw_bits[bit_index];

      if (!data_bit)
        j_state = ~j_state;

      wire_bits.push_back(symbol(p.speed, j_state));

      if (data_bit)
        ones_count++;
      else
        ones_count = 0;

      // Insert a stuffed zero after six consecutive data ones.  The
      // stuffed zero is represented by an NRZI transition and is not
      // included in the original raw_bits queue.
      if (ones_count == 6) begin
        j_state = ~j_state;
        wire_bits.push_back(symbol(p.speed, j_state));
        ones_count = 0;
      end
    end

    if (p.speed == HS) begin
      // HS EOP is not SE0.  It is the unstuffed NRZ pattern 01111111:
      // the leading zero forces one transition and the seven following
      // ones hold that new line state.  The SOF delimiter is 40 symbols;
      // all other HS packets use 8 symbols.  After these symbols the
      // transmitter releases the bus; release/idle is outside this frame
      // queue because the wire monitor captures only while tx_valid is high.
      j_state = ~j_state;
      repeat (eop_bits)
        wire_bits.push_back(symbol(p.speed, j_state));
    end
    else begin
      // LS/FS EOP: two bit times of SE0 followed by one J bit time.
      wire_bits.push_back(2'b00);
      wire_bits.push_back(2'b00);
      wire_bits.push_back(symbol(p.speed, 1'b1));
    end
  endfunction

endclass

// DATA0 construction is separate from physical wire encoding.
// The returned byte stream is PID + payload + CRC16 (low byte first).
class usb_packet_builder;

  // USB CRC16: reflected polynomial 0xA001, initial value 0xFFFF,
  // final complement.  The CRC is calculated over payload bytes only;
  // the PID is not included in the DATA packet CRC.
  static function bit [15:0] crc16(input byte unsigned payload[$]);
    bit [15:0] crc;
    bit mix;

    crc = 16'hFFFF;
    foreach (payload[byte_index]) begin
      for (int bit_index = 0; bit_index < 8; bit_index++) begin
        mix = crc[0] ^ payload[byte_index][bit_index];
        crc = crc >> 1;
        if (mix)
          crc = crc ^ 16'hA001;
      end
    end

    return ~crc;
  endfunction

  // pattern values retained for compatibility with existing tests:
  //   0 = 00, 1 = FF, 2 = 7F, 3 = alternating 55/AA, other = random.
  // count is the payload length; zero-length DATA0 is permitted.
  static function usb_packet data0(
      input speed_t speed,
      input int count,
      input int pattern
  );
    usb_packet p;
    byte unsigned payload[$];
    bit [15:0] crc;

    p = usb_packet::type_id::create("usb_data0");
    p.speed = speed;
    p.sof   = 1'b0;

    // A negative count is treated as an empty payload rather than allowing
    // an invalid loop bound to create tool-dependent behavior.
    if (count < 0)
      count = 0;

    for (int i = 0; i < count; i++) begin
      case (pattern)
        0:       payload.push_back(8'h00);
        1:       payload.push_back(8'hFF);
        2:       payload.push_back(8'h7F);
        3:       payload.push_back((i % 2) ? 8'hAA : 8'h55);
        default: payload.push_back($urandom_range(255, 0));
      endcase
    end

    crc = crc16(payload);

    // DATA0 PID = 8'hC3. CRC16 is sent least-significant byte first.
    p.data.push_back(8'hC3);
    foreach (payload[i])
      p.data.push_back(payload[i]);
    p.data.push_back(crc[7:0]);
    p.data.push_back(crc[15:8]);

    return p;
  endfunction

endclass

