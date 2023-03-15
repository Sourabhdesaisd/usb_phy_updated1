// Nominal USB 2.0 source model: Ch. 7.1.8-10, 7.1.13.2.
// Output queue is one {dp,dm} pair per bit time. It has no RTL dependencies.
class usb_model;
  static function logic [1:0] symbol(speed_t speed, bit j);
    if (speed == LS) return j ? 2'b01 : 2'b10;
    return j ? 2'b10 : 2'b01;
  endfunction
  static function void encode(usb_packet p, ref logic [1:0] wire_bits[$]);
    bit raw[$], j, bit_value;
    int ones, n_sync;
    wire_bits.delete(); raw.delete();
    n_sync = (p.speed == HS) ? 32 : 8;
    for (int i=0; i<n_sync-1; i++) raw.push_back(0);
    raw.push_back(1);
    foreach(p.data[i]) for(int k=0;k<8;k++) raw.push_back(p.data[i][k]);
    j=1; ones=0;
    foreach(raw[i]) begin
      bit_value=raw[i];
      if (!bit_value) j=!j;
      wire_bits.push_back(symbol(p.speed,j));
      if(bit_value) ones++; else ones=0;
      if(ones==6) begin
        j=!j; wire_bits.push_back(symbol(p.speed,j)); ones=0;
      end
    end
    if(p.speed==HS) begin
      j=!j;
      for(int i=0;i<(p.sof ? 40 : 8);i++) wire_bits.push_back(symbol(p.speed,j));
    end else begin
      wire_bits.push_back(2'b00); wire_bits.push_back(2'b00);
      wire_bits.push_back(symbol(p.speed,1));
    end
  endfunction
  static function int clocks_per_bit(speed_t speed);
    case(speed) LS: return 320; FS: return 40; HS: return 1; default: return 0; endcase
  endfunction
endclass

// USB DATA packet construction is separate from wire encoding.  DATA0 PID
// (0xc3), payload, and CRC16/USB (reflected 0xa001, init/xorout 0xffff).
class usb_packet_builder;
  static function bit [15:0] crc16(input byte unsigned payload[$]);
    bit [15:0] crc; bit mix;
    crc=16'hffff;
    foreach(payload[i]) for(int k=0;k<8;k++) begin
      mix=crc[0]^payload[i][k]; crc=crc>>1;
      if(mix) crc=crc^16'ha001;
    end
    return ~crc;
  endfunction
  static function usb_packet data0(speed_t speed, int count, int pattern);
    usb_packet p; byte unsigned payload[$]; bit [15:0] crc;
    p=usb_packet::type_id::create("usb_data0"); p.speed=speed; p.sof=0;
    for(int i=0;i<count;i++) begin
      case(pattern)
        0:payload.push_back(8'h00); 1:payload.push_back(8'hff);
        2:payload.push_back(8'h7f); 3:payload.push_back((i%2)?8'haa:8'h55);
        default:payload.push_back($urandom_range(255,0));
      endcase
    end
    crc=crc16(payload); p.data.push_back(8'hc3);
    foreach(payload[i]) p.data.push_back(payload[i]);
    p.data.push_back(crc[7:0]); p.data.push_back(crc[15:8]);
    return p;
  endfunction
endclass
