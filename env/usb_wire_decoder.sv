// Decoder operates on sampled DUT pins, without invoking usb_model::encode.
// It checks source SYNC, timing, NRZI, mandatory stuffing and EOP and returns
// the independently decoded post-SYNC byte stream.
class usb_wire_decoder;
  static function string decode(usb_wire_frame frame, bit sof, ref byte unsigned data[$]);
    logic [1:0] symbols[$], jline, kline, prev, cur;
    bit decoded_bit;
    byte unsigned current;
    int cpb, sync_len, end_len, end_start, ones, bit_idx;
    data.delete();
    case(frame.speed)
      LS: begin cpb=320; jline=2'b01; kline=2'b10; end_len=3; end
      FS: begin cpb=40;  jline=2'b10; kline=2'b01; end_len=3; end
      HS: begin cpb=1;   jline=2'b10; kline=2'b01; end_len=sof?40:8; end
      default: return "invalid speed";
    endcase
    if(frame.samples.size()%cpb!=0) return "TX enable width not an integer number of symbols";
    for(int i=0;i<frame.samples.size();i+=cpb) begin
      cur=frame.samples[i];
      if($isunknown(cur)) return "unknown pin value while TX enabled";
      for(int n=1;n<cpb;n++) if(frame.samples[i+n] !== cur) return "pin changed within symbol period";
      symbols.push_back(cur);
    end
    sync_len=(frame.speed==HS)?32:8; end_start=symbols.size()-end_len;
    if(end_start<sync_len) return "packet shorter than SYNC and EOP";
    for(int i=0;i<sync_len;i++) begin
      cur=((i==sync_len-1 || (i%2)==0)?kline:jline);
      if(symbols[i] !== cur) return $sformatf("invalid SYNC at symbol %0d",i);
    end
    if(frame.speed==HS) begin
      if(symbols[end_start-1]!==jline && symbols[end_start-1]!==kline) return "invalid final data symbol";
      cur=(symbols[end_start-1]==jline)?kline:jline;
      for(int i=end_start;i<symbols.size();i++) if(symbols[i]!==cur) return "invalid HS EOP";
    end else if(symbols[end_start]!==2'b00 || symbols[end_start+1]!==2'b00 || symbols[end_start+2]!==jline)
      return "invalid LS/FS EOP";
    prev=kline; ones=1; bit_idx=0; current=0;
    for(int i=sync_len;i<end_start;i++) begin
      cur=symbols[i];
      if(cur!==jline && cur!==kline) return $sformatf("invalid data line state at symbol %0d",i);
      decoded_bit=(cur==prev); prev=cur;
      if(ones==6) begin
        if(decoded_bit!=0) return $sformatf("missing stuffed zero at symbol %0d",i);
        ones=0; continue;
      end
      if(decoded_bit) ones++; else ones=0;
      current[bit_idx]=decoded_bit; bit_idx++;
      if(bit_idx==8) begin data.push_back(current); current=0; bit_idx=0; end
    end
    if(ones==6) return "missing trailing stuffed zero";
    if(bit_idx!=0) return "partial final data byte";
    return "";
  endfunction
endclass
