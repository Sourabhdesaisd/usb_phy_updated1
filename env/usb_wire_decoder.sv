
class usb_wire_decoder;

  static function string decode(
      input usb_wire_frame frame,
      input bit sof,
      ref byte unsigned data[$]
  );
    logic [1:0] symbols[$];
    logic [1:0] jline;
    logic [1:0] kline;
    logic [1:0] expected_sync;
    logic [1:0] previous_symbol;
    logic [1:0] current_symbol;
    bit decoded_bit;
    byte unsigned current_byte;
    int clocks_per_bit;
    int sync_length;
    int eop_length;
    int eop_start;
    int consecutive_ones;
    int bit_index;

    data.delete();
    symbols.delete();

    if (frame == null)
      return "null wire-frame handle";

    // Translate captured clock samples to one symbol per USB bit time.
    case (frame.speed)
      LS: begin
        clocks_per_bit = 320;
        jline          = 2'b01;
        kline          = 2'b10;
        eop_length     = 3;
      end
      FS: begin
        clocks_per_bit = 40;
        jline          = 2'b10;
        kline          = 2'b01;
        eop_length     = 3;
      end
      HS: begin
        clocks_per_bit = 1;
        jline          = 2'b10;
        kline          = 2'b01;
        eop_length     = sof ? 40 : 8;
      end
      default:
        return $sformatf("unsupported or unknown speed value %b", frame.speed);
    endcase

    if (frame.samples.size() == 0)
      return "empty wire frame";

    if (frame.end_cycle < frame.start_cycle)
      return "frame end cycle precedes frame start cycle";

    if ((frame.end_cycle - frame.start_cycle + 1) != frame.samples.size())
      return $sformatf(
          "cycle metadata mismatch: start=%0d end=%0d samples=%0d",
          frame.start_cycle, frame.end_cycle, frame.samples.size()
      );

    if ((frame.samples.size() % clocks_per_bit) != 0)
      return $sformatf(
          "captured sample count %0d is not a multiple of %0d clocks per bit",
          frame.samples.size(), clocks_per_bit
      );

    for (int sample_index = 0;
         sample_index < frame.samples.size();
         sample_index += clocks_per_bit) begin
      current_symbol = frame.samples[sample_index];

      if ($isunknown(current_symbol))
        return $sformatf("unknown D+/D- value at sample %0d", sample_index);

      for (int offset = 1; offset < clocks_per_bit; offset++) begin
        if (frame.samples[sample_index + offset] !== current_symbol)
          return $sformatf(
              "line state changed inside bit period at sample %0d (offset %0d)",
              sample_index, offset
          );
      end

      symbols.push_back(current_symbol);
    end

    sync_length = (frame.speed == HS) ? 32 : 8;
    eop_start   = symbols.size() - eop_length;

    if (eop_start < (sync_length + 8))
      return $sformatf(
          "frame too short: symbols=%0d requires SYNC(%0d), PID(8) and EOP(%0d)",
          symbols.size(), sync_length, eop_length
      );

    // Validate the physical SYNC pattern.  NRZI starts in J; every zero
    // toggles the line and the final one leaves the line in K.
    for (int sync_index = 0; sync_index < sync_length; sync_index++) begin
      if ((sync_index == (sync_length - 1)) || ((sync_index % 2) == 0))
        expected_sync = kline;
      else
        expected_sync = jline;

      if (symbols[sync_index] !== expected_sync)
        return $sformatf(
            "invalid SYNC symbol %0d: observed=%b expected=%b",
            sync_index, symbols[sync_index], expected_sync
        );
    end

    // Validate EOP independently of the decoded packet bytes.
    if (frame.speed == HS) begin
      // HS EOP is an unstuffed run of 8 symbols opposite to the final data
      // symbol.  HS SOF uses a 40-symbol EOP.
      previous_symbol = symbols[eop_start - 1];
      if ((previous_symbol !== jline) && (previous_symbol !== kline))
        return "invalid line state immediately before HS EOP";

      current_symbol = (previous_symbol == jline) ? kline : jline;
      for (int eop_index = eop_start;
           eop_index < symbols.size();
           eop_index++) begin
        if (symbols[eop_index] !== current_symbol)
          return $sformatf(
              "invalid HS EOP symbol %0d: observed=%b expected=%b",
              eop_index - eop_start, symbols[eop_index], current_symbol
          );
      end
    end
    else begin
      // LS/FS EOP is two bit times of SE0 followed by one J bit time.
      if (symbols[eop_start] !== 2'b00)
        return "LS/FS EOP first symbol is not SE0";
      if (symbols[eop_start + 1] !== 2'b00)
        return "LS/FS EOP second symbol is not SE0";
      if (symbols[eop_start + 2] !== jline)
        return "LS/FS EOP final symbol is not J";
    end

    // The SYNC field ends in a one, so the stuffing counter starts at one.
    // USB serializes each byte least-significant bit first.
    previous_symbol  = kline;
    consecutive_ones = 1;
    bit_index        = 0;
    current_byte     = 8'h00;

    for (int symbol_index = sync_length;
         symbol_index < eop_start;
         symbol_index++) begin
      current_symbol = symbols[symbol_index];

      if ((current_symbol !== jline) && (current_symbol !== kline))
        return $sformatf(
            "invalid data line state at symbol %0d: %b",
            symbol_index, current_symbol
        );

      // NRZI: no line transition represents one; a transition represents 0.
      decoded_bit     = (current_symbol === previous_symbol);
      previous_symbol = current_symbol;

      // After six consecutive data ones, the next physical symbol must be a
      // stuffed zero.  It is checked and removed, not delivered as data.
      if (consecutive_ones == 6) begin
        if (decoded_bit !== 1'b0)
          return $sformatf(
              "missing or incorrect stuffed zero at symbol %0d",
              symbol_index
          );
        consecutive_ones = 0;
        continue;
      end

      if (decoded_bit)
        consecutive_ones++;
      else
        consecutive_ones = 0;

      current_byte[bit_index] = decoded_bit;
      bit_index++;

      if (bit_index == 8) begin
        data.push_back(current_byte);
        current_byte = 8'h00;
        bit_index    = 0;
      end
    end

    if (consecutive_ones == 6)
      return "missing stuffed zero immediately before EOP";

    if (bit_index != 0)
      return $sformatf("partial final byte: only %0d of 8 bits decoded", bit_index);

    if (data.size() == 0)
      return "packet contains no PID or data bytes";

    return "";
  endfunction

endclass

