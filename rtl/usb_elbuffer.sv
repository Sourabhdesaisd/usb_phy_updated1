// file: usb_rx_elastic_buffer.sv   (module usb_rx_elastic_buffer)
//
// RX elastic buffer between the 480 MHz PHY receive path (after the SIPO / usb2_rx_ctrl byte
// stage) and the SIE, which runs on the 60 MHz clock divided from the same PLL.
//
//   480 MHz side (write)                       SIE side (read, 60 MHz)
//   in_active / in_valid / in_data ...  -->  [ token FIFO ]  -->  DataOut / RxValid / RxActive ...
//
// Only one clock (clk, 480 MHz) is used.  The SIE side is a clock-enable view of it: every
// SIE-facing output is a flop that changes only in the clk cycle where sie_clk_en = 1
// (the cycle that ends with the rising edge of the divided SIE clock, see usb_sie_clk_gen).
// The outputs are therefore stable for a whole 60 MHz period, and the SIE sees one consistent
// snapshot at every one of its edges.  Because both clocks come from the same PLL there is no
// asynchronous crossing and no Gray-coded pointers are needed.
//
// What is stored (one token per entry, in arrival order, so packet framing, bytes and the
// error status always stay in order):
//   T_START : rx_active rose            (packet start, SYNC accepted)
//   T_DATA  : one byte with its sop / eop tags (rx_valid of usb2_rx_ctrl)
//   T_END   : rx_active fell, carries the final error flags of the packet
//
// SIE side behaviour (one token at most per SIE clock):
//   T_START : RxActive = 1, RxError = 0, packet status flags cleared
//   T_DATA  : RxValid = 1 for one SIE clock with DataOut, rx_sop, rx_eop
//   T_END   : RxError = final value while RxActive is still 1, status flags updated;
//             on the next SIE clock RxActive = 0 and RxError = 0
//   So RxError is visible in the last SIE clock in which RxActive is high, which is the
//   clock the SIE samples when RxActive falls (same rule as before: "sample RxError when
//   RxActive falls").  Errors that happen in the middle of the packet are reported at its end.
//
// Release rule (this is what makes it elastic): the T_START token is released only when
// PREFILL bytes are already queued behind it, or when the whole packet (T_END) is already in
// the buffer.  After that, tokens are read at one per SIE clock.  In HS the PHY delivers one byte
// per 8 clk = one per SIE clock, so with PREFILL = 2 the SIE gets a gap-free RxValid stream
// even when the data rate differs from the local rate by a few hundred ppm (about one byte
// in a 1 KB packet).  RxValid is allowed to drop inside a packet if the PHY side is late; that
// is legal UTMI behaviour (RxActive stays high).
//
// Guarantees expected from the PHY side (true for usb2_rx_ctrl):
//   * packets are separated by many clocks
//   * in_valid normally does not coincide with the clock in which in_active falls (the last
//     byte is released one clock earlier); if it does, the T_END waits one clock
// A byte that does not fit is dropped and the packet is reported with RxError = 1 and
// rx_eb_overflow = 1; one slot is always kept free for the T_END token.
module usb_rx_elastic_buffer
#(
    parameter int WIDTH   = 8,     // must be >= 5 (the T_END token carries its flags in data[4:0])
    parameter int DEPTH   = 16,    // tokens, power of 2
    parameter int PREFILL = 2      // bytes queued behind T_START before a packet is released
)(
    input  logic             clk,           // 480 MHz PHY clock
    input  logic             rst_n,
    input  logic             sie_clk_en,    // 1 in the clk cycle that ends at the rising edge of the SIE clock

    // ---------------- from the PHY side (480 MHz, outputs of usb2_rx_ctrl and top) ----------------
    input  logic             in_active,     // rx_active
    input  logic             in_valid,      // rx_valid
    input  logic [WIDTH-1:0] in_data,       // rx_data
    input  logic             in_sop,        // rx_sop
    input  logic             in_eop,        // rx_eop
    input  logic             in_error,      // rx_error (visible only while in_active = 1)
    input  logic             in_stuff_err,  // sticky status flags of usb2_rx_ctrl
    input  logic             in_align_err,
    input  logic             in_line_err,
    input  logic             in_sync_err,   // 1-clk pulse (not packet related)
    input  logic             in_bus_reset,  // level
    input  logic [1:0]       in_line_state,

    // ---------------- to the SIE (registered, change only at SIE clock edges) ----------------
    output logic [WIDTH-1:0] DataOut,
    output logic             RxValid,
    output logic             RxActive,
    output logic             RxError,
    output logic [1:0]       LineState,
    output logic             rx_sop,
    output logic             rx_eop,
    output logic             rx_stuff_err,
    output logic             rx_align_err,
    output logic             rx_line_err,
    output logic             rx_sync_err,
    output logic             rx_bus_reset,
    output logic             rx_eb_overflow // a byte was dropped in the last packet
);
    localparam int PTR_W = $clog2(DEPTH);
    localparam int ENT_W = WIDTH + 4;      // {typ[1:0], eop, sop, data}

    localparam logic [1:0] T_START = 2'd0;
    localparam logic [1:0] T_DATA  = 2'd1;
    localparam logic [1:0] T_END   = 2'd2;

    // Parameter rules (checked in the testbench, not in the RTL):
    //   DEPTH   a power of 2, at least 8
    //   WIDTH   at least 5 (the T_END token keeps its flags in data[4:0])
    //   PREFILL below DEPTH-2

    // ------------------------------------------------------------------
    // token FIFO
    // ------------------------------------------------------------------
    logic [ENT_W-1:0] mem [DEPTH];
    logic [PTR_W:0]   wr_ptr, rd_ptr;                 // one extra bit: full / empty
    logic [PTR_W:0]   level;
    logic             empty;
    logic [ENT_W-1:0] head;
    logic [1:0]       head_typ;
    logic             head_sop, head_eop;
    logic [WIDTH-1:0] head_data;

    assign level     = wr_ptr - rd_ptr;
    assign empty     = (level == '0);
    assign head      = mem[rd_ptr[PTR_W-1:0]];
    assign head_typ  = head[WIDTH+3:WIDTH+2];
    assign head_eop  = head[WIDTH+1];
    assign head_sop  = head[WIDTH];
    assign head_data = head[WIDTH-1:0];

    // ------------------------------------------------------------------
    // write side (clk)
    // ------------------------------------------------------------------
    logic act_d;                 // in_active delayed
    logic err_d;                 // in_error delayed (value of the last clock in which in_active was 1)
    logic end_err;               // that value, kept if the T_END has to wait
    logic err_sel;
    logic ev_start, ev_end, want_end, end_done;
    logic end_pend;              // T_END that had to wait behind a byte
    logic ovf_pkt;               // a byte of the current packet was dropped
    logic push;
    logic [ENT_W-1:0] push_ent;
    logic [WIDTH-1:0] end_dat;
    logic space_data, space_any;

    assign ev_start   = in_active & ~act_d;
    assign ev_end     = ~in_active & act_d;
    assign want_end   = ev_end | end_pend;
    assign err_sel    = ev_end ? err_d : end_err;
    assign space_data = (level < (PTR_W+1)'(DEPTH-1));  // keep one slot for T_END
    assign space_any  = (level < (PTR_W+1)'(DEPTH));
    assign end_done   = ~in_valid & want_end & space_any;   // the T_END is pushed in this clock

    // T_END token data bits: [0] stuff, [1] line, [2] align, [3] final RxError, [4] overflow
    always_comb begin
        end_dat    = '0;
        end_dat[0] = in_stuff_err;
        end_dat[1] = in_line_err;
        end_dat[2] = in_align_err;
        end_dat[3] = err_sel | ovf_pkt;
        end_dat[4] = ovf_pkt;
    end

    // at most one token per clock: byte, then end, then start
    always_comb begin
        push     = 1'b0;
        push_ent = '0;
        if (in_valid) begin
            if (space_data) begin
                push     = 1'b1;
                push_ent = {T_DATA, in_eop, in_sop, in_data};
            end
        end else if (want_end) begin
            if (space_any) begin
                push     = 1'b1;
                push_ent = {T_END, 1'b0, 1'b0, end_dat};
            end
        end else if (ev_start) begin
            if (space_any) begin
                push     = 1'b1;
                push_ent = {T_START, 1'b0, 1'b0, {WIDTH{1'b0}}};
            end
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr   <= '0;
            act_d    <= 1'b0;
            err_d    <= 1'b0;
            end_err  <= 1'b0;
            end_pend <= 1'b0;
            ovf_pkt  <= 1'b0;
        end else begin
            act_d <= in_active;
            err_d <= in_error;
            if (ev_end) end_err <= err_d;

            if (push) wr_ptr <= wr_ptr + 1'b1;

            // a T_END that collides with a byte (or finds no room) waits
            end_pend <= want_end & ~end_done;

            // byte dropped because the buffer is full
            if (ev_start)                    ovf_pkt <= 1'b0;
            else if (in_valid & ~space_data) ovf_pkt <= 1'b1;
        end
    end

    // token memory: no reset needed, only entries between rd_ptr and wr_ptr are ever read
    always_ff @(posedge clk) begin
        if (push) mem[wr_ptr[PTR_W-1:0]] <= push_ent;
    end

    // ------------------------------------------------------------------
    // read side (clk with sie_clk_en)
    // ------------------------------------------------------------------
    logic [3:0] end_cnt;         // T_END tokens in the buffer (releases short packets)
    logic       end_push, end_pop;
    logic       end_pend_s;      // RxActive drops on the next SIE clock
    logic       start_ok;        // the packet at the head may be released
    logic       pop;

    assign end_push = push & (push_ent[WIDTH+3:WIDTH+2] == T_END);

    // enough bytes queued behind T_START, or the whole packet is already in the buffer
    assign start_ok = (level > (PTR_W+1)'(PREFILL)) | (end_cnt != '0);

    always_comb begin
        pop     = 1'b0;
        end_pop = 1'b0;
        if (sie_clk_en && !end_pend_s && !empty) begin
            case (head_typ)
                T_START: pop = start_ok;
                T_DATA : pop = 1'b1;
                T_END  : begin pop = 1'b1; end_pop = 1'b1; end
                default: pop = 1'b1;     // never written; drop it
            endcase
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd_ptr         <= '0;
            end_cnt        <= '0;
            end_pend_s     <= 1'b0;
            DataOut        <= '0;
            RxValid        <= 1'b0;
            RxActive       <= 1'b0;
            RxError        <= 1'b0;
            LineState      <= '0;
            rx_sop         <= 1'b0;
            rx_eop         <= 1'b0;
            rx_stuff_err   <= 1'b0;
            rx_align_err   <= 1'b0;
            rx_line_err    <= 1'b0;
            rx_bus_reset   <= 1'b0;
            rx_eb_overflow <= 1'b0;
        end else begin
            if (pop) rd_ptr <= rd_ptr + 1'b1;

            // T_END counter (a push and a pop in the same clock cancel)
            case ({end_push, end_pop})
                2'b10:   end_cnt <= end_cnt + 1'b1;
                2'b01:   end_cnt <= end_cnt - 1'b1;
                default: ;
            endcase

            if (sie_clk_en) begin
                // line status: plain snapshot every SIE clock
                LineState    <= in_line_state;
                rx_bus_reset <= in_bus_reset;

                // one-SIE-clock strobes
                RxValid <= 1'b0;
                rx_sop  <= 1'b0;
                rx_eop  <= 1'b0;

                if (end_pend_s) begin
                    // end of packet: RxError was visible during the last RxActive clock
                    RxActive   <= 1'b0;
                    RxError    <= 1'b0;
                    end_pend_s <= 1'b0;
                end else if (pop) begin
                    case (head_typ)
                        T_START: begin
                            RxActive       <= 1'b1;
                            RxError        <= 1'b0;
                            rx_stuff_err   <= 1'b0;
                            rx_align_err   <= 1'b0;
                            rx_line_err    <= 1'b0;
                            rx_eb_overflow <= 1'b0;
                        end
                        T_DATA: begin
                            RxValid <= 1'b1;
                            DataOut <= head_data;
                            rx_sop  <= head_sop;
                            rx_eop  <= head_eop;
                        end
                        T_END: begin
                            RxError        <= head_data[3];
                            rx_stuff_err   <= head_data[0];
                            rx_line_err    <= head_data[1];
                            rx_align_err   <= head_data[2];
                            rx_eb_overflow <= head_data[4];
                            end_pend_s     <= 1'b1;
                        end
                        default: ;
                    endcase
                end
            end
        end
    end

    // rx_sync_err: 1-clk pulse on clk, stretched so that the SIE sees it for one SIE clock
    logic sync_hold;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sync_hold   <= 1'b0;
            rx_sync_err <= 1'b0;
        end else if (sie_clk_en) begin
            rx_sync_err <= sync_hold | in_sync_err;
            sync_hold   <= 1'b0;
        end else if (in_sync_err) begin
            sync_hold   <= 1'b1;
        end
    end

endmodule

