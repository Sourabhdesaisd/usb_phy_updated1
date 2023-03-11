// file: piso.sv   (module usb_piso)
//
// Packet sequencer + parallel-in/serial-out.
//   IDLE -> SYNC -> DATA -> HOLD -> IDLE
//                        -> ABORT -> HOLD          (FS/LS underrun, USB 2.0 8.6.4)
//
//  * Starts only on a bit_tick, when the FIFO head is a SOP byte.
//  * SYNC (NRZ, LSB first, then NRZI-encoded downstream):
//        LS/FS : 0000_0001            -> KJKJKJKK            ( 8 bits)
//        HS    : 31 x 0 then 1        -> (KJ)x15 KK          (32 bits)
//  * SYNC and DATA are emitted back-to-back, one bit per bit_tick, with no
//    bubble.  The only thing that may pause the PISO is the bit stuffer
//    (stuff_ready = 0 while a stuffed '0' is being inserted).
//  * serial_sop  : tags the first SYNC bit
//    serial_last : tags the last bit of the packet before the EOP
//                  (last real data bit, or last ABORT bit)
//  * After the last bit the PISO goes to HOLD and stays there until the
//    downstream EOP generator reports eop_done.  Nothing new can start
//    while the EOP is on the line.
//  * Underrun: at a byte boundary the current byte is not flagged EOP and the
//    SIE has no next byte (FIFO empty, or the next head is already a new SOP).
//    'underrun' pulses for 1 clk and the packet is terminated:
//      FS / LS : ABORT (USB 2.0 8.6.4): ABORT_ONES (>= 7) NRZ '1's are sent with
//                serial_nostuff = 1, so the bit stuffer does NOT insert a '0'.
//                The line holds one level for ABORT_ONES bit times = a bit-stuff
//                violation; the normal EOP (SE0 SE0 J) follows the last '1'.
//                The receiver sees the complete bytes sent so far, then the
//                violation, and must discard the packet.
//      HS      : unchanged: the packet ends at the byte boundary with the normal
//                EOP.  The HS abort of 8.6.4 (complemented CRC16) belongs to the
//                protocol layer, which owns the CRC.
//    How the protocol layer aborts a packet on purpose (for example a
//    retransmission it cannot reproduce): it simply stops presenting bytes
//    (sie_valid = 0) after the last byte it has, without sie_eop on that byte.
module usb_piso
#(
    parameter int WIDTH      = 8,
    parameter int ABORT_ONES = 8     // FS/LS underrun: raw '1's sent (values < 7 are raised to 7)
)(
    input  logic             clk,
    input  logic             rst_n,
    input  logic             bit_tick,
    input  speed_t           usb_speed,

    // FIFO head
    input  logic             piso_valid,
    input  logic [WIDTH-1:0] piso_data,
    input  logic             piso_sop,
    input  logic             piso_eop,
    output logic             piso_load,        // 1-clk

    // bit stuffer / EOP generator handshake
    input  logic             stuff_ready,     // 0 = stuffer inserting a 0
    input  logic             eop_done,        // EOP (+gap) finished

    // serial side (valid for the whole bit time, consumed on bit_tick)
    output logic             serial_out,
    output logic             serial_valid,
    output logic             serial_sop,
    output logic             serial_last,
    output logic             serial_nostuff,  // NEW: bit is not counted / stuffed by the bit stuffer

    output logic             busy,
    output logic             underrun
);
    typedef enum logic [2:0] { IDLE, SYNC, DATA, ABORT, HOLD } state_t;
    state_t state;

    localparam int CNT_W = $clog2(WIDTH);
    localparam int AB_N  = (ABORT_ONES < 7) ? 7 : ABORT_ONES;   // at least 7 ones = violation
    localparam int AB_W  = $clog2(AB_N);

    logic [5:0]       sync_cnt;
    logic [5:0]       sync_len;
    logic [WIDTH-1:0] sh;
    logic [CNT_W-1:0] bit_cnt;
    logic             cur_last;
    logic [AB_W-1:0]  ab_cnt;

    logic byte_end, adv, no_next, go_abort, ab_end;

    assign sync_len = (usb_speed == HS) ? 6'd32 : 6'd8;
    assign byte_end = (bit_cnt == CNT_W'(WIDTH-1));
    assign adv      = bit_tick && stuff_ready;
    // current byte is the last one of the packet, or the SIE ran dry
    assign no_next  = cur_last || !piso_valid || piso_sop;
    // the SIE ran dry (not a normal end): FS/LS abort with a bit-stuff violation
    assign go_abort = !cur_last && (usb_speed != HS);
    assign ab_end   = (ab_cnt == AB_W'(AB_N-1));

    assign busy = (state != IDLE);

    //---------------- combinational serial outputs ----------------
    always_comb begin
        serial_out     = 1'b0;
        serial_valid   = 1'b0;
        serial_sop     = 1'b0;
        serial_last    = 1'b0;
        serial_nostuff = 1'b0;
        unique case (state)
            SYNC: begin
                serial_valid = 1'b1;
                serial_out   = (sync_cnt == sync_len - 1'b1);  // last sync bit = 1
                serial_sop   = (sync_cnt == '0);
            end
            DATA: begin
                serial_valid = 1'b1;
                serial_out   = sh[0];
                // on an FS/LS underrun the EOP comes after the ABORT bits, not here
                serial_last  = byte_end && no_next && !go_abort;
            end
            ABORT: begin
                serial_valid   = 1'b1;
                serial_out     = 1'b1;                         // NRZ 1 = no transition
                serial_nostuff = 1'b1;                         // no stuffed 0 -> violation
                serial_last    = ab_end;                       // EOP follows the last one
            end
            default: ;
        endcase
    end

    //---------------- FIFO pop strobe ----------------
    always_comb begin
        piso_load = 1'b0;
        if (bit_tick && state == IDLE && piso_valid)
            piso_load = 1'b1;                                   // start / flush stale byte
        else if (adv && state == DATA && byte_end && !no_next)
            piso_load = 1'b1;                                   // next byte of same packet
    end

    //---------------- sequencer ----------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state    <= IDLE;
            sync_cnt <= '0;
            sh       <= '0;
            bit_cnt  <= '0;
            cur_last <= 1'b0;
            ab_cnt   <= '0;
            underrun <= 1'b0;
        end else begin
            underrun <= 1'b0;

            if (bit_tick) begin
                unique case (state)
                    IDLE: begin
                        if (piso_valid && piso_sop) begin
                            sh       <= piso_data;      // first data byte pre-loaded
                            cur_last <= piso_eop;
                            bit_cnt  <= '0;
                            sync_cnt <= '0;
                            state    <= SYNC;
                        end
                        // a non-SOP head is simply popped (discarded) above
                    end

                    SYNC: if (stuff_ready) begin
                        if (sync_cnt == sync_len - 1'b1) begin
                            bit_cnt <= '0;
                            state   <= DATA;
                        end else
                            sync_cnt <= sync_cnt + 1'b1;
                    end

                    DATA: if (stuff_ready) begin
                        sh      <= sh >> 1;
                        bit_cnt <= bit_cnt + 1'b1;
                        if (byte_end) begin
                            if (no_next) begin
                                underrun <= !cur_last;
                                if (go_abort) begin
                                    ab_cnt <= '0;
                                    state  <= ABORT;   // FS/LS underrun: send the violation
                                end else
                                    state  <= HOLD;    // last bit consumed
                            end else begin
                                sh       <= piso_data;
                                cur_last <= piso_eop;
                                bit_cnt  <= '0;
                            end
                        end
                    end

                    ABORT: if (stuff_ready) begin
                        if (ab_end)
                            state  <= HOLD;            // last '1' consumed, EOP follows
                        else
                            ab_cnt <= ab_cnt + 1'b1;
                    end

                    HOLD: if (eop_done)
                        state <= IDLE;

                    default: state <= IDLE;
                endcase
            end
        end
    end
endmodule

