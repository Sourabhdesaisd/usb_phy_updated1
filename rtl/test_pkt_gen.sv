// file: usb2_test_pkt_gen.sv   (module usb2_test_pkt_gen)
//
// Test_Packet generator for the HS device test mode (USB 2.0 section 7.1.20 / 9.4.9, selector 4).
//
// It plays the role of the SIE: it offers the packet bytes to the PISO with the SAME handshake the
// SIE uses (sie_valid / sie_data / sie_sop / sie_eop / sie_ready, one step per sie_clk_en).  Like any SIE
// packet, the bytes handed to the PISO are PID + data + CRC; the PISO adds SYNC, the stuffer adds the stuff
// bits, then NRZI and the normal HS EOP follow.  After the packet it waits until the TX path is idle, counts
// GAP_BYTES SIE clocks (1 SIE clock = 8 HS bit times) and sends the packet again, until 'en' is removed.
// Idle time on the line between two test packets: about 8 * GAP_BYTES + 6 bit times
// (88 + 6 = 94 for the default 11), never less than 8 * GAP_BYTES.
// Time references (USB 2.0 7.1.20 Test_Packet): the gap must be at least the minimum inter-packet delay of 7.1.18 and at
// most 125 us.  The minimum for two packets in the same direction is THSIPDSD = 88 HS bit times (7.1.18.2) = 183 ns, so
// GAP_BYTES = 11 gives 94 bit times = 196 ns, i.e. inside the window; the upper limit 125 us = 60000 bit times is far away.
//
// Test packet on the wire (USB 2.0 section 7.1.20, test packet table):
//    SYNC  |  DATA0 PID  |  53 data bytes  |  CRC16  |  EOP
// Bytes offered to the PISO, first byte first (56 bytes):
//    C3                                   DATA0 PID (NRZ 11000011, i.e. KKJKJKKK)
//    9 x 00   JKJKJKJK                    8 x AA   JJKKJJKK         8 x EE   JJJJKKKK
//    FE, 11 x FF   (7 J, 7 K, ... after stuffing)                   7F BF DF EF F7 FB FD
//    FC 7E BF DF EF F7 FB FD 7E
//    B6 CE                                CRC16 of the 53 data bytes (NRZ 0110110101110011)
// The 53 data bytes, the PID and the CRC bytes were rebuilt from the NRZ strings of the spec table and the
// CRC was recomputed independently; please still compare with your own copy of the specification.
//
// 'en' must change only while 'busy' = 0 and 'starting' = 0 (phy_tx_top takes care of that).  If 'en'
// is removed in the middle of a packet the packet is still completed.
//
// Rule kept from the SIE interface: sie_valid is a register and does not depend on sie_ready;
// data / sop / eop change only on a sie_clk_en edge, after sie_ready has been seen high.
module usb2_test_pkt_gen
#(
    parameter int GAP_BYTES = 11          // idle SIE clocks between two packets (1 SIE clock = 8 HS bit times)
)(
    input  logic       clk,
    input  logic       rst_n,
    input  logic       sie_clk_en,        // 1 clk before each rising edge of the clk/8 SIE clock

    input  logic       en,                // 1 = send test packets (Test_Packet, HS only)
    input  logic       sie_ready,         // PISO has taken the offered byte (SIE-side meaning)
    input  logic       tx_idle,           // PISO and EOP generator are both idle

    output logic [7:0] data,
    output logic       valid,
    output logic       sop,
    output logic       eop,
    output logic       busy,              // a packet is being offered
    output logic       starting           // 1 in the clock in which the next packet starts (en must not change then)
);
    localparam int NBYTES = 56;           // DATA0 PID + 53 data bytes + CRC16 (2 bytes)
    localparam int GAP_N  = (GAP_BYTES < 1) ? 1 : GAP_BYTES;
    localparam int GAP_W  = $clog2(GAP_N + 1);

    typedef enum logic { S_GAP, S_SEND } state_t;
    state_t           state;
    logic [5:0]       idx;
    logic [GAP_W-1:0] gcnt;

    function automatic logic [7:0] tp_byte(input logic [5:0] i);
        case (i)
            6'd0 : tp_byte = 8'hC3;
            6'd1 : tp_byte = 8'h00;
            6'd2 : tp_byte = 8'h00;
            6'd3 : tp_byte = 8'h00;
            6'd4 : tp_byte = 8'h00;
            6'd5 : tp_byte = 8'h00;
            6'd6 : tp_byte = 8'h00;
            6'd7 : tp_byte = 8'h00;
            6'd8 : tp_byte = 8'h00;
            6'd9 : tp_byte = 8'h00;
            6'd10: tp_byte = 8'hAA;
            6'd11: tp_byte = 8'hAA;
            6'd12: tp_byte = 8'hAA;
            6'd13: tp_byte = 8'hAA;
            6'd14: tp_byte = 8'hAA;
            6'd15: tp_byte = 8'hAA;
            6'd16: tp_byte = 8'hAA;
            6'd17: tp_byte = 8'hAA;
            6'd18: tp_byte = 8'hEE;
            6'd19: tp_byte = 8'hEE;
            6'd20: tp_byte = 8'hEE;
            6'd21: tp_byte = 8'hEE;
            6'd22: tp_byte = 8'hEE;
            6'd23: tp_byte = 8'hEE;
            6'd24: tp_byte = 8'hEE;
            6'd25: tp_byte = 8'hEE;
            6'd26: tp_byte = 8'hFE;
            6'd27: tp_byte = 8'hFF;
            6'd28: tp_byte = 8'hFF;
            6'd29: tp_byte = 8'hFF;
            6'd30: tp_byte = 8'hFF;
            6'd31: tp_byte = 8'hFF;
            6'd32: tp_byte = 8'hFF;
            6'd33: tp_byte = 8'hFF;
            6'd34: tp_byte = 8'hFF;
            6'd35: tp_byte = 8'hFF;
            6'd36: tp_byte = 8'hFF;
            6'd37: tp_byte = 8'hFF;
            6'd38: tp_byte = 8'h7F;
            6'd39: tp_byte = 8'hBF;
            6'd40: tp_byte = 8'hDF;
            6'd41: tp_byte = 8'hEF;
            6'd42: tp_byte = 8'hF7;
            6'd43: tp_byte = 8'hFB;
            6'd44: tp_byte = 8'hFD;
            6'd45: tp_byte = 8'hFC;
            6'd46: tp_byte = 8'h7E;
            6'd47: tp_byte = 8'hBF;
            6'd48: tp_byte = 8'hDF;
            6'd49: tp_byte = 8'hEF;
            6'd50: tp_byte = 8'hF7;
            6'd51: tp_byte = 8'hFB;
            6'd52: tp_byte = 8'hFD;
            6'd53: tp_byte = 8'h7E;
            6'd54: tp_byte = 8'hB6;
            6'd55: tp_byte = 8'hCE;
            default: tp_byte = 8'h00;
        endcase
    endfunction

    assign data = tp_byte(idx);
    assign sop  = (idx == 6'd0);
    assign eop  = (idx == 6'(NBYTES - 1));
    assign busy = (state == S_SEND);
    assign starting = sie_clk_en && (state == S_GAP) && en && tx_idle && (gcnt == GAP_W'(GAP_N));

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= S_GAP;
            idx   <= '0;
            gcnt  <= '0;
            valid <= 1'b0;
        end else if (sie_clk_en) begin
            case (state)
                S_GAP: begin
                    idx <= '0;
                    if (!en || !tx_idle)
                        gcnt <= '0;                      // count only while enabled and the line is idle
                    else if (gcnt == GAP_W'(GAP_N)) begin
                        gcnt  <= '0;
                        valid <= 1'b1;                   // offer byte 0 (sop)
                        state <= S_SEND;
                    end else
                        gcnt <= gcnt + 1'b1;
                end

                S_SEND: if (sie_ready) begin             // the PISO took the byte on offer
                    if (idx == 6'(NBYTES - 1)) begin
                        idx   <= '0;
                        valid <= 1'b0;
                        gcnt  <= '0;
                        state <= S_GAP;
                    end else
                        idx <= idx + 1'b1;
                end

                default: state <= S_GAP;
            endcase
        end
    end
endmodule

