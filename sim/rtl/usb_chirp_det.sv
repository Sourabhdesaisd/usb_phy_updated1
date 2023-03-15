// file: usb2_chirp_detect.sv   (module usb2_chirp_detect)
//
// Hub chirp detector for the HS detection handshake, USB 2.0 7.1.7.5 (device side, step 8):
// the device must see Chirp K - J - K - J - K - J at minimum, every K and J present for at least TFILT (2.5 us).
// Time references: TFILT >= 2.5 us (Table 7-13, 7.1.7.5 step 8a); the hub sends each chirp K / J for TDCHBIT = 40 .. 60 us
// (Table 7-13, step 6), so a real chirp state is about 16 .. 24 times longer than the filter time.
// After the third J the control block switches to HS within TWTHS = 500 us (Table 7-14, step 8a).
// The filtering of "present for TFILT" is done outside (k_f / j_f from the line filter of the control block);
// this block only checks the ORDER of the filtered states.
//
//   en        1 while the device listens (after its own chirp K has ended), 0 clears everything
//   k_f, j_f  the line is K (J) and has been so for >= TFILT
//   inv_f     the line is SE0 or SE1 (anything that is not K or J) for a short debounce time:
//             it breaks the sequence (K / J to K / J transitions with a few ns of skew do not count)
//   chirp_ok  K J K J K J seen, stays 1 until en = 0
//
// armed: the device's own chirp K may still be in the filter when en rises.  The detector only starts after the
// line has left K once (SE0 / SE1 or J seen), so the device never counts its own chirp as a hub chirp.
module usb2_chirp_detect (
    input  logic clk,
    input  logic rst_n,
    input  logic en,
    input  logic k_f,
    input  logic j_f,
    input  logic inv_f,
    output logic chirp_ok
);
    logic       armed;
    logic [2:0] seq;                 // number of K / J states seen in order (0 .. 6)
    logic       expect_k;

    assign expect_k = ~seq[0];       // even count: the next state must be K, odd: J
    assign chirp_ok = armed && (seq == 3'd6);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            armed <= 1'b0;
            seq   <= 3'd0;
        end else if (!en) begin
            armed <= 1'b0;
            seq   <= 3'd0;
        end else if (!armed) begin
            seq <= 3'd0;
            if (inv_f || j_f) armed <= 1'b1;
        end else if (seq != 3'd6) begin
            if (inv_f)                    seq <= 3'd0;
            else if (expect_k && k_f)     seq <= seq + 3'd1;
            else if (!expect_k && j_f)    seq <= seq + 3'd1;
        end
    end
endmodule

