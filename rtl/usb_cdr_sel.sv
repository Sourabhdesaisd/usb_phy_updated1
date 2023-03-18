//==============================================================================
// usb_cdr_sel : common wrapper that selects the CDR implementation at compile time
//
//   +define+USE_NCO_CDR   -> NCO-based CDR   (nco/*.sv,    top = usb2_cdr_top)
//   (nothing defined)     -> counter-based CDR (no_nco/*.sv, top = usb_cdr_top)
//
// Common speed encoding (both cores agree): 2'b00 = LS, 2'b01 = FS, 2'b10 = HS.
//
// Outputs
//   dp_out / dm_out    : recovered line state
//   recovered_bit_clk  : recovered bit clock
//                        (NCO: 1-clk pulse at the input bit centre;  no-NCO: toggling clock)
//
// Clock requirement differs per build:
//   NCO    : clk = 480 MHz (LS/FS), 1.92 GHz (HS, 4 samples/bit)
//   no-NCO : clk = 480 MHz for all speeds (HS retimer samples on the negedge)
//==============================================================================
module usb_cdr_sel #(
    parameter DEGLITCH_W = 2
)(
    input  wire       clk,
    input  wire       rstn,
    input  wire [1:0] speed,        // 00 LS, 01 FS, 10 HS
    input  wire       dp,
    input  wire       dm,
    output wire       dp_out,
    output wire       dm_out,
    output wire       recovered_bit_clk
);
`ifdef USE_NCO_CDR
    usb2_cdr_top #(.DEGLITCH_W(DEGLITCH_W)) u_cdr (
        .clk_sys           (clk),
        .rstn              (rstn),
        .speed             (speed),
        .dp                (dp),
        .dm                (dm),
        .dp_out            (dp_out),
        .dm_out            (dm_out),
        .recovered_bit_clk (recovered_bit_clk)
    );
`else
    usb_cdr_top #(.DEGLITCH_CNT(DEGLITCH_W)) u_cdr (
        .clk           (clk),
        .rst_n         (rstn),
        .speed         (speed),
        .dp            (dp),
        .dm            (dm),
        .dp_out        (dp_out),
        .dm_out        (dm_out),
        .recovered_clk (recovered_bit_clk)
    );
`endif
endmodule
