//==============================================================================
// usb2_cdr_oversampler : shift register of the last OS ce-samples of rx_s.
//   sample_window[k] = rx_s delayed by (k+2) ce ticks  (tap0 = newest).
//==============================================================================
module usb2_cdr_oversampler #(
    parameter integer OS = 40,
    parameter         RST_LVL = 1'b1
)(
    input  wire          clk_sys,
    input  wire          rstn,
    input  wire          ce,             // sample enable: 1 = FS (480 MHz), 1 of 8 clk = LS (60 MHz)
    input  wire          rx_s,

    output wire [OS-1:0] sample_shift,
    output reg  [OS-1:0] sample_window,
    output reg           rx_s_d
);
    // One shift register for both speeds.  The sampling rate is set by ce, so
    // OS taps always span exactly one bit:  FS 480/12 = 40,  LS 60/1.5 = 40.
    reg [OS-1:0] shift_reg;
    assign sample_shift = shift_reg;

    always @(posedge clk_sys or negedge rstn) begin
        if (!rstn) begin
            shift_reg     <= {OS{RST_LVL}};
            sample_window <= {OS{RST_LVL}};
            rx_s_d        <= RST_LVL;
        end else if (ce) begin
            shift_reg     <= {shift_reg[OS-2:0], rx_s};
            sample_window <= shift_reg;
            rx_s_d        <= rx_s;
        end
    end
endmodule
