// file: usb_sie_clk_gen.sv
// Divides the 480 MHz PHY clock by DIV (8 -> 60 MHz) for the SIE / upper layers.
// Time reference: 480 MHz is the HS bit rate (USB 2.0 7.1.11, 480.00 Mb/s +/- 500 ppm); 60 MHz = one byte (8 HS bit times) per
// SIE clock, period 16.67 ns.  sie_clk inherits the accuracy of the PLL.
//   sie_clk    : divided clock (rising edge aligned to a clk edge)
//   sie_clk_en : high for the one clk cycle that ENDS with the rising edge of
//                sie_clk. Use it as a clock-enable (always_ff @(posedge clk)
//                if (sie_clk_en) ...) in simulation to avoid derived-clock races.
module usb_sie_clk_gen
#(
    parameter int DIV = 8
)(
    input  logic clk,
    input  logic rst_n,
    output logic sie_clk,
    output logic sie_clk_en
);
    localparam int CNT_W = (DIV > 1) ? $clog2(DIV) : 1;
    logic [CNT_W-1:0] cnt, cnt_n;

    assign cnt_n      = (cnt == CNT_W'(DIV-1)) ? '0 : cnt + 1'b1;
    assign sie_clk_en = (cnt == CNT_W'(DIV/2-1));

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt     <= '0;
            sie_clk <= 1'b0;
        end else begin
            cnt     <= cnt_n;
            sie_clk <= (cnt_n >= CNT_W'(DIV/2));
        end
    end
endmodule

