// file: usb2_phy_us_tick.sv   (module usb2_phy_us_tick)
//
// 1 us time base for the speed / power control (usb2_phy_spd_ctrl).
// tick_us is high for exactly one clk every 1 us.  It is free running: the control block measures
// times with an accuracy of +/- 1 us, and every window in USB 2.0 7.1.7.5 - 7.1.7.7 is wider than that.
// The narrowest windows are TWTREV (3.0 .. 3.125 ms = 125 us wide) and TWTRSTHS (100 .. 875 us), both Table 7-14.
//
// CLK_HZ must be a multiple of 1 MHz and at least 2 MHz (480 MHz: one tick every 480 clk).
module usb2_phy_us_tick
#(
    parameter int CLK_HZ = 480_000_000
)(
    input  logic clk,
    input  logic rst_n,
    output logic tick_us
);
    localparam int DIV   = CLK_HZ / 1_000_000;      // clk cycles per us
    localparam int CNT_W = $clog2(DIV);

    logic [CNT_W-1:0] cnt;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt     <= '0;
            tick_us <= 1'b0;
        end else if (cnt == CNT_W'(DIV - 1)) begin
            cnt     <= '0;
            tick_us <= 1'b1;
        end else begin
            cnt     <= cnt + 1'b1;
            tick_us <= 1'b0;
        end
    end
endmodule

