module usb_cdr_top #(
    parameter int unsigned CLK_FREQ_HZ  = 480_000_000,
    parameter int unsigned DEGLITCH_CNT = 1
) (
    input  logic       clk,        // 480 MHz PLL clock
    input  logic       rst_n,
   // input  logic       en,
    input  logic [1:0] speed,      // 0 = FS, 1 = LS, 2 = HS

    input  logic       dp,
    input  logic       dm,

    output logic       dp_out,
    output logic       dm_out,
    output logic       recovered_clk
);

    localparam logic [1:0] SPEED_HS = 2'd2;
    localparam logic       en=1'b1;
    logic       cdr_strobe;     // internal (not a port)

    logic is_hs;
    assign is_hs = (speed == SPEED_HS);

    logic fsls_dp_out, fsls_dm_out, fsls_strobe, fsls_rclk;
    logic hs_dp_out,   hs_dm_out,   hs_strobe,   hs_rclk;

    // LS/FS CDR (active when speed is not HS)
    usb_fs_ls_cdr_core #(
        .CLK_FREQ_HZ  (CLK_FREQ_HZ),
        .DEGLITCH_CNT (DEGLITCH_CNT)
    ) u_cdr_fs_ls (
        .clk           (clk),
        .rst_n         (rst_n),
        .en            (en && !is_hs),
        .speed         (speed),
        .dp            (dp),
        .dm            (dm),
        .dp_out        (fsls_dp_out),
        .dm_out        (fsls_dm_out),
        .cdr_strobe    (fsls_strobe),
        .recovered_clk (fsls_rclk)
    );

    // HS retimer (active only when speed is HS)
    usb_hs_cdr #(
        .IDLE_DP (1'b0),     // HS idle is SE0
        .IDLE_DM (1'b0)
    ) u_cdr_hs (
        .clk_hs        (clk),
        .rst_n         (rst_n),
        .en            (en && is_hs),
        .dp            (dp),
        .dm            (dm),
        .dp_out        (hs_dp_out),
        .dm_out        (hs_dm_out),
        .cdr_strobe    (hs_strobe),
        .recovered_clk (hs_rclk)
    );

    // Output select
    always_comb begin
        if (is_hs) begin
            dp_out        = hs_dp_out;
            dm_out        = hs_dm_out;
            cdr_strobe    = hs_strobe;
           // recovered_clk = hs_rclk;
            recovered_clk = cdr_strobe;
        end
        else begin
            dp_out        = fsls_dp_out;
            dm_out        = fsls_dm_out;
            cdr_strobe    = fsls_strobe;
            //recovered_clk = fsls_rclk;
            recovered_clk = cdr_strobe;
        end
    end

endmodule
