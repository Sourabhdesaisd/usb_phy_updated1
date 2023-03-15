// USB High-Speed (480 Mbps) CDR
// clk_hs runs at the bit rate (480 MHz, OSR = 1), so there is no oversampling.
// Data is synchronised with a 2-FF chain on the posedge, then sampled on the
// negedge, which lands in the middle of the bit period.
module usb_hs_cdr #(
    // HS idle state is SE0 (both lines low)
    parameter bit IDLE_DP = 1'b0,
    parameter bit IDLE_DM = 1'b0
) (
    input  logic clk_hs,
    input  logic rst_n,
    input  logic en,

    input  logic dp,
    input  logic dm,

    output logic dp_out,
    output logic dm_out,
    output logic cdr_strobe,
    output logic recovered_clk
);

         // 1. Two-flop synchroniser (posedge)
         logic dp_meta, dp_ff;
    logic dm_meta, dm_ff;

    always_ff @(posedge clk_hs or negedge rst_n) begin
        if (!rst_n) begin
            dp_meta <= IDLE_DP;
            dp_ff   <= IDLE_DP;
            dm_meta <= IDLE_DM;
            dm_ff   <= IDLE_DM;
        end
        else begin
            dp_meta <= dp;
            dp_ff   <= dp_meta;
            dm_meta <= dm;
            dm_ff   <= dm_meta;
        end
    end

         // 2. Centre sampling on the negedge
         logic en_n;

    always_ff @(negedge clk_hs or negedge rst_n) begin
        if (!rst_n) begin
            dp_out     <= IDLE_DP;
            dm_out     <= IDLE_DM;
            cdr_strobe <= 1'b0;
            en_n       <= 1'b0;
        end
        else begin
            en_n <= en;
            if (en) begin
                dp_out     <= dp_ff;
                dm_out     <= dm_ff;
                cdr_strobe <= 1'b1;   // one valid bit every clock
            end
            else begin
                dp_out     <= IDLE_DP;
                dm_out     <= IDLE_DM;
                cdr_strobe <= 1'b0;
            end
        end
    end

         // 3. Recovered clock
         // Enable is captured on the negedge (clock low), so the gate cannot glitch.
    assign recovered_clk = clk_hs & en_n;

endmodule
