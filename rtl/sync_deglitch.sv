module usb_fs_ls_sync_deglitch #(
       parameter int unsigned DEGLITCH_CNT = 1
) (
    input  logic clk,
    input  logic rst_n,
    input  logic en,

    // Idle line state (runtime, set by the core from speed)
    input  logic idle_dp,
    input  logic idle_dm,

    input  logic dp,
    input  logic dm,

    output logic dp_sync,
    output logic dm_sync
);
    localparam int CNT_W =
        (DEGLITCH_CNT <= 1) ? 1 : $clog2(DEGLITCH_CNT);

    // Synchronizer registers
    logic dp_meta, dp_ff;
    logic dm_meta, dm_ff;

    // Two-flop synchronizer
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dp_meta <= idle_dp;
            dp_ff   <= idle_dp;

            dm_meta <= idle_dm;
            dm_ff   <= idle_dm;
        end
        else begin
            dp_meta <= dp;
            dp_ff   <= dp_meta;

            dm_meta <= dm;
            dm_ff   <= dm_meta;
        end
    end

    // Optional deglitch filtering
    generate
        if (DEGLITCH_CNT <= 1) begin : gen_no_deglitch

            assign dp_sync = dp_ff;
            assign dm_sync = dm_ff;

        end
        else begin : gen_deglitch

            logic dp_filtered;
            logic dm_filtered;

            logic [CNT_W-1:0] dp_count;
            logic [CNT_W-1:0] dm_count;

            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    dp_filtered <= idle_dp;
                    dm_filtered <= idle_dm;

                    dp_count <= '0;
                    dm_count <= '0;
                end
                else if (!en) begin
                    dp_filtered <= idle_dp;
                    dm_filtered <= idle_dm;

                    dp_count <= '0;
                    dm_count <= '0;
                end
                else begin

                    // D+
                    if (dp_ff == dp_filtered) begin
                        dp_count <= '0;
                    end
                    else if (dp_count == DEGLITCH_CNT-1) begin
                        dp_filtered <= dp_ff;
                        dp_count    <= '0;
                    end
                    else begin
                        dp_count <= dp_count + 1'b1;
                    end

                    // D-
                    if (dm_ff == dm_filtered) begin
                        dm_count <= '0;
                    end
                    else if (dm_count == DEGLITCH_CNT-1) begin
                        dm_filtered <= dm_ff;
                        dm_count    <= '0;
                    end
                    else begin
                        dm_count <= dm_count + 1'b1;
                    end
                end
            end

            assign dp_sync = dp_filtered;
            assign dm_sync = dm_filtered;

        end
    endgenerate

endmodule
