module usb_fs_ls_phase_counter #(
    parameter int unsigned PHASE_W = 9   // must match the core's PHASE_W
) (
    input  logic               clk,
    input  logic               rst_n,
    input  logic               en,
    input  logic [PHASE_W-1:0] osr,
    input  logic               edge_detect,

    output logic [PHASE_W-1:0] phase_count,
    output logic               phase_valid
);

    // On every detected edge the count restarts at 0, so the bit boundary is
    // phase 0 and oversampling fires at sample_phase - 1, i.e. sample_phase
    // clocks after the edge (the middle of the bit).
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            phase_count <= '0;
            phase_valid <= 1'b0;
        end
        else if (!en) begin
            phase_count <= '0;
            phase_valid <= 1'b0;
        end
        else if (edge_detect) begin
            phase_count <= '0;
            phase_valid <= 1'b1;
        end
        else if (phase_valid) begin
            if (phase_count == osr - 1'b1)
                phase_count <= '0;
            else
                phase_count <= phase_count + 1'b1;
        end
    end

endmodule
