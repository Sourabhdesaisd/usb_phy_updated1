module usb_fs_ls_oversampling #(
    parameter int unsigned PHASE_W = 9   // must match the core's PHASE_W
) (
    input  logic [PHASE_W-1:0] sample_phase,
    input  logic [PHASE_W-1:0] phase_count,
    input  logic               phase_valid,

    output logic               sample_enable
);

    assign sample_enable =
        phase_valid && (phase_count == (sample_phase - 1'b1));
/*assign sample_enable =
        phase_valid && (phase_count == (sample_phase - 3'd3));*/

endmodule
