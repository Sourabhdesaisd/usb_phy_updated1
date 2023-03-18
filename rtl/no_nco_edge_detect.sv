module usb_fs_ls_edge_detect (
    input  logic clk,
    input  logic rst_n,
    input  logic en,

    input  logic idle_dp,     // runtime idle level of D+ (set by the core)
    input  logic dp_sync,

    output logic edge_detect
);

    logic dp_prev;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            dp_prev <= idle_dp;
        else if (!en)
            dp_prev <= idle_dp;
        else
            dp_prev <= dp_sync;
    end

    // Detect both rising and falling transitions
    assign edge_detect = en && (dp_sync ^ dp_prev);

endmodule
