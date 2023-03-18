//==============================================================================
// usb2_cdr_error_detection
//   edge  = rx_s ^ rx_s_d ; phase_value <= phase on an edge ;
//   error = phase_value - edge_ref (wrapped) ; ted = top TED_W bits (1 LSB = 2^-TED_W UI)
//   ted > 0 : edge late in NCO phase  (NCO early)   ted < 0 : edge early (NCO late)
//   edge_ref is a run-time input because it depends on the speed (OS differs LS/FS vs HS).
//==============================================================================
module usb2_cdr_error_detection #(
    parameter W     = 24,
    parameter TED_W = 6
)(
    input  wire                     clk_sys,
    input  wire                     rstn,
    input  wire                     ce,
    input  wire                     rx_s,
    input  wire                     rx_s_d,
    input  wire [W-1:0]             phase,
    input  wire [W-1:0]             edge_ref,
    output wire                     edge_o,
    output reg  [W-1:0]             phase_value,
    output wire signed [W-1:0]      error,
    output wire signed [TED_W-1:0]  ted_value,
    output wire                     ted_valid
);
    wire edge_w = rx_s ^ rx_s_d;
    assign edge_o = edge_w;

    // timing: the subtract phase - edge_ref is done when the edge is captured and stored in error_r,
    // so the loop filter / NCO see a plain register (same cycle as before: error_r == phase_value - edge_ref).
    reg edge_q;
    reg [W-1:0] error_r;
    always @(posedge clk_sys or negedge rstn) begin
        if (!rstn) begin
            edge_q      <= 1'b0;
            phase_value <= {W{1'b0}};
            error_r     <= {W{1'b0}};
        end else if (ce) begin
            edge_q <= edge_w;
            if (edge_w) begin
                phase_value <= phase;
                error_r     <= phase - edge_ref;
            end
        end
    end

    assign error     = $signed(error_r);
    wire signed [TED_W-1:0] ted_raw = error[W-1 -: TED_W];
    assign ted_value = edge_q ? ted_raw : {TED_W{1'b0}};
    assign ted_valid = edge_q;
endmodule
