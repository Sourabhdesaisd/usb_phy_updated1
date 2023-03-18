//==============================================================================
// usb2_cdr_phase_acc  (NCO)
//   step_eff = clamp(step_nom + loop_delta, step_nom -/+ lim)
//   phase   <= phase + step_eff + phase_adj       (on ce)
//   carry   -> bit_strobe (registered; phase then shows the residual after the wrap)
//   phase_adj is the one-shot proportional correction; the phase saturates at 0 rather
//   than wrapping backwards (a backwards wrap would create a duplicate strobe).
//   early_strobe : pulse EARLY clk_sys *before* the data strobe, i.e. on the bit centre as seen
//                  on the INPUT pins (see top: it is the pipeline-compensated recovered_bit_clk).
//==============================================================================
/*module usb2_cdr_phase_acc #(
    parameter W       = 24,
    parameter LOOP_W  = 18
)(
    input  wire                     clk_sys,
    input  wire                     rstn,
    input  wire                     ce,
    input  wire                     acc_reset,
    input  wire [W-1:0]             step_nom,
    input  wire [W-1:0]             reset_phase,
    input  wire [W-1:0]             lim,
    input  wire [W-1:0]             early_thr,      // phase value at which early_strobe fires
    input  wire                     early_en,
    input  wire signed [LOOP_W-1:0] loop_delta,
    input  wire signed [W-1:0]      phase_adj,
    output reg  [W-1:0]             phase,
    output reg                      bit_strobe,
    output reg                      early_strobe,
    output wire [W-1:0]             step_eff
);
    wire signed [W+2:0] limx = $signed({3'b000, lim});
    wire signed [W+2:0] nom  = $signed({3'b000, step_nom});
    wire signed [W+2:0] sum  = nom + $signed({{(W+3-LOOP_W){loop_delta[LOOP_W-1]}}, loop_delta});
    wire signed [W+2:0] lo   = nom - limx;
    wire signed [W+2:0] hi   = nom + limx;
    wire signed [W+2:0] stc  = (sum < lo) ? lo : (sum > hi) ? hi : sum;
    assign step_eff = stc[W-1:0];

    wire signed [W+2:0] nxt  = $signed({3'b000, phase}) + $signed({3'b000, step_eff})
                             + $signed({{3{phase_adj[W-1]}}, phase_adj});
    wire carry = (nxt >= $signed({3'b001, {W{1'b0}}}));
    wire neg   = nxt[W+2];
    wire [W-1:0] phase_n = carry ? (nxt - $signed({3'b001, {W{1'b0}}})) : neg ? {W{1'b0}} : nxt[W-1:0];

    always @(posedge clk_sys or negedge rstn) begin
        if (!rstn) begin
            phase <= reset_phase; bit_strobe <= 1'b0; early_strobe <= 1'b0;
        end else if (acc_reset) begin
            phase <= reset_phase; bit_strobe <= 1'b0; early_strobe <= 1'b0;
        end else if (ce) begin
            phase        <= phase_n;
          //  bit_strobe   <= carry;
          //  bit_strobe   <= early_strobe;
           // early_strobe <= early_en && !carry && (phase_n >= early_thr) && (phase < early_thr);
            bit_strobe <= early_en && !carry && (phase_n >= early_thr) && (phase < early_thr);
        end
    end
endmodule*/



//==============================================================================
// usb2_cdr_phase_acc  (NCO)
//   step_eff = clamp(step_nom + loop_delta, step_nom -/+ lim)
//   phase   <= phase + step_eff + phase_adj       (on ce)
//   carry   -> bit_strobe (registered; phase then shows the residual after the wrap)
//   phase_adj is the one-shot proportional correction; the phase saturates at 0 rather
//   than wrapping backwards (a backwards wrap would create a duplicate strobe).
//   early_strobe : pulse EARLY clk_sys *before* the data strobe, i.e. on the bit centre as seen
//                  on the INPUT pins (see top: it is the pipeline-compensated recovered_bit_clk).
//==============================================================================
module usb2_cdr_phase_acc #(
    parameter W       = 24,
    parameter LOOP_W  = 18
)(
    input  wire                     clk_sys,
    input  wire                     rstn,
    input  wire                     ce,
    input  wire                     acc_reset,
    input  wire [W-1:0]             step_nom,
    input  wire [W-1:0]             reset_phase,
    input  wire [W-1:0]             lim,
    input  wire [W-1:0]             early_thr,      // phase value at which early_strobe fires
    input  wire                     early_en,
    input  wire signed [LOOP_W-1:0] loop_delta,
    input  wire signed [W-1:0]      phase_adj,
    output reg  [W-1:0]             phase,
    output wire                     bit_strobe,       // 1 clk_sys pulse (registered strobe qualified by ce)
    output wire                     early_strobe,     // 1 clk_sys pulse
    output wire [W-1:0]             step_eff
);
    wire signed [W+2:0] limx = $signed({3'b000, lim});
    wire signed [W+2:0] nom  = $signed({3'b000, step_nom});
    wire signed [W+2:0] sum  = nom + $signed({{(W+3-LOOP_W){loop_delta[LOOP_W-1]}}, loop_delta});
    wire signed [W+2:0] lo   = nom - limx;
    wire signed [W+2:0] hi   = nom + limx;
    wire signed [W+2:0] stc  = (sum < lo) ? lo : (sum > hi) ? hi : sum;
    // timing: the clamp (add + 2 compares + mux) is registered, so the phase adder starts from a flop.
    // step_eff follows loop_delta one clk_sys later; loop_delta only changes on ce, so LS is unaffected and
    // in FS/HS the frequency path just gets 1 clk of extra latency (negligible against the loop bandwidth).
    reg [W-1:0] step_eff_r;
    always @(posedge clk_sys or negedge rstn) begin
        if (!rstn) step_eff_r <= step_nom;
        else       step_eff_r <= stc[W-1:0];
    end
    assign step_eff = step_eff_r;

    wire signed [W+2:0] nxt  = $signed({3'b000, phase}) + $signed({3'b000, step_eff})
                             + $signed({{3{phase_adj[W-1]}}, phase_adj});
    // timing: no wide compare / subtract.  phase < 2^W and |step+phase_adj| < 2^(W-1), so nxt < 2^(W+1):
    // carry is just bit W, and the wrapped phase nxt - 2^W is simply the low W bits.
    wire neg   = nxt[W+2];
    wire carry = ~neg & (nxt[W+1] | nxt[W]);
    wire [W-1:0] phase_n = neg ? {W{1'b0}} : nxt[W-1:0];

    // Exactly one early strobe and one data strobe per NCO period.
    //   fired = the early strobe was already issued in this period.  The old edge test
    //   (phase < thr <= phase_n && !carry) lost the strobe when a one-shot phase_adj jumped
    //   the phase straight over the wrap (missed bit = slip) and repeated it when a negative
    //   phase_adj pulled the phase back under early_thr (duplicate bit = slip).
    //   If the early point is jumped over, the early strobe fires together with the carry.
    reg  fired;
    reg  bit_strobe_r, early_strobe_r;   // registered at the ce edge, so they stay high until the next ce edge (8 clk in LS)
    // Qualify with ce: the registered strobe is high for DIV clk_sys, ce is true only in the last of them,
    // so the visible strobe is exactly 1 clk_sys wide (same instant the sampler already used).
    assign bit_strobe   = bit_strobe_r   & ce;
    assign early_strobe = early_strobe_r & ce;
    wire hit_early = early_en && !fired && (carry || (phase_n >= early_thr));

    always @(posedge clk_sys or negedge rstn) begin
        if (!rstn) begin
            phase <= reset_phase; bit_strobe_r <= 1'b0; early_strobe_r <= 1'b0; fired <= 1'b0;
        end else if (acc_reset) begin
            phase <= reset_phase; bit_strobe_r <= 1'b0; early_strobe_r <= 1'b0; fired <= 1'b0;
        end else if (ce) begin
            phase        <= phase_n;
            bit_strobe_r   <= carry;                     // data strobe: phase shows the residual
            early_strobe_r <= hit_early;
            fired        <= carry ? 1'b0 : (fired | hit_early);
        end
    end
endmodule
