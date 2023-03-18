//==============================================================================
// usb2_cdr_loop_filter  -  2nd-order loop, textbook split:
//   P path : ONE-SHOT PHASE correction  p_adj = -Kp * ted   (added to the NCO phase once per edge)
//   I path : FREQUENCY integrator       i_state += -Ki * ted (step units, saturated)
//   loop_delta = i_state  (goes to the NCO step), p_adj goes to the NCO phase.
//
// Units: 1 UI = 2^ACC_W phase LSB.  ted LSB = 2^-TED_W UI.
//   Kp = 2^-KPsh  [UI of phase correction per UI of error, per edge]
//   Ki = 2^-KIsh  [UI/bit of frequency change per UI of error, per edge]
//   p_adj   = -(ted << (ACC_W-TED_W-KPsh))
//   i_delta = -ted * round(2^(ACC_W-TED_W-KIsh) / OS)      (OS = samples per bit of that speed)
//
// Loop dynamics for transition density rho (~0.5):  wn^2 = rho*Ki,  zeta = Kp*sqrt(rho)/(2*sqrt(Ki)) [per bit]
// Gain sets: [LS], [FS], [HS] x [HI = ACQUIRE, LO = TRACK];  speed 00 = LS, 01 = FS, 10 = HS.
//==============================================================================
module usb2_cdr_loop_filter #(
    parameter TED_W   = 6,
    parameter LOOP_W  = 18,
    parameter ACC_W   = 24,
    parameter OS_X    = 40,       // samples/bit LS and FS
    parameter OS_H    = 4,        // samples/bit HS
    parameter KP_L_HI = 2, parameter KP_L_LO = 2,      // LS
    parameter KI_L_HI = 5, parameter KI_L_LO = 6,
    parameter KP_X_HI = 2, parameter KP_X_LO = 3,      // FS
    parameter KI_X_HI = 6, parameter KI_X_LO = 8,
    parameter KP_H_HI = 2, parameter KP_H_LO = 5,
    parameter KI_H_HI = 9, parameter KI_H_LO = 11
)(
    input  wire                     clk_sys,
    input  wire                     rstn,
    input  wire                     ce,
    input  wire signed [TED_W-1:0]  ted_value,
    input  wire                     ted_valid,
    input  wire                     gain_sel,       // 1 = HI (ACQUIRE), 0 = LO (TRACK)
    input  wire                     loop_reset,
    input  wire [1:0]               speed,
    input  wire [ACC_W-1:0]         lim,            // |i_state| limit, step units (per speed)
    output wire signed [LOOP_W-1:0] loop_delta,     // frequency word  -> NCO step
    output wire signed [ACC_W-1:0]  p_adj,          // phase correction (valid with ted_valid)
    output wire signed [LOOP_W-1:0] i_delta,
    output reg  signed [LOOP_W-1:0] i_state
);
    localparam integer SH0 = ACC_W - TED_W;
    localparam integer KIM_L_HI = ((1 << (SH0 - KI_L_HI)) + OS_X/2) / OS_X;
    localparam integer KIM_L_LO = ((1 << (SH0 - KI_L_LO)) + OS_X/2) / OS_X;
    localparam integer KIM_X_HI = ((1 << (SH0 - KI_X_HI)) + OS_X/2) / OS_X;
    localparam integer KIM_X_LO = ((1 << (SH0 - KI_X_LO)) + OS_X/2) / OS_X;
    localparam integer KIM_H_HI = ((1 << (SH0 - KI_H_HI)) + OS_H/2) / OS_H;
    localparam integer KIM_H_LO = ((1 << (SH0 - KI_H_LO)) + OS_H/2) / OS_H;

    wire is_hs = (speed == 2'b10);
    wire is_ls = (speed == 2'b00);
    // timing: every gain set is a compile-time constant, so build the six results from constants and mux them
    // (no variable multiplier, no barrel shifter).  Behaviour is identical to the old kp_sh / ki_mul selection.
    wire [2:0] gsel = is_hs ? (gain_sel ? 3'd0 : 3'd1) :
                      is_ls ? (gain_sel ? 3'd2 : 3'd3) : (gain_sel ? 3'd4 : 3'd5);

    wire signed [ACC_W+1:0] ted_x = ted_value;

    wire signed [ACC_W+1:0] p0 = -(ted_x <<< (SH0 - KP_H_HI));
    wire signed [ACC_W+1:0] p1 = -(ted_x <<< (SH0 - KP_H_LO));
    wire signed [ACC_W+1:0] p2 = -(ted_x <<< (SH0 - KP_L_HI));
    wire signed [ACC_W+1:0] p3 = -(ted_x <<< (SH0 - KP_L_LO));
    wire signed [ACC_W+1:0] p4 = -(ted_x <<< (SH0 - KP_X_HI));
    wire signed [ACC_W+1:0] p5 = -(ted_x <<< (SH0 - KP_X_LO));
    wire signed [ACC_W+1:0] p_full = (gsel==3'd0) ? p0 : (gsel==3'd1) ? p1 : (gsel==3'd2) ? p2 :
                                     (gsel==3'd3) ? p3 : (gsel==3'd4) ? p4 : p5;
    assign p_adj = p_full[ACC_W-1:0];

    localparam signed [ACC_W+1:0] KM0 = KIM_H_HI, KM1 = KIM_H_LO, KM2 = KIM_L_HI,
                                  KM3 = KIM_L_LO, KM4 = KIM_X_HI, KM5 = KIM_X_LO;
    wire signed [ACC_W+1:0] d0 = -(ted_x * KM0);
    wire signed [ACC_W+1:0] d1 = -(ted_x * KM1);
    wire signed [ACC_W+1:0] d2 = -(ted_x * KM2);
    wire signed [ACC_W+1:0] d3 = -(ted_x * KM3);
    wire signed [ACC_W+1:0] d4 = -(ted_x * KM4);
    wire signed [ACC_W+1:0] d5 = -(ted_x * KM5);
    wire signed [ACC_W+1:0] i_d = (gsel==3'd0) ? d0 : (gsel==3'd1) ? d1 : (gsel==3'd2) ? d2 :
                                  (gsel==3'd3) ? d3 : (gsel==3'd4) ? d4 : d5;
    assign i_delta = i_d[LOOP_W-1:0];

    wire signed [ACC_W+1:0] limx = $signed({2'b00, lim});
    wire signed [ACC_W+1:0] i_sum = $signed({{(ACC_W+2-LOOP_W){i_state[LOOP_W-1]}}, i_state}) + i_d;
    wire signed [ACC_W+1:0] i_sat = (i_sum > limx) ? limx : (i_sum < -limx) ? -limx : i_sum;

    always @(posedge clk_sys or negedge rstn) begin
        if (!rstn)                i_state <= {LOOP_W{1'b0}};
        else if (loop_reset)      i_state <= {LOOP_W{1'b0}};
        else if (ce && ted_valid) i_state <= i_sat[LOOP_W-1:0];
    end
    assign loop_delta = i_state;
endmodule
