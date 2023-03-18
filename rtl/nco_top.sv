//==============================================================================
// usb2_cdr_top : USB 2.0 LS / FS (and HS, see below) digital clock-and-data recovery
//   rx_serial -> Sync+Deglitch -> Oversampler -> Edge detect/TED -> Loop filter -> NCO -> Sampler
//
// Clock plan.  clk_sys = 480 MHz (from the PLL) and the operating mode is selected ONLY by 'speed':
//   speed 00 = LS : clk_sys = clk_sys (480 MHz),  ce = 1 of 8, OS = 40 samples/bit
//   speed 01 = FS : clk_sys = clk_sys (480 MHz),  ce = 1,      OS = 40 samples/bit
//   speed 10 = HS : clk_sys = 4 x clk_sys (1.92 GHz, x4 multiplier inside the top), ce = 1, OS = 4 samples/bit
//   Changing 'speed' at run time switches the core clock and restarts the lock FSM (back to IDLE).
//
// FAST_TAP / DEGLITCH_W : latency knobs. data_strobe (rx_bit_valid) comes 5 clk after the input bit centre (FAST_TAP=0, DEGLITCH_W=2)
//                     down to 2 clk (FAST_TAP=2, DEGLITCH_W=1, no glitch filtering).
// recovered_bit_clk : 1-clk pulse on the bit centre as seen on the INPUT pins (LS/FS: pipeline-
//                     compensated, fires EARLY clocks before the data is ready).
// rx_bit_valid      : 1-clk pulse, qualifies recovered_data / dp_out / dm_out (data is centred).
// Inputs: dp/dm only.  rx_serial is derived inside (LS: dm, FS: dp, held through SE0); in HS, dp must carry
//         the PHY's HS differential-receiver output.  HS 'packet present' is derived internally from edge activity.
//==============================================================================
/*module usb2_cdr_top #(
    parameter OS         = 40,                 // samples per bit at LS and FS (ce ticks)
    parameter ACC_WIDTH  = 24,
    parameter TED_W      = 6,
    parameter LOOP_W     = ACC_WIDTH - 6,
    parameter DEGLITCH_W = 2,                  // LS/FS (480 MHz core): glitches shorter than this many clk_sys are removed
    // loop gains, K = 2^-n   (see loop_filter.sv)
    parameter KP_L_HI = 2, parameter KP_L_LO = 2,
    parameter KI_L_HI = 5, parameter KI_L_LO = 6,
    parameter KP_X_HI = 2, parameter KP_X_LO = 3,
    parameter KI_X_HI = 6, parameter KI_X_LO = 8,
    parameter KP_H_HI = 2, parameter KP_H_LO = 5,   // HS ACQUIRE Kp = 1/4: pulls in from a +-0.5 UI first-edge error (1/16 hung up near +-0.5 UI until the ACQ timeout)
    parameter KI_H_HI = 9, parameter KI_H_LO = 11,
    // lock detector (|ted| in 1/64 UI)
    parameter TED_THR_X = 8,  parameter TED_BAD_X = 24,
    parameter TED_THR_H = 16, parameter TED_BAD_H = 31,
    parameter FAST_TAP   = 0,                  // 0: sample_window (2 ticks) 1: sample_shift (1) 2: rx_s directly (0)
    parameter EDGE_MIN   = 4,
    parameter M_GOOD     = 3,
    parameter BAD_MAX    = 20,
    parameter HS_IDLE_UI = 10                  // HS: no edge for this many bit times = no packet
)(
    input  wire       clk_sys,
    input  wire       rstn,
    input  wire [1:0] speed,            // 00 LS, 01 FS, 10 HS
    input  wire       dp,
    input  wire       dm,
    output logic      dp_out,
    output logic      dm_out,
    output logic      recovered_bit_clk
);
    wire rx_bit_valid;                  // internal: qualifies dp_out / dm_out (not a port)
    // effective clock multiple of the core clock (clk_sys) over 480 MHz
    localparam integer CME_H    = 4;                 // HS core clock = 4 x 480 MHz
    localparam integer DG       = DEGLITCH_W;        // deglitch width in clk_sys (LS/FS)
    wire clk_x4, clk_sys;
    wire is_hs_clk = (speed == 2'b10);
    usb2_cdr_pll_x4 u_pll (.clk_ref(clk_sys), .clk_x4(clk_x4));     // SIM MODEL: replace with the real x4 multiplier
    // core clock select: 480 MHz for LS/FS, x4 for HS.  SIM MODEL: use a glitch-free clock-mux cell for synthesis.
    assign clk_sys = is_hs_clk ? clk_x4 : clk_sys;

    localparam integer OS_H     = CME_H;
    localparam integer PIPE_LAT = 2 - FAST_TAP;   // sample tap latency in ce ticks
    localparam integer EDGE_LAT = 2;           // edge -> edge_q -> FSM state, in ce ticks
    localparam integer DIV_FS   = 1;                // clk_sys per ce tick, FS (480 MHz core)
    localparam integer DIV_LS   = 8;                // LS
    localparam integer LAT_IN   = (DG <= 1) ? 2 : (1 + DG);   // rx_serial -> rx_s, clk_sys
    localparam integer LOG2_OS  = $clog2(OS);

    //----------------------------------------------------------------------------------------------
    // per-speed constants (64-bit math)
    //----------------------------------------------------------------------------------------------
    localparam [63:0] TWO_W = 64'd1 << ACC_WIDTH;
    // phase step per ce tick:  1 UI = 2^ACC_WIDTH
    localparam [63:0] ST_X = TWO_W / OS;          // LS / FS
    localparam [63:0] ST_H = TWO_W / OS_H;        // HS
    // phase at which an on-time edge is captured so that the data strobe lands on the bit centre
    localparam [63:0] RF_X = TWO_W - (((OS   + 2*PIPE_LAT - 1) * ST_X) >> 1);
    localparam [63:0] RF_H = TWO_W - (((OS_H + 2*PIPE_LAT - 1) * ST_H) >> 1);
    // phase where the early strobe fires: (LAT_IN + PIPE_LAT*div) clk_sys before the data strobe
    localparam [63:0] EF_FS = TWO_W - (((LAT_IN + PIPE_LAT*DIV_FS) * ST_X) / DIV_FS);
    localparam [63:0] EF_LS = TWO_W - (((LAT_IN + PIPE_LAT*DIV_LS) * ST_X) / DIV_LS);

    localparam [ACC_WIDTH-1:0] STEP_X  = ST_X,  STEP_H  = ST_H;
    localparam [ACC_WIDTH-1:0] REF_X   = RF_X,  REF_H   = RF_H;
    localparam [ACC_WIDTH-1:0] RST_X   = RF_X + EDGE_LAT*ST_X;
    localparam [ACC_WIDTH-1:0] RST_H   = RF_H + EDGE_LAT*ST_H;
    localparam [ACC_WIDTH-1:0] ERLY_FS = EF_FS;
    localparam [ACC_WIDTH-1:0] ERLY_LS = EF_LS;
    localparam [ACC_WIDTH-1:0] LIM_LS  = (STEP_X + 25)  / 50;     // 2.0 %
    localparam [ACC_WIDTH-1:0] LIM_FS  = (STEP_X + 100) / 200;    // 0.5 %
    localparam [ACC_WIDTH-1:0] LIM_HS  = (STEP_H + 200) / 400;    // 0.25 %

    wire is_ls = (speed == 2'b00);
    wire is_hs = (speed == 2'b10);
    wire [ACC_WIDTH-1:0] step_nom    = is_hs ? STEP_H : STEP_X;
    wire [ACC_WIDTH-1:0] edge_ref    = is_hs ? REF_H  : REF_X;
    wire [ACC_WIDTH-1:0] reset_phase = is_hs ? RST_H  : RST_X;
    wire [ACC_WIDTH-1:0] lim         = is_hs ? LIM_HS : is_ls ? LIM_LS : LIM_FS;
    wire [ACC_WIDTH-1:0] early_thr   = is_ls ? ERLY_LS : ERLY_FS;
    wire                 early_en    = ~is_hs;
    wire [4:0]           dg_w        = is_hs ? 5'd1 : DG;

    //----------------------------------------------------------------------------------------------
    // enable synchroniser and clock enable
    //----------------------------------------------------------------------------------------------
    // speed change -> one-cycle FSM restart (IDLE: NCO parked, integrator cleared), then re-acquire
    reg [1:0] speed_q;
    always @(posedge clk_sys or negedge rstn) begin
        if (!rstn) speed_q <= speed;
        else       speed_q <= speed;
    end
    wire en_eff = (speed == speed_q);

    // rx_serial from the line: J = 1.  Held through SE0 / inactive so EOP does not create false edges.
    wire diff = dp ^ dm;
    reg  rx_last;
    always @(posedge clk_sys or negedge rstn) begin
        if (!rstn)     rx_last <= 1'b1;
        else if (diff) rx_last <= is_ls ? dm : dp;
    end
    wire rx_serial = diff ? (is_ls ? dm : dp) : rx_last;

    localparam integer CE_W = $clog2(DIV_LS) + 1;
    reg [CE_W-1:0] ce_cnt;
    wire [CE_W-1:0] div_m1 = is_hs ? {CE_W{1'b0}} : is_ls ? DIV_LS-1 : DIV_FS-1;
    wire ce = (ce_cnt >= div_m1);
    always @(posedge clk_sys or negedge rstn) begin
        if (!rstn)    ce_cnt <= {CE_W{1'b0}};
        else if (ce)  ce_cnt <= {CE_W{1'b0}};
        else          ce_cnt <= ce_cnt + 1'b1;
    end

    //----------------------------------------------------------------------------------------------
    wire rx_sync, rx_s, d_p_sync, d_n_sync, se0_l, se1_l, idle_l;
    wire [OS-1:0] sample_shift, sample_window;
    wire rx_s_d;
    wire [ACC_WIDTH-1:0] phase, phase_value, step_eff;
    wire signed [ACC_WIDTH-1:0] error, p_adj;
    wire edge_w;
    wire signed [TED_W-1:0] ted_value;
    wire ted_valid;
    wire signed [LOOP_W-1:0] loop_delta, i_delta, i_state;
    wire data_strobe, early_strobe, sample_tap, sel_o;
    // bit_strobe = 1 clk pulse at the bit centre as seen on the INPUT pins (LS/FS: early strobe; HS: no early strobe, so the data strobe)
    // data_strobe = 1 clk pulse when the sampled data is ready (about 5 clk after the centre); loads rx_bit_valid/recovered data
    wire bit_strobe = early_en ? early_strobe : data_strobe;
    wire acc_reset, loop_reset, gain_sel, locked;
    wire [1:0] fsm_state;

    // HS packet-present: set by any edge, cleared after HS_IDLE_UI bit times without one (ce ticks)
    localparam integer HS_IDLE_T = HS_IDLE_UI * OS_H;
    reg [11:0] hs_idle_cnt;
    always @(posedge clk_sys or negedge rstn) begin
        if (!rstn)          hs_idle_cnt <= HS_IDLE_T;
        else if (ce) begin
            if (edge_w)                      hs_idle_cnt <= 12'd0;
            else if (hs_idle_cnt < HS_IDLE_T) hs_idle_cnt <= hs_idle_cnt + 1'b1;
        end
    end
    wire hs_rx_active = (hs_idle_cnt < HS_IDLE_T);

    // line state: in HS the activity flag replaces SE0 / J detection
    wire se0  = is_hs ? ~hs_rx_active : se0_l;
    wire se1  = is_hs ? 1'b0 : se1_l;   // HS: only 'no activity' (se0) is an EOP; se1 must not be hs_rx_active or line_bad is always 1
    wire idle = is_hs ? ~hs_rx_active : idle_l;

    usb2_cdr_sync_deglitch u_sync (
        .clk_sys(clk_sys), .rstn(rstn), .rx_serial(rx_serial), .d_p(dp), .d_n(dm), .speed(speed),
        .dg_w(dg_w), .rx_sync(rx_sync), .rx_s(rx_s), .d_p_sync(d_p_sync), .d_n_sync(d_n_sync),
        .se0(se0_l), .se1(se1_l), .idle(idle_l));

    usb2_cdr_oversampler #(.OS(OS)) u_os (
        .clk_sys(clk_sys), .rstn(rstn), .ce(ce), .rx_s(rx_s),
        .sample_shift(sample_shift), .sample_window(sample_window), .rx_s_d(rx_s_d));

    usb2_cdr_error_detection #(.W(ACC_WIDTH), .TED_W(TED_W)) u_ted (
        .clk_sys(clk_sys), .rstn(rstn), .ce(ce), .rx_s(rx_s), .rx_s_d(rx_s_d), .phase(phase),
        .edge_ref(edge_ref), .edge_o(edge_w), .phase_value(phase_value), .error(error),
        .ted_value(ted_value), .ted_valid(ted_valid));

    // the loop is frozen while the NCO is parked, and in HS edges outside a packet are ignored
    wire lf_valid = ted_valid & ~acc_reset & (~is_hs | hs_rx_active);
    wire signed [ACC_WIDTH-1:0] p_adj_g = (ce && lf_valid) ? p_adj : {ACC_WIDTH{1'b0}};

    usb2_cdr_loop_filter #(.TED_W(TED_W), .LOOP_W(LOOP_W), .ACC_W(ACC_WIDTH), .OS_X(OS), .OS_H(OS_H),
        .KP_L_HI(KP_L_HI), .KP_L_LO(KP_L_LO), .KI_L_HI(KI_L_HI), .KI_L_LO(KI_L_LO),
        .KP_X_HI(KP_X_HI), .KP_X_LO(KP_X_LO), .KI_X_HI(KI_X_HI), .KI_X_LO(KI_X_LO),
        .KP_H_HI(KP_H_HI), .KP_H_LO(KP_H_LO), .KI_H_HI(KI_H_HI), .KI_H_LO(KI_H_LO)) u_lf (
        .clk_sys(clk_sys), .rstn(rstn), .ce(ce), .ted_value(ted_value), .ted_valid(lf_valid),
        .gain_sel(gain_sel), .loop_reset(loop_reset), .speed(speed), .lim(lim),
        .loop_delta(loop_delta), .p_adj(p_adj), .i_delta(i_delta), .i_state(i_state));

    usb2_cdr_phase_acc #(.W(ACC_WIDTH), .LOOP_W(LOOP_W)) u_nco (
        .clk_sys(clk_sys), .rstn(rstn), .ce(ce), .acc_reset(acc_reset | ~en_eff),
        .step_nom(step_nom), .reset_phase(reset_phase), .lim(lim),
        .early_thr(early_thr), .early_en(early_en),
        .loop_delta(loop_delta), .phase_adj(p_adj_g),
        .phase(phase), .bit_strobe(data_strobe), .early_strobe(early_strobe), .step_eff(step_eff));

    wire [OS-1:0] tap_vec = (FAST_TAP == 2) ? {sample_shift[OS-2:0], rx_s} :
                            (FAST_TAP == 1) ? sample_shift : sample_window;

    usb2_cdr_sampler #(.OS(OS), .W(ACC_WIDTH)) u_smp (
        .clk_sys(clk_sys), .rstn(rstn), .ce(ce & en_eff), .d_p_sync(d_p_sync), .d_n_sync(d_n_sync),
        .sample_window(tap_vec), .phase(phase), .step_eff(step_eff),
        .bit_strobe(data_strobe), .early_strobe(early_strobe), .early_en(early_en),
        .sample_tap(sample_tap), .sel_o(sel_o), .recovered_bit_clk(recovered_bit_clk),
        .dp_out(dp_out), .dm_out(dm_out), .recovered_data(), .rx_bit_valid(rx_bit_valid));

    usb2_cdr_lock_fsm #(.TED_W(TED_W), .EDGE_MIN(EDGE_MIN), .M_GOOD(M_GOOD), .BAD_MAX(BAD_MAX)) u_fsm (
        .clk_sys(clk_sys), .rstn(rstn), .ce(ce), .enable(en_eff),
        .se0(se0), .se1(se1), .idle(idle),
        .ted_value(ted_value), .ted_valid(ted_valid & (~is_hs | hs_rx_active)),
        .ted_thr(is_hs ? 7'(TED_THR_H) : 7'(TED_THR_X)), .ted_bad(is_hs ? 7'(TED_BAD_H) : 7'(TED_BAD_X)),
        .se0_qual(is_hs ? 12'd8 : 12'(OS)), .idle_qual(12'd6),
        .idle_acq_qual(is_hs ? 12'd2047 : 12'(7*OS)), .timeout(is_hs ? 12'd256 : 12'(32*OS)),
        .acc_reset(acc_reset), .loop_reset(loop_reset), .gain_sel(gain_sel),
        .locked(locked), .state_o(fsm_state));
endmodule*/


//==============================================================================
// usb2_cdr_top : USB 2.0 LS / FS (and HS, see below) digital clock-and-data recovery
//   rx_serial -> Sync+Deglitch -> Oversampler -> Edge detect/TED -> Loop filter -> NCO -> Sampler
//
// Clock plan.  clk_sys comes from an external PLL + glitch-free clock mux, selected by 'speed':
//   speed 00 = LS : 480 MHz,  ce = 1 of 8, OS = 40 samples/bit
//   speed 01 = FS : 480 MHz,  ce = 1,      OS = 40 samples/bit
//   speed 10 = HS : 1.92 GHz, ce = 1,      OS = 4 samples/bit
//   Hold rstn low while speed / clk_sys change.  Outputs are synchronous to clk_sys.
//
// FAST_TAP / DEGLITCH_W : latency knobs. data_strobe (rx_bit_valid) comes 5 clk after the input bit centre (FAST_TAP=0, DEGLITCH_W=2)
//                     down to 2 clk (FAST_TAP=2, DEGLITCH_W=1, no glitch filtering).
// recovered_bit_clk : 1-clk pulse on the bit centre as seen on the INPUT pins (LS/FS: pipeline-
//                     compensated, fires EARLY clocks before the data is ready).
// rx_bit_valid      : 1-clk pulse, qualifies recovered_data / dp_out / dm_out (data is centred).
// Inputs: dp/dm only.  rx_serial is derived inside (LS: dm, FS: dp, held through SE0); in HS, dp must carry
//         the PHY's HS differential-receiver output.  HS 'packet present' is derived internally from edge activity.
//==============================================================================
module usb2_cdr_top #(
    parameter OS         = 40,                 // samples per bit at LS and FS (ce ticks)
    parameter ACC_WIDTH  = 24,
    parameter TED_W      = 6,
    parameter LOOP_W     = ACC_WIDTH - 6,
    parameter DEGLITCH_W = 2,                  // LS/FS (480 MHz core): glitches shorter than this many clk_sys are removed
    // loop gains, K = 2^-n   (see loop_filter.sv)
    parameter KP_L_HI = 2, parameter KP_L_LO = 2,
    parameter KI_L_HI = 5, parameter KI_L_LO = 6,
    parameter KP_X_HI = 2, parameter KP_X_LO = 3,
    parameter KI_X_HI = 6, parameter KI_X_LO = 8,
    parameter KP_H_HI = 2, parameter KP_H_LO = 5,   // HS ACQUIRE Kp = 1/4: pulls in from a +-0.5 UI first-edge error (1/16 hung up near +-0.5 UI until the ACQ timeout)
    parameter KI_H_HI = 9, parameter KI_H_LO = 11,
    // lock detector (|ted| in 1/64 UI)
    parameter TED_THR_X = 8,  parameter TED_BAD_X = 24,
    parameter TED_THR_H = 16, parameter TED_BAD_H = 31,
    parameter FAST_TAP   = 0,                  // 0: sample_window (2 ticks) 1: sample_shift (1) 2: rx_s directly (0)
    parameter EDGE_MIN   = 4,
    parameter M_GOOD     = 3,
    parameter BAD_MAX    = 20,
    parameter HS_IDLE_UI = 10                  // HS: no edge for this many bit times = no packet
)(
    input  wire       clk_sys,         // from clock block: 480 MHz (LS/FS), 1.92 GHz (HS)
    input  wire       rstn,
    input  wire [1:0] speed,            // 00 LS, 01 FS, 10 HS
    input  wire       dp,
    input  wire       dm,
    output logic      dp_out,
    output logic      dm_out,
    output logic      recovered_bit_clk
);
    wire rx_bit_valid;                  // internal: qualifies dp_out / dm_out (not a port)
    // effective clock multiple of the core clock (clk_sys) over 480 MHz
    localparam integer CME_H    = 4;                 // HS core clock = 4 x 480 MHz
    localparam integer DG       = DEGLITCH_W;        // deglitch width in clk_sys (LS/FS)

    localparam integer OS_H     = CME_H;
    localparam integer PIPE_LAT = 2 - FAST_TAP;   // sample tap latency in ce ticks
    localparam integer EDGE_LAT = 2;           // edge -> edge_q -> FSM state, in ce ticks
    localparam integer DIV_FS   = 1;                // clk_sys per ce tick, FS (480 MHz core)
    localparam integer DIV_LS   = 8;                // LS
    localparam integer LAT_IN   = ((DG <= 1) ? 2 : (1 + DG)) + 2;   // +2 for the input synchroniser
    localparam integer LOG2_OS  = $clog2(OS);

    //----------------------------------------------------------------------------------------------
    // per-speed constants (64-bit math)
    //----------------------------------------------------------------------------------------------
    localparam [63:0] TWO_W = 64'd1 << ACC_WIDTH;
    // phase step per ce tick:  1 UI = 2^ACC_WIDTH
    localparam [63:0] ST_X = TWO_W / OS;          // LS / FS
    localparam [63:0] ST_H = TWO_W / OS_H;        // HS
    // phase at which an on-time edge is captured so that the data strobe lands on the bit centre
    localparam [63:0] RF_X = TWO_W - (((OS   + 2*PIPE_LAT - 1) * ST_X) >> 1);
    localparam [63:0] RF_H = TWO_W - (((OS_H + 2*PIPE_LAT - 1) * ST_H) >> 1);
    // phase where the early strobe fires: (LAT_IN + PIPE_LAT*div) clk_sys before the data strobe
    localparam [63:0] EF_FS = TWO_W - (((LAT_IN + PIPE_LAT*DIV_FS) * ST_X) / DIV_FS);
    localparam [63:0] EF_LS = TWO_W - (((LAT_IN + PIPE_LAT*DIV_LS) * ST_X) / DIV_LS);

    localparam [ACC_WIDTH-1:0] STEP_X  = ST_X,  STEP_H  = ST_H;
    localparam [ACC_WIDTH-1:0] REF_X   = RF_X,  REF_H   = RF_H;
    localparam [ACC_WIDTH-1:0] RST_X   = RF_X + EDGE_LAT*ST_X;
    localparam [ACC_WIDTH-1:0] RST_H   = RF_H + EDGE_LAT*ST_H;
    localparam [ACC_WIDTH-1:0] ERLY_FS = EF_FS;
    localparam [ACC_WIDTH-1:0] ERLY_LS = EF_LS;
    localparam [ACC_WIDTH-1:0] LIM_LS  = (STEP_X + 25)  / 50;     // 2.0 %
    localparam [ACC_WIDTH-1:0] LIM_FS  = (STEP_X + 100) / 200;    // 0.5 %
    localparam [ACC_WIDTH-1:0] LIM_HS  = (STEP_H + 200) / 400;    // 0.25 %

    wire is_ls = (speed == 2'b00);
    wire is_hs = (speed == 2'b10);
    wire [ACC_WIDTH-1:0] step_nom    = is_hs ? STEP_H : STEP_X;
    wire [ACC_WIDTH-1:0] edge_ref    = is_hs ? REF_H  : REF_X;
    wire [ACC_WIDTH-1:0] reset_phase = is_hs ? RST_H  : RST_X;
    wire [ACC_WIDTH-1:0] lim         = is_hs ? LIM_HS : is_ls ? LIM_LS : LIM_FS;
    wire [ACC_WIDTH-1:0] early_thr   = is_ls ? ERLY_LS : ERLY_FS;
    wire                 early_en    = ~is_hs;
    wire [4:0]           dg_w        = is_hs ? 5'd1 : DG;

    //----------------------------------------------------------------------------------------------
    // enable synchroniser and clock enable
    //----------------------------------------------------------------------------------------------
    // speed change -> one-cycle FSM restart (IDLE: NCO parked, integrator cleared), then re-acquire
    reg [1:0] speed_q;
    always @(posedge clk_sys or negedge rstn) begin
        if (!rstn) speed_q <= 2'b01;
        else       speed_q <= speed;
    end
    wire en_eff = (speed == speed_q);

    // rx_serial from the line: J = 1.  Held through SE0 / inactive so EOP does not create false edges.
    // 2-FF synchroniser: nothing uses raw dp / dm after this point
    reg [1:0] dp_sy, dm_sy;
    always @(posedge clk_sys or negedge rstn) begin
        if (!rstn) begin
            dp_sy <= 2'b11;
            dm_sy <= 2'b00;
        end else begin
            dp_sy <= {dp_sy[0], dp};
            dm_sy <= {dm_sy[0], dm};
        end
    end
    wire dp_s = dp_sy[1];
    wire dm_s = dm_sy[1];

    wire diff = dp_s ^ dm_s;
    reg  rx_last;
    always @(posedge clk_sys or negedge rstn) begin
        if (!rstn)     rx_last <= 1'b1;
        else if (diff) rx_last <= is_ls ? dm_s : dp_s;
    end
    wire rx_serial = diff ? (is_ls ? dm_s : dp_s) : rx_last;

    localparam integer CE_W = $clog2(DIV_LS) + 1;
    reg [CE_W-1:0] ce_cnt;
    wire [CE_W-1:0] div_m1 = is_hs ? {CE_W{1'b0}} : is_ls ? DIV_LS-1 : DIV_FS-1;
    wire ce = (ce_cnt >= div_m1);
    always @(posedge clk_sys or negedge rstn) begin
        if (!rstn)    ce_cnt <= {CE_W{1'b0}};
        else if (ce)  ce_cnt <= {CE_W{1'b0}};
        else          ce_cnt <= ce_cnt + 1'b1;
    end

    //----------------------------------------------------------------------------------------------
    wire rx_sync, rx_s, d_p_sync, d_n_sync, se0_l, se1_l, idle_l;
    wire [OS-1:0] sample_shift, sample_window;
    wire rx_s_d;
    wire [ACC_WIDTH-1:0] phase, phase_value, step_eff;
    wire signed [ACC_WIDTH-1:0] error, p_adj;
    wire edge_w;
    wire signed [TED_W-1:0] ted_value;
    wire ted_valid;
    wire signed [LOOP_W-1:0] loop_delta, i_delta, i_state;
    wire data_strobe, early_strobe, sample_tap, sel_o;
    // bit_strobe = 1 clk pulse at the bit centre as seen on the INPUT pins (LS/FS: early strobe; HS: no early strobe, so the data strobe)
    // data_strobe = 1 clk pulse when the sampled data is ready (about 5 clk after the centre); loads rx_bit_valid/recovered data
    wire bit_strobe = early_en ? early_strobe : data_strobe;
    wire acc_reset, loop_reset, gain_sel, locked;
    wire [1:0] fsm_state;

    // HS packet-present: set by any edge, cleared after HS_IDLE_UI bit times without one (ce ticks)
    localparam integer HS_IDLE_T = HS_IDLE_UI * OS_H;
    reg [11:0] hs_idle_cnt;
    always @(posedge clk_sys or negedge rstn) begin
        if (!rstn)          hs_idle_cnt <= HS_IDLE_T;
        else if (ce) begin
            if (edge_w)                      hs_idle_cnt <= 12'd0;
            else if (hs_idle_cnt < HS_IDLE_T) hs_idle_cnt <= hs_idle_cnt + 1'b1;
        end
    end
    wire hs_rx_active = (hs_idle_cnt < HS_IDLE_T);

    // line state: in HS the activity flag replaces SE0 / J detection
    wire se0  = is_hs ? ~hs_rx_active : se0_l;
    wire se1  = is_hs ? 1'b0 : se1_l;   // HS: only 'no activity' (se0) is an EOP; se1 must not be hs_rx_active or line_bad is always 1
    wire idle = is_hs ? ~hs_rx_active : idle_l;

    usb2_cdr_sync_deglitch u_sync (
        .clk_sys(clk_sys), .rstn(rstn), .rx_serial(rx_serial), .d_p(dp), .d_n(dm), .speed(speed),
        .dg_w(dg_w), .rx_sync(rx_sync), .rx_s(rx_s), .d_p_sync(d_p_sync), .d_n_sync(d_n_sync),
        .se0(se0_l), .se1(se1_l), .idle(idle_l));

    usb2_cdr_oversampler #(.OS(OS)) u_os (
        .clk_sys(clk_sys), .rstn(rstn), .ce(ce), .rx_s(rx_s),
        .sample_shift(sample_shift), .sample_window(sample_window), .rx_s_d(rx_s_d));

    usb2_cdr_error_detection #(.W(ACC_WIDTH), .TED_W(TED_W)) u_ted (
        .clk_sys(clk_sys), .rstn(rstn), .ce(ce), .rx_s(rx_s), .rx_s_d(rx_s_d), .phase(phase),
        .edge_ref(edge_ref), .edge_o(edge_w), .phase_value(phase_value), .error(error),
        .ted_value(ted_value), .ted_valid(ted_valid));

    // the loop is frozen while the NCO is parked, and in HS edges outside a packet are ignored
    wire lf_valid = ted_valid & ~acc_reset & (~is_hs | hs_rx_active);
    wire signed [ACC_WIDTH-1:0] p_adj_g = (ce && lf_valid) ? p_adj : {ACC_WIDTH{1'b0}};

    usb2_cdr_loop_filter #(.TED_W(TED_W), .LOOP_W(LOOP_W), .ACC_W(ACC_WIDTH), .OS_X(OS), .OS_H(OS_H),
        .KP_L_HI(KP_L_HI), .KP_L_LO(KP_L_LO), .KI_L_HI(KI_L_HI), .KI_L_LO(KI_L_LO),
        .KP_X_HI(KP_X_HI), .KP_X_LO(KP_X_LO), .KI_X_HI(KI_X_HI), .KI_X_LO(KI_X_LO),
        .KP_H_HI(KP_H_HI), .KP_H_LO(KP_H_LO), .KI_H_HI(KI_H_HI), .KI_H_LO(KI_H_LO)) u_lf (
        .clk_sys(clk_sys), .rstn(rstn), .ce(ce), .ted_value(ted_value), .ted_valid(lf_valid),
        .gain_sel(gain_sel), .loop_reset(loop_reset), .speed(speed), .lim(lim),
        .loop_delta(loop_delta), .p_adj(p_adj), .i_delta(i_delta), .i_state(i_state));

    usb2_cdr_phase_acc #(.W(ACC_WIDTH), .LOOP_W(LOOP_W)) u_nco (
        .clk_sys(clk_sys), .rstn(rstn), .ce(ce), .acc_reset(acc_reset | ~en_eff),
        .step_nom(step_nom), .reset_phase(reset_phase), .lim(lim),
        .early_thr(early_thr), .early_en(early_en),
        .loop_delta(loop_delta), .phase_adj(p_adj_g),
        .phase(phase), .bit_strobe(data_strobe), .early_strobe(early_strobe), .step_eff(step_eff));

    wire [OS-1:0] tap_vec = (FAST_TAP == 2) ? {sample_shift[OS-2:0], rx_s} :
                            (FAST_TAP == 1) ? sample_shift : sample_window;

    usb2_cdr_sampler #(.OS(OS), .W(ACC_WIDTH)) u_smp (
        .clk_sys(clk_sys), .rstn(rstn), .ce(ce & en_eff), .d_p_sync(d_p_sync), .d_n_sync(d_n_sync),
        .sample_window(tap_vec), .phase(phase), .step_eff(step_eff),
        .bit_strobe(data_strobe), .early_strobe(early_strobe), .early_en(early_en),
        .sample_tap(sample_tap), .sel_o(sel_o), .recovered_bit_clk(recovered_bit_clk),
        .dp_out(dp_out), .dm_out(dm_out), .recovered_data(), .rx_bit_valid(rx_bit_valid));

    usb2_cdr_lock_fsm #(.TED_W(TED_W), .EDGE_MIN(EDGE_MIN), .M_GOOD(M_GOOD), .BAD_MAX(BAD_MAX)) u_fsm (
        .clk_sys(clk_sys), .rstn(rstn), .ce(ce), .enable(en_eff),
        .se0(se0), .se1(se1), .idle(idle),
        .ted_value(ted_value), .ted_valid(ted_valid & (~is_hs | hs_rx_active)),
        .ted_thr(is_hs ? 7'(TED_THR_H) : 7'(TED_THR_X)), .ted_bad(is_hs ? 7'(TED_BAD_H) : 7'(TED_BAD_X)),
        .se0_qual(is_hs ? 12'd8 : 12'(OS)), .idle_qual(12'd6),
        .idle_acq_qual(is_hs ? 12'd2047 : 12'(7*OS)), .timeout(is_hs ? 12'd256 : 12'(32*OS)),
        .acc_reset(acc_reset), .loop_reset(loop_reset), .gain_sel(gain_sel),
        .locked(locked), .state_o(fsm_state));
endmodule
