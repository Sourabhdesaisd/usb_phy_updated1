// file: usb2_phy_spd_ctrl.sv   (module usb2_phy_spd_ctrl)
//
// Speed and power control of the USB 2.0 device PHY: bus reset, high-speed detection handshake (chirp),
// suspend, resume and remote wakeup.  Everything the spec puts between "the cable is plugged in" and
// "packets flow" lives here, so that neither the SIE nor the protocol layer needs timers for it.
//
// Spec references (USB 2.0 specification, revision 2.0 text of April 2000)
//   7.1.7.5  Reset signaling and the HS detection handshake (device steps 3a / 3b / 3c, 4, 8a / 8b)
//   7.1.7.6  Suspending            7.1.7.7  Resume (host resume and remote wakeup)
//   Table 7-13  Hub event timings              Table 7-14  Device event timings
//
// TIME REFERENCES.  T0 = start of the SE0 of a reset (step 2 of 7.1.7.5).  Every time constant of this block is listed here
// with its spec value and the setting used in this RTL.
//
//   symbol     spec value                where in the spec         setting here
//   ---------  ------------------------  ------------------------  ----------------------------------------------------
//   TFILT      >= 2.5 us (K / J of the   Table 7-13, 7.1.7.5 8a    TFILT_NS = 2500: every K and J of the hub chirp
//              hub chirp)                                          sequence must be present this long
//   TFILTSE0   >= 2.5 us (SE0 of a       Table 7-14, 7.1.7.5 3a    TFILT_NS = 2500: SE0 shorter than this is no reset
//              reset from suspend / FS)  and 3b                    (normal FS / LS EOP SE0 lasts 2 bit times only)
//   TWTRSTFS   2.5 us .. 3.0 ms          Table 7-14, 7.1.7.5 3b    chirp K starts about 2.5 us after T0 (TFILT + sync)
//              (wait after SE0 before
//              the HS handshake, from FS)
//   TUCH       >= 1.0 ms (own chirp K)   Table 7-14, 7.1.7.5 4     CHIRP_K_US = 1200
//   TUCHEND    <= 7.0 ms after T0        Table 7-14, 7.1.7.5 4     chirp K starts at 2.5 us (from FS) or about
//              (own chirp K finished)                              TWTREV + TWTRSTHS = 3.25 ms (from HS) after T0 and
//                                                                  lasts 1.2 ms: it ends at 1.2 ms / 4.5 ms
//   TWTFS      1.0 .. 2.5 ms (give up    Table 7-14, 7.1.7.5 8b    CHIRP_WAIT_US = 2000
//              when the hub does not
//              answer, counted from the
//              end of the own chirp K)
//   TWTHS      <= 500 us (HS terminations Table 7-14, 7.1.7.5 8a   about TFILT (2.5 us) after the third hub chirp J
//              on after the sequence)
//   TWTREV     HS idle 3.0 ms, revert    Table 7-14, 7.1.7.6 and   HS_IDLE_US = 3050
//              to FS at the latest at    7.1.7.5 3c
//              3.125 ms
//   TWTRSTHS   sample the bus 100 .. 875 Table 7-14, 7.1.7.6 and   HS_SAMPLE_US = 200
//              us after the revert       7.1.7.5 3c
//   suspend    constant idle > 3.0 ms    7.1.7.6                   FS_IDLE_US = 3050 (FS / LS), TWTREV + sample (HS)
//   T2SUSP     fully suspended <= 10 ms  Table 7-14, 7.1.7.6       "suspended" is raised at 3.05 ms (FS / LS) or at
//              after the bus went idle                             3.05 + 0.2 = 3.25 ms (HS) after the last activity
//                                                                  (the spec allows up to 3.125 + 0.875 = 4.0 ms for HS)
//   TWTRSM     5 ms of idle before a     Table 7-14, 7.1.7.7       RWU_IDLE_US = 5010.  FS / LS: counted from the last
//              remote wakeup                                       activity, the wakeup K starts about 5.01 ms after it.
//                                                                  HS: the idle timer restarts when the line is J after
//                                                                  the HS -> FS revert, the K starts about 8.06 ms
//                                                                  (3.05 + 5.01) after the last activity
//   bus_idle   idle for 5 ms, output  upper layers (not a      BUS_IDLE_US = 5010.  Same idle timer as TWTRSM, so FS / LS
//              for the upper layers   spec value)             5.01 ms and HS about 8.06 ms after the last activity
//   TDRSMUP    1 .. 15 ms (device K of   Table 7-14, 7.1.7.7       RWU_K_US = 10000
//              a remote wakeup)
//   HS return  <= 2 low-speed bit times  7.1.7.7                   K -> SE0 needs DEB_NS (100 ns) + 2-FF sync + one
//   after      = 1.333 us after the                                registered output, about 130 ns
//   resume     K -> SE0 transition
//
// Hub / host durations that this block does NOT measure (they are the duty of the host or hub; the block only has to work
// for any value in the allowed range):
//   TDRST 10 .. 20 ms (hub) and TDRSTR 50 ms (root port)  reset length (Table 7-13)
//   TWTDCH <= 100 us, TDCHBIT 40 .. 60 us, TDCHSE0 100 .. 500 us   hub chirp timing (Table 7-13, 7.1.7.5 steps 6 and 7)
//   TDRSMDN >= 20 ms (hub resume), TURSM <= 1.0 ms (hub rebroadcast)   (Table 7-13, 7.1.7.7)
//   TRSTRCY / TRSMRCY 10 ms   recovery times (Table 7-14)
// Why the long reset is safe in HS: the hub sends chirps without gaps until TDCHSE0 before the end of reset (7.1.7.5 step 6)
// and then holds SE0 for 100 .. 500 us only, so the idle timer HS_IDLE_US (3.05 ms) never runs out during the reset.
//
// STATES
//   S_OFF         connect_en = 0 (no VBUS / not connected): pull-up off, terminations off
//   S_FS          full-speed (or low-speed) default / active state.  Pull-up on, FS terminations.
//                 SE0 for TFILTSE0 (2.5 us) = reset (3b).   Constant J for FS_IDLE_US (> 3.0 ms) = suspend.
//   S_FS_RST      reset in progress and the device runs FS (no chirp: FS / LS device, or the chirp failed):
//                 waits until the SE0 of the reset is over
//   S_HS          high-speed state.  Pull-up off, HS terminations on.  No bus activity for HS_IDLE_US (3.0 .. 3.125 ms,
//                 TWTREV) = suspend OR reset (HS idle and reset are both "SE0", the device cannot tell yet)
//   S_HS_REV      reverted to FS terminations (HS terminations off, pull-up on).  After HS_SAMPLE_US (100 .. 875 us,
//                 TWTRSTHS) the bus is sampled: SE0 = reset (3c, chirp follows), J = suspend, K = resume
//   S_CHIRP_K     the device drives Chirp K for CHIRP_K_US (>= 1.0 ms TUCH, and it must end <= 7.0 ms TUCHEND after the
//                 start of reset).  Pull-up stays on, HS terminations stay off.
//   S_CHIRP_WAIT  the device listens for the hub chirp K-J-K-J-K-J (each state >= 2.5 us TFILT).  Seen -> HS (pull-up off,
//                 HS terminations on, within 500 us TWTHS).  Not seen CHIRP_WAIT_US (1.0 .. 2.5 ms TWTFS) after the
//                 own chirp ended -> FS default, wait for the end of reset.
//   S_SUSP        suspended.  FS idle J on the bus, pull-up stays on.  K = resume, SE0 >= 2.5 us = reset from suspend (3a),
//                 wakeup_req + 5 ms of constant idle = remote wakeup
//   S_RESUME      resume signaling (K) on the bus, driven by the host or by the hub for us.  When K ends (K -> SE0) the device
//                 returns to the speed it had before the suspend: HS without arbitration (the K -> SE0 edge to hs_term_en
//                 takes a few clk, the spec allows 2 low-speed bit times = 1.33 us)
//   S_RWU_K       the device drives resume K itself (remote wakeup) for RWU_K_US (1 .. 15 ms, TDRSMUP)
//
// OUTPUTS (all registered, all move together with the state)
//   phy_speed     LS / FS / HS the PHY data path must use (feed it to the usb_speed input of every sub-block)
//   pu_en         connect the 1.5 k pull-up (D+ for FS / HS-capable, D- for LS = phy_speed LS)
//   hs_term_en    HS terminations + HS driver / receiver (analog)
//   chirp_k_en    drive Chirp K: high-speed current into D-, pull-up on, HS terminations off (analog); the PHY TX
//                 also puts K on dp / dm / tx_valid through force_k
//   resume_k_en   drive full-speed K (remote wakeup resume signaling)
//   suspended     1 while suspended.  The analog side may power down (it must keep a low power K / SE0 detector)
//   bus_reset     1 while a reset is in progress (from detection until the HS handshake is done, or until the SE0 is over)
//   bus_idle      1 once the bus has been idle for BUS_IDLE_US (5 ms), 0 from the first bus activity on.  It uses the idle timer of the
//                 suspend and remote wakeup logic (idle_us), so it is 1 exactly when a remote wakeup K would be allowed to start.  Only in
//                 the states in which the bus is observed (FS, HS, HS revert, suspended).  In an HS test mode (susp_inhibit) it stays 0.
//                 FS / LS: 5.01 ms after the last activity.  HS: the idle timer restarts at the HS -> FS revert (3.05 ms), so about 8.06 ms.
//
// INPUTS
//   cap_speed     LS: low-speed device.  FS: full-speed only.  HS: high-speed capable (does the chirp handshake).  Static.
//   connect_en    1 = attached to a powered host and allowed to connect (VBUS valid and soft connect)
//   lin_dp/lin_dm raw single-ended receiver outputs (asynchronous; synchronized here).  Connect to analog_d_plus /
//                 analog_d_minus (not to the CDR output: the CDR may be off in suspend and may not follow chirps or SE0; CDR source not checked).
//                 In CHIRP_WAIT they must carry the hub chirp K / J (J: dp=1 dm=0, K: dp=0 dm=1).  Chirp levels are only about 300 mV
//                 differential, so a full-speed single-ended receiver does not see them: the analog side must give a chirp-capable decode.
//   hs_squelch    HS envelope detector: 1 = no HS signal on the bus.  Tie to 1'b1 if the analog side has none;
//                 bus activity in HS is then taken from rx_active and tx_active only (SOF every 125 us keeps it alive)
//   rx_active     PHY RX packet active (RxActive)       tx_active   PHY TX driving the line (tx_valid)
//   wakeup_req    the link asks for remote wakeup (a rising edge while suspended).  The device waits until the bus has been
//                 idle for RWU_IDLE_US (5 ms, TWTRSM) and then drives K.
//   susp_inhibit  1 = never revert from HS and never suspend (counts as bus activity).  Connect it to (test_sel in 1 .. 4, the HS
//                 test modes; 5 .. 7 are normal operation): in an HS test mode the host may leave the bus quiet for longer than 3 ms and the device must stay in the test mode.
//
// NOT HERE: squelch / eye / impedance of the analog front end, the inter-packet timing (7.1.18), the 480 MHz PLL
// start-up.  Clocking: the block runs on clk and measures time from CLK_HZ.  If clk is stopped in suspend, the analog
// K / SE0 detector has to restart it; the line state is sampled again as soon as clk runs (K and SE0 last >= 1 ms).
module usb2_phy_spd_ctrl
    import usb_phy_pkg::*;
#(
    parameter int CLK_HZ        = 480_000_000,
    parameter int TFILT_NS      = 2500,  // TFILT (Table 7-13) / TFILTSE0 (Table 7-14): K, J and SE0 must be present >= 2.5 us (7.1.7.5 steps 3a, 3b, 8a)
    parameter int DEB_NS        = 100,  // design choice, not a spec value: glitch filter for K -> SE0 (end of resume), end of reset SE0 and a break in the chirp sequence; must stay far below 1.333 us (HS return after resume, 7.1.7.7)
    parameter int HS_IDLE_US    = 3050,  // TWTREV (Table 7-14, 7.1.7.6): HS idle for 3.0 ms, revert to FS at the latest at 3.125 ms -> 3.05 ms
    parameter int FS_IDLE_US    = 3050,  // 7.1.7.6: constant idle for more than 3.0 ms starts suspend (fully suspended within T2SUSP = 10 ms, Table 7-14) -> 3.05 ms
    parameter int HS_SAMPLE_US  = 200,  // TWTRSTHS (Table 7-14, 7.1.7.6): sample the bus no earlier than 100 us and no later than 875 us after the revert -> 200 us
    parameter int CHIRP_K_US    = 1200,  // TUCH (Table 7-14, 7.1.7.5 step 4): own chirp K >= 1.0 ms; TUCHEND: it must end <= 7.0 ms after T0 -> 1.2 ms
    parameter int CHIRP_WAIT_US = 2000,  // TWTFS (Table 7-14, 7.1.7.5 step 8b): no hub chirp -> revert to FS 1.0 .. 2.5 ms after the own chirp ended -> 2.0 ms
    parameter int RWU_IDLE_US   = 5010,  // TWTRSM (Table 7-14, 7.1.7.7): remote wakeup only after 5 ms of constant idle.  TWTRSM is a hard minimum: the free-running 1 us tick makes a count of N last N-1 .. N us and clk may be 500 ppm slow (2.5 us in 5 ms), so 10 us of margin -> 5.01 ms
    parameter int RWU_K_US      = 10000,  // TDRSMUP (Table 7-14, 7.1.7.7): the device drives resume K for 1 .. 15 ms -> 10 ms
    parameter int BUS_IDLE_US   = 5010    // bus_idle output: constant bus idle for 5 ms (asked for by the upper layers, not a spec value).  Same margin as RWU_IDLE_US: 5 ms minimum despite the 1 us tick and 500 ppm -> 5.01 ms
)(
    input  logic   clk,
    input  logic   rst_n,

    input  speed_t cap_speed,
    input  logic   connect_en,

    input  logic   lin_dp,
    input  logic   lin_dm,
    input  logic   hs_squelch,
    input  logic   rx_active,
    input  logic   tx_active,
    input  logic   wakeup_req,
    input  logic   susp_inhibit,

    output speed_t phy_speed,
    output logic   pu_en,
    output logic   hs_term_en,
    output logic   chirp_k_en,
    output logic   resume_k_en,
    output logic   suspended,
    output logic   bus_reset,
    output logic   bus_idle
);
    localparam int CPU        = CLK_HZ / 1_000_000;            // clk per us
    localparam int TFILT_CLKS = (CPU * TFILT_NS) / 1000;       // 1200 at 480 MHz
    localparam int DEB_RAW    = (CPU * DEB_NS) / 1000;         // 48 at 480 MHz
    localparam int DEB_CLKS   = (DEB_RAW < 2) ? 2 : DEB_RAW;
    localparam int LW         = $clog2(TFILT_CLKS + 2);
    localparam int TW         = 14;                            // timers count us up to 16383
    localparam logic [TW-1:0] T_MAX = '1;

    typedef enum logic [3:0] {
        S_OFF        = 4'd0,
        S_FS         = 4'd1,
        S_FS_RST     = 4'd2,
        S_HS         = 4'd3,
        S_HS_REV     = 4'd4,
        S_CHIRP_K    = 4'd5,
        S_CHIRP_WAIT = 4'd6,
        S_SUSP       = 4'd7,
        S_RESUME     = 4'd8,
        S_RWU_K      = 4'd9
    } state_t;

    state_t st_q, st_n;

    //----------------------------------------------------------------------------------------------
    // 1 us tick
    //----------------------------------------------------------------------------------------------
    logic tick_us;

    usb2_phy_us_tick #(.CLK_HZ(CLK_HZ)) u_tick (
        .clk     (clk),
        .rst_n   (rst_n),
        .tick_us (tick_us)
    );

    //----------------------------------------------------------------------------------------------
    // line: synchronizer, J / K / SE0 / SE1, "state stable for" counter
    //----------------------------------------------------------------------------------------------
    logic dp_s1, dp_s2, dm_s1, dm_s2;
    logic [1:0]    code_q;
    logic [LW-1:0] lcnt;
    logic          ls, hs_cap;
    logic          se0, se1, jst, kst;
    logic          same, f_filt, f_deb;
    logic          se0_f, j_f, k_f, inv_f, se0_d;

    assign ls     = (cap_speed == LS);
    assign hs_cap = (cap_speed == HS);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dp_s1 <= 1'b1;  dp_s2 <= 1'b1;          // FS J on reset
            dm_s1 <= 1'b0;  dm_s2 <= 1'b0;
        end else begin
            dp_s1 <= lin_dp;  dp_s2 <= dp_s1;
            dm_s1 <= lin_dm;  dm_s2 <= dm_s1;
        end
    end

    assign se0 = ~dp_s2 & ~dm_s2;
    assign se1 =  dp_s2 &  dm_s2;
    assign jst = ls ? (~dp_s2 &  dm_s2) : ( dp_s2 & ~dm_s2);      // FS / HS: J = D+ high, LS: J = D- high
    assign kst = ls ? ( dp_s2 & ~dm_s2) : (~dp_s2 &  dm_s2);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            code_q <= 2'b10;
            lcnt   <= '0;
        end else begin
            code_q <= {dp_s2, dm_s2};
            // S_OFF holds the counter at 0: before the attach the bus reads SE0 (nothing is connected), which must not
            // look like a reset when connect_en rises; the pull-up then brings J well before TFILT has passed
            if (st_q == S_OFF)                      lcnt <= '0;
            else if ({dp_s2, dm_s2} != code_q)      lcnt <= '0;
            else if (lcnt != LW'(TFILT_CLKS))       lcnt <= lcnt + 1'b1;
        end
    end

    assign same   = ({dp_s2, dm_s2} == code_q);                    // line unchanged since the last clk
    assign f_filt = same && (lcnt == LW'(TFILT_CLKS));             // present for >= TFILT
    assign f_deb  = same && (lcnt >= LW'(DEB_CLKS));               // present for >= DEB

    assign se0_f  = se0 & f_filt;
    assign j_f    = jst & f_filt;
    assign k_f    = kst & f_filt;
    assign inv_f  = (se0 | se1) & f_deb;
    assign se0_d  = se0 & f_deb;

    //----------------------------------------------------------------------------------------------
    // hub chirp detector
    //----------------------------------------------------------------------------------------------
    logic chirp_ok;

    usb2_chirp_detect u_chirp (
        .clk      (clk),
        .rst_n    (rst_n),
        .en       (st_q == S_CHIRP_WAIT),
        .k_f      (k_f),
        .j_f      (j_f),
        .inv_f    (inv_f),
        .chirp_ok (chirp_ok)
    );

    //----------------------------------------------------------------------------------------------
    // timers (us): state timer and bus-idle timer
    //----------------------------------------------------------------------------------------------
    logic [TW-1:0] tmr_us;
    logic [TW-1:0] idle_us;
    logic          idle_cnt_st;      // states in which bus idle time is measured
    logic          bus_act;          // bus activity (resets the idle timer)

    assign idle_cnt_st = (st_q == S_FS) || (st_q == S_HS) || (st_q == S_HS_REV) || (st_q == S_SUSP);
    assign bus_act     = susp_inhibit | ((st_q == S_HS) ? (~hs_squelch | rx_active | tx_active) : ~jst);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tmr_us  <= '0;
            idle_us <= '0;
        end else begin
            if (st_n != st_q)                              tmr_us <= '0;
            else if (tick_us && (tmr_us != T_MAX))         tmr_us <= tmr_us + 1'b1;

            if (!idle_cnt_st || bus_act)                   idle_us <= '0;
            else if (tick_us && (idle_us != T_MAX))        idle_us <= idle_us + 1'b1;
        end
    end

    //----------------------------------------------------------------------------------------------
    // memory: was the device in HS before the suspend, remote wakeup request
    //----------------------------------------------------------------------------------------------
    logic was_hs;
    logic wakeup_req_q;
    logic rwu_pend;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            was_hs       <= 1'b0;
            wakeup_req_q <= 1'b0;
            rwu_pend     <= 1'b0;
        end else begin
            wakeup_req_q <= wakeup_req;

            if (st_q == S_HS && st_n == S_HS_REV)
                was_hs <= 1'b1;
            else if (st_n == S_OFF || st_n == S_FS || st_n == S_FS_RST || st_n == S_HS ||
                     st_n == S_CHIRP_K || st_n == S_CHIRP_WAIT)
                was_hs <= 1'b0;

            if (st_q != S_SUSP)                            rwu_pend <= 1'b0;
            else if (wakeup_req && !wakeup_req_q)          rwu_pend <= 1'b1;
        end
    end

    //----------------------------------------------------------------------------------------------
    // state machine
    //----------------------------------------------------------------------------------------------
    always_comb begin
        st_n = st_q;
        if (!connect_en) begin
            st_n = S_OFF;
        end else begin
            case (st_q)
                S_OFF: st_n = S_FS;

                S_FS: begin
                    if (se0_f)                                      st_n = hs_cap ? S_CHIRP_K : S_FS_RST;
                    else if (idle_us >= TW'(FS_IDLE_US))            st_n = S_SUSP;  // 7.1.7.6: more than 3.0 ms of constant idle: suspend
                end

                S_FS_RST: begin
                    if (!se0 && f_deb)                              st_n = S_FS;
                end

                S_HS: begin
                    if (idle_us >= TW'(HS_IDLE_US))                 st_n = S_HS_REV;  // TWTREV: HS idle 3.0 ms (Table 7-14): revert to FS terminations
                end

                S_HS_REV: begin
                    if (tmr_us >= TW'(HS_SAMPLE_US)) begin  // TWTRSTHS: look at the line 100 .. 875 us after the revert (SE0 = reset, J = suspend, K = resume)
                        if (se0_f)                                  st_n = hs_cap ? S_CHIRP_K : S_FS_RST;
                        else if (j_f)                               st_n = S_SUSP;
                        else if (k_f)                               st_n = S_RESUME;
                        else                                        st_n = S_FS;
                    end
                end

                S_CHIRP_K: begin
                    if (tmr_us >= TW'(CHIRP_K_US))                  st_n = S_CHIRP_WAIT;  // TUCH: chirp K >= 1.0 ms; TUCHEND: ends <= 7.0 ms after T0
                end

                S_CHIRP_WAIT: begin
                    if (chirp_ok)                                   st_n = S_HS;
                    else if (tmr_us >= TW'(CHIRP_WAIT_US))          st_n = S_FS_RST;  // TWTFS: no hub chirp within 1.0 .. 2.5 ms after the own chirp: stay FS
                end

                S_SUSP: begin
                    if (se0_f)                                      st_n = hs_cap ? S_CHIRP_K : S_FS_RST;
                    else if (k_f)                                   st_n = S_RESUME;
                    else if (rwu_pend && idle_us >= TW'(RWU_IDLE_US)) st_n = S_RWU_K;  // TWTRSM: 5 ms of constant idle before the wakeup K
                end

                S_RESUME: begin
                    if (se0_d)                                      st_n = was_hs ? S_HS : S_FS;  // 7.1.7.7: K -> SE0 ends the resume; HS must be back within 2 LS bit times = 1.333 us (only DEB_NS + sync here)
                    else if (j_f)                                   st_n = S_SUSP;
                end

                S_RWU_K: begin
                    if (tmr_us >= TW'(RWU_K_US))                    st_n = S_RESUME;  // TDRSMUP: wakeup K lasts 1 .. 15 ms, then the hub takes over (TURSM <= 1 ms, Table 7-13)
                end

                default: st_n = S_OFF;
            endcase
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) st_q <= S_OFF;
        else        st_q <= st_n;
    end

    //----------------------------------------------------------------------------------------------
    // bus_idle: the bus has been idle for BUS_IDLE_US (5 ms).  idle_us is the timer of the suspend and remote wakeup logic: it
    // restarts at every bus activity (see bus_act) and runs only in the states in which the bus is observed.  Gated with the
    // next state, so it never shows for one clk while the PHY already leaves (e.g. into S_RWU_K).
    //----------------------------------------------------------------------------------------------
    logic bus_idle_i;

    assign bus_idle_i = ((st_n == S_FS) || (st_n == S_HS) || (st_n == S_HS_REV) || (st_n == S_SUSP)) && (idle_us >= TW'(BUS_IDLE_US));

    //----------------------------------------------------------------------------------------------
    // outputs: decoded from the next state, registered (they change together with st_q)
    //----------------------------------------------------------------------------------------------
    logic o_pu, o_hs, o_ck, o_rk, o_susp, o_rst;

    always_comb begin
        o_pu   = 1'b0;
        o_hs   = 1'b0;
        o_ck   = 1'b0;
        o_rk   = 1'b0;
        o_susp = 1'b0;
        o_rst  = 1'b0;
        case (st_n)
            S_FS:         o_pu = 1'b1;
            S_FS_RST:     begin o_pu = 1'b1; o_rst = 1'b1; end
            S_HS:         o_hs = 1'b1;
            S_HS_REV:     o_pu = 1'b1;
            S_CHIRP_K:    begin o_pu = 1'b1; o_ck = 1'b1; o_rst = 1'b1; end
            S_CHIRP_WAIT: begin o_pu = 1'b1; o_rst = 1'b1; end
            S_SUSP:       begin o_pu = 1'b1; o_susp = 1'b1; end
            S_RESUME:     o_pu = 1'b1;
            S_RWU_K:      begin o_pu = 1'b1; o_rk = 1'b1; end
            default:      ;
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pu_en       <= 1'b0;
            hs_term_en  <= 1'b0;
            chirp_k_en  <= 1'b0;
            resume_k_en <= 1'b0;
            suspended   <= 1'b0;
            bus_reset   <= 1'b0;
            bus_idle    <= 1'b0;
            phy_speed   <= FS;
        end else begin
            pu_en       <= o_pu;
            hs_term_en  <= o_hs;
            chirp_k_en  <= o_ck;
            resume_k_en <= o_rk;
            suspended   <= o_susp;
            bus_reset   <= o_rst;
            bus_idle    <= bus_idle_i;
            phy_speed   <= o_hs ? HS : (ls ? LS : FS);
        end
    end
endmodule

