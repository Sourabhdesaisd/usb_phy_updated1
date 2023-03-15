// file: tb_usb2_phy_top.sv   (module tb_usb2_phy_top)
//
// ONE top-level, self-checking testbench for the complete USB 2.0 device PHY (phy_top):
//   speed / power control (usb2_phy_spd_ctrl) + TX path + RX path + CDR block, all through the ports of phy_top.
// Testbench only (not synthesizable).  Every test case prints a "[TCnn] START" banner, its measured values ("info"),
// each failed check ("FAIL") and a "[TCnn] PASS" or "[TCnn] FAIL" line.  The summary table at the end lists all test cases
// and ends with "TEST PASSED" or "TEST FAILED (n errors)".
//
// IMPORTANT: this testbench and the RTL were written and checked by static checks and a Python cycle model of the speed
// control only.  No HDL simulator was available where they were written, so they have NOT been compiled or simulated.
// If a compile error shows up, it is a testbench typo: please send the first error message.
//
// ------------------------------------------------------------------------------------------------------------------
// TEST CASES  (time references are from the USB 2.0 specification, Table 7-13 hub / Table 7-14 device, and 7.1.x)
//  A  attach, reset, detach
//   TC01  reset state of every output, device detached (connect_en = 0), reset while attached
//   TC02  attach of an FS, an LS and an HS-capable device: pull-up on, speed FS / LS, line idle J, no reset
//   TC03  SE0 glitch filter: SE0 shorter than TFILTSE0 (2.5 us) is ignored, 3 us SE0 is a reset            (7.1.7.5 3a)
//   TC04  FS-only device: bus reset (SE0), no chirp, recovery when SE0 ends
//   TC05  LS device: bus reset (SE0), no chirp, recovery
//   TC06  detach from HS (connect_en = 0), re-attach and full HS handshake again
//  B  HS detection handshake (7.1.7.5)
//   TC07  handshake: device chirp K start / length (TWTRSTFS, TUCH, TUCHEND), HS switch (TWTHS), bus_reset behaviour
//   TC08  hub chirps of 40 us and 60 us (TDCHBIT limits) and hub chirps that start 0.9 ms late (TWTFS >= 1.0 ms)
//   TC09  hub does not chirp (full-speed hub): device falls back to FS and stays there
//   TC10  incomplete / too short / too late hub chirps are not accepted (TWTFS <= 2.5 ms, TFILT 2.5 us)
//   TC11  reset of 10 ms (TDRST minimum), hub chirps until TDCHSE0 = 100 us before the end: device stays in HS
//   TC12  reset of 20 ms (TDRST maximum), TDCHSE0 = 500 us: device stays in HS     (+LONG: also 50 ms, TDRSTR)
//   TC13  reset while in HS: revert to FS after TWTREV, sample after TWTRSTHS, chirp, HS again           (7.1.7.5 3c)
//  C  suspend, resume, remote wakeup (7.1.7.6, 7.1.7.7)
//   TC14  FS device: SOF every 1 ms keeps it awake, then suspend after > 3 ms idle (T2SUSP)
//   TC15  HS device: SOF every 125 us (micro-frame) keeps it in HS
//   TC16  HS device: idle > 3 ms: revert (TWTREV), sample (TWTRSTHS), suspended (T2SUSP)
//   TC17  HS device: host resume (K for RESUME_MS, then low-speed EOP), back in HS within 2 LS bit times
//   TC18  FS device: suspend and host resume
//   TC19  LS device: suspend and host resume (LS polarity)
//   TC20  HS device: remote wakeup (TWTRSM 5 ms, TDRSMUP 1 .. 15 ms, hub takes over within TURSM 1 ms)
//   TC21  reset from suspend (7.1.7.5 3a): HS handshake from the suspended state
//  D  packets
//   TC22  HS TX: NAK, DATA0, SOF (40-bit EOP), exact symbols on the line, sie_ready handshake
//   TC23  HS RX: token, DATA with bit stuffing, handshake, zero length data, SOF                (needs the CDR block)
//   TC24  HS RX: bit stuff violation = EOP (no error), the tail is ignored, next packet is received (needs the CDR block)
//   TC25  FS TX: NAK, DATA0: exact symbols, 83.33 ns bit time, SE0 SE0 J EOP
//   TC26  FS RX: token, DATA                                                                    (needs the CDR block)
//   TC27  LS TX and RX: LS polarity, 666.7 ns bit time                                          (needs the CDR block)
//  E  HS test modes (7.1.20)
//   TC28  test_sel = 0, 5, 6, 7: normal operation
//   TC29  Test_J, Test_K: steady level, SIE cut off, exit; reset leaves the mode
//   TC30  Test_Packet: 4 packets equal to the spec table, gaps >= 88 bit times (7.1.18.2) and <= 125 us
//   TC31  Test_SE0_NAK: every IN token is answered with NAK, stays in HS during a > 3 ms idle time (needs the CDR block)
//   TC32  FS / LS ignore test_sel
//   TC33  test mode request around the start of a SIE packet (all phases of the SIE clock): the packet is never cut
//   TC34  SIE-facing status (phy_speed, suspended, rx_bus_reset) changes only in a sie_clk_en cycle (checked all the time)
//
// RUN:  see README.md.  Plusargs:  +TC=n  run only test case n          +RESUME_MS=n  host resume K length (default 20)
//                                  +LONG  also run a 50 ms root-port reset (TDRSTR)    +SKIP_RX  skip the CDR dependent test cases
// Needs the CDR block: either your own usb_cdr_top.sv or tb/usb_cdr_top_model.sv (ideal stand-in, see README.md).
// Time unit does not matter: one clk period is 2 time units; every time is counted in clk cycles (480 clk = 1 us).
module tb_usb2_phy_top;
    import usb_phy_pkg::*;

    //------------------------------------------------------------------------------------------
    // testbench parameters
    //------------------------------------------------------------------------------------------
    parameter int MAX_RESP_BT     = 192;      // longest accepted time from the end of a host token to the start of the NAK, measured at the
                                              // pins (includes CDR and RX latency); USB 2.0 7.1.18.2 / 7.1.19.1, adapt to your protocol layer
    parameter bit CHECK_LINESTATE = 1'b1;     // TC29: also check RX LineState = forced level (path analog pins -> CDR -> RX)
    parameter int TP_GAP_BYTES    = 11;       // default of phy_tx_top (not a phy_top parameter)
    parameter int RESUME_MS_DEF   = 20;       // host resume K length: TDRSMDN >= 20 ms (Table 7-13)

    // parameters of phy_top: same names and default values as in the module header
    parameter int FIFO_DEPTH         = 16;
    parameter int CLK_HZ             = 480_000_000;
    parameter int BAD_LIMIT          = 8;
    parameter int HS_SYNC_MIN_ALT    = 11;
    parameter int HS_SYNC_MAX_ALT    = 31;
    parameter int FSLS_SYNC_MIN_ALT  = 7;
    parameter int FSLS_SYNC_MAX_ALT  = 15;
    parameter int SYNC_ERR_MIN       = 5;
    parameter int EOP_SE0_MIN        = 1;
    parameter int EOP_SE0_MAX        = 3;
    parameter int HS_HOLDOFF_MAX     = 16384;
    parameter int RESET_SE0_NS       = 2500;
    parameter bit ALIGN_IN_RXERROR   = 1'b0;
    parameter int EB_DEPTH           = 16;
    parameter int EB_PREFILL         = 2;

    localparam int CPU      = CLK_HZ / 1_000_000;     // clk cycles per us (480)
    localparam int T_TFILT  = (CPU * 5) / 2;          // 2.5 us in clk cycles
    localparam int MAX_SYM  = 1100;                   // symbols of one packet
    localparam int MAX_RUN  = 12;                     // TX runs stored
    localparam int MAX_EV   = 1100;                   // line changes stored per run
    localparam int QN       = 4;
    localparam int MAX_B    = 64;
    localparam int TP_SYMS  = 522;
    localparam int MAX_RXP  = 64;
    localparam int RX_BYTES = 16;
    localparam int NTC      = 34;

    // indices of the logged status signals (event logger)
    localparam int E_PU  = 0;     // pu_en
    localparam int E_HS  = 1;     // hs_term_en
    localparam int E_CK  = 2;     // chirp_k_en
    localparam int E_RK  = 3;     // resume_k_en
    localparam int E_SU  = 4;     // suspended
    localparam int E_RBR = 5;     // rx_bus_reset (SIE side)
    localparam int E_BR  = 6;     // bus reset of the speed control (before the SIE alignment): u_phy_top.fsm_bus_reset
    localparam int E_TV  = 7;     // tx_valid

    //------------------------------------------------------------------------------------------
    // clock, DUT
    //------------------------------------------------------------------------------------------
    logic        clk = 1'b0;
    always #1 clk = ~clk;

    logic        rst_n;
    speed_t      usb_speed;               // capability of the device: LS, FS or HS
    logic        connect_en, wakeup_req;
    logic        sof_packet;
    logic [2:0]  test_sel;

    logic        sie_clk, sie_clk_en;
    logic [7:0]  sie_data;
    logic        sie_valid, sie_sop, sie_eop, sie_ready;
    logic        dp, dm, tx_valid;

    logic        analog_d_plus, analog_d_minus, hs_squelch;
    logic [7:0]  DataOut;
    logic        RxValid, RxActive, RxError;
    logic [1:0]  LineState;
    logic        rx_sop, rx_eop;
    logic        rx_stuff_err, rx_align_err, rx_line_err, rx_sync_err, rx_bus_reset;
    speed_t      phy_speed;
    logic        pu_en, hs_term_en, chirp_k_en, resume_k_en, suspended;

    // 60 MHz SIE clock enable from the RTL divider (as in the real top level)
    usb_sie_clk_gen #(.DIV(8)) u_sie_clk (
        .clk        (clk),
        .rst_n      (rst_n),
        .sie_clk    (sie_clk),
        .sie_clk_en (sie_clk_en)
    );

    phy_top #(
        .WIDTH              (8),
        .CLK_HZ             (CLK_HZ),
        .BAD_LIMIT          (BAD_LIMIT),
        .HS_SYNC_MIN_ALT    (HS_SYNC_MIN_ALT),
        .HS_SYNC_MAX_ALT    (HS_SYNC_MAX_ALT),
        .FSLS_SYNC_MIN_ALT  (FSLS_SYNC_MIN_ALT),
        .FSLS_SYNC_MAX_ALT  (FSLS_SYNC_MAX_ALT),
        .SYNC_ERR_MIN       (SYNC_ERR_MIN),
        .EOP_SE0_MIN        (EOP_SE0_MIN),
        .EOP_SE0_MAX        (EOP_SE0_MAX),
        .HS_HOLDOFF_MAX     (HS_HOLDOFF_MAX),
        .RESET_SE0_NS       (RESET_SE0_NS),
        .ALIGN_IN_RXERROR   (ALIGN_IN_RXERROR),
        .EB_DEPTH           (EB_DEPTH),
        .EB_PREFILL         (EB_PREFILL)
    ) u_phy_top (
        .clk            (clk),
        .rst_n          (rst_n),
        .usb_speed      (usb_speed),
        .sie_clk_en     (sie_clk_en),
        .dp             (dp),
        .dm             (dm),
        .tx_valid       (tx_valid),
        .analog_d_plus  (analog_d_plus),
        .analog_d_minus (analog_d_minus),
        .test_sel       (test_sel),
        .connect_en     (connect_en),
        .hs_squelch     (hs_squelch),
        .wakeup_req     (wakeup_req),
        .sof_packet     (sof_packet),
        .sie_data       (sie_data),
        .sie_valid      (sie_valid),
        .sie_sop        (sie_sop),
        .sie_eop        (sie_eop),
        .sie_ready      (sie_ready),
        .DataOut        (DataOut),
        .RxValid        (RxValid),
        .RxActive       (RxActive),
        .RxError        (RxError),
        .LineState      (LineState),
        .rx_sop         (rx_sop),
        .rx_eop         (rx_eop),
        .rx_stuff_err   (rx_stuff_err),
        .rx_align_err   (rx_align_err),
        .rx_line_err    (rx_line_err),
        .rx_sync_err    (rx_sync_err),
        .rx_bus_reset   (rx_bus_reset),
        .phy_speed      (phy_speed),
        .pu_en          (pu_en),
        .hs_term_en     (hs_term_en),
        .chirp_k_en     (chirp_k_en),
        .resume_k_en    (resume_k_en),
        .suspended      (suspended)
    );

    logic fsm_br;
    assign fsm_br = u_phy_top.fsm_bus_reset;   // bus reset of the speed control before the SIE alignment (hierarchical, testbench only)

    //------------------------------------------------------------------------------------------
    // bus model (analog side).  Code = {D+, D-}.  The device drives the bus while tx_valid = 1.  Otherwise the host
    // drives it while hdrv = 1.  Otherwise nobody drives it and the bus follows the device terminations:
    //    pull-up connected (pu_en = 1)  -> idle J  (FS: D+ high; LS: D- high)
    //    no pull-up (HS terminations, detached) -> SE0
    // hs_squelch: HS envelope detector = 1 when there is no differential signal (J / K) on the bus.
    //------------------------------------------------------------------------------------------
    logic        hdrv, hdp, hdm;
    logic [1:0]  line_und, line_cd;

    always_comb begin
        if (pu_en === 1'b1) line_und = (usb_speed == LS) ? 2'b01 : 2'b10;
        else                line_und = 2'b00;
        if (tx_valid === 1'b1)  line_cd = {dp, dm};
        else if (hdrv === 1'b1) line_cd = {hdp, hdm};
        else                    line_cd = line_und;
    end

    assign analog_d_plus  = line_cd[1];
    assign analog_d_minus = line_cd[0];
    assign hs_squelch     = ~(line_cd[1] ^ line_cd[0]);

    //------------------------------------------------------------------------------------------
    // bookkeeping: checks, test case table
    //------------------------------------------------------------------------------------------
    int n_checks, n_err;
    int cyc;
    int cur_tc, tc_c0, tc_e0;
    int tc_chk [1:NTC];
    int tc_err [1:NTC];
    int tc_st  [1:NTC];           // 0 not run, 1 pass, 2 fail, 3 skipped
    string tc_ttl [1:NTC];
    int sel_tc, resume_ms;
    bit run_long, skip_rx;

    function automatic real us_now();
        return real'(cyc) / real'(CPU);
    endfunction

    function automatic int us2clk(input int us);
        return us * CPU;
    endfunction

    task automatic check(input bit c, input string msg);
        n_checks = n_checks + 1;
        if (!c) begin
            n_err = n_err + 1;
            if (n_err <= 300) $display("[TC%02d]   FAIL: %s   (at %0.3f us)", cur_tc, msg, us_now());
        end
    endtask

    task automatic info(input string msg);
        $display("[TC%02d]   info: %s", cur_tc, msg);
    endtask

    task automatic tc_begin(input int n, input string title);
        cur_tc = n;
        tc_ttl[n] = title;
        tc_c0 = n_checks;
        tc_e0 = n_err;
        $display("");
        $display("================================================================================");
        $display("[TC%02d] START : %s", n, title);
        $display("================================================================================");
    endtask

    task automatic tc_end();
        tc_chk[cur_tc] = n_checks - tc_c0;
        tc_err[cur_tc] = n_err - tc_e0;
        if (tc_err[cur_tc] == 0) begin
            tc_st[cur_tc] = 1;
            $display("[TC%02d] PASS  : %s   (%0d checks)", cur_tc, tc_ttl[cur_tc], tc_chk[cur_tc]);
        end else begin
            tc_st[cur_tc] = 2;
            $display("[TC%02d] FAIL  : %s   (%0d of %0d checks failed)", cur_tc, tc_ttl[cur_tc], tc_err[cur_tc], tc_chk[cur_tc]);
        end
    endtask

    task automatic tc_skip(input int n, input string title, input string why);
        tc_ttl[n] = title;
        tc_st[n]  = 3;
        $display("");
        $display("[TC%02d] SKIPPED : %s   (%s)", n, title, why);
    endtask

    function automatic bit run_tc(input int n);
        return (sel_tc == 0) || (sel_tc == n);
    endfunction

    task automatic wait_clks(input int n);
        repeat (n) @(posedge clk);
    endtask

    task automatic wait_us(input int n);
        wait_clks(n * CPU);
    endtask

    //------------------------------------------------------------------------------------------
    // event logger: rising / falling edges of the status outputs (cycle number of the first clk that sees the new value)
    //------------------------------------------------------------------------------------------
    logic [7:0] sig_now, sig_prev;
    int ev_r  [0:7];              // cycle of the last rising edge   (-1 = none since ev_clear)
    int ev_f  [0:7];              // cycle of the last falling edge
    int ev_nr [0:7];              // number of rising edges
    int ev_nf [0:7];              // number of falling edges

    task automatic ev_clear();
        for (int i = 0; i < 8; i++) begin
            ev_r[i] = -1; ev_f[i] = -1; ev_nr[i] = 0; ev_nf[i] = 0;
        end
    endtask

    initial begin
        cyc = 0; sig_prev = 8'h00; sig_now = 8'h00;
        for (int i = 0; i < 8; i++) begin
            ev_r[i] = -1; ev_f[i] = -1; ev_nr[i] = 0; ev_nf[i] = 0;
        end
    end

    always @(posedge clk) begin
        cyc <= cyc + 1;
        sig_now = {tx_valid, fsm_br, rx_bus_reset, suspended, resume_k_en, chirp_k_en, hs_term_en, pu_en};
        for (int i = 0; i < 8; i++) begin
            if (sig_now[i] === 1'b1 && sig_prev[i] !== 1'b1) begin
                ev_r[i]  = cyc;
                ev_nr[i] = ev_nr[i] + 1;
            end
            if (sig_now[i] !== 1'b1 && sig_prev[i] === 1'b1) begin
                ev_f[i]  = cyc;
                ev_nf[i] = ev_nf[i] + 1;
            end
        end
        sig_prev = sig_now;
    end

    //------------------------------------------------------------------------------------------
    // TC34 monitor: phy_speed, suspended and rx_bus_reset (SIE side) may change only after a clk cycle with sie_clk_en = 1
    //------------------------------------------------------------------------------------------
    speed_t al_ps;
    logic   al_su, al_rbr, al_en_q, al_rst_q, al_valid;
    int     al_viol, al_n;

    initial begin
        al_valid = 1'b0; al_viol = 0; al_n = 0; al_rst_q = 1'b0; al_en_q = 1'b0; al_su = 1'b0; al_rbr = 1'b0; al_ps = FS;
    end

    always @(posedge clk) begin
        if (al_valid && rst_n === 1'b1 && al_rst_q === 1'b1) begin
            if (phy_speed !== al_ps) begin
                al_n = al_n + 1;
                if (al_en_q !== 1'b1) al_viol = al_viol + 1;
            end
            if (suspended !== al_su) begin
                al_n = al_n + 1;
                if (al_en_q !== 1'b1) al_viol = al_viol + 1;
            end
            if (rx_bus_reset !== al_rbr) begin
                al_n = al_n + 1;
                if (al_en_q !== 1'b1) al_viol = al_viol + 1;
            end
        end
        al_ps    = phy_speed;
        al_su    = suspended;
        al_rbr   = rx_bus_reset;
        al_en_q  = sie_clk_en;
        al_rst_q = rst_n;
        al_valid = 1'b1;
    end

    //------------------------------------------------------------------------------------------
    // SIE model, TX side: queue of packets, one byte on offer, advances on the clk edge that ends a
    // sie_clk_en cycle with the sie_ready seen in that cycle
    //------------------------------------------------------------------------------------------
    byte unsigned t_pk [0:MAX_B-1];           // packet being prepared (bytes 0 .. t_len-1)
    int           t_len;

    byte unsigned q_data [0:QN-1][0:MAX_B-1];
    int           q_len  [0:QN-1];
    int           q_wr, q_rd;
    int           cur_q, cur_len, cur_idx;
    bit           cur_active;
    bit           sie_abort;
    int           taken;

    initial begin
        q_wr = 0; q_rd = 0; cur_active = 1'b0; cur_idx = 0; cur_len = 0; cur_q = 0; taken = 0; sie_abort = 1'b0;
    end

    always @(posedge clk) begin
        if (rst_n !== 1'b1 || sie_abort) begin
            sie_valid  <= 1'b0;
            sie_data   <= 8'h00;
            sie_sop    <= 1'b0;
            sie_eop    <= 1'b0;
            cur_active = 1'b0;
            cur_idx    = 0;
            q_rd       = q_wr;
        end else if (sie_clk_en === 1'b1) begin
            if (sie_valid && sie_ready) begin
                taken = taken + 1;
                if (cur_idx == cur_len - 1) begin
                    cur_active = 1'b0;
                    sie_valid <= 1'b0;
                    sie_sop   <= 1'b0;
                    sie_eop   <= 1'b0;
                end else begin
                    cur_idx   = cur_idx + 1;
                    sie_data  <= q_data[cur_q][cur_idx];
                    sie_sop   <= 1'b0;
                    sie_eop   <= (cur_idx == cur_len - 1);
                end
            end
            if (!cur_active && (q_wr != q_rd)) begin
                cur_q      = q_rd % QN;
                q_rd       = q_rd + 1;
                cur_len    = q_len[cur_q];
                cur_idx    = 0;
                cur_active = 1'b1;
                sie_valid <= 1'b1;
                sie_data  <= q_data[cur_q][0];
                sie_sop   <= 1'b1;
                sie_eop   <= (cur_len == 1);
            end
        end
    end

    task automatic sie_send(input int n);             // queue t_pk[0 .. n-1]
        while ((q_wr - q_rd) >= QN) @(posedge clk);
        for (int i = 0; i < n; i++) q_data[q_wr % QN][i] = t_pk[i];
        q_len[q_wr % QN] = n;
        q_wr = q_wr + 1;
    endtask

    task automatic sie_flush();                       // drop a packet that the PHY has not started to take
        sie_abort = 1'b1;
        wait_clks(3);
        sie_abort = 1'b0;
        wait_clks(1);
    endtask

    task automatic set_pkt_data();
        t_pk[0] = 8'hA5; t_pk[1] = 8'h3C; t_pk[2] = 8'hFF; t_pk[3] = 8'h00; t_pk[4] = 8'h81;
        t_len = 5;
    endtask

    task automatic set_pkt_nak();                     // NAK handshake: PID byte 0x5A
        t_pk[0] = 8'h5A;
        t_len = 1;
    endtask

    //------------------------------------------------------------------------------------------
    // token helpers (IN token = PID 0x69, then {ep[0], addr[6:0]}, {crc5, ep[3:1]}; SOF = PID 0xA5, frame[7:0], {crc5, frame[10:8]})
    //------------------------------------------------------------------------------------------
    function automatic bit [4:0] crc5_11(input bit [10:0] d);    // d[0] is sent first
        bit [4:0] c;
        c = 5'h1F;
        for (int i = 0; i < 11; i++) begin
            if (c[0] ^ d[i]) c = (c >> 1) ^ 5'h14;
            else             c = c >> 1;
        end
        return ~c;
    endfunction

    function automatic bit tok_crc_ok(input byte unsigned b1, input byte unsigned b2);
        bit [10:0] d;
        d = {b2[2:0], b1};                            // {ep[3:1], ep[0], addr[6:0]}
        return (crc5_11(d) == b2[7:3]);
    endfunction

    task automatic set_token(input int addr, input int ep);
        bit [4:0] c;
        c = crc5_11({ep[3:0], addr[6:0]});
        t_pk[0] = 8'h69;
        t_pk[1] = {ep[0], addr[6:0]};
        t_pk[2] = {c, ep[3:1]};
        t_len = 3;
    endtask

    task automatic set_sof(input int frame);
        bit [4:0] c;
        c = crc5_11(frame[10:0]);
        t_pk[0] = 8'hA5;
        t_pk[1] = frame[7:0];
        t_pk[2] = {c, frame[10:8]};
        t_len = 3;
    endtask

    function automatic int tok_addr(input int i);
        case (i)
            0: return 8'h00;
            1: return 8'h15;
            2: return 8'h7F;
            3: return 8'h01;
            4: return 8'h3A;
            default: return 8'h40;
        endcase
    endfunction

    function automatic int tok_ep(input int i);
        case (i)
            0: return 0;
            1: return 14;
            2: return 15;
            3: return 0;
            4: return 5;
            default: return 3;
        endcase
    endfunction

    //------------------------------------------------------------------------------------------
    // SIE model, RX side: capture packets (DataOut / RxValid / rx_sop / rx_eop at every sie_clk_en) and
    // the protocol-layer stand-in for Test_SE0_NAK (answers an IN token with a correct CRC5 with a NAK)
    //------------------------------------------------------------------------------------------
    bit           rx_cap_en, proto_en;
    int           rx_n, rx_cur_len, rx_err_cnt, nak_cnt, rx_stuff_cnt;
    byte unsigned rx_cur [0:RX_BYTES-1];
    int           rx_len [0:MAX_RXP-1];
    byte unsigned rx_b   [0:MAX_RXP-1][0:RX_BYTES-1];

    initial begin
        rx_cap_en = 1'b0; proto_en = 1'b0; rx_n = 0; rx_cur_len = 0; rx_err_cnt = 0; nak_cnt = 0; rx_stuff_cnt = 0;
    end

    always @(posedge clk) begin
        if (rx_cap_en && sie_clk_en === 1'b1) begin
            if (RxActive === 1'b1 && RxError === 1'b1) rx_err_cnt = rx_err_cnt + 1;
            if (rx_stuff_err === 1'b1)                 rx_stuff_cnt = rx_stuff_cnt + 1;
            if (RxValid === 1'b1) begin
                if (rx_sop === 1'b1) rx_cur_len = 0;
                if (rx_cur_len < RX_BYTES) rx_cur[rx_cur_len] = DataOut;
                rx_cur_len = rx_cur_len + 1;
                if (rx_eop === 1'b1) begin
                    if (rx_n < MAX_RXP) begin
                        rx_len[rx_n] = rx_cur_len;
                        for (int i = 0; i < RX_BYTES; i++) rx_b[rx_n][i] = rx_cur[i];
                    end
                    rx_n = rx_n + 1;
                    if (proto_en && rx_cur_len == 3 && rx_cur[0] == 8'h69 && tok_crc_ok(rx_cur[1], rx_cur[2])) begin
                        if ((q_wr - q_rd) < QN) begin
                            q_data[q_wr % QN][0] = 8'h5A;
                            q_len[q_wr % QN]     = 1;
                            q_wr                 = q_wr + 1;
                            nak_cnt              = nak_cnt + 1;
                        end
                    end
                    rx_cur_len = 0;
                end
            end
        end
    end

    // RX diagnostics (ports only): what the RX path does while the host drives a packet.  Printed as "RX diag" lines.
    bit         host_busy, dbg_act_q;
    logic [1:0] dbg_ls_q;
    int         dbg_jk_clks, dbg_act_rise, dbg_valid, dbg_sync_err, dbg_stuff, dbg_align, dbg_line, dbg_ls_chg;

    initial begin
        host_busy = 1'b0; dbg_act_q = 1'b0; dbg_ls_q = 2'b00;
        dbg_jk_clks = 0; dbg_act_rise = 0; dbg_valid = 0; dbg_sync_err = 0; dbg_stuff = 0; dbg_align = 0; dbg_line = 0; dbg_ls_chg = 0;
    end

    always @(posedge clk) begin
        if (host_busy && (analog_d_plus ^ analog_d_minus) === 1'b1) dbg_jk_clks = dbg_jk_clks + 1;
        if (sie_clk_en === 1'b1) begin
            if (RxActive === 1'b1 && !dbg_act_q)  dbg_act_rise = dbg_act_rise + 1;
            dbg_act_q = (RxActive === 1'b1);
            if (RxValid      === 1'b1)            dbg_valid    = dbg_valid + 1;
            if (rx_sync_err  === 1'b1)            dbg_sync_err = dbg_sync_err + 1;
            if (rx_stuff_err === 1'b1)            dbg_stuff    = dbg_stuff + 1;
            if (rx_align_err === 1'b1)            dbg_align    = dbg_align + 1;
            if (rx_line_err  === 1'b1)            dbg_line     = dbg_line + 1;
            if (host_busy && LineState !== dbg_ls_q) dbg_ls_chg = dbg_ls_chg + 1;
            dbg_ls_q = LineState;
        end
    end

    task automatic rx_diag(input string tag);
        $display("[TC%02d]   %s RX diag: J/K clks on the pins %0d | RxActive rises %0d | RxValid bytes %0d | rx_sync_err %0d | stuff/align/line err %0d/%0d/%0d | LineState changes %0d",
                 cur_tc, tag, dbg_jk_clks, dbg_act_rise, dbg_valid, dbg_sync_err, dbg_stuff, dbg_align, dbg_line, dbg_ls_chg);
        if (dbg_jk_clks == 0)
            $display("[TC%02d]   %s   no J/K was driven on analog_d_plus / analog_d_minus (testbench problem)", cur_tc, tag);
        else if (dbg_ls_chg == 0 && dbg_act_rise == 0)
            $display("[TC%02d]   %s   LineState never changed and RxActive never rose: the symbols do not reach the RX top (check the CDR block: d_plus / d_minus / sample_valid)", cur_tc, tag);
        else if (dbg_act_rise == 0)
            $display("[TC%02d]   %s   RxActive never rose: SYNC was not detected inside the RX path (check d_plus / d_minus / sample_valid behind the CDR, then rx_sync_err)", cur_tc, tag);
        else if (dbg_valid == 0)
            $display("[TC%02d]   %s   RxActive rose but no byte came out (RX control / elastic buffer)", cur_tc, tag);
    endtask

    //------------------------------------------------------------------------------------------
    // TX line monitor: every contiguous tx_valid = 1 stretch is one run.  Stored as a list of line changes
    // (offset in clk from the start of the run, code {dp, dm}), so FS / LS symbols (40 / 320 clk) need little memory.
    //------------------------------------------------------------------------------------------
    bit          mon_en;
    int          r_ev_off [0:MAX_RUN-1][0:MAX_EV-1];
    logic [1:0]  r_ev_cd  [0:MAX_RUN-1][0:MAX_EV-1];
    int          r_nev    [0:MAX_RUN-1];
    int          r_len    [0:MAX_RUN-1];
    int          r_start  [0:MAX_RUN-1];
    int          run_cnt, run_ovf;
    bit          in_run;
    int          cur_off, cur_start;
    logic [1:0]  cur_cd_q;
    int          hs_line_err;

    initial begin
        mon_en = 1'b1; in_run = 1'b0; run_cnt = 0; run_ovf = 0; cur_off = 0; cur_start = 0; hs_line_err = 0; cur_cd_q = 2'bxx;
    end

    always @(posedge clk) begin
        if (mon_en) begin
            if (tx_valid === 1'b1) begin
                if (!in_run) begin
                    in_run    = 1'b1;
                    cur_off   = 0;
                    cur_start = cyc;
                    cur_cd_q  = 2'bxx;
                    if (run_cnt < MAX_RUN) r_nev[run_cnt] = 0;
                end
                if (usb_speed == HS && hs_term_en === 1'b1 && dp === dm) hs_line_err = hs_line_err + 1;
                if ({dp, dm} !== cur_cd_q) begin
                    if (run_cnt < MAX_RUN && r_nev[run_cnt] < MAX_EV) begin
                        r_ev_off[run_cnt][r_nev[run_cnt]] = cur_off;
                        r_ev_cd[run_cnt][r_nev[run_cnt]]  = {dp, dm};
                        r_nev[run_cnt] = r_nev[run_cnt] + 1;
                    end
                    cur_cd_q = {dp, dm};
                end
                cur_off = cur_off + 1;
            end else if (in_run) begin
                in_run = 1'b0;
                if (run_cnt < MAX_RUN) begin
                    r_len[run_cnt]   = cur_off;
                    r_start[run_cnt] = cur_start;
                    run_cnt = run_cnt + 1;
                end else begin
                    run_ovf = run_ovf + 1;
                end
            end
        end
    end

    // steady level checker (Test_J / Test_K)
    bit lvl_en, lvl_dp;
    int lvl_err, lvl_n;
    initial begin lvl_en = 1'b0; lvl_dp = 1'b1; lvl_err = 0; lvl_n = 0; end
    always @(posedge clk) begin
        if (lvl_en) begin
            lvl_n = lvl_n + 1;
            if (!(tx_valid === 1'b1 && dp === lvl_dp && dm === ~lvl_dp)) lvl_err = lvl_err + 1;
        end
    end

    // RX LineState seen by the SIE (sampled once per SIE clock)
    bit         ls_en;
    logic [1:0] ls_exp;
    int         ls_err, ls_n;
    initial begin ls_en = 1'b0; ls_exp = 2'b10; ls_err = 0; ls_n = 0; end
    always @(posedge clk) begin
        if (ls_en && sie_clk_en === 1'b1) begin
            ls_n = ls_n + 1;
            if (LineState !== ls_exp) ls_err = ls_err + 1;
        end
    end

    // sie_ready must stay low in the test modes
    bit rdy_chk_en;
    int rdy_viol;
    initial begin rdy_chk_en = 1'b0; rdy_viol = 0; end
    always @(posedge clk) begin
        if (rdy_chk_en && sie_ready === 1'b1) rdy_viol = rdy_viol + 1;
    end

    // idle checker: tx_valid must stay 0
    bit idle_en;
    int idle_viol;
    initial begin idle_en = 1'b0; idle_viol = 0; end
    always @(posedge clk) begin
        if (idle_en && tx_valid !== 1'b0) idle_viol = idle_viol + 1;
    end

    // rx_bus_reset must stay 0 (HS test modes)
    bit rbr_en;
    int rbr_viol;
    initial begin rbr_en = 1'b0; rbr_viol = 0; end
    always @(posedge clk) begin
        if (rbr_en && rx_bus_reset === 1'b1) rbr_viol = rbr_viol + 1;
    end

    //------------------------------------------------------------------------------------------
    // symbols.  Code = {D+, D-}: FS / HS  J = 10, K = 01;  LS  J = 01, K = 10;  SE0 = 00.
    //------------------------------------------------------------------------------------------
    function automatic logic [1:0] jcd(input speed_t s);
        return (s == LS) ? 2'b01 : 2'b10;
    endfunction

    function automatic logic [1:0] kcd(input speed_t s);
        return (s == LS) ? 2'b10 : 2'b01;
    endfunction

    function automatic int bit_clks(input speed_t s);          // clk cycles per bit time: HS 1, FS 40 (83.33 ns), LS 320 (666.7 ns)
        case (s)
            HS:      return 1;
            FS:      return CLK_HZ / 12_000_000;
            default: return CLK_HZ / 1_500_000;
        endcase
    endfunction

    logic [1:0] tp_cd  [0:MAX_SYM-1];          // test packet of the spec table, SYNC .. EOP (HS)
    int         tp_n;
    logic [1:0] pk_cd  [0:MAX_SYM-1];          // device packet t_pk[0 .. t_len-1] on the line, SYNC .. EOP
    int         pk_n;
    logic [1:0] hs_cd  [0:MAX_SYM-1];          // host packet driven on the line
    int         hst_n;
    logic [1:0] tmp_cd [0:MAX_SYM-1];

    function automatic string rep(input string s, input int n);
        string r;
        r = "";
        for (int i = 0; i < n; i++) r = {r, s};
        return r;
    endfunction

    // NRZ strings of the spec table (7.1.20): S = stuffed bit (a 0 on the wire), a 0 or an S toggles the line, a 1 keeps it
    task automatic build_tp();
        string f [0:9];
        bit    prev;
        int    n;
        f[0] = {rep("00000000", 3), "00000001"};             // SYNC            32
        f[1] = "11000011";                                   // DATA0 PID        8
        f[2] = rep("00000000", 9);                           // 00 x 9          72
        f[3] = rep("01010101", 8);                           // AA x 8          64
        f[4] = rep("01110111", 8);                           // EE x 8          64
        f[5] = {"0", rep("111111S", 15), "111111"};          // FE, FF x 11     97 data bits
        f[6] = {"S111111S", rep("0111111S", 7)};             // 7F BF .. FD     55 data bits
        f[7] = {"00111111", rep("S0111111", 9), "S0"};       // FC 7E .. 7E     72 data bits
        f[8] = "0110110101110011";                           // CRC16           16
        f[9] = "01111111";                                   // EOP              8
        prev = 1'b1;
        n    = 0;
        for (int k = 0; k < 10; k++)
            for (int i = 0; i < f[k].len(); i++) begin
                if (f[k].getc(i) != "1") prev = ~prev;
                if (n < TP_SYMS) tp_cd[n] = prev ? jcd(HS) : kcd(HS);
                n = n + 1;
            end
        tp_n = n;
    endtask

    // Packet on the wire for speed spd: SYNC (HS: KJ x 15, KK = 32 symbols; FS / LS: KJ x 3, KK = 8 symbols, 7.1.10),
    // data LSB first, a 0 stuffed after six 1s (also after the last bit, 7.1.9), NRZI, EOP (7.1.13.2):
    //   FS / LS: SE0, SE0, J     HS: 8 symbols (40 for SOF) of the polarity opposite to the last data symbol.
    // to_host = 0: result in pk_cd (what the device must put on the line), 1: result in hs_cd (host stimulus).
    // nostuff = 1: no bit stuffing at all (the host sends a stuffing violation if the data has more than six 1s in a row).
    task automatic build_syms(input speed_t spd, input bit to_host, input bit sof40, input bit nostuff);
        bit prev, b;
        int n, ones, nsync, eoplen;
        logic [1:0] jc, kc;
        jc = jcd(spd);
        kc = kcd(spd);
        prev = 1'b1;
        n    = 0;
        nsync = (spd == HS) ? 32 : 8;
        for (int i = 0; i < nsync; i++) begin
            if (i != nsync - 1) prev = ~prev;
            tmp_cd[n] = prev ? jc : kc;
            n = n + 1;
        end
        ones = 1;                                            // the last SYNC bit is a 1
        for (int by = 0; by < t_len; by++)
            for (int bt = 0; bt < 8; bt++) begin
                b = t_pk[by][bt];
                if (!b) prev = ~prev;
                tmp_cd[n] = prev ? jc : kc;
                n = n + 1;
                ones = b ? ones + 1 : 0;
                if (ones == 6 && !nostuff) begin             // stuffed 0
                    prev = ~prev;
                    tmp_cd[n] = prev ? jc : kc;
                    n = n + 1;
                    ones = 0;
                end
            end
        if (spd == HS) begin
            eoplen = sof40 ? 40 : 8;
            for (int e = 0; e < eoplen; e++) begin
                tmp_cd[n] = (~prev) ? jc : kc;
                n = n + 1;
            end
        end else begin
            tmp_cd[n] = 2'b00; n = n + 1;
            tmp_cd[n] = 2'b00; n = n + 1;
            tmp_cd[n] = jc;    n = n + 1;
        end
        for (int i = 0; i < n; i++) begin
            if (to_host) hs_cd[i] = tmp_cd[i];
            else         pk_cd[i] = tmp_cd[i];
        end
        if (to_host) hst_n = n;
        else         pk_n  = n;
    endtask

    // compare captured TX run r with the expected packet (which = 0: test packet tp_cd, 1: device packet pk_cd).
    // The code is sampled in the middle of every bit time.  Returns -1 when equal, -2 when the length is not
    // (number of symbols) x (bit time), -3 when there is no such run, -4 when a line change is not on a bit time
    // boundary, otherwise the index of the first wrong symbol.
    function automatic int cmp_run(input int r, input speed_t spd, input int which);
        int P, nsym, e, off;
        logic [1:0] exp_c, got_c;
        if (r >= run_cnt) return -3;
        P    = bit_clks(spd);
        nsym = (which == 0) ? tp_n : pk_n;
        if (r_len[r] != nsym * P) return -2;
        for (int j = 1; j < r_nev[r]; j++)
            if ((r_ev_off[r][j] % P) != 0) return -4;
        e = 0;
        for (int i = 0; i < nsym; i++) begin
            off = i * P + P / 2;
            while ((e + 1) < r_nev[r] && r_ev_off[r][e+1] <= off) e = e + 1;
            got_c = r_ev_cd[r][e];
            exp_c = (which == 0) ? tp_cd[i] : pk_cd[i];
            if (got_c !== exp_c) return i;
        end
        return -1;
    endfunction

    function automatic int n_tp(input speed_t spd);
        int c;
        c = 0;
        for (int k = 0; k < run_cnt; k++) if (cmp_run(k, spd, 0) == -1) c = c + 1;
        return c;
    endfunction

    function automatic int n_pk(input speed_t spd);
        int c;
        c = 0;
        for (int k = 0; k < run_cnt; k++) if (cmp_run(k, spd, 1) == -1) c = c + 1;
        return c;
    endfunction

    function automatic int n_bad(input speed_t spd, input bit allow_tp, input bit allow_pk);
        int c;
        c = 0;
        for (int k = 0; k < run_cnt; k++)
            if (!(allow_tp && cmp_run(k, spd, 0) == -1) && !(allow_pk && cmp_run(k, spd, 1) == -1)) c = c + 1;
        return c;
    endfunction

    // text of a cmp_run result, for the FAIL lines
    function automatic string cmp_txt(input int k, input speed_t spd, input int which, input int rc);
        if (rc == -3) return "no such TX run";
        if (rc == -2) return $sformatf("run length %0d clk, expected %0d clk (symbols x bit time)", r_len[k], ((which == 0) ? tp_n : pk_n) * bit_clks(spd));
        if (rc == -4) return "a line change is not on a bit time boundary (bit time error)";
        return $sformatf("first wrong symbol is %0d", rc);
    endfunction

    //------------------------------------------------------------------------------------------
    // host / hub model: drives the bus
    //------------------------------------------------------------------------------------------
    int host_end;                              // clk count of the first clk after the last host packet

    task automatic h_drive(input logic [1:0] cd);
        hdrv <= 1'b1;
        hdp  <= cd[1];
        hdm  <= cd[0];
    endtask

    task automatic h_se0();
        h_drive(2'b00);
    endtask

    task automatic h_release();                // host stops driving: bus follows the device (FS / LS idle J, HS idle SE0)
        hdrv <= 1'b0;
    endtask

    // one packet t_pk[0 .. n-1] of speed spd on the bus, then the host lets go of the bus
    task automatic host_send(input speed_t spd, input int n, input bit sof40, input bit nostuff);
        int P;
        t_len = n;
        build_syms(spd, 1'b1, sof40, nostuff);
        P = bit_clks(spd);
        host_busy = 1'b1;
        for (int i = 0; i < hst_n; i++) begin
            h_drive(hs_cd[i]);
            wait_clks(P);
        end
        h_release();
        wait_clks(1);
        host_busy = 1'b0;
        host_end = cyc;
    endtask

    // Reset sequence of a hub port, USB 2.0 7.1.7.5 (all times in us):
    //   T0: the hub drives SE0.  mode 0: after the device chirp K the hub sends chirp K, J, K, J ... of chirp_us each
    //   (TDCHBIT 40 .. 60 us) until tdchse0_us before the end of the reset (TDCHSE0 100 .. 500 us), then SE0 up to the end.
    //   mode 1: the hub does not chirp (full-speed hub).  mode 2 / 3: npairs chirp pairs only (mode 3 is used with short chirps).
    //   gap_us: pause between the end of the device chirp K and the first hub chirp (TWTDCH <= 100 us for a real hub).
    //   ktmo_us: how long the hub waits for the device chirp K (the device may start it only after TWTREV / TWTRSTHS).
    // Results: rs_t0 (T0), rs_ks / rs_ke (device chirp K start / end on the bus), rs_ch0 (first hub chirp), rs_j3s (start of the
    // third chirp J), rs_pairs (hub chirp pairs sent), rs_kseen (device chirp K seen), rs_end (end of the reset).
    int rs_t0, rs_ks, rs_ke, rs_ch0, rs_j3s, rs_pairs, rs_end;
    bit rs_kseen;

    task automatic host_reset(input int reset_us, input int mode, input int chirp_us, input int tdchse0_us,
                              input int npairs, input int gap_us, input int ktmo_us);
        int t_chirp_end, n;
        rs_kseen = 1'b0; rs_ks = -1; rs_ke = -1; rs_ch0 = -1; rs_j3s = -1; rs_pairs = 0;
        h_se0();
        rs_t0  = cyc;
        rs_end = rs_t0 + us2clk(reset_us);
        for (n = 0; n < us2clk(ktmo_us) && !rs_kseen; n++) begin       // the hub watches for the device chirp K in every mode
            @(posedge clk);
            if (line_cd === kcd(HS)) begin
                rs_kseen = 1'b1;
                rs_ks    = cyc;
            end
        end
        if (rs_kseen) begin
            while (line_cd === kcd(HS) && (cyc - rs_ks) < us2clk(8000)) @(posedge clk);
            rs_ke = cyc;
            if (mode != 1) begin
                wait_clks(us2clk(gap_us));
                t_chirp_end = rs_end - us2clk(tdchse0_us);
                while ((cyc + 2 * us2clk(chirp_us)) <= t_chirp_end && (mode == 0 || rs_pairs < npairs)) begin
                    if (rs_ch0 < 0) rs_ch0 = cyc;
                    h_drive(kcd(HS));
                    wait_clks(us2clk(chirp_us));
                    h_drive(jcd(HS));
                    if (rs_pairs == 2) rs_j3s = cyc;
                    wait_clks(us2clk(chirp_us));
                    rs_pairs = rs_pairs + 1;
                end
                if (tdchse0_us == 0) h_release();      // tdchse0_us = 0: the reset ends right after the last chirp (no SE0 tail)
                else                 h_se0();
            end
        end
        while (cyc < rs_end) @(posedge clk);
        h_release();
    endtask

    // end of a host resume: low-speed EOP = SE0 for two LS bit times (1.333 us), then J (7.1.7.7)
    task automatic host_resume_end();
        h_se0();
        wait_clks(2 * bit_clks(LS));
        h_release();
    endtask

    //------------------------------------------------------------------------------------------
    // device control helpers
    //------------------------------------------------------------------------------------------
    bit dev_susp_hs;                           // the device is suspended and was in HS before
    int dev_t_idle, dev_t_rev, dev_t_susp;     // goto_hs_susp: end of the last bus activity, revert to FS, suspended seen

    task automatic stop_checkers();
        lvl_en = 1'b0; ls_en = 1'b0; rdy_chk_en = 1'b0; idle_en = 1'b0; rbr_en = 1'b0;
        rx_cap_en = 1'b0; proto_en = 1'b0;
    endtask

    task automatic clear_stats();              // call only while the TX path is idle
        in_run = 1'b0; run_cnt = 0; run_ovf = 0; taken = 0; hs_line_err = 0;
        lvl_err = 0; lvl_n = 0; ls_err = 0; ls_n = 0; rdy_viol = 0; idle_viol = 0; rbr_viol = 0;
        rx_n = 0; rx_cur_len = 0; rx_err_cnt = 0; nak_cnt = 0; rx_stuff_cnt = 0;
        dbg_jk_clks = 0; dbg_act_rise = 0; dbg_valid = 0; dbg_sync_err = 0; dbg_stuff = 0; dbg_align = 0; dbg_line = 0; dbg_ls_chg = 0;
        ev_clear();
    endtask

    // power-on: reset pulse, then the device is attached (conn = 1) or not.  cap = capability of the device (usb_speed input).
    task automatic dut_power_on(input speed_t cap, input bit conn);
        stop_checkers();
        rst_n      <= 1'b0;
        usb_speed  <= cap;
        connect_en <= 1'b0;
        test_sel   <= 3'd0;
        sof_packet <= 1'b0;
        wakeup_req <= 1'b0;
        hdrv       <= 1'b0;
        hdp        <= 1'b0;
        hdm        <= 1'b0;
        dev_susp_hs = 1'b0;
        wait_clks(8);
        rst_n      <= 1'b1;
        wait_clks(8);
        clear_stats();
        if (conn) connect_en <= 1'b1;
        wait_clks(16);
    endtask

    task automatic wait_tx_idle();             // tx_valid low for 64 clk in a row
        int quiet;
        quiet = 0;
        for (int g = 0; g < 20000 && quiet < 64; g++) begin
            @(posedge clk);
            if (tx_valid === 1'b0) quiet = quiet + 1;
            else                   quiet = 0;
        end
    endtask

    task automatic sync_phase(input int ph);   // line up with the SIE clock enable, then ph more clocks
        while (sie_clk_en !== 1'b1) @(posedge clk);
        repeat (ph) @(posedge clk);
    endtask

    task automatic wait_tx_start(input int timeout, output bit got);
        got = 1'b0;
        for (int i = 0; i < timeout && !got; i++) begin
            @(posedge clk);
            if (tx_valid === 1'b1) got = 1'b1;
        end
    endtask

    // one HS SOF from the host (restarts the bus idle time of the device); leaves the packet bytes in t_pk
    task automatic hs_poke();
        set_sof(16'h123);
        host_send(HS, 3, 1'b1, 1'b0);
        wait_clks(40);
    endtask

    // attached HS device brought to HS by a hub reset of 2.2 ms (device chirp K 1.2 ms, hub chirps 40 us after it)
    task automatic bringup_hs();
        dut_power_on(HS, 1'b1);
        wait_us(10);
        host_reset(2200, 0, 50, 100, 0, 40, 100);
        wait_us(5);
        check(hs_term_en === 1'b1 && pu_en === 1'b0, "bring-up: the device is not in HS after the chirp handshake (hs_term_en / pu_en)");
        check(phy_speed === HS,                      "bring-up: phy_speed is not HS after the chirp handshake");
        clear_stats();
    endtask

    // make sure the device is attached, in HS, not suspended, test mode off, and the bus idle timer restarted
    task automatic ensure_hs();
        if (!(connect_en === 1'b1 && usb_speed == HS && hs_term_en === 1'b1 && phy_speed === HS && suspended === 1'b0)) begin
            bringup_hs();
        end else begin
            stop_checkers();
            test_sel   <= 3'd0;
            sof_packet <= 1'b0;
            wakeup_req <= 1'b0;
            sie_flush();
            wait_tx_idle();
            clear_stats();
        end
        hs_poke();
        clear_stats();
    endtask

    // HS device brought into suspend (idle > 3 ms: revert, sample, suspended)
    task automatic goto_hs_susp();
        int g;
        if (!(suspended === 1'b1 && dev_susp_hs)) begin
            ensure_hs();
            for (g = 0; g < us2clk(7000) && suspended !== 1'b1; g++) @(posedge clk);
            check(suspended === 1'b1, "device did not reach suspend within 7 ms of bus idle");
            dev_susp_hs = 1'b1;
            dev_t_idle  = host_end;
            dev_t_rev   = ev_f[E_HS];
            dev_t_susp  = ev_r[E_SU];
            wait_us(5);
        end
    endtask

    // report of the measured numbers of the handshake (for the info lines)
    function automatic real us_of(input int clks);
        return real'(clks) / real'(CPU);
    endfunction

    //==========================================================================================
    // A  attach, reset, detach
    //==========================================================================================
    task automatic attach(input speed_t cap);          // device of capability cap attached, bus idle (J)
        dut_power_on(cap, 1'b1);
        wait_us(5);
    endtask

    task automatic tc01();
        tc_begin(1, "Reset state of every output, device detached, reset while attached");
        dut_power_on(HS, 1'b0);
        wait_us(2);
        check(pu_en === 1'b0,        "pu_en must be 0 while connect_en = 0 (detached: no pull-up)");
        check(hs_term_en === 1'b0,   "hs_term_en must be 0 after reset");
        check(chirp_k_en === 1'b0,   "chirp_k_en must be 0 after reset");
        check(resume_k_en === 1'b0,  "resume_k_en must be 0 after reset");
        check(suspended === 1'b0,    "suspended must be 0 after reset");
        check(tx_valid === 1'b0,     "tx_valid must be 0 after reset");
        check(rx_bus_reset === 1'b0, "rx_bus_reset must be 0 after reset");
        check(RxActive === 1'b0 && RxValid === 1'b0, "RxActive / RxValid must be 0 after reset");
        check(sie_ready === 1'b0,    "sie_ready must be 0 with no packet to send");
        check(phy_speed === FS,      "phy_speed reset value must be FS");
        check(line_cd === 2'b00,     "a detached device shows SE0 on the bus (no pull-up)");
        connect_en <= 1'b1;
        wait_us(1);
        check(pu_en === 1'b1,        "pu_en must be 1 one microsecond after connect_en = 1");
        rst_n <= 1'b0;
        wait_clks(3);
        check(pu_en === 1'b0 && hs_term_en === 1'b0 && chirp_k_en === 1'b0 && resume_k_en === 1'b0 && suspended === 1'b0,
              "all speed / power outputs must go inactive at once when rst_n is asserted (asynchronous reset)");
        check(tx_valid === 1'b0 && RxActive === 1'b0 && sie_ready === 1'b0, "tx_valid / RxActive / sie_ready must be 0 in reset");
        rst_n <= 1'b1;
        wait_us(1);
        check(pu_en === 1'b1,        "the device must attach again when rst_n is released while connect_en = 1");
        tc_end();
    endtask

    task automatic tc02();
        speed_t cap;
        int t0;
        tc_begin(2, "Attach of an FS, an LS and an HS-capable device");
        for (int k = 0; k < 3; k++) begin
            case (k)
                0:       cap = FS;
                1:       cap = LS;
                default: cap = HS;
            endcase
            dut_power_on(cap, 1'b0);
            wait_us(1);
            check(pu_en === 1'b0, $sformatf("%s device: no pull-up before connect_en", cap.name()));
            t0 = cyc;
            connect_en <= 1'b1;
            wait_us(20);
            check(ev_nr[E_PU] == 1 && pu_en === 1'b1, $sformatf("%s device: pu_en must rise once after connect_en", cap.name()));
            info($sformatf("%s device: pull-up on %0d clk after connect_en", cap.name(), ev_r[E_PU] - t0));
            check(hs_term_en === 1'b0 && chirp_k_en === 1'b0, $sformatf("%s device: no HS terminations and no chirp at attach (7.1.7.3: a device attaches in FS / LS)", cap.name()));
            check(phy_speed === ((cap == LS) ? LS : FS),      $sformatf("%s device: phy_speed after attach must be %s", cap.name(), (cap == LS) ? "LS" : "FS"));
            check(line_cd === jcd(cap),                        $sformatf("%s device: bus idle must be J (FS: D+ high, LS: D- high)", cap.name()));
            check(ev_nr[E_BR] == 0 && ev_nr[E_TV] == 0 && ev_nr[E_SU] == 0, $sformatf("%s device: no reset, no TX, no suspend after attach", cap.name()));
        end
        tc_end();
    endtask

    task automatic tc03();
        int w [0:3];
        int t0, d;
        tc_begin(3, "SE0 glitch filter: SE0 < TFILTSE0 (2.5 us) is not a reset (7.1.7.5 step 3a)");
        attach(FS);
        w[0] = 80;  w[1] = 480;  w[2] = 960;  w[3] = 1150;      // 167 ns (FS EOP, 2 bit times), 1.0 us, 2.0 us, 2.4 us
        for (int k = 0; k < 4; k++) begin
            ev_clear();
            h_se0();
            wait_clks(w[k]);
            h_release();
            wait_us(5);
            check(ev_nr[E_BR] == 0 && ev_nr[E_RBR] == 0, $sformatf("SE0 of %0.3f us must not be taken as a reset", us_of(w[k])));
            check(pu_en === 1'b1 && suspended === 1'b0,   $sformatf("SE0 of %0.3f us: pull-up must stay on", us_of(w[k])));
        end
        info("SE0 of 0.167 / 1.0 / 2.0 / 2.4 us were ignored");
        ev_clear();
        t0 = cyc;
        h_se0();
        wait_us(3);
        h_release();
        wait_us(5);
        check(ev_nr[E_BR] == 1, "SE0 of 3 us must be detected as a reset (bus_reset)");
        d = ev_r[E_BR] - t0;
        info($sformatf("reset detected %0.3f us after the start of SE0 (filter 2.5 us)", us_of(d)));
        check(d >= T_TFILT && d <= us2clk(3), "reset detection time must be >= 2.5 us (TFILTSE0) and <= the 3 us SE0");
        d = ev_f[E_BR] - (t0 + us2clk(3));
        check(d <= us2clk(1), "bus_reset must fall within 1 us after the SE0 has ended");
        check(ev_nr[E_CK] == 0 && ev_nr[E_TV] == 0, "a full-speed only device must not chirp");
        tc_end();
    endtask

    // reset of an FS-only or LS device (no chirp handshake)
    task automatic fsls_reset(input speed_t cap);
        int t0, t1, d;
        attach(cap);
        ev_clear();
        t0 = cyc;
        h_se0();
        wait_us(1000);
        check(fsm_br === 1'b1 && pu_en === 1'b1, "during the SE0 of the reset: bus_reset = 1 and the pull-up stays on");
        check(phy_speed === cap,                  "during the reset the device keeps its speed");
        check(ev_nr[E_RBR] >= 1,                  "rx_bus_reset must reach the SIE (elastic buffer path)");
        t1 = cyc;
        h_release();
        wait_us(5);
        check(ev_nr[E_BR] == 1, "exactly one bus reset must be reported");
        d = ev_r[E_BR] - t0;
        info($sformatf("%s device: reset detected %0.3f us after the start of SE0 (TFILTSE0 2.5 us)", cap.name(), us_of(d)));
        check(d >= T_TFILT && d <= us2clk(3), "reset detection time must be 2.5 us .. 3 us");
        d = ev_f[E_BR] - t1;
        info($sformatf("%s device: bus_reset fell %0.3f us after the end of SE0", cap.name(), us_of(d)));
        check(d <= us2clk(1), "bus_reset must fall within 1 us after the SE0 has ended");
        check(ev_nr[E_CK] == 0 && ev_nr[E_HS] == 0 && ev_nr[E_TV] == 0, "no chirp K, no HS terminations, no TX in the reset of an FS / LS device");
        check(ev_nf[E_PU] == 0 && pu_en === 1'b1, "the pull-up must stay on during the reset");
        check(phy_speed === cap && rx_bus_reset === 1'b0 && suspended === 1'b0, "after the reset: same speed, no reset, not suspended");
        check(line_cd === jcd(cap), "bus idle J after the reset");
    endtask

    task automatic tc04();
        tc_begin(4, "FS-only device: bus reset (SE0), no chirp, recovery");
        fsls_reset(FS);
        tc_end();
    endtask

    task automatic tc05();
        tc_begin(5, "LS device: bus reset (SE0), no chirp, recovery");
        fsls_reset(LS);
        tc_end();
    endtask

    task automatic tc06();
        tc_begin(6, "Detach from HS, re-attach, full HS handshake again");
        ensure_hs();
        ev_clear();
        connect_en <= 1'b0;
        wait_us(2);
        check(hs_term_en === 1'b0 && pu_en === 1'b0 && chirp_k_en === 1'b0, "detach: HS terminations, pull-up and chirp must be off");
        check(phy_speed === FS && suspended === 1'b0 && tx_valid === 1'b0,  "detach: phy_speed FS, not suspended, no TX");
        check(line_cd === 2'b00, "detach: the bus shows SE0");
        wait_us(10);
        connect_en <= 1'b1;
        wait_us(10);
        check(pu_en === 1'b1 && hs_term_en === 1'b0 && phy_speed === FS, "re-attach: pull-up on, FS (the handshake needs a reset)");
        check(line_cd === jcd(FS), "re-attach: bus idle J");
        host_reset(2200, 0, 50, 100, 0, 40, 100);
        wait_us(5);
        check(hs_term_en === 1'b1 && pu_en === 1'b0 && phy_speed === HS, "re-attach: the device must reach HS after a reset");
        tc_end();
    endtask

    //==========================================================================================
    // B  HS detection handshake (7.1.7.5)
    //==========================================================================================
    task automatic tc07();
        int d;
        tc_begin(7, "HS detection handshake: chirp K, hub chirps, switch to HS (7.1.7.5)");
        dut_power_on(HS, 1'b1);
        wait_us(10);
        ev_clear();
        host_reset(2200, 0, 50, 100, 0, 40, 100);
        wait_us(20);
        check(rs_kseen, "the device must drive chirp K after the hub SE0 (HS capable device)");
        d = rs_ks - rs_t0;
        info($sformatf("device chirp K starts %0.3f us after T0 (TWTRSTFS: 2.5 us .. 3.0 ms)", us_of(d)));
        check(d >= T_TFILT && d <= us2clk(3000), "chirp K start must be 2.5 us .. 3.0 ms after T0 (TWTRSTFS)");
        d = rs_ke - rs_ks;
        info($sformatf("device chirp K lasts %0.3f us (TUCH >= 1.0 ms)", us_of(d)));
        check(d >= us2clk(1000), "chirp K must last >= 1.0 ms (TUCH)");
        d = rs_ke - rs_t0;
        info($sformatf("device chirp K ends %0.3f us after T0 (TUCHEND <= 7.0 ms)", us_of(d)));
        check(d <= us2clk(7000), "chirp K must end <= 7.0 ms after T0 (TUCHEND)");
        check(ev_nr[E_CK] == 1 && ev_nf[E_CK] == 1, "chirp_k_en must pulse exactly once");
        check(ev_nr[E_HS] == 1 && ev_nf[E_HS] == 0, "hs_term_en must rise once and stay");
        d = ev_r[E_HS] - rs_j3s;
        info($sformatf("HS terminations on %0.3f us after the start of the 3rd hub chirp J (TWTHS <= 500 us)", us_of(d)));
        check(rs_j3s > 0 && d > 0 && d <= us2clk(500), "HS must be entered <= 500 us after the 3rd chirp J starts (TWTHS)");
        check(ev_nr[E_PU] == 0 && ev_nf[E_PU] == 1, "the pull-up must be removed once, when HS is entered");
        check((ev_f[E_PU] - ev_r[E_HS]) <= 2 && (ev_r[E_HS] - ev_f[E_PU]) <= 2, "pull-up off and HS terminations on must happen together");
        check(ev_nr[E_BR] == 1 && ev_nf[E_BR] == 1, "bus_reset must be high from the reset detection until HS is entered");
        check((ev_f[E_BR] - ev_r[E_HS]) <= 2 && (ev_r[E_HS] - ev_f[E_BR]) <= 2, "bus_reset must fall when HS is entered");
        check(ev_nr[E_RBR] >= 1 && rx_bus_reset === 1'b0, "rx_bus_reset must have pulsed to the SIE and be low at the end");
        check(ev_nr[E_SU] == 0, "no suspend during the handshake");
        check(hs_term_en === 1'b1 && pu_en === 1'b0 && chirp_k_en === 1'b0 && phy_speed === HS, "final state: HS terminations on, pull-up off, phy_speed HS");
        tc_end();
    endtask

    task automatic hs_case(input int chirp_us, input int gap_us, input int reset_us, input string tag);
        dut_power_on(HS, 1'b1);
        wait_us(10);
        host_reset(reset_us, 0, chirp_us, 100, 0, gap_us, 100);
        wait_us(10);
        check(rs_kseen, {tag, ": no device chirp K"});
        check(ev_nr[E_HS] == 1 && ev_nf[E_HS] == 0 && hs_term_en === 1'b1 && phy_speed === HS, {tag, ": the device must be in HS after the handshake"});
        info($sformatf("%s: %0d hub chirp pairs of %0d us, first hub chirp %0.3f us after the end of the device chirp K, HS on %0.3f us after the 3rd chirp J started",
                       tag, rs_pairs, chirp_us, us_of(rs_ch0 - rs_ke), us_of(ev_r[E_HS] - rs_j3s)));
    endtask

    task automatic tc08();
        tc_begin(8, "Hub chirps of 40 us and 60 us (TDCHBIT) and hub chirps that start 0.9 ms late");
        hs_case(40, 40,  2200, "chirp 40 us");
        hs_case(60, 40,  2200, "chirp 60 us");
        hs_case(50, 900, 2600, "hub starts 0.9 ms after the device chirp K (TWTFS >= 1.0 ms must still accept it)");
        tc_end();
    endtask

    // the device must end in FS: mode 1 = hub does not chirp, 2 / 3 = npairs pairs only, tail_us = SE0 after the chirps
    task automatic fs_case(input int mode, input int chirp_us, input int gap_us, input int reset_us, input int npairs,
                           input int tail_us, input bit late, input string tag);
        dut_power_on(HS, 1'b1);
        wait_us(10);
        host_reset(reset_us, mode, chirp_us, tail_us, npairs, gap_us, 100);
        wait_us(10);
        check(rs_kseen, {tag, ": no device chirp K"});
        check((rs_ke - rs_ks) >= us2clk(1000), {tag, ": chirp K shorter than TUCH (1.0 ms)"});
        check(ev_nr[E_CK] == 1, {tag, ": the device must chirp exactly once"});
        check(ev_nr[E_HS] == 0 && hs_term_en === 1'b0, {tag, ": the device must NOT enter HS"});
        check(pu_en === 1'b1 && ev_nf[E_PU] == 0 && phy_speed === FS, {tag, ": the device must stay in FS (pull-up on)"});
        check(fsm_br === 1'b0 && rx_bus_reset === 1'b0, {tag, ": bus_reset must be low at the end of the reset"});
        if (!late) begin
            check((ev_f[E_BR] - rs_end) <= us2clk(1), {tag, ": bus_reset must fall within 1 us after the end of the reset"});
        end
        check(line_cd === jcd(FS), {tag, ": bus idle J after the reset"});
        info($sformatf("%s: device chirp K %0.3f us long, no HS, FS after the reset", tag, us_of(rs_ke - rs_ks)));
    endtask

    task automatic tc09();
        tc_begin(9, "Hub does not chirp (full-speed hub): device falls back to FS");
        fs_case(1, 50, 40, 5000, 0, 100, 1'b0, "no hub chirp");
        tc_end();
    endtask

    task automatic tc10();
        tc_begin(10, "Incomplete, too short and too late hub chirps are not accepted");
        fs_case(2, 50, 40,   4000, 2, 100, 1'b0, "only K J K J (2 pairs)");
        fs_case(3, 1,  40,   4000, 3, 100, 1'b0, "chirps of 1 us (< TFILT 2.5 us)");
        fs_case(2, 50, 2600, 4500, 4, 0,   1'b1, "hub starts 2.6 ms after the device chirp K (TWTFS <= 2.5 ms: device has given up)");
        tc_end();
    endtask

    task automatic long_reset_case(input int reset_us, input int tdchse0_us, input string tag);
        dut_power_on(HS, 1'b1);
        wait_us(10);
        host_reset(reset_us, 0, 50, tdchse0_us, 0, 40, 100);
        wait_us(50);
        check(rs_kseen, {tag, ": no device chirp K"});
        check(ev_nr[E_HS] == 1 && ev_nf[E_HS] == 0, {tag, ": the device must enter HS once and never leave it until the reset ends and after"});
        check(hs_term_en === 1'b1 && phy_speed === HS && pu_en === 1'b0, {tag, ": the device must be in HS at the end of the reset"});
        check(ev_nr[E_SU] == 0 && ev_nr[E_BR] == 1 && ev_nf[E_BR] == 1, {tag, ": one bus reset, ending with the handshake, no suspend"});
        info($sformatf("%s: reset %0d us, %0d hub chirp pairs, TDCHSE0 %0d us, HS entered %0.3f us after T0 and held to the end of the reset",
                       tag, reset_us, rs_pairs, tdchse0_us, us_of(ev_r[E_HS] - rs_t0)));
    endtask

    task automatic tc11();
        tc_begin(11, "Reset of 10 ms (TDRST minimum): device stays in HS until the end");
        long_reset_case(10000, 100, "10 ms reset");
        tc_end();
    endtask

    task automatic tc12();
        tc_begin(12, "Reset of 20 ms (TDRST maximum, TDCHSE0 500 us): device stays in HS");
        long_reset_case(20000, 500, "20 ms reset");
        if (run_long) long_reset_case(50000, 500, "50 ms reset (TDRSTR root port)");
        tc_end();
    endtask

    task automatic tc13();
        int t_idle, d;
        tc_begin(13, "Reset while in HS: revert (TWTREV), sample (TWTRSTHS), chirp, HS again (7.1.7.5 step 3c)");
        ensure_hs();
        t_idle = host_end;
        host_reset(5700, 0, 50, 100, 0, 40, 4500);
        wait_us(20);
        check(rs_kseen, "the device must drive chirp K after the revert");
        check(ev_nf[E_HS] == 1 && ev_nr[E_HS] == 1, "hs_term_en must fall once (revert) and rise once (handshake)");
        d = ev_f[E_HS] - t_idle;
        info($sformatf("revert to FS terminations %0.3f us after the last bus activity (TWTREV 3.0 .. 3.125 ms)", us_of(d)));
        check(d >= us2clk(3000) && d <= us2clk(3125), "the revert must happen 3.000 .. 3.125 ms after the bus went idle (TWTREV)");
        check((ev_r[E_PU] - ev_f[E_HS]) <= 2 && (ev_f[E_HS] - ev_r[E_PU]) <= 2, "the pull-up must come on with the revert");
        d = ev_r[E_CK] - ev_f[E_HS];
        info($sformatf("chirp K starts %0.3f us after the revert (TWTRSTHS 100 .. 875 us)", us_of(d)));
        check(d >= us2clk(100) && d <= us2clk(875), "the line must be sampled 100 .. 875 us after the revert (TWTRSTHS)");
        d = rs_ke - t_idle;
        info($sformatf("chirp K ends %0.3f us after the start of the reset (TUCHEND <= 7.0 ms)", us_of(d)));
        check(d <= us2clk(7000), "chirp K must end <= 7.0 ms after the start of the reset (TUCHEND)");
        check(ev_nr[E_SU] == 0, "SE0 after the revert is a reset, not a suspend");
        check(hs_term_en === 1'b1 && phy_speed === HS, "the device must be back in HS after the second handshake");
        tc_end();
    endtask

    //==========================================================================================
    // C  suspend, resume, remote wakeup (7.1.7.6, 7.1.7.7)
    //==========================================================================================
    task automatic tc14();
        int t_next, t_last, d;
        tc_begin(14, "FS device: SOF every 1 ms keeps it awake, then suspend after > 3 ms idle (T2SUSP)");
        attach(FS);
        ev_clear();
        for (int k = 0; k < 5; k++) begin
            t_next = cyc + us2clk(1000);
            set_sof(k + 1);
            host_send(FS, 3, 1'b0, 1'b0);
            t_last = host_end;
            while (cyc < t_next) @(posedge clk);
        end
        check(ev_nr[E_SU] == 0 && suspended === 1'b0, "with a SOF every 1 ms (5 ms in total) the device must not suspend");
        for (int g = 0; g < us2clk(10500) && suspended !== 1'b1; g++) @(posedge clk);
        check(suspended === 1'b1, "the device must suspend when the bus stays idle");
        d = ev_r[E_SU] - t_last;
        info($sformatf("suspended %0.3f us after the last SOF (idle > 3.0 ms; fully suspended within T2SUSP = 10 ms)", us_of(d)));
        check(d >= us2clk(3000) && d <= us2clk(10000), "suspend must come after > 3.0 ms idle and within 10 ms (7.1.7.6, T2SUSP)");
        check(pu_en === 1'b1 && hs_term_en === 1'b0 && phy_speed === FS && ev_nf[E_PU] == 0, "suspended FS device: pull-up on, FS");
        tc_end();
    endtask

    task automatic tc15();
        int t_next;
        tc_begin(15, "HS device: SOF every 125 us (micro-frame) keeps it in HS");
        ensure_hs();
        ev_clear();
        for (int k = 0; k < 32; k++) begin
            t_next = cyc + us2clk(125);
            set_sof(k + 2);
            host_send(HS, 3, 1'b1, 1'b0);
            while (cyc < t_next) @(posedge clk);
        end
        check(ev_nf[E_HS] == 0 && hs_term_en === 1'b1 && phy_speed === HS && suspended === 1'b0, "with a SOF every 125 us (4 ms) the device must stay in HS (no revert)");
        check(ev_nr[E_SU] == 0, "no suspend");
        tc_end();
    endtask

    task automatic tc16();
        int t_idle, d;
        tc_begin(16, "HS device: bus idle > 3 ms: revert, sample, suspended (7.1.7.6)");
        ensure_hs();
        t_idle = host_end;
        for (int g = 0; g < us2clk(7000) && suspended !== 1'b1; g++) @(posedge clk);
        check(suspended === 1'b1, "the HS device must suspend when the bus stays idle");
        d = ev_f[E_HS] - t_idle;
        info($sformatf("revert to FS terminations %0.3f us after the last activity (TWTREV 3.0 .. 3.125 ms)", us_of(d)));
        check(d >= us2clk(3000) && d <= us2clk(3125), "revert 3.000 .. 3.125 ms after the bus went idle (TWTREV)");
        d = ev_r[E_SU] - ev_f[E_HS];
        info($sformatf("suspended %0.3f us after the revert (TWTRSTHS 100 .. 875 us)", us_of(d)));
        check(d >= us2clk(100) && d <= us2clk(875), "J must be sampled 100 .. 875 us after the revert (TWTRSTHS)");
        d = ev_r[E_SU] - t_idle;
        info($sformatf("suspended %0.3f us after the last activity (T2SUSP <= 10 ms)", us_of(d)));
        check(d <= us2clk(10000), "the device must be suspended within 10 ms of the bus going idle (T2SUSP)");
        check(pu_en === 1'b1 && hs_term_en === 1'b0 && phy_speed === FS, "suspended: pull-up on, FS terminations");
        check(ev_nr[E_RBR] == 0 && ev_nr[E_CK] == 0 && ev_nr[E_TV] == 0, "idle J after the revert is a suspend: no reset, no chirp, no TX");
        dev_susp_hs = 1'b1;
        dev_t_idle  = t_idle;
        dev_t_rev   = ev_f[E_HS];
        dev_t_susp  = ev_r[E_SU];
        tc_end();
    endtask

    // host resume of a suspended device: K for resume_ms, then the low-speed EOP.  was_hs = the device returns to HS.
    task automatic resume_case(input speed_t cap, input bit was_hs, input string tag);
        int t_k, t_se0, d;
        ev_clear();
        t_k = cyc;
        h_drive(kcd(cap));
        wait_us(20);
        check(ev_nf[E_SU] == 1 && suspended === 1'b0, {tag, ": suspended must fall when the resume K arrives"});
        d = ev_f[E_SU] - t_k;
        info($sformatf("%s: suspended fell %0.3f us after the start of the resume K (filter 2.5 us)", tag, us_of(d)));
        check(d <= us2clk(10), {tag, ": resume K must be recognised within 10 us"});
        wait_us(resume_ms * 1000 - 20);
        check(suspended === 1'b0 && hs_term_en === 1'b0 && pu_en === 1'b1, {tag, ": during the resume K the device is out of suspend, FS terminations, pull-up on"});
        t_se0 = cyc;
        host_resume_end();
        wait_us(20);
        d = was_hs ? (ev_r[E_HS] - t_se0) : 0;
        if (was_hs) begin
            info($sformatf("%s: HS terminations on %0.3f us after the K -> SE0 edge (<= 2 LS bit times = 1.333 us)", tag, us_of(d)));
            check(ev_nr[E_HS] == 1 && d <= 2 * bit_clks(LS), {tag, ": HS must be back within 2 low-speed bit times after the end of the resume (7.1.7.7)"});
            check(hs_term_en === 1'b1 && pu_en === 1'b0 && phy_speed === HS, {tag, ": back in HS"});
        end else begin
            check(ev_nr[E_HS] == 0 && hs_term_en === 1'b0 && pu_en === 1'b1 && phy_speed === cap, {tag, ": back in the FS / LS state with the pull-up on"});
            check(line_cd === jcd(cap), {tag, ": bus idle J after the resume"});
        end
        check(suspended === 1'b0 && ev_nr[E_SU] == 0, {tag, ": not suspended after the resume"});
    endtask

    task automatic tc17();
        tc_begin(17, "HS device: host resume (K, then low-speed EOP): back in HS within 2 LS bit times (7.1.7.7)");
        goto_hs_susp();
        resume_case(HS, 1'b1, "HS resume");
        // the data path must work again
        clear_stats();
        set_pkt_nak();
        build_syms(HS, 1'b0, 1'b0, 1'b0);
        sie_send(t_len);
        wait_clks(500);
        expect_run(0, HS, 1, "NAK after the resume");
        tc_end();
    endtask

    task automatic fsls_susp_resume(input speed_t cap);
        attach(cap);
        for (int g = 0; g < us2clk(5000) && suspended !== 1'b1; g++) @(posedge clk);
        check(suspended === 1'b1, {cap.name(), " device: must suspend after > 3 ms idle"});
        check(pu_en === 1'b1 && phy_speed === cap, {cap.name(), " device: suspended with the pull-up on"});
        resume_case(cap, 1'b0, {cap.name(), " resume"});
    endtask

    task automatic tc18();
        tc_begin(18, "FS device: suspend and host resume (7.1.7.6, 7.1.7.7)");
        fsls_susp_resume(FS);
        tc_end();
    endtask

    task automatic tc19();
        tc_begin(19, "LS device: suspend and host resume (LS polarity)");
        fsls_susp_resume(LS);
        tc_end();
    endtask

    task automatic tc20();
        int t_hub, d, len;
        tc_begin(20, "HS device: remote wakeup (TWTRSM, TDRSMUP, hub takes over within TURSM)");
        ensure_hs();
        ev_clear();
        wakeup_req <= 1'b1;
        wait_us(20);
        wakeup_req <= 1'b0;
        wait_us(5);
        check(ev_nr[E_RK] == 0 && ev_nr[E_TV] == 0, "wakeup_req while the device is not suspended must be ignored");
        goto_hs_susp();
        ev_clear();
        wakeup_req <= 1'b1;
        for (int g = 0; g < us2clk(9000) && resume_k_en !== 1'b1; g++) @(posedge clk);
        check(resume_k_en === 1'b1, "the device must drive resume K after wakeup_req");
        d = ev_r[E_RK] - dev_t_idle;
        info($sformatf("remote wakeup K starts %0.3f us after the last bus activity (suspend entry 3.0 ms + TWTRSM 5 ms)", us_of(d)));
        check(d >= us2clk(8000), "remote wakeup must wait 5 ms after the start of suspend (TWTRSM)");
        wait_clks(4);
        check(suspended === 1'b0, "suspended must fall when the device starts the wakeup");
        check(tx_valid === 1'b1 && dp === 1'b0 && dm === 1'b1, "resume K: D+ low, D- high driven by the device");
        wakeup_req <= 1'b0;
        wait_us(100);
        h_drive(kcd(FS));                                   // the hub reflects the K upstream within TURSM = 1 ms
        t_hub = cyc;
        for (int g = 0; g < us2clk(20000) && resume_k_en === 1'b1; g++) @(posedge clk);
        len = ev_f[E_RK] - ev_r[E_RK];
        info($sformatf("the device drove the wakeup K for %0.3f us (TDRSMUP 1 .. 15 ms)", us_of(len)));
        check(ev_nf[E_RK] == 1 && len >= us2clk(1000) && len <= us2clk(15000), "the wakeup K must last 1 .. 15 ms (TDRSMUP)");
        wait_clks(4);
        check(line_cd === kcd(FS), "the hub K must keep the bus in K after the device released it");
        while (cyc < t_hub + us2clk(resume_ms * 1000)) @(posedge clk);
        d = cyc;
        host_resume_end();
        wait_us(20);
        d = ev_r[E_HS] - d;
        info($sformatf("HS terminations on %0.3f us after the K -> SE0 edge (<= 1.333 us)", us_of(d)));
        check(ev_nr[E_HS] == 1 && d <= 2 * bit_clks(LS), "HS must be back within 2 LS bit times after the end of the resume");
        check(hs_term_en === 1'b1 && pu_en === 1'b0 && phy_speed === HS && suspended === 1'b0, "back in HS after the remote wakeup");
        clear_stats();
        set_pkt_nak();
        build_syms(HS, 1'b0, 1'b0, 1'b0);
        sie_send(t_len);
        wait_clks(500);
        expect_run(0, HS, 1, "NAK after the remote wakeup");
        tc_end();
    endtask

    task automatic tc21();
        int d;
        tc_begin(21, "Reset from suspend (7.1.7.5 step 3a): chirp handshake from the suspended state");
        goto_hs_susp();
        ev_clear();
        host_reset(2600, 0, 50, 100, 0, 40, 100);
        wait_us(20);
        check(rs_kseen, "SE0 >= 2.5 us in suspend is a reset: the device must chirp");
        d = rs_ks - rs_t0;
        info($sformatf("chirp K starts %0.3f us after the start of SE0", us_of(d)));
        check(d >= T_TFILT && d <= us2clk(3000), "chirp K must start 2.5 us .. 3.0 ms after the SE0");
        check(ev_nf[E_SU] == 1 && suspended === 1'b0, "suspended must fall at the reset");
        check(ev_nr[E_HS] == 1 && hs_term_en === 1'b1 && phy_speed === HS, "HS must be entered after the hub chirps");
        tc_end();
    endtask

    //==========================================================================================
    // D  packets
    //==========================================================================================
    // compare TX run k with the expected device packet (which = 1) or test packet (which = 0)
    task automatic expect_run(input int k, input speed_t spd, input int which, input string what);
        int rc;
        rc = cmp_run(k, spd, which);
        check(rc == -1, {what, ": ", cmp_txt(k, spd, which, rc)});
    endtask

    // compare RX packet idx with the bytes t_pk[0 .. t_len-1] that the host sent
    task automatic rx_expect(input int idx, input string tag);
        int n;
        n = t_len;
        check(rx_n > idx, {tag, ": the RX path delivered no packet"});
        if (rx_n > idx) begin
            check(rx_len[idx] == n, $sformatf("%s: RX length %0d byte(s), sent %0d", tag, rx_len[idx], n));
            for (int i = 0; i < n && i < RX_BYTES; i++)
                check(rx_b[idx][i] === t_pk[i], $sformatf("%s: RX byte %0d is %02h, sent %02h", tag, i, rx_b[idx][i], t_pk[i]));
        end
    endtask

    task automatic tc22();
        tc_begin(22, "HS TX: NAK, DATA0, SOF (40-bit EOP) and back-to-back packets, exact symbols (7.1.10, 7.1.13.2.2)");
        ensure_hs();
        set_pkt_nak();
        build_syms(HS, 1'b0, 1'b0, 1'b0);
        sie_send(t_len);
        wait_clks(600);
        check(run_cnt == 1, $sformatf("NAK: %0d TX runs, expected 1", run_cnt));
        expect_run(0, HS, 1, "NAK handshake (SYNC 32 + PID + EOP 8 symbols)");
        info($sformatf("NAK on the line: %0d symbols = %0d bit times", pk_n, r_len[0]));
        set_pkt_data();
        build_syms(HS, 1'b0, 1'b0, 1'b0);
        sie_send(t_len);
        wait_clks(700);
        check(run_cnt == 2, $sformatf("DATA0: %0d TX runs, expected 2", run_cnt));
        expect_run(1, HS, 1, "DATA0 packet with bit stuffing");
        sof_packet <= 1'b1;
        set_sof(5);
        build_syms(HS, 1'b0, 1'b1, 1'b0);
        sie_send(t_len);
        wait_clks(900);
        sof_packet <= 1'b0;
        check(run_cnt == 3, $sformatf("SOF: %0d TX runs, expected 3", run_cnt));
        expect_run(2, HS, 1, "SOF packet (EOP of 40 bit times)");
        info($sformatf("SOF on the line: %0d symbols, EOP 40 bit times (7.1.13.2.2)", pk_n));
        set_pkt_nak();
        build_syms(HS, 1'b0, 1'b0, 1'b0);
        sie_send(t_len);
        sie_send(t_len);
        wait_clks(1200);
        check(run_cnt == 5, $sformatf("two queued NAKs: %0d TX runs, expected 5 in total", run_cnt));
        expect_run(3, HS, 1, "first of two back-to-back NAKs");
        expect_run(4, HS, 1, "second of two back-to-back NAKs");
        if (run_cnt >= 5) info($sformatf("idle time between the two back-to-back NAKs: %0d bit times (the protocol layer has to keep 88 bit times, 7.1.18.2)", r_start[4] - (r_start[3] + r_len[3])));
        check(taken == 11, $sformatf("SIE bytes taken: %0d, expected 11 (sie_valid / sie_ready handshake)", taken));
        check(hs_line_err == 0, "HS line was neither J nor K while tx_valid");
        check(run_ovf == 0, "TX run buffer overflow");
        tc_end();
    endtask

    task automatic tc23();
        tc_begin(23, "HS RX: token, DATA with bit stuffing, handshake, zero length data, SOF");
        ensure_hs();
        rx_cap_en = 1'b1;
        set_token(0, 0);
        host_send(HS, 3, 1'b0, 1'b0);
        wait_clks(600);
        rx_expect(0, "IN token 69 00 10");
        t_pk[0] = 8'h4B; t_pk[1] = 8'h01; t_pk[2] = 8'hFF; t_pk[3] = 8'hFF; t_pk[4] = 8'h7F;
        t_pk[5] = 8'h80; t_pk[6] = 8'h55; t_pk[7] = 8'hAA; t_pk[8] = 8'h12; t_pk[9] = 8'h34;
        host_send(HS, 10, 1'b0, 1'b0);
        wait_clks(800);
        rx_expect(1, "DATA1 10 bytes (FF FF: bit stuffing removed)");
        t_pk[0] = 8'hD2;
        host_send(HS, 1, 1'b0, 1'b0);
        wait_clks(600);
        rx_expect(2, "ACK handshake");
        t_pk[0] = 8'hC3; t_pk[1] = 8'h00; t_pk[2] = 8'h00;
        host_send(HS, 3, 1'b0, 1'b0);
        wait_clks(600);
        rx_expect(3, "zero length DATA0");
        set_sof(16'h2AB);
        host_send(HS, 3, 1'b1, 1'b0);
        wait_clks(900);
        rx_expect(4, "SOF with 40-bit EOP");
        rx_diag("HS RX");
        check(rx_err_cnt == 0, $sformatf("RxError seen %0d times for good packets", rx_err_cnt));
        check(rx_n == 5, $sformatf("RX path delivered %0d packets, host sent 5", rx_n));
        rx_cap_en = 1'b0;
        tc_end();
    endtask

    // In HS a bit stuff violation (seven 1s in a row = 8 identical NRZI symbols) is the same pattern as the packet EOP
    // (7.1.13.2.2: NRZI 01111111, a bit stuff violation on purpose), so the receiver cannot tell the two apart: it
    // closes the packet there, reports no error (the SIE / protocol layer finds the short packet with its CRC and length
    // check) and ignores the rest of the line until the bus is idle.  This is the documented behaviour of usb2_rx_ctrl and
    // usb2_rx_sync_eop_detector.  FS / LS are different: there the violation is flagged (rx_stuff_err, RxError).
    task automatic tc24();
        int n0;
        tc_begin(24, "HS RX: a bit stuff violation ends the packet like an EOP (no error), the next good packet is received");
        ensure_hs();
        rx_cap_en = 1'b1;
        t_pk[0] = 8'hC3; t_pk[1] = 8'hFF; t_pk[2] = 8'hFF; t_pk[3] = 8'hFF;
        host_send(HS, 4, 1'b0, 1'b1);                    // no stuffing: 26 identical symbols in a row, then 8 of the other level
        wait_clks(900);
        rx_diag("HS stuff violation");
        info($sformatf("violation packet: %0d packet(s) delivered to the SIE, RxError seen %0d times, rx_stuff_err %0d times", rx_n, rx_err_cnt, rx_stuff_cnt));
        check(dbg_act_rise == 1, $sformatf("RxActive rose %0d times for one packet with a stuff violation, expected 1 (the tail must not start a second packet)", dbg_act_rise));
        check(rx_err_cnt == 0,   "RxError must stay low: in HS the stuff violation is the EOP, not an error");
        check(rx_stuff_cnt == 0, "rx_stuff_err must stay low in HS (the violation is the EOP)");
        n0 = rx_n;
        set_token(3, 5);
        host_send(HS, 3, 1'b0, 1'b0);
        wait_clks(800);
        check(rx_n > n0, "the RX path must receive a good packet after the violation");
        if (rx_n > n0) rx_expect(rx_n - 1, "token after the stuff violation");
        rx_cap_en = 1'b0;
        tc_end();
    endtask

    task automatic tc25();
        tc_begin(25, "FS TX: NAK and DATA0, exact symbols, 83.33 ns bit time, EOP SE0 SE0 J");
        attach(FS);
        set_pkt_nak();
        build_syms(FS, 1'b0, 1'b0, 1'b0);
        sie_send(t_len);
        wait_clks(2500);
        check(run_cnt == 1, $sformatf("NAK: %0d TX runs, expected 1", run_cnt));
        expect_run(0, FS, 1, "FS NAK handshake");
        info($sformatf("FS NAK: %0d symbols x %0d clk = %0d clk (%0.1f ns)", pk_n, bit_clks(FS), r_len[0], 1000.0 * us_of(r_len[0])));
        set_pkt_data();
        build_syms(FS, 1'b0, 1'b0, 1'b0);
        sie_send(t_len);
        wait_clks(6000);
        check(run_cnt == 2, $sformatf("DATA0: %0d TX runs, expected 2", run_cnt));
        expect_run(1, FS, 1, "FS DATA0 packet");
        check(taken == 6, $sformatf("SIE bytes taken: %0d, expected 6", taken));
        check(line_cd === jcd(FS), "bus idle J after the packet (EOP ends with J)");
        tc_end();
    endtask

    task automatic tc26();
        tc_begin(26, "FS RX: token and DATA");
        attach(FS);
        rx_cap_en = 1'b1;
        set_token(0, 0);
        host_send(FS, 3, 1'b0, 1'b0);
        wait_clks(2500);
        rx_expect(0, "FS IN token");
        t_pk[0] = 8'h4B; t_pk[1] = 8'h01; t_pk[2] = 8'hFF; t_pk[3] = 8'hFF; t_pk[4] = 8'h7F;
        t_pk[5] = 8'h80; t_pk[6] = 8'h55; t_pk[7] = 8'hAA; t_pk[8] = 8'h12; t_pk[9] = 8'h34;
        host_send(FS, 10, 1'b0, 1'b0);
        wait_clks(3000);
        rx_expect(1, "FS DATA1 10 bytes");
        rx_diag("FS RX");
        check(rx_err_cnt == 0, $sformatf("RxError seen %0d times for good packets", rx_err_cnt));
        rx_cap_en = 1'b0;
        tc_end();
    endtask

    task automatic tc27();
        tc_begin(27, "LS TX and RX: LS polarity, 666.7 ns bit time");
        attach(LS);
        set_pkt_nak();
        build_syms(LS, 1'b0, 1'b0, 1'b0);
        sie_send(t_len);
        wait_clks(9000);
        check(run_cnt == 1, $sformatf("NAK: %0d TX runs, expected 1", run_cnt));
        expect_run(0, LS, 1, "LS NAK handshake");
        info($sformatf("LS NAK: %0d symbols x %0d clk = %0d clk (%0.1f ns)", pk_n, bit_clks(LS), r_len[0], 1000.0 * us_of(r_len[0])));
        check(line_cd === jcd(LS), "bus idle J (D- high) after the packet");
        rx_cap_en = 1'b1;
        set_token(0, 0);
        host_send(LS, 3, 1'b0, 1'b0);
        wait_clks(6000);
        rx_expect(0, "LS IN token");
        rx_diag("LS RX");
        rx_cap_en = 1'b0;
        tc_end();
    endtask

    //==========================================================================================
    // E  HS device test modes (7.1.20)
    //==========================================================================================
    task automatic tc28();
        int sels [0:3];
        tc_begin(28, "test_sel = 0, 5, 6, 7: normal operation");
        ensure_hs();
        sels[0] = 0; sels[1] = 5; sels[2] = 6; sels[3] = 7;
        for (int k = 0; k < 4; k++) begin
            clear_stats();
            test_sel <= sels[k][2:0];
            wait_clks(40);
            set_pkt_nak();
            build_syms(HS, 1'b0, 1'b0, 1'b0);
            sie_send(t_len);
            wait_clks(500);
            expect_run(0, HS, 1, $sformatf("test_sel = %0d: NAK handshake", sels[k]));
            set_pkt_data();
            build_syms(HS, 1'b0, 1'b0, 1'b0);
            sie_send(t_len);
            wait_clks(600);
            check(run_cnt == 2, $sformatf("test_sel = %0d: %0d TX runs, expected 2", sels[k], run_cnt));
            expect_run(1, HS, 1, $sformatf("test_sel = %0d: DATA0 packet", sels[k]));
            check(taken == 6, $sformatf("test_sel = %0d: SIE bytes taken %0d, expected 6", sels[k], taken));
            check(hs_line_err == 0, $sformatf("test_sel = %0d: HS line was neither J nor K", sels[k]));
            wait_tx_idle();
        end
        test_sel <= 3'd0;
        tc_end();
    endtask

    task automatic level_case(input logic [2:0] sel, input string tag);
        bit got;
        int t0;
        ensure_hs();
        lvl_dp     = (sel == 3'd1);                // Test_J: D+ high, Test_K: D- high
        ls_exp     = (sel == 3'd1) ? 2'b10 : 2'b01;
        rdy_chk_en = 1'b1;
        t0 = cyc;
        test_sel <= sel;
        wait_tx_start(60, got);
        check(got, {tag, ": the line must be driven within 60 clk of test_sel"});
        info($sformatf("%s: forced level started %0d clk after test_sel", tag, cyc - t0));
        wait_clks(40);
        lvl_en = 1'b1;
        ls_en  = 1'b1;
        wait_clks(2000);
        set_pkt_data();
        sie_send(t_len);                            // the SIE tries to send during the test mode
        wait_clks(600);
        lvl_en = 1'b0;
        ls_en  = 1'b0;
        check(lvl_err == 0,  {tag, ": the level must be steady (tx_valid, dp, dm)"});
        check(lvl_n >= 2000, {tag, ": the level checker did not run"});
        if (CHECK_LINESTATE) begin
            check(ls_n >= 100, {tag, ": the LineState checker did not run"});
            check(ls_err == 0, {tag, ": RX LineState is not the forced level (path analog pins -> CDR -> RX top)"});
        end
        check(rdy_viol == 0, {tag, ": sie_ready seen high in the test mode"});
        check(taken == 0,    {tag, ": a SIE byte was taken in the test mode"});
        check(run_cnt == 0,  {tag, ": tx_valid fell during the test mode"});
        check(hs_line_err == 0, {tag, ": HS line was neither J nor K"});
        // leaving: the protocol layer keeps test_sel until the next reset (9.4.9); a reset must end the mode
        sie_flush();
        rdy_chk_en = 1'b0;
        rst_n <= 1'b0;
        wait_clks(8);
        rst_n <= 1'b1;
        idle_en = 1'b1;
        wait_us(20);
        idle_en = 1'b0;
        check(idle_viol == 0, {tag, ": tx_valid high after the reset although test_sel is still set"});
        check(hs_term_en === 1'b0 && pu_en === 1'b1 && phy_speed === FS, {tag, ": after the reset the device must be back in FS (attach state)"});
        test_sel <= 3'd0;
        wait_clks(10);
    endtask

    task automatic tc29();
        tc_begin(29, "Test_J and Test_K: steady level, SIE cut off, reset leaves the mode");
        level_case(3'd1, "Test_J");
        level_case(3'd2, "Test_K");
        tc_end();
    endtask

    task automatic tc30();
        int g, gmin, gmax;
        tc_begin(30, "Test_Packet: 4 packets equal to the spec table, gap 88 bit times .. 125 us (7.1.20, 7.1.18.2)");
        ensure_hs();
        sof_packet <= 1'b1;                        // must not change the EOP of the test packet
        rdy_chk_en = 1'b1;
        rx_cap_en  = 1'b1;
        test_sel  <= 3'd4;
        wait_clks(150);
        set_pkt_data();
        sie_send(t_len);                           // the SIE offers a packet during the mode
        wait_clks(3300);
        check(run_cnt >= 4, $sformatf("only %0d test packets captured, expected at least 4", run_cnt));
        for (int k = 0; k < 4 && k < run_cnt; k++)
            expect_run(k, HS, 0, $sformatf("test packet %0d against the spec table (522 symbols)", k));
        gmin = 8 * TP_GAP_BYTES;
        gmax = 8 * TP_GAP_BYTES + 12;
        for (int k = 1; k < 4 && k < run_cnt; k++) begin
            g = r_start[k] - (r_start[k-1] + r_len[k-1]);
            check(g >= gmin && g <= gmax, $sformatf("gap %0d bit times is not in the design range %0d .. %0d", g, gmin, gmax));
            check(g >= 88 && g <= us2clk(125), $sformatf("gap %0d bit times is not in the spec range 88 bit times .. 125 us (7.1.18.2 / 7.1.20)", g));
            if (k == 1) info($sformatf("gap between test packets = %0d bit times = %0.1f ns", g, 1000.0 * us_of(g)));
        end
        check(n_bad(HS, 1'b1, 1'b0) == 0, "a run is not a whole test packet");
        check(rdy_viol == 0, "sie_ready seen high in Test_Packet");
        check(taken == 0, "a SIE byte was taken in Test_Packet");
        check(hs_line_err == 0, "HS line was neither J nor K");
        check(run_ovf == 0, "TX run buffer overflow");
        info($sformatf("the RX path delivered %0d packet(s) while the PHY was sending (its own packets on the line); the protocol layer has to ignore them", rx_n));
        sie_flush();
        rdy_chk_en = 1'b0;
        rx_cap_en  = 1'b0;
        test_sel  <= 3'd0;
        sof_packet <= 1'b0;
        wait_clks(3000);
        wait_tx_idle();
        idle_en = 1'b1;
        wait_clks(800);
        idle_en = 1'b0;
        check(idle_viol == 0, "the line must be idle after test_sel = 0");
        tc_end();
    endtask

    task automatic tc31();
        int lat, lat_min, lat_max, ntok_rx, k, n_before;
        byte unsigned tok [0:5][0:2];
        int host_end_q [0:5];
        tc_begin(31, "Test_SE0_NAK: every IN token answered with NAK, device stays in HS during a > 3 ms idle time");
        ensure_hs();
        test_sel  <= 3'd3;
        rx_cap_en = 1'b1;
        proto_en  = 1'b1;
        rbr_en    = 1'b1;
        set_pkt_nak();
        build_syms(HS, 1'b0, 1'b0, 1'b0);          // expected NAK on the line
        wait_clks(40);
        for (int i = 0; i < 6; i++) begin
            set_token(tok_addr(i), tok_ep(i));
            for (int j = 0; j < 3; j++) tok[i][j] = t_pk[j];
            host_send(HS, 3, 1'b0, 1'b0);
            host_end_q[i] = host_end;
            wait_clks(500);
        end
        rx_diag("Test_SE0_NAK");
        check(nak_cnt == 6, $sformatf("the protocol-layer stand-in saw %0d of 6 IN tokens", nak_cnt));
        check(run_cnt == 6, $sformatf("%0d TX runs for 6 tokens", run_cnt));
        lat_min = 1000000;
        lat_max = 0;
        for (int i = 0; i < 6 && i < run_cnt; i++) begin
            expect_run(i, HS, 1, $sformatf("response %0d is a NAK handshake", i));
            lat = r_start[i] - host_end_q[i];
            if (lat < lat_min) lat_min = lat;
            if (lat > lat_max) lat_max = lat;
            check(lat <= MAX_RESP_BT, $sformatf("NAK %0d starts %0d bit times after the token, limit %0d (7.1.18.2)", i, lat, MAX_RESP_BT));
        end
        info($sformatf("NAK response time after the end of the token: %0d .. %0d bit times (at the pins, includes CDR and RX latency)", lat_min, lat_max));
        k = 0;
        ntok_rx = 0;
        for (int i = 0; i < rx_n && i < MAX_RXP; i++) begin
            if (rx_len[i] == 3 && rx_b[i][0] == 8'h69) begin
                if (k < 6)
                    check(rx_b[i][0] == tok[k][0] && rx_b[i][1] == tok[k][1] && rx_b[i][2] == tok[k][2],
                          $sformatf("RX token %0d is %02h %02h %02h, sent %02h %02h %02h", k, rx_b[i][0], rx_b[i][1], rx_b[i][2], tok[k][0], tok[k][1], tok[k][2]));
                k = k + 1;
                ntok_rx = ntok_rx + 1;
            end
        end
        check(ntok_rx == 6, $sformatf("the RX path delivered %0d of 6 tokens", ntok_rx));
        check(rx_err_cnt == 0, $sformatf("RxError seen %0d times", rx_err_cnt));
        check(hs_line_err == 0, "HS line was neither J nor K");
        // the device stays in HS receive mode: a bus idle time of more than 3 ms must not suspend it (test mode)
        idle_en = 1'b1;
        wait_us(3300);
        idle_en = 1'b0;
        check(idle_viol == 0, "tx_valid high during the idle time");
        check(rbr_viol == 0, "rx_bus_reset seen in HS during the idle time");
        check(ev_nf[E_HS] == 0 && hs_term_en === 1'b1 && suspended === 1'b0, "the device left HS or suspended during the idle time in Test_SE0_NAK (susp_inhibit)");
        n_before = run_cnt;
        set_token(tok_addr(0), tok_ep(0));
        host_send(HS, 3, 1'b0, 1'b0);
        wait_clks(500);
        check(run_cnt == n_before + 1, "no NAK for the IN token after the long idle time");
        if (run_cnt == n_before + 1) expect_run(n_before, HS, 1, "NAK after the long idle time");
        proto_en = 1'b0;
        rx_cap_en = 1'b0;
        rbr_en = 1'b0;
        test_sel <= 3'd0;
        wait_clks(100);
        tc_end();
    endtask

    task automatic tc32();
        speed_t cap;
        int ms [0:2];
        tc_begin(32, "FS and LS ignore test_sel (HS only, 7.1.20)");
        ms[0] = 1; ms[1] = 2; ms[2] = 4;
        for (int k = 0; k < 2; k++) begin
            cap = (k == 0) ? FS : LS;
            attach(cap);
            for (int m = 0; m < 3; m++) begin
                idle_viol = 0;
                test_sel <= ms[m][2:0];
                idle_en = 1'b1;
                wait_clks(600);
                idle_en = 1'b0;
                check(idle_viol == 0, $sformatf("%s device: test_sel = %0d drove the line", cap.name(), ms[m]));
            end
            test_sel <= 3'd0;
            wait_clks(10);
        end
        tc_end();
    endtask

    // mode request around a SIE packet that is just starting, every offset and every phase of the SIE clock
    task automatic scan_mode_request(input logic [2:0] mode);
        int trials, c_whole, c_before, bad_taken, bad_runs, bad_cnt, bad_lvl;
        trials = 0; c_whole = 0; c_before = 0; bad_taken = 0; bad_runs = 0; bad_cnt = 0; bad_lvl = 0;
        set_pkt_data();
        build_syms(HS, 1'b0, 1'b0, 1'b0);
        for (int ph = 0; ph < 8; ph++)
            for (int off = 0; off < 48; off++) begin
                clear_stats();
                sync_phase(ph);
                sie_send(5);
                wait_clks(off);
                test_sel <= mode;
                wait_clks((mode == 3'd4) ? 1100 : 450);
                trials = trials + 1;
                if (taken == 5) c_whole  = c_whole + 1;
                if (taken == 0) c_before = c_before + 1;
                if (taken != 0 && taken != 5) begin
                    bad_taken = bad_taken + 1;
                    if (bad_taken <= 5) $display("[TC%02d]   mode %0d: SIE packet cut (taken %0d of 5) at phase %0d offset %0d", cur_tc, mode, taken, ph, off);
                end
                if (n_bad(HS, (mode == 3'd4), 1'b1) != 0) begin
                    bad_runs = bad_runs + 1;
                    if (bad_runs <= 5) $display("[TC%02d]   mode %0d: damaged run at phase %0d offset %0d", cur_tc, mode, ph, off);
                end
                if (n_pk(HS) != ((taken == 5) ? 1 : 0)) bad_cnt = bad_cnt + 1;
                if (mode == 3'd4) begin
                    if (n_tp(HS) < 1) bad_cnt = bad_cnt + 1;
                end else begin
                    lvl_dp  = (mode == 3'd1);
                    lvl_err = 0;
                    lvl_n   = 0;
                    lvl_en  = 1'b1;
                    wait_clks(40);
                    lvl_en  = 1'b0;
                    if (lvl_err != 0 || lvl_n < 40) bad_lvl = bad_lvl + 1;
                end
                sie_flush();                          // a SIE packet that was never taken is dropped
                test_sel <= 3'd0;
                wait_clks((mode == 3'd4) ? 3000 : 100);
                wait_tx_idle();
            end
        check(bad_taken == 0, $sformatf("mode %0d: %0d trials with a cut SIE packet", mode, bad_taken));
        check(bad_runs  == 0, $sformatf("mode %0d: %0d trials with a damaged run", mode, bad_runs));
        check(bad_cnt   == 0, $sformatf("mode %0d: %0d trials with a wrong run count / test packet missing", mode, bad_cnt));
        check(bad_lvl   == 0, $sformatf("mode %0d: %0d trials without the forced level", mode, bad_lvl));
        check(c_whole  > 0,   $sformatf("mode %0d: the scan never met a SIE packet that was already started", mode));
        check(c_before > 0,   $sformatf("mode %0d: the scan never met a request before the SIE packet started", mode));
        info($sformatf("mode %0d: %0d trials, SIE packet sent whole in %0d, not started in %0d", mode, trials, c_whole, c_before));
    endtask

    task automatic tc33();
        tc_begin(33, "Test mode request around the start of a SIE packet (every phase of the SIE clock): the packet is never cut");
        ensure_hs();
        scan_mode_request(3'd1);
        scan_mode_request(3'd2);
        scan_mode_request(3'd4);
        tc_end();
    endtask

    task automatic tc34();
        tc_begin(34, "SIE-facing status changes only in a sie_clk_en cycle (monitor ran during all test cases)");
        info($sformatf("%0d changes of phy_speed / suspended / rx_bus_reset observed, %0d outside a sie_clk_en cycle", al_n, al_viol));
        check(al_viol == 0, $sformatf("%0d changes of phy_speed / suspended / rx_bus_reset happened outside a sie_clk_en cycle", al_viol));
        if (sel_tc == 0) check(al_n >= 20, "the monitor saw too few changes (test case sequence did not run)");
        tc_end();
    endtask

    //==========================================================================================
    // main
    //==========================================================================================
    task automatic summary();
        int np, nf, ns, nn;
        np = 0; nf = 0; ns = 0; nn = 0;
        $display("");
        $display("================================================================================");
        $display("SUMMARY  (CDR dependent: TC23 TC24 TC26 TC27, LineState part of TC29, TC31)");
        $display("================================================================================");
        for (int i = 1; i <= NTC; i++) begin
            case (tc_st[i])
                1: begin $display("TC%02d  PASS     %3d checks   %s", i, tc_chk[i], tc_ttl[i]); np = np + 1; end
                2: begin $display("TC%02d  FAIL     %3d checks   %s   (%0d failed)", i, tc_chk[i], tc_ttl[i], tc_err[i]); nf = nf + 1; end
                3: begin $display("TC%02d  SKIPPED            %s", i, tc_ttl[i]); ns = ns + 1; end
                default: nn = nn + 1;
            endcase
        end
        $display("");
        $display("test cases: %0d passed, %0d failed, %0d skipped, %0d not run", np, nf, ns, nn);
        $display("checks: %0d   errors: %0d   simulated: %0d clk = %0.3f ms", n_checks, n_err, cyc, us_now() / 1000.0);
        if (n_err == 0) $display("TEST PASSED");
        else            $display("TEST FAILED (%0d errors)", n_err);
    endtask

    initial begin
        n_checks = 0; n_err = 0; cur_tc = 0; sel_tc = 0; resume_ms = RESUME_MS_DEF;
        for (int i = 1; i <= NTC; i++) begin
            tc_st[i] = 0; tc_chk[i] = 0; tc_err[i] = 0; tc_ttl[i] = "";
        end
        if (!$value$plusargs("TC=%d", sel_tc)) sel_tc = 0;
        if (!$value$plusargs("RESUME_MS=%d", resume_ms)) resume_ms = RESUME_MS_DEF;
        run_long = $test$plusargs("LONG");
        skip_rx  = $test$plusargs("SKIP_RX");

        rst_n = 1'b0; usb_speed = HS; connect_en = 1'b0; wakeup_req = 1'b0; test_sel = 3'd0; sof_packet = 1'b0;
        sie_data = 8'h00; sie_valid = 1'b0; sie_sop = 1'b0; sie_eop = 1'b0;
        hdrv = 1'b0; hdp = 1'b0; hdm = 1'b0; host_end = 0;
        t_len = 0; pk_n = 0; hst_n = 0; tp_n = 0; dev_susp_hs = 1'b0; dev_t_idle = 0; dev_t_rev = 0; dev_t_susp = 0;
        for (int i = 0; i < MAX_B; i++) t_pk[i] = 8'h00;

        build_tp();
        check(tp_n == TP_SYMS, $sformatf("testbench: the expected test packet has %0d symbols, not %0d", tp_n, TP_SYMS));
        check(crc5_11(11'h000) == 5'h02, "testbench: CRC5 of address 0 endpoint 0 is not 0x02");
        check(crc5_11(11'h001) == 5'h1D, "testbench: CRC5 of address 1 endpoint 0 is not 0x1D");

        $display("");
        $display("USB 2.0 PHY top-level testbench: clk = %0d Hz, resume K = %0d ms%s%s", CLK_HZ, resume_ms,
                 (sel_tc != 0) ? $sformatf(", only TC%02d", sel_tc) : "", run_long ? ", +LONG" : "");
        wait_clks(20);

        if (run_tc(1))  tc01();
        if (run_tc(2))  tc02();
        if (run_tc(3))  tc03();
        if (run_tc(4))  tc04();
        if (run_tc(5))  tc05();
        if (run_tc(6))  tc06();
        if (run_tc(7))  tc07();
        if (run_tc(8))  tc08();
        if (run_tc(9))  tc09();
        if (run_tc(10)) tc10();
        if (run_tc(11)) tc11();
        if (run_tc(12)) tc12();
        if (run_tc(13)) tc13();
        if (run_tc(14)) tc14();
        if (run_tc(15)) tc15();
        if (run_tc(16)) tc16();
        if (run_tc(17)) tc17();
        if (run_tc(18)) tc18();
        if (run_tc(19)) tc19();
        if (run_tc(20)) tc20();
        if (run_tc(21)) tc21();
        if (run_tc(22)) tc22();
        if (run_tc(23)) begin if (skip_rx) tc_skip(23, "HS RX packets", "+SKIP_RX"); else tc23(); end
        if (run_tc(24)) begin if (skip_rx) tc_skip(24, "HS RX bit stuff violation", "+SKIP_RX"); else tc24(); end
        if (run_tc(25)) tc25();
        if (run_tc(26)) begin if (skip_rx) tc_skip(26, "FS RX packets", "+SKIP_RX"); else tc26(); end
        if (run_tc(27)) tc27();
        if (run_tc(28)) tc28();
        if (run_tc(29)) tc29();
        if (run_tc(30)) tc30();
        if (run_tc(31)) begin if (skip_rx) tc_skip(31, "Test_SE0_NAK", "+SKIP_RX"); else tc31(); end
        if (run_tc(32)) tc32();
        if (run_tc(33)) tc33();
        if (run_tc(34)) tc34();

        summary();
        $finish;
    end

    // watchdog
    always @(posedge clk) begin
        if (cyc > 1_000_000_000) begin
            $display("TEST FAILED: watchdog (the testbench ran for more than 1e9 clk)");
            $finish;
        end
    end

    initial begin
        $shm_open("wave.shm");
        $shm_probe("ACTMF");
    end
endmodule

