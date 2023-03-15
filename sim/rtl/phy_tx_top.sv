// file: phy_tx_top.sv
//
//  SIE -> [test mux] -> PISO -> BIT STUFFER -> NRZI -> line-state conv -+
//             ^         ^  |                    |        |                 +-> MUX -> [test force] -> pads
//             |         |  +- sop/last tags ----+--------+--- eop_start
//   test_pkt_gen -------+--------------- eop_done ---- EOP GEN ----------+
//
//  Control summary
//   * One bit_tick for everything.  Every stage moves only on bit_tick.
//   * serial_sop / serial_last travel with the bit through stuffer and NRZI
//     (the 'last' tag moves onto a trailing stuffed bit if one is needed).
//   * eop_start = nrzi_valid & nrzi_last : the last data symbol is on the
//     line now; the EOP generator takes over on the very next bit_tick.
//   * While EOP runs, the PISO sits in HOLD (so stuffer/NRZI see no bits);
//     eop_done releases it.  The next packet may start any time after that.
//   * SYNC + DATA + (stuff) + EOP are therefore back-to-back symbols,
//     one per bit time, with no idle symbol inside a packet.
//   * TX underrun (USB 2.0 8.6.4), FS/LS: the SIE has no next byte at a byte
//     boundary and the current byte had no sie_eop.  The PISO then sends
//     ABORT_ONES NRZ '1's with serial_nostuff = 1 (the stuffer inserts no '0'),
//     i.e. a bit-stuff violation, followed by the normal EOP.  The protocol
//     layer aborts a packet it cannot reproduce by simply stopping sie_valid
//     without sie_eop.  HS: unchanged (normal EOP); the protocol layer
//     complements the CRC16.
//
//  CHIRP K / RESUME K (new, USB 2.0 7.1.7.5 and 7.1.7.7)
//   Time references: how long K is driven (chirp K >= 1.0 ms TUCH, ends <= 7.0 ms after T0 TUCHEND; remote wakeup K 1 .. 15 ms
//   TDRSMUP, all Table 7-14) is decided by usb2_phy_spd_ctrl, this module only forces the level while force_k = 1.
//   force_k = 1 (from usb2_phy_spd_ctrl: chirp_k_en | resume_k_en) puts the K level on dp / dm with tx_valid = 1, in any
//   speed (FS / HS: dp = 0, dm = 1; LS: dp = 1, dm = 0), cuts the SIE off like Test_J / Test_K and keeps sie_ready at 0.
//   force_k = 0: no change at all.  The speed control only sets it while the PHY runs FS (chirp / resume), so the
//   TX path is idle then; the analog side uses chirp_k_en / resume_k_en to pick the driver (HS current / FS driver).
//
//  No holding register: the SIE drives the PISO directly (clk = 480 MHz,
//  SIE runs on clk/8 = 60 MHz).
//   * piso_pop is a 1-clk strobe on the 480 MHz clock.  The SIE only looks
//     at sie_ready on its own (60 MHz) edge, so sie_ready is stretched
//     until that edge: sie_ready = piso_pop | sie_ready_hold.
//   * sie_clk_en = 1 in the 480 MHz cycle that ends with the rising edge of
//     the divided SIE clock (see usb_sie_clk_gen).
//   * SIE rule: keep sie_valid/sie_data/sie_sop/sie_eop stable until
//     sie_ready is seen high at a 60 MHz edge; then present the next byte.
//     sie_valid must not depend combinationally on sie_ready.
//     HS needs a new byte every 60 MHz cycle (8 bit times).
//
//  HS DEVICE TEST MODES (new, USB 2.0 section 7.1.20; selector of SetFeature(TEST_MODE), 9.4.9)
//   test_sel   mode              what this module does
//     0        off               nothing: the module behaves exactly as without test modes
//     1        Test_J            D+ high / D- low driven continuously (HS J), drivers on
//     2        Test_K            D+ low / D- high driven continuously (HS K), drivers on
//     3        Test_SE0_NAK      nothing here: normal TX/RX.  The protocol layer must answer
//                                every IN token with NAK
//     4        Test_Packet       usb2_test_pkt_gen sends the test packet (PID, 53 bytes, CRC16) again and
//                                again through the normal SYNC / stuffing / NRZI / EOP path
//     5..7     Test_Force_Enable (hubs only) and reserved: treated as off
//   * Only in HS (usb_speed = HS).  In FS / LS test_sel is ignored.
//   * Time references, 7.1.20: the transition into the mode must complete within 3 ms after the status stage of
//     SetFeature(TEST_MODE); the only way out is a power cycle (upstream port).  Test_Packet: gap between packets
//     >= 88 bit times (7.1.18.2) and <= 125 us.
//   * A new test_sel value is taken over only while the TX path is idle (no packet, no EOP,
//     no test packet on the way), so a packet is never cut.  The protocol layer sets test_sel
//     after the status stage of SetFeature(TEST_MODE) and keeps it until the next reset.
//   * Test_J / Test_K: the SIE is cut off (sie_valid is not seen by the PISO) and sie_ready
//     stays 0.  Test_Packet: the SIE is replaced by the generator and sie_ready stays 0.
//   * test_sel = 0 gives the old behaviour.  All other ports are unchanged.
module phy_tx_top
#(
    parameter int WIDTH        = 8,
    parameter int CLK_HZ       = 480_000_000,
    parameter int TP_GAP_BYTES = 11     // Test_Packet: idle SIE clocks between packets (1 SIE clock = 8 HS bit times, about 8 x this + 6 on the line)
)(
    input  logic             clk,
    input  logic             rst_n,
    input  logic             sie_clk_en,     // 1 clk before each rising edge of the clk/8 SIE clock

    input  speed_t           usb_speed,      // keep static while tx is busy
    input  logic             sof_packet,     // HS: use 40-bit SOF EOP

    // SIE interface
    input  logic [WIDTH-1:0] sie_data,
    input  logic             sie_valid,
    input  logic             sie_sop,
    input  logic             sie_eop,
    output logic             sie_ready,

    // USB pads
    output logic             dp,
    output logic             dm,
    output logic             tx_valid,

    // HS device test modes (new): USB 2.0 TEST_MODE selector, 0 = off
    input  logic [2:0]       test_sel,

    // chirp K / resume K from the speed control (new): K level on the line, 0 = no change
    input  logic             force_k
);
    localparam logic [2:0] TM_OFF = 3'd0;
    localparam logic [2:0] TM_J   = 3'd1;
    localparam logic [2:0] TM_K   = 3'd2;
    localparam logic [2:0] TM_PKT = 3'd4;    // 3 = Test_SE0_NAK needs no logic here

    logic bit_tick;
    logic             tx_busy;
    logic             tx_underrun;
    logic             piso_pop;
    logic             sie_ready_hold;
    logic             sie_ready_i;
    logic serial_out, serial_valid, serial_sop, serial_last, serial_nostuff;
    logic stuff_ready;
    logic stuffed_bit, stuffed_valid, stuffed_sop, stuffed_last;
    logic nrzi_bit, nrzi_valid, nrzi_last;
    logic [1:0] data_line_state;
    logic data_line_valid;
    logic eop_start, eop_valid, eop_done, eop_busy;
    logic [1:0] eop_line_state;
    logic [1:0] mux_line_state;
    logic       mux_valid;
    logic [1:0] tx_line_state;

    // test mode
    logic [2:0]       tm_sel_q;        // test_sel as taken over (changes only while idle)
    logic [2:0]       tm_mode;         // effective mode (off unless HS)
    logic             tm_j, tm_k, tm_jk, tm_pkt;
    logic             tm_cut;          // SIE cut off: Test_J / Test_K or a forced chirp / resume K
    logic             tm_idle;
    logic [1:0]       tm_line_state;   // forced J or K
    logic [WIDTH-1:0] tg_data;
    logic             tg_valid, tg_sop, tg_eop, tg_busy, tg_starting;
    logic [WIDTH-1:0] piso_data;
    logic             piso_valid, piso_sop, piso_eop;
    logic             eop_sof;

    //----------------------------------------------------------------
    // test mode control
    //----------------------------------------------------------------
    // idle = nothing is on the line or about to start: no packet, no EOP, no test packet, and the PISO is
    // not taking a byte in this very clock (so a mode change can never land in the middle of a packet)
    assign tm_idle = !tx_busy && !eop_busy && !tg_busy && !tg_starting && !piso_pop;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)        tm_sel_q <= TM_OFF;
        else if (tm_idle)  tm_sel_q <= test_sel;
    end

    assign tm_mode = (usb_speed == HS) ? tm_sel_q : TM_OFF;
    assign tm_j    = (tm_mode == TM_J);
    assign tm_k    = (tm_mode == TM_K);
    assign tm_jk   = tm_j | tm_k;
    assign tm_pkt  = (tm_mode == TM_PKT);

    // forced J / K level: same encoding as the data path (tx_line_state_converter)
    tx_line_state_converter u_tm_conv (
               .nrzi_bit	(tm_j),
               .nrzi_valid	(1'b1),
               .usb_speed	(usb_speed),
               .line_state	(tm_line_state),
               .line_valid	()
    );

    // Test_Packet generator: acts as the SIE
    usb2_test_pkt_gen #(.GAP_BYTES(TP_GAP_BYTES)) u_tpg (
               .clk			(clk),
               .rst_n		(rst_n),
               .sie_clk_en	(sie_clk_en),
               .en			(tm_pkt),
               .sie_ready	(sie_ready_i),
               .tx_idle		(!tx_busy && !eop_busy),
               .data		(tg_data),
               .valid		(tg_valid),
               .sop			(tg_sop),
               .eop			(tg_eop),
               .busy		(tg_busy),
               .starting	(tg_starting)
    );

    // what the PISO sees: the SIE, the generator, or nothing (Test_J / Test_K)
    assign tm_cut     = tm_jk | force_k;
    assign piso_valid = tm_pkt ? tg_valid : (tm_cut ? 1'b0 : sie_valid);
    assign piso_data  = tm_pkt ? tg_data  : sie_data;
    assign piso_sop   = tm_pkt ? tg_sop   : sie_sop;
    assign piso_eop   = tm_pkt ? tg_eop   : sie_eop;
    assign eop_sof    = tm_pkt ? 1'b0     : sof_packet;     // test packet has the normal 8-bit EOP

	//bit enabler for usb_speed
    usb_speed_tick #(.CLK_HZ(CLK_HZ)) u_tick (
        			 .clk		(clk),
					 .rst_n		(rst_n),
					 .usb_speed	(usb_speed),
					 .bit_tick	(bit_tick)
    );

	// SIE ready handshake (SIE samples only at its 60 MHz edge)
	always_ff @(posedge clk or negedge rst_n) begin
		if (!rst_n)          sie_ready_hold <= 1'b0;
		else if (sie_clk_en) sie_ready_hold <= 1'b0;
		else if (piso_pop)   sie_ready_hold <= 1'b1;
	end
	assign sie_ready_i = piso_pop | sie_ready_hold;
	// in a test mode the real SIE gets no ready (it is not being served)
	assign sie_ready   = sie_ready_i & ~(tm_pkt | tm_cut);

	//tx byte serializer
    usb_piso #(.WIDTH(WIDTH)
			  ) u_piso (
        	   .clk			(clk),
			   .rst_n		(rst_n),
			   .bit_tick	(bit_tick),
			   .usb_speed	(usb_speed),
        	   .piso_valid	(piso_valid),
			   .piso_data	(piso_data),
        	   .piso_sop	(piso_sop),
			   .piso_eop	(piso_eop),
			   .piso_load	(piso_pop),
        	   .stuff_ready	(stuff_ready),
			   .eop_done	(eop_done),
        	   .serial_out	(serial_out),
			   .serial_valid(serial_valid),
        	   .serial_sop	(serial_sop),
			   .serial_last	(serial_last),
			   .serial_nostuff(serial_nostuff),
        	   .busy		(tx_busy),
			   .underrun	(tx_underrun)
    );
	//bit stuffer
    usb2_bit_stuffer u_stuffer (
        	   .clk				(clk),
			   .rst_n			(rst_n),
			   .bit_tick		(bit_tick),
        	   .bit_in			(serial_out),
			   .bit_in_valid	(serial_valid),
        	   .bit_in_sop		(serial_sop),
			   .bit_in_last		(serial_last),
			   .bit_in_nostuff	(serial_nostuff),
			   .bit_in_ready	(stuff_ready),
        	   .bit_out			(stuffed_bit),
			   .bit_out_valid	(stuffed_valid),
        	   .bit_out_sop		(stuffed_sop),
			   .bit_out_last	(stuffed_last)
    );
	//nrzi encoder
    usb_nrzi_encoder u_nrzi (
        	   .clk				(clk),
			   .rst_n			(rst_n),
			   .bit_tick		(bit_tick),
        	   .bit_in			(stuffed_bit),
			   .bit_in_valid	(stuffed_valid),
        	   .bit_in_sop		(stuffed_sop),
			   .bit_in_last		(stuffed_last),
        	   .nrzi_out		(nrzi_bit),
			   .nrzi_out_valid	(nrzi_valid),
        	   .nrzi_out_last	(nrzi_last)
    );
	// data line state converter
    tx_line_state_converter u_line_conv (
        	   .nrzi_bit	(nrzi_bit),
			   .nrzi_valid	(nrzi_valid),
			   .usb_speed	(usb_speed),
        	   .line_state	(data_line_state),
			   .line_valid	(data_line_valid)
    );

    // last data symbol is on the line -> EOP takes over at the next tick
    assign eop_start = nrzi_valid && nrzi_last;
	//EOP pattern generator
    usb_eop_gen u_eop (
        	   .clk				(clk),
			   .rst_n			(rst_n),
			   .bit_tick		(bit_tick),
			   .usb_speed		(usb_speed),
        	   .eop_start		(eop_start),
			   .sof_packet		(eop_sof),
			   .last_nrzi_state	(nrzi_bit),
               .eop_line_state	(eop_line_state),
			   .eop_valid		(eop_valid),
               .eop_done		(eop_done),
			   .busy			(eop_busy)
    );
	//tx line state selector
    usb_tx_line_mux u_mux (
        	   .usb_speed		(usb_speed),
        	   .data_line_state	(data_line_state),
			   .data_valid		(data_line_valid),
        	   .eop_line_state	(eop_line_state),
			   .eop_valid		(eop_valid),
        	   .tx_line_state	(mux_line_state),
        	   .tx_valid		(mux_valid)
    );

    // Test_J / Test_K: the forced level replaces the packet path (nothing else is on the line then)
    // Chirp K / resume K: K level in any speed (nothing else is on the line then)
    assign tx_valid      = mux_valid | tm_jk | force_k;
    assign tx_line_state = tm_jk ? tm_line_state : mux_line_state;

	always_comb begin
		if (force_k) begin
			dp = (usb_speed == LS);        // K: LS D+ high / D- low,  FS and HS D+ low / D- high
			dm = (usb_speed != LS);
		end else
		case(usb_speed)
			LS: begin
				dp = (tx_valid)? tx_line_state[1]:1'b0;
				dm = (tx_valid)? tx_line_state[0]:1'b1;
			end
			FS: begin
				dp = (tx_valid)? tx_line_state[1]:1'b1;
				dm = (tx_valid)? tx_line_state[0]:1'b0;
			end
			HS: begin
				dp = (tx_valid)? tx_line_state[1]:1'b0;
				dm = (tx_valid)? tx_line_state[0]:1'b0;
			end
			default: begin
				dp = 1'b0;
				dm = 1'b0;
			end
		endcase
	end
endmodule

