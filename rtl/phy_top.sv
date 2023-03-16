// Interface changes of this version:
//   removed ports   tx_valid, RxError, LineState: they are internal signals now (the upper layers do not use them); put them back as ports if they are needed again
//   new input       test_mode_active: test_sel is valid while it is 1 (otherwise no test mode)
//   changed port    test_sel is 8 bit now (USB 2.0 Table 9-7): 01H Test_J, 02H Test_K, 03H Test_SE0_NAK, 04H Test_Packet; 00H, 05H (Test_Force_Enable: not for a device) and all other values: no test mode
//   new output      bus_idle (bus idle for 5 ms), seen at the SIE clock.  There is no disconnect output: build it in the top module from connect_en
// phy_top: PHY top of the USB 2.0 device PHY: TX path, RX path, CDR and the speed / power control (usb2_phy_spd_ctrl), which is always part of it.
//   usb_speed is the speed CAPABILITY of the device (LS / FS / HS-capable).  The speed that TX, RX and CDR really run at is the internal net "speed" (the output phy_speed is the same value seen at the SIE clock, up to one SIE clock later): FS after
//   attach, HS after a successful chirp handshake (reset), FS again when the bus has been idle for 3 ms (suspend or reset, 7.1.7.5 / 7.1.7.6).
//
// Clocks and time references (USB 2.0 specification, revision 2.0 text)
//   clk 480 MHz = HS bit rate 480.00 Mb/s +/- 500 ppm (7.1.11); the FS / LS bit times (83.33 ns / 666.7 ns) are 40 / 320 clk.
//   sie_clk_en: one pulse per 8 clk = 60 MHz SIE clock (HS: one byte per SIE clock).  It is an input of this module; the
//     divider outside (usb_sie_clk_gen) makes it.  phy_speed, suspended, bus_idle and rx_bus_reset change only in a clk cycle with
//     sie_clk_en = 1 (the SIE sees them up to 2 SIE clocks = 33 ns after the speed control changed them: negligible
//     against TWTHS = 500 us, 7.1.7.5 step 8a).
//   All times of the reset / chirp / suspend / resume / remote wakeup sequences are in usb2_phy_spd_ctrl (table "TIME
//   REFERENCES" in its header: TFILT / TFILTSE0 2.5 us, TWTRSTFS, TUCH 1.0 ms, TUCHEND 7.0 ms, TWTFS 1.0 .. 2.5 ms, TWTHS
//   500 us, TWTREV 3.0 .. 3.125 ms, TWTRSTHS 100 .. 875 us, TWTRSM 5 ms, TDRSMUP 1 .. 15 ms; Table 7-14 and 7.1.7.5 .. 7.1.7.7).
//   Packet level times: SYNC 8 symbols (LS / FS) or 32 symbols (HS) 7.1.10; EOP 7.1.13.2.1 / 7.1.13.2.2; inter-packet delay 7.1.18.
module phy_top #(
	parameter int WIDTH      = 8,
    parameter int FIFO_DEPTH = 16,
    parameter int CLK_HZ            = 480_000_000,
    parameter int BAD_LIMIT         = 8,
    parameter int HS_SYNC_MIN_ALT   = 11,  // HS SYNC is 32 symbols (7.1.10); hubs may drop up to 4 bits each, so the receiver accepts a SYNC down to 12 symbols
    parameter int HS_SYNC_MAX_ALT   = 31,  // HS: max alternating symbols (full 32-symbol SYNC, 7.1.10)
    parameter int FSLS_SYNC_MIN_ALT = 7,  // FS/LS: SYNC is 8 symbols = KJ KJ KJ KK (7.1.10)
    parameter int FSLS_SYNC_MAX_ALT = 15,    // FS/LS: max alternating symbols (up to 4 extra KJ pairs tolerated)
    parameter int SYNC_ERR_MIN      = 5,
    parameter int EOP_SE0_MIN       = 1,  // FS/LS EOP (7.1.13.2.1): the transmitter sends SE0 for 2 bit times and then J; the receiver accepts a shorter SE0 down to about 1 bit
    parameter int EOP_SE0_MAX       = 3,
    parameter int HS_HOLDOFF_MAX    = 16384, // HS: SYNC search off after EOP until line idle (safety limit)
    parameter int RESET_SE0_NS      = 2500,  // TFILT / TFILTSE0 = 2.5 us (Table 7-13 / 7-14): SE0, K and J must last this long for reset, resume and chirp detection (speed / power control)
    parameter bit ALIGN_IN_RXERROR  = 1'b0,
	parameter int EB_DEPTH			= 16,
	parameter int EB_PREFILL        = 2

)(
	input  logic             clk,
    input  logic             rst_n,
    input  speed_t           usb_speed,      // keep static while tx is busy
	input  logic			 sie_clk_en, 	
	// to analog drivers.  tx_valid, RxError and LineState are not ports any more: they are internal signals (declared below)
    output logic             dp,
    output logic             dm,

	// analog front end inputs to CDR block
   	input logic 			 analog_d_plus,
	input logic 			 analog_d_minus,
	
	input logic [7:0] test_sel,          // CHANGED: 8 bit test selector, USB 2.0 Table 9-7 (most significant byte of wIndex of SetFeature(TEST_MODE)): 01H Test_J, 02H Test_K, 03H Test_SE0_NAK, 04H Test_Packet.  00H (reserved), 05H (Test_Force_Enable: hubs only, not for a device) and all other values (06H .. FFH, reserved or vendor specific): no test mode
	input logic       test_mode_active,  // NEW: 1 = test_sel is valid, 0 = test_sel is ignored (no test mode).  The upper layer holds it high until the next reset (USB 2.0 9.4.9)

	// NEW: speed / power control
	input  logic             connect_en,     // VBUS valid and soft connect
	input  logic             hs_squelch,     // HS envelope detector, 1 = no signal (tie to 1'b1 if the analog side has none)
	input  logic             wakeup_req,     // remote wakeup request from the protocol layer / device framework

	// SIE <-> PHY interface 
    input  logic             sof_packet,     // HS: use 40-bit SOF EOP
    input  logic [WIDTH-1:0] sie_data,
    input  logic             sie_valid,
    input  logic             sie_sop,
    input  logic             sie_eop,
    output logic             sie_ready,
    output logic [WIDTH-1:0] DataOut,
    output logic             RxValid,
    output logic             RxActive,

    // packet markers, qualified by RxValid: first and last byte of a packet
    output logic             rx_sop,
    output logic             rx_eop,

    // optional status / debug (not part of the UTMI interface; may be left open)
    output logic             rx_stuff_err,
    output logic             rx_align_err,
    output logic             rx_line_err,
    output logic             rx_sync_err,
    output logic             rx_bus_reset,    // bus reset of the speed / power control (LS / FS / HS), seen at the SIE clock

    // NEW: speed / power control (analog switches and status)
    output speed_t           phy_speed,       // same value as the internal "speed" of TX / RX / CDR, seen at the SIE clock (up to one SIE clock later); changes only in a sie_clk_en cycle
    output logic             pu_en,           // 1.5 k pull-up (D+, or D- when phy_speed = LS)
    output logic             hs_term_en,      // HS terminations + HS driver / receiver
    output logic             chirp_k_en,      // drive chirp K (HS current into D-)
    output logic             resume_k_en,     // drive FS K (remote wakeup resume)
    output logic             suspended,       // link is suspended; changes only at the SIE clock edge (like the RX outputs)

    // NEW: status for the upper layers; changes only in a sie_clk_en cycle, like suspended
    output logic             bus_idle         // 1 once the bus has been idle for 5 ms (BUS_IDLE_US), 0 from the first bus activity on.  Details in usb2_phy_spd_ctrl
);
	// from CDR / sampler block output
    logic             d_plus;
    logic             d_minus;
	logic recovered_bit_clk;
	logic rx_eb_overflow;
	speed_t speed;              // speed of TX / RX / CDR, from the speed / power control
	speed_t speed_cap;          // NEW: usb_speed, checked (capability)
	logic   fsm_bus_reset;      // NEW
	logic   force_k;            // NEW: chirp K / resume K on dp / dm
	logic   suspended_fsm;      // NEW: raw output of the control (480 MHz), re-registered at the SIE clock for the output
	logic   bus_idle_fsm;       // NEW: raw output of the control, re-registered at the SIE clock for the output bus_idle
	logic   tx_valid;           // internal now: the TX path drives dp / dm (also feeds the speed control as tx_active)
	logic   RxError;            // internal now: combined RX error of the RX path (not used at the top)
	logic [1:0] LineState;      // internal now: line state of the RX path (not used at the top)
	logic [2:0] test_sel_eff;   // NEW: test_sel decoded (Table 9-7) and qualified by test_mode_active
	always_comb begin
		case(usb_speed)
			LS:speed_cap = LS;
			FS:speed_cap = FS;
			HS:speed_cap = HS;
			default: speed_cap=FS;
		endcase
	end

	// NEW: speed / power control: reset, chirp, suspend, resume, remote wakeup (reads the raw analog line, not the CDR output)
	usb2_phy_spd_ctrl #(
				.CLK_HZ			(CLK_HZ),
				.TFILT_NS		(RESET_SE0_NS)
				) u_spd (
				.clk			(clk),
				.rst_n			(rst_n),
				.cap_speed		(speed_cap),
				.connect_en		(connect_en),
				.lin_dp			(analog_d_plus),
				.lin_dm			(analog_d_minus),
				.hs_squelch		(hs_squelch),
				.rx_active		(RxActive),
				.tx_active		(tx_valid),
				.wakeup_req		(wakeup_req),
				.susp_inhibit	((test_sel_eff >= 3'd1) && (test_sel_eff <= 3'd4)),   // HS test modes: bus may stay quiet > 3 ms
				.phy_speed		(speed),
				.pu_en			(pu_en),
				.hs_term_en		(hs_term_en),
				.chirp_k_en		(chirp_k_en),
				.resume_k_en	(resume_k_en),
				.suspended		(suspended_fsm),
				.bus_reset		(fsm_bus_reset),
				.bus_idle		(bus_idle_fsm)
	);
	assign force_k      = chirp_k_en | resume_k_en;

	// NEW: test_sel counts only while test_mode_active = 1; otherwise no test mode (0).  The 8 bit selector (Table 9-7) is decoded to the 3 bit code
	// of the TX path (1 = Test_J, 2 = Test_K, 3 = Test_SE0_NAK, 4 = Test_Packet, 0 = off); every selector the device does not support gives 0.
	// The TX path takes a new value over only while it is idle (see phy_tx_top), and susp_inhibit of the speed control uses the same decoded value.
	always_comb begin
		test_sel_eff = 3'd0;
		if (test_mode_active) begin
			case (test_sel)
				8'h01:   test_sel_eff = 3'd1;   // Test_J
				8'h02:   test_sel_eff = 3'd2;   // Test_K
				8'h03:   test_sel_eff = 3'd3;   // Test_SE0_NAK (no PHY logic: the protocol layer must NAK every IN token)
				8'h04:   test_sel_eff = 3'd4;   // Test_Packet
				default: test_sel_eff = 3'd0;   // 00H reserved, 05H Test_Force_Enable (not for a device), 06H .. FFH reserved / vendor specific
			endcase
		end
	end

	// NEW: SIE-facing status (protocol layer, 60 MHz): registers that change only in the clk cycle where sie_clk_en = 1, the same rule as
	// every output of the RX elastic buffer, so the SIE sees stable values for a whole SIE clock.  The analog switches stay unregistered.
	always_ff @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			phy_speed <= FS;
			suspended <= 1'b0;
			bus_idle <= 1'b0;
		end else if (sie_clk_en) begin
			phy_speed <= speed;
			suspended <= suspended_fsm;
			bus_idle <= bus_idle_fsm;
		end
	end

	// phy Tx path
	phy_tx_top #(
				.WIDTH      (WIDTH),
				.CLK_HZ     (CLK_HZ)
				) dut_tx(
    			.clk         (clk),
    			.rst_n       (rst_n),
    			.usb_speed   (speed),     
    			.sof_packet  (sof_packet),
				.sie_clk_en	 (sie_clk_en),
    			.sie_data    (sie_data),
    			.sie_valid   (sie_valid),
    			.sie_sop     (sie_sop),
    			.sie_eop     (sie_eop),
    			.sie_ready   (sie_ready),
    			.dp          (dp),
    			.dm          (dm),
				.tx_valid    (tx_valid),
				.test_sel	 (test_sel_eff),
				.force_k	 (force_k)          // NEW
	);
	// phy Rx path
	phy_rx_top #(
    			.WIDTH				(WIDTH),             
    			.BAD_LIMIT  		(BAD_LIMIT),       
    			.HS_SYNC_MIN_ALT 	(HS_SYNC_MIN_ALT),     
    			.HS_SYNC_MAX_ALT 	(HS_SYNC_MAX_ALT),     
    			.FSLS_SYNC_MIN_ALT	(FSLS_SYNC_MIN_ALT),    
    			.FSLS_SYNC_MAX_ALT	(FSLS_SYNC_MAX_ALT),    
    			.SYNC_ERR_MIN		(SYNC_ERR_MIN),      
    			.EOP_SE0_MIN		(EOP_SE0_MIN),         
    			.EOP_SE0_MAX		(EOP_SE0_MAX),       
    			.HS_HOLDOFF_MAX		(HS_HOLDOFF_MAX),    
    			.ALIGN_IN_RXERROR	(ALIGN_IN_RXERROR),
				.EB_DEPTH			(EB_DEPTH),
				.EB_PREFILL			(EB_PREFILL)
				) dut_rx(
    			.clk			(clk),
    			.rst_n			(rst_n),
    			.usb_speed		(speed),
				.sie_clk_en		(sie_clk_en),
				.bus_reset		(fsm_bus_reset),   // NEW: reset of the speed / power control
    			.d_plus			(d_plus),
    			.d_minus		(d_minus),
    			.sample_valid	(recovered_bit_clk),
    			.DataOut		(DataOut),
    			.RxValid		(RxValid),
    			.RxActive		(RxActive),
    			.RxError		(RxError),
    			.LineState		(LineState),
    			.rx_sop			(rx_sop),
    			.rx_eop			(rx_eop),
    			.rx_stuff_err	(rx_stuff_err),
    			.rx_align_err	(rx_align_err),
    			.rx_line_err	(rx_line_err),
    			.rx_sync_err	(rx_sync_err),
    			.rx_bus_reset	(rx_bus_reset),
				.rx_eb_overflow(rx_eb_overflow)
	);
	//clock and data recovery block
	usb_cdr_top #(.CLK_FREQ_HZ(CLK_HZ)) 
			dut_cdr(
    			.clk			(clk),
    			.rst_n			(rst_n),
    			.speed			(speed),
    			.dp				(analog_d_plus),
    			.dm				(analog_d_minus),
    			.dp_out			(d_plus),
    			.dm_out			(d_minus),
    			.cdr_strobe	    (recovered_bit_clk)
    );
	
endmodule

