// file: phy_tx_top.sv
//
//  SIE -> PISO -> BIT STUFFER -> NRZI -> line-state conv -+
//             ^  |                    |        |            +-> MUX -> pads
//             |  +- sop/last tags ----+--------+--- eop_start
//             +--------------- eop_done ---- EOP GEN -------+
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
//     complements the CRC16.  No port of this module changed.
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
module phy_tx_top
#(
    parameter int WIDTH      = 8,
    parameter int CLK_HZ     = 480_000_000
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
	output logic 			 tx_valid
);
    logic bit_tick;
    logic             tx_busy;
    logic             tx_underrun;
    logic             piso_pop;
    logic             sie_ready_hold;
    logic serial_out, serial_valid, serial_sop, serial_last, serial_nostuff;
    logic stuff_ready;
    logic stuffed_bit, stuffed_valid, stuffed_sop, stuffed_last;
    logic nrzi_bit, nrzi_valid, nrzi_last;
    logic [1:0] data_line_state;
    logic data_line_valid;
    logic eop_start, eop_valid, eop_done, eop_busy;
    logic [1:0] eop_line_state;
    logic [1:0] tx_line_state;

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
	assign sie_ready = piso_pop | sie_ready_hold;

	//tx byte serializer
    usb_piso #(.WIDTH(WIDTH)
			  ) u_piso (
        	   .clk			(clk), 
			   .rst_n		(rst_n), 
			   .bit_tick	(bit_tick), 
			   .usb_speed	(usb_speed),
        	   .fifo_valid	(sie_valid), 
			   .fifo_data	(sie_data),
        	   .fifo_sop	(sie_sop), 
			   .fifo_eop	(sie_eop), 
			   .fifo_pop	(piso_pop),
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
			   .sof_packet		(sof_packet),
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
        	   .tx_line_state	(tx_line_state),     
			   .tx_valid		(tx_valid)
    );

	always_comb begin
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
		endcase
	end
endmodule



