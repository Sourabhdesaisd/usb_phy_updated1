// file: tb_phy_tx_nofifo.sv -- self-checking testbench, phy_tx_top without holding register
// SIE model runs at 60 MHz (clk/8) using sie_clk_en, samples sie_ready only at its edge.
module tb_phy_tx_nofifo;
    import usb_phy_pkg::*;

    logic clk = 1'b0;
    logic rst_n;
    always #1.0416667 clk = ~clk;            // 480 MHz

    speed_t      usb_speed;
    logic        sof_packet;
    logic [7:0]  sie_data;
    logic        sie_valid, sie_sop, sie_eop, sie_ready;
    logic        tx_valid, dp, dm;
    logic        sie_clk, sie_clk_en;
	logic analog_enable;
	logic analog_serial;
	logic analog_d_plus;
	logic analog_d_minus;
	logic Rx_valid;
	logic Rx_Active;
	logic Rx_error;
	logic [7:0]DataOut;
	logic [1:0]LineState;
	logic rx_sop,rx_eop;
	logic rx_stuff_err;
	logic rx_align_err;
	logic rx_line_err;
	logic rx_sync_err;
	logic rx_bus_reset;

    usb_sie_clk_gen #(.DIV(8)) u_div (.clk(clk), .rst_n(rst_n), .sie_clk(sie_clk), .sie_clk_en(sie_clk_en));

    	phy_top  dut_phy_top(
				 .clk(clk),
    			 .rst_n(rst_n),
    			 .usb_speed(usb_speed),      
    			 .sof_packet(sof_packet),     
    			 .sie_data(sie_data),
    			 .sie_valid(sie_valid),
				 .sie_clk_en(sie_clk_en),
    			 .sie_sop(sie_sop),
    			 .sie_eop(sie_eop),
    			 .sie_ready(sie_ready),
    			 .dp(dp),
    			 .dm(dm),
				 .tx_valid(tx_valid),
    			 .DataOut(DataOut),
    			 .RxValid(RxValid),
    			 .RxActive(RxActive),
    			 .RxError(RxError),
    			 .LineState(LineState),
    			 .rx_sop(rx_sop),
    			 .rx_eop(rx_eop),
				 .analog_d_plus(analog_d_plus),
				 .analog_d_minus(analog_d_minus),
    			 .rx_stuff_err(rx_stuff_err),
    			 .rx_align_err(rx_align_err),
    			 .rx_line_err(rx_line_err),
    			 .rx_sync_err(rx_sync_err),
    			 .rx_bus_reset(rx_bus_reset)   
);
    logic [7:0] exp_bytes [$];
    int         exp_len   [$];
    speed_t     exp_speed [$];
    logic       exp_sof   [$];
    int         n_sent = 0, n_done = 0, errors = 0;

    // SIE byte queue (head stays until accepted)
    logic [7:0] sq_data [$];
    logic       sq_sop  [$];
    logic       sq_eop  [$];

    // 60 MHz SIE model: update only at its edge, ready sampled only there
    always @(posedge clk) if (sie_clk_en) begin
        if (sie_valid && sie_ready) begin
            void'(sq_data.pop_front()); void'(sq_sop.pop_front()); void'(sq_eop.pop_front());
        end
        if (sq_data.size() > 0) begin
            sie_data  <= sq_data[0];
            sie_sop   <= sq_sop[0];
            sie_eop   <= sq_eop[0];
            sie_valid <= 1'b1;
        end else begin
            sie_valid <= 1'b0;
            sie_sop   <= 1'b0;
            sie_eop   <= 1'b0;
        end
    end

    task automatic push_packet(input speed_t speed, input logic [7:0] payload [], input logic is_sof = 1'b0);
        @(negedge clk);
        sof_packet = is_sof;
        exp_len.push_back(payload.size());
        exp_speed.push_back(speed);
        exp_sof.push_back(is_sof);
        foreach (payload[i]) begin
            exp_bytes.push_back(payload[i]);
            sq_data.push_back(payload[i]);
            sq_sop.push_back(i == 0);
            sq_eop.push_back(i == payload.size()-1);
        end
        n_sent++;
    endtask

    task automatic wait_idle();
        while (n_done != n_sent || sq_data.size() != 0 || tx_valid) @(posedge clk);
        repeat (40) @(posedge clk);
    endtask

    task automatic set_speed(input speed_t s);
        wait_idle();
        usb_speed = s;
        repeat (5) @(posedge clk);
        $display("[%0t] ---- speed = %s ----", $time, s.name());
    endtask

    //---------------------------------------------------------- line monitor
    logic [1:0] win [$];
    logic       in_win = 1'b0;

    task automatic fail(input string msg);
        errors++;
        $display("[%0t] ERROR: %s", $time, msg);
    endtask

    task automatic check_window();
        speed_t      spd;
        logic        sof;
        int          len, bit_clks, n, nsym, ndata, eop_len, e, sync_len, ones, nb;
        logic [1:0]  jsym, prev;
        logic [1:0]  sym [$];
        logic        nrz [$];
        logic        dst [$];
        logic [7:0]  exp_b;

        if (exp_len.size() == 0) begin fail("line activity but no packet expected"); win.delete(); return; end
        len = exp_len.pop_front();
        spd = exp_speed.pop_front();
        sof = exp_sof.pop_front();

        bit_clks = (spd == HS) ? 1 : (spd == FS) ? 40 : 320;
        jsym     = (spd == LS) ? 2'b01 : 2'b10;
        sync_len = (spd == HS) ? 32 : 8;
        n        = win.size();

        // continuity / bit-time checks
        if (n % bit_clks != 0) fail($sformatf("window %0d clks is not a multiple of bit time %0d", n, bit_clks));
        nsym = n / bit_clks;
        for (int i = 0; i < nsym; i++) begin
            for (int j = 0; j < bit_clks; j++)
                if (win[i*bit_clks+j] !== win[i*bit_clks])
                    fail($sformatf("symbol %0d not stable for a full bit time", i));
            sym.push_back(win[i*bit_clks]);
        end

        // split data / EOP
        if (spd == HS) begin
            eop_len = sof ? 40 : 8;
            ndata   = nsym - eop_len;
            if (ndata < sync_len) fail("HS packet too short"); 
            else begin
                for (int i = ndata; i < nsym; i++)
                    if (sym[i] !== ~sym[ndata-1] || (sym[i] !== 2'b01 && sym[i] !== 2'b10))
                        fail($sformatf("HS EOP symbol %0d wrong (%b)", i-ndata, sym[i]));
            end
        end else begin
            e = -1;
            for (int i = 0; i < nsym; i++) if (e < 0 && sym[i] === 2'b00) e = i;
            if (e < 0 || nsym != e + 3) fail($sformatf("FS/LS EOP shape wrong (first SE0 at %0d, nsym %0d)", e, nsym));
            else begin
                if (sym[e+1] !== 2'b00) fail("EOP: second SE0 missing");
                if (sym[e+2] !== jsym)  fail("EOP: final J missing / wrong polarity");
            end
            ndata = (e < 0) ? 0 : e;
        end

        // NRZI decode
        prev = jsym;
        for (int i = 0; i < ndata; i++) begin
            if (sym[i] !== 2'b01 && sym[i] !== 2'b10) fail($sformatf("bad data symbol %b at %0d", sym[i], i));
            nrz.push_back(sym[i] === prev);
            prev = sym[i];
        end

        // sync
        for (int i = 0; i < sync_len && i < nrz.size(); i++)
            if (nrz[i] !== (i == sync_len-1)) fail($sformatf("SYNC bit %0d wrong", i));

        // destuff (final '1' of sync counts as first '1')
        ones = 1;
        for (int i = sync_len; i < nrz.size(); i++) begin
            if (ones == 6) begin
                if (nrz[i] !== 1'b0) fail("missing stuffed 0");
                ones = 0;
            end else begin
                dst.push_back(nrz[i]);
                ones = nrz[i] ? ones + 1 : 0;
            end
        end
        if (ones == 6) fail("missing stuffed 0 before EOP");

        // payload compare
        if (dst.size() != len*8) fail($sformatf("payload bits %0d, expected %0d", dst.size(), len*8));
        else
            for (int b = 0; b < len; b++) begin
                exp_b = exp_bytes[b];
                for (int k = 0; k < 8; k++)
                    if (dst[b*8+k] !== exp_b[k]) fail($sformatf("byte %0d bit %0d mismatch", b, k));
            end
        for (int b = 0; b < len; b++) void'(exp_bytes.pop_front());

        $display("[%0t] %s packet of %0d bytes decoded, %0d symbols (%0d data) %s",
                 $time, spd.name(), len, nsym, ndata, sof ? "(SOF EOP)" : "");
        win.delete();
        n_done++;
    endtask

    always @(posedge clk) begin
        if (tx_valid) begin
            win.push_back({dp, dm});
            in_win <= 1'b1;
        end else if (in_win) begin
            in_win <= 1'b0;
            check_window();
        end
    end

    //---------------------------------------------------------- main test
    initial begin
        rst_n = 0; usb_speed = FS; sof_packet = 0;
        sie_data = '0; sie_valid = 0; sie_sop = 0; sie_eop = 0;
        repeat (20) @(posedge clk);
        rst_n = 1;
        repeat (10) @(posedge clk);

        // ---- Full speed
        set_speed(FS);
        push_packet(FS, '{8'hA5, 8'h5A, 8'hC3, 8'h3C});
        wait_idle();
        push_packet(FS, '{8'hFF, 8'hFF, 8'hFF});                // stuffing at end of packet
        wait_idle();
        // back-to-back : second packet queued while first is still on the line
        push_packet(FS, '{8'h2D, 8'h01, 8'h02});
        push_packet(FS, '{8'hC3, 8'hFF, 8'h7F, 8'hFC});
        push_packet(FS, '{8'hD2});
        wait_idle();

        // ---- Low speed
        set_speed(LS);
        push_packet(LS, '{8'h01, 8'h02, 8'h03});
        wait_idle();
        push_packet(LS, '{8'hFF, 8'hFF});
        push_packet(LS, '{8'h5A});
        wait_idle();

        // ---- High speed (every packet must be gapless: SYNC+data+EOP in one tx_valid window)
        set_speed(HS);
        push_packet(HS, '{8'hA5, 8'h5A, 8'hC3, 8'h3C, 8'h00, 8'hFF});
        wait_idle();
        push_packet(HS, '{8'hA5, 8'hFF, 8'h5A}, 1'b1);          // SOF-style 40-bit EOP
        wait_idle();
        push_packet(HS, '{8'hFF, 8'hFF, 8'hFF, 8'hFF});
        push_packet(HS, '{8'hE1});
        wait_idle();

        push_packet(HS, '{8'h01,8'h02,8'h03,8'h04,8'h05,8'h06,8'h07,8'h08,8'hFF,8'hFF,8'hFF,8'hFF,8'h7E,8'h7E});
        wait_idle();

        // ---- back to FS to prove speed switching works
        set_speed(FS);
        push_packet(FS, '{8'h69, 8'h00, 8'h10});
        wait_idle();

        if (errors == 0 && n_done == n_sent) $display("\n*** TEST PASSED (%0d packets) ***", n_done);
        else                                  $display("\n*** TEST FAILED: %0d errors, %0d/%0d packets ***", errors, n_done, n_sent);
        $finish;
    end

    initial begin
        #5ms;
        $display("*** TIMEOUT ***");
        $finish;
    end

    initial begin
        $shm_open("wave.shm");
        $shm_probe("ACTMF");
    end
endmodule

