module tb;
	logic clk;
	logic rst_n;
	logic clk_60m;
	logic ph_slot;

	usb_sie_clk_gen dut(.clk(clk),.rst_n(rst_n),.sie_clk(clk_60m),.sie_clk_en(ph_slot));

	initial begin
		clk=0;
		forever #1.041667 clk=~clk;
	end
	initial begin
		rst_n=1'b0;
		#10;
		rst_n=1'b1;
		#200 $finish();
	end
	initial begin
		$shm_open("wave.shm");
		$shm_probe("ACTMF");
	end
endmodule
