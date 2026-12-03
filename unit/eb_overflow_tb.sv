`timescale 1ns/1ps
// Standalone elastic-buffer test. This isolates the buffer; it does not
// substitute for a passing PHY top-level overflow test.
module eb_overflow_tb;
  logic clk=0, rst_n=0, sie_clk_en=0;
  always #1 clk=~clk;
  logic in_active=0,in_valid=0,in_sop=0,in_eop=0,in_error=0;
  logic in_stuff_err=0,in_align_err=0,in_line_err=0,in_sync_err=0,in_bus_reset=0;
  logic [7:0] in_data=0; logic [1:0] in_line_state=2'b10;
  wire [7:0] DataOut; wire RxValid,RxActive,RxError,rx_sop,rx_eop;
  wire rx_stuff_err,rx_align_err,rx_line_err,rx_sync_err,rx_bus_reset,rx_eb_overflow;
  wire [1:0] LineState;
  int received=0; bit saw_error=0,saw_overflow=0,saw_active=0,saw_finish=0;
  usb_rx_elastic_buffer #(.WIDTH(8),.DEPTH(16),.PREFILL(2)) dut(.*);
  initial begin
    repeat(4) @(negedge clk); rst_n=1;
    // T_START consumes one entry. With one slot reserved for T_END, a 16-slot
    // buffer holds at most 14 data bytes while reads are disabled.
    @(negedge clk); in_active=1;
    @(negedge clk);
    for(int i=0;i<64;i++) begin
      in_valid=1; in_data=i; in_sop=(i==0); in_eop=(i==63);
      @(negedge clk);
    end
    in_valid=0; in_sop=0; in_eop=0; in_active=0;
    repeat(4) @(negedge clk); sie_clk_en=1;
    for(int cycles=0;cycles<80;cycles++) begin
      @(negedge clk);
      if(RxActive) saw_active=1;
      if(RxValid) begin
        if(DataOut !== 8'(received)) $fatal(1,"wrong retained byte %0d: %02x",received,DataOut);
        if(received==0 && rx_sop!==1'b1) $fatal(1,"first retained byte missing SOP");
        received++;
      end
      if(RxError) saw_error=1;
      if(rx_eb_overflow) saw_overflow=1;
      if(saw_active && !RxActive) saw_finish=1;
    end
    if(received!=14) $fatal(1,"expected 14 retained bytes, got %0d",received);
    if(!saw_error || !saw_overflow || !saw_finish)
      $fatal(1,"missing end/error/overflow: end=%0b error=%0b overflow=%0b",saw_finish,saw_error,saw_overflow);
    $display("EB_OVERFLOW_UNIT_PASS retained=%0d",received);
    $finish;
  end
endmodule
