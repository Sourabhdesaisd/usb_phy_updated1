`timescale 1ns/1ps
// Independent abstract token queue, sampled once per 480 MHz clock.
// This is a unit test for the supplied elastic buffer, not USB packet logic.
`ifndef EB_TEST_DEPTH
`define EB_TEST_DEPTH 16
`endif
`ifndef EB_TEST_PREFILL
`define EB_TEST_PREFILL 2
`endif
module eb_model_tb #(parameter int DEPTH=`EB_TEST_DEPTH, PREFILL=`EB_TEST_PREFILL);
  logic clk=0, rst_n=0, sie_clk_en=0;
  always #1 clk=~clk;
  logic in_active=0,in_valid=0,in_sop=0,in_eop=0,in_error=0;
  logic in_stuff_err=0,in_align_err=0,in_line_err=0,in_sync_err=0,in_bus_reset=0;
  logic [7:0] in_data=0; logic [1:0] in_line_state=2'b10;
  wire [7:0] DataOut; wire RxValid,RxActive,RxError,rx_sop,rx_eop;
  wire rx_stuff_err,rx_align_err,rx_line_err,rx_sync_err,rx_bus_reset,rx_eb_overflow;
  wire [1:0] LineState;
  usb_rx_elastic_buffer #(.WIDTH(8),.DEPTH(DEPTH),.PREFILL(PREFILL)) dut(.*);

  typedef enum bit [1:0] {START,DATA,END_PACKET} token_kind_t;
  typedef struct packed {
    token_kind_t kind; bit [7:0] data; bit sop,eop,err,stuff,align,line,overflow;
  } token_t;
  token_t q[$];
  bit act_prev, err_prev, end_pending, saved_err, overflow, release_pending;
  bit ex_valid,ex_active,ex_error,ex_sop,ex_eop,ex_stuff,ex_align,ex_line,ex_overflow;
  byte ex_data; int dropped, retained, checked, finished;

  always @(posedge clk) begin : reference_and_check
    token_t push_item, head; bit do_push, do_pop, start_event, end_event, want_end, has_end;
    int old_size;
    if(!rst_n) begin
      q.delete(); act_prev=0; err_prev=0; end_pending=0; saved_err=0; overflow=0;
      release_pending=0; ex_valid=0; ex_active=0; ex_error=0; ex_sop=0; ex_eop=0;
      ex_stuff=0; ex_align=0; ex_line=0; ex_overflow=0; ex_data=0;
      dropped=0; retained=0; checked=0; finished=0;
    end else begin
      old_size=q.size(); start_event=in_active && !act_prev; end_event=!in_active && act_prev;
      want_end=end_event || end_pending; has_end=0;
      foreach(q[i]) if(q[i].kind==END_PACKET) has_end=1;
      do_pop=0;
      if(sie_clk_en && !release_pending && old_size>0) begin
        head=q[0];
        if(head.kind!=START || old_size>PREFILL || has_end) do_pop=1;
      end
      do_push=0; push_item='0;
      if(in_valid) begin
        if(old_size<DEPTH-1) begin
          push_item.kind=DATA; push_item.data=in_data;
          push_item.sop=in_sop; push_item.eop=in_eop; do_push=1; retained++;
        end else dropped++;
      end else if(want_end && old_size<DEPTH) begin
        push_item.kind=END_PACKET; push_item.err=(end_event?err_prev:saved_err)||overflow;
        push_item.stuff=in_stuff_err; push_item.align=in_align_err;
        push_item.line=in_line_err; push_item.overflow=overflow; do_push=1;
      end else if(!want_end && start_event && old_size<DEPTH) begin
        push_item.kind=START; do_push=1;
      end
      if(sie_clk_en) begin
        ex_valid=0; ex_sop=0; ex_eop=0;
        if(release_pending) begin ex_active=0; ex_error=0; release_pending=0; finished++; end
        else if(do_pop) begin
          case(head.kind)
            START: begin ex_active=1; ex_error=0; ex_stuff=0; ex_align=0; ex_line=0; ex_overflow=0; end
            DATA: begin ex_valid=1; ex_data=head.data; ex_sop=head.sop; ex_eop=head.eop; end
            END_PACKET: begin ex_error=head.err; ex_stuff=head.stuff; ex_align=head.align;
              ex_line=head.line; ex_overflow=head.overflow; release_pending=1; end
          endcase
        end
      end
      if(do_pop) begin head=q.pop_front(); end
      if(do_push) q.push_back(push_item);
      if(end_event) saved_err=err_prev;
      end_pending=want_end && !(do_push && push_item.kind==END_PACKET);
      if(start_event) overflow=0;
      else if(in_valid && old_size>=DEPTH-1) overflow=1;
      act_prev=in_active; err_prev=in_error;
      #0.001;
      if({RxValid,RxActive,RxError,rx_sop,rx_eop,rx_stuff_err,rx_align_err,rx_line_err,rx_eb_overflow}
           !== {ex_valid,ex_active,ex_error,ex_sop,ex_eop,ex_stuff,ex_align,ex_line,ex_overflow})
        $fatal(1,"EB status mismatch at time %0t",$time);
      if(ex_valid && DataOut!==ex_data) $fatal(1,"EB byte mismatch expected %02x got %02x",ex_data,DataOut);
      checked++;
    end
  end
  task packet(int length, bit stall, bit last_collision, bit inject_error);
    @(negedge clk); sie_clk_en=stall?0:1; in_active=1; in_error=0;
    @(negedge clk);
    for(int i=0;i<length;i++) begin
      in_valid=1; in_data=i; in_sop=(i==0); in_eop=(i==length-1);
      if(last_collision && i==length-1) in_active=0;
      if(inject_error && i==length-1) in_error=1;
      @(negedge clk);
    end
    in_valid=0; in_sop=0; in_eop=0; in_active=0;
    repeat(4) @(negedge clk); sie_clk_en=1;
    repeat(4*DEPTH+40) @(negedge clk); in_error=0;
  endtask
  initial begin
    repeat(4) @(negedge clk); rst_n=1;
    packet(0,0,0,0); packet(1,0,0,0); packet(2,0,0,0);
    packet(DEPTH-2,1,0,0); packet(DEPTH-1,1,0,0);
    packet(DEPTH+16,1,0,0); packet(DEPTH+16,1,1,1);
    for(int n=0;n<8;n++) packet((n%3)+1,0,0,0);
    packet(8,0,0,0);
    if(dropped==0 || finished<16 || checked<100) $fatal(1,"insufficient coverage: drop=%0d finished=%0d checks=%0d",dropped,finished,checked);
    $display("EB_MODEL_UNIT_PASS checked=%0d retained=%0d dropped=%0d finished=%0d",checked,retained,dropped,finished);
    $finish;
  end
endmodule
