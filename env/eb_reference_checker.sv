`timescale 1ns/1ps
// Top-level elastic-buffer reference checker. The reference observes only
// the documented ctl_* input transaction stream and enabled SIE outputs.
module eb_reference_checker # (parameter int DEPTH=16, PREFILL=2) (
  input logic clk,rst_n,sie_clk_en,
  input logic in_active,in_valid,in_sop,in_eop,in_error,
  input logic in_stuff_err,in_align_err,in_line_err,
  input logic [7:0] in_data,
  input logic [7:0] DataOut,
  input logic RxValid,RxActive,RxError,rx_sop,rx_eop,
  input logic rx_stuff_err,rx_align_err,rx_line_err,rx_eb_overflow
);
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
endmodule
