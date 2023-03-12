`timescale 1ns/1ps

// Independent token-level reference model for the RX elastic-buffer boundary.
// The model predicts the SIE-facing outputs from the PHY-side byte/status stream.
// It intentionally does not instantiate or reuse the DUT elastic-buffer RTL.
module eb_reference_checker #(
  parameter int DEPTH   = 16,
  parameter int PREFILL = 2
) (
  input logic       clk,
  input logic       rst_n,
  input logic       sie_clk_en,

  input logic       in_active,
  input logic       in_valid,
  input logic       in_sop,
  input logic       in_eop,
  input logic       in_error,
  input logic       in_stuff_err,
  input logic       in_align_err,
  input logic       in_line_err,
  input logic [7:0] in_data,

  input logic [7:0] DataOut,
  input logic       RxValid,
  input logic       RxActive,
  input logic       RxError,
  input logic       rx_sop,
  input logic       rx_eop,
  input logic       rx_stuff_err,
  input logic       rx_align_err,
  input logic       rx_line_err,
  input logic       rx_eb_overflow
);

  localparam logic [1:0] TOK_START = 2'd0;
  localparam logic [1:0] TOK_DATA  = 2'd1;
  localparam logic [1:0] TOK_END   = 2'd2;

  typedef struct packed {
    logic [1:0] kind;
    logic [7:0] data;
    logic       sop;
    logic       eop;
    logic       err;
    logic       stuff;
    logic       align;
    logic       line;
    logic       overflow;
  } token_t;

  // Queue represents the expected token FIFO.  Four-state fields are used so
  // X values on the input boundary are not silently converted to zero.
  token_t token_q[$];

  logic act_prev;
  logic err_prev;
  logic end_pending;
  logic saved_err;
  logic overflow_seen;
  logic release_pending;

  logic exp_valid;
  logic exp_active;
  logic exp_error;
  logic exp_sop;
  logic exp_eop;
  logic exp_stuff;
  logic exp_align;
  logic exp_line;
  logic exp_overflow;
  logic [7:0] exp_data;

  int unsigned dropped_bytes;
  int unsigned retained_bytes;
  int unsigned checked_cycles;
  int unsigned completed_packets;
  int unsigned packet_count;

  initial begin
    if (DEPTH < 8)
      $fatal(1, "EB checker: DEPTH must be at least 8; got %0d", DEPTH);
    if ((DEPTH & (DEPTH - 1)) != 0)
      $fatal(1, "EB checker: DEPTH must be a power of two; got %0d", DEPTH);
    if (PREFILL < 0 || PREFILL >= (DEPTH - 2))
      $fatal(1, "EB checker: PREFILL must be in range [0, DEPTH-3]; got %0d for DEPTH=%0d",
             PREFILL, DEPTH);
  end

  // Asynchronous reset mirrors the reset behavior of the DUT buffer.  The
  // reference state itself is updated with blocking assignments so every
  // expected value is derived from the pre-edge queue state explicitly.
  always @(posedge clk or negedge rst_n) begin : reference_and_check
    token_t push_item;
    token_t head_item;
    logic do_push;
    logic do_pop;
    logic start_event;
    logic end_event;
    logic want_end;
    logic has_end;
    int unsigned old_size;

    if (!rst_n) begin
      token_q.delete();

      act_prev       = 1'b0;
      err_prev       = 1'b0;
      end_pending    = 1'b0;
      saved_err      = 1'b0;
      overflow_seen  = 1'b0;
      release_pending= 1'b0;

      exp_valid      = 1'b0;
      exp_active     = 1'b0;
      exp_error      = 1'b0;
      exp_sop        = 1'b0;
      exp_eop        = 1'b0;
      exp_stuff      = 1'b0;
      exp_align      = 1'b0;
      exp_line       = 1'b0;
      exp_overflow   = 1'b0;
      exp_data       = '0;

      dropped_bytes     = 0;
      retained_bytes    = 0;
      checked_cycles    = 0;
      completed_packets = 0;
      packet_count      = 0;
    end
    else begin
      old_size   = token_q.size();
      start_event= in_active && !act_prev;
      end_event  = !in_active && act_prev;
      want_end   = end_event || end_pending;
      has_end    = 1'b0;

      foreach (token_q[i]) begin
        if (token_q[i].kind == TOK_END)
          has_end = 1'b1;
      end

      // Read-side decision uses the queue contents as they existed at the
      // beginning of this clock, just like the DUT's registered FIFO pointers.
      do_pop   = 1'b0;
      head_item= '0;
      if (sie_clk_en && !release_pending && (old_size != 0)) begin
        head_item = token_q[0];
        if ((head_item.kind != TOK_START) ||
            (old_size > PREFILL) || has_end)
          do_pop = 1'b1;
      end

      // Write-side priority: DATA, then END, then START.  Keep one FIFO slot
      // free for END while accepting payload bytes.
      do_push  = 1'b0;
      push_item= '0;

      if (in_valid) begin
        if (old_size < (DEPTH - 1)) begin
          push_item.kind     = TOK_DATA;
          push_item.data     = in_data;
          push_item.sop      = in_sop;
          push_item.eop      = in_eop;
          do_push            = 1'b1;
          retained_bytes++;
        end
        else begin
          dropped_bytes++;
        end
      end
      else if (want_end) begin
        if (old_size < DEPTH) begin
          push_item.kind     = TOK_END;
          push_item.err      = ((end_event ? err_prev : saved_err) || overflow_seen);
          push_item.stuff    = in_stuff_err;
          push_item.align    = in_align_err;
          push_item.line     = in_line_err;
          push_item.overflow = overflow_seen;
          do_push            = 1'b1;
        end
      end
      else if (start_event) begin
        if (old_size < DEPTH) begin
          push_item.kind = TOK_START;
          do_push        = 1'b1;
          packet_count++;
        end
      end

      if (sie_clk_en) begin
        exp_valid = 1'b0;
        exp_sop   = 1'b0;
        exp_eop   = 1'b0;

        if (release_pending) begin
          exp_active      = 1'b0;
          exp_error       = 1'b0;
          release_pending= 1'b0;
          completed_packets++;
        end
        else if (do_pop) begin
          case (head_item.kind)
            TOK_START: begin
              exp_active   = 1'b1;
              exp_error    = 1'b0;
              exp_stuff    = 1'b0;
              exp_align    = 1'b0;
              exp_line     = 1'b0;
              exp_overflow = 1'b0;
            end

            TOK_DATA: begin
              exp_valid = 1'b1;
              exp_data  = head_item.data;
              exp_sop   = head_item.sop;
              exp_eop   = head_item.eop;
            end

            TOK_END: begin
              exp_error      = head_item.err;
              exp_stuff      = head_item.stuff;
              exp_align      = head_item.align;
              exp_line       = head_item.line;
              exp_overflow   = head_item.overflow;
              release_pending= 1'b1;
            end

            default: begin
              $fatal(1, "EB checker: illegal reference token kind %b at time %0t",
                     head_item.kind, $time);
            end
          endcase
        end
      end

      // Apply the FIFO operations after both read and write decisions have
      // been made from old_size, preserving simultaneous push/pop semantics.
      if (do_pop) begin
        void'(token_q.pop_front());
      end
      if (do_push) begin
        token_q.push_back(push_item);
      end

      if (end_event)
        saved_err = err_prev;

      end_pending = want_end && !(do_push && (push_item.kind == TOK_END));

      if (start_event)
        overflow_seen = 1'b0;
      else if (in_valid && (old_size >= (DEPTH - 1)))
        overflow_seen = 1'b1;

      act_prev = in_active;
      err_prev = in_error;

      if (token_q.size() > DEPTH) begin
        $fatal(1, "EB checker reference FIFO overflow: size=%0d DEPTH=%0d at time %0t",
               token_q.size(), DEPTH, $time);
      end

      // DUT updates SIE-visible signals with nonblocking assignments.  Sample
      // after the NBA region; 1 ps is below one PHY clock period.
      #0.001;

      if ({RxValid, RxActive, RxError, rx_sop, rx_eop,
           rx_stuff_err, rx_align_err, rx_line_err, rx_eb_overflow} !==
          {exp_valid, exp_active, exp_error, exp_sop, exp_eop,
           exp_stuff, exp_align, exp_line, exp_overflow}) begin
        $fatal(1,
          "EB status mismatch at %0t packet=%0d queue=%0d expected=%b got=%b",
          $time, packet_count, token_q.size(),
          {exp_valid, exp_active, exp_error, exp_sop, exp_eop,
           exp_stuff, exp_align, exp_line, exp_overflow},
          {RxValid, RxActive, RxError, rx_sop, rx_eop,
           rx_stuff_err, rx_align_err, rx_line_err, rx_eb_overflow});
      end

      if (exp_valid && (DataOut !== exp_data)) begin
        $fatal(1,
          "EB data mismatch at %0t packet=%0d expected=%02x got=%02x",
          $time, packet_count, exp_data, DataOut);
      end

      checked_cycles++;
    end
  end

endmodule

