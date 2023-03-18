//==============================================================================
// usb2_cdr_sampler
//   Tap_pick : at the data strobe the NCO shows the residual r (0 <= r < step) after the wrap.
//              tap = sample_window[ r >= step/2 ]   -> sample nearest to the bit centre
//              (works for any OS; the old phase_idx/phase_frac slice assumed OS = 2^n)
//   Out regs : recovered_data / rx_bit_valid / dp_out / dm_out load on the data strobe.
//   dp/dm    : captured on the early (centre-of-input) strobe, released with the data.
//   recovered_bit_clk = early strobe (EARLY_EN) or data strobe (HS / EARLY_EN = 0).
//
//   HS pin alignment: dp_out / dm_out take d_p_sync / d_n_sync delayed by 0 or 1 clk (sel), which
//   is one UI ahead of recovered_data (still taken from sample_window).
//==============================================================================
module usb2_cdr_sampler #(
    parameter OS  = 40,
    parameter W   = 24
)(
    input  wire                clk_sys,
    input  wire                rstn,
    input  wire                ce,
    input  wire                d_p_sync,
    input  wire                d_n_sync,
    input  wire [OS-1:0]       sample_window,
    input  wire [W-1:0]        phase,
    input  wire [W-1:0]        step_eff,
    input  wire                bit_strobe,
    input  wire                early_strobe,
    input  wire                early_en,
    output wire                sample_tap,
    output wire                sel_o,
    output wire                recovered_bit_clk,
    output wire                dp_out,
    output wire                dm_out,
    output reg                 recovered_data,
    output wire                rx_bit_valid
);
    wire sel = (phase >= (step_eff >> 1));
    assign sel_o = sel;
    assign sample_tap = sample_window[sel];

    // ctr = bit_strobe of the top level: 1 clk pulse at the bit centre (LS/FS: early strobe, HS: data strobe).
    // dp_out / dm_out / rx_bit_valid change in the SAME cycle as the strobe pulse starts: during the pulse
    // they pass the live d_p_sync / d_n_sync, and the value is registered at the end of the pulse and held
    // until the next strobe.
    wire ctr = early_en ? early_strobe : bit_strobe;

    // HS: the sample picked from sample_window is (sel + 6) clk behind the dp/dm pins.  One UI is 4 clk,
    // so the same position in the NEXT bit is (sel + 2) clk behind the pins, i.e. d_p_sync delayed by sel.
    // Using it removes the 1-UI output delay without moving the sampling point inside the bit.
    // (The first SYNC bit that was output before is therefore no longer presented.)
    reg dp_d, dm_d;
    always @(posedge clk_sys or negedge rstn) begin
        if (!rstn) begin
            dp_d <= 1'b1;
            dm_d <= 1'b0;
        end else if (ce) begin
            dp_d <= d_p_sync;
            dm_d <= d_n_sync;
        end
    end
    wire dp_new = (!early_en && sel) ? dp_d : d_p_sync;
    wire dm_new = (!early_en && sel) ? dm_d : d_n_sync;

    reg dp_hold, dm_hold;
    always @(posedge clk_sys or negedge rstn) begin
        if (!rstn) begin
            dp_hold <= 1'b1; dm_hold <= 1'b0;
        end else if (ctr) begin
            dp_hold <= dp_new;
            dm_hold <= dm_new;
        end
    end
    assign dp_out       = ctr ? dp_new : dp_hold;
    assign dm_out       = ctr ? dm_new : dm_hold;
    assign rx_bit_valid = ctr;

    // internal recovered bit: still taken at the data strobe (needs the sample window), not a top-level output
    always @(posedge clk_sys or negedge rstn) begin
        if (!rstn)          recovered_data <= 1'b1;
        else if (bit_strobe) recovered_data <= sample_tap;
    end

    assign recovered_bit_clk = early_en ? (early_strobe & ce) : (bit_strobe & ce);
endmodule
