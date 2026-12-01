// Simulation assertions at the existing phy_top testbench interface.
// These are protocol/integration safety properties; the scoreboard checks
// packet data, encoding and timing. No RTL hierarchy or internal state used.
module usb_phy_top_assertions (
    usb_phy_if phy_if,
    usb_bus_if bus_if
);
  import usb_phy_pkg::*;

  a_rx_sop_valid: assert property (@(posedge phy_if.clk)
    disable iff (!phy_if.rst_n)
    phy_if.rx_sop |-> phy_if.RxValid)
    else $error("RX SOP without RxValid");

  a_rx_eop_valid: assert property (@(posedge phy_if.clk)
    disable iff (!phy_if.rst_n)
    phy_if.rx_eop |-> phy_if.RxValid)
    else $error("RX EOP without RxValid");

  a_rx_valid_active: assert property (@(posedge phy_if.clk)
    disable iff (!phy_if.rst_n)
    phy_if.RxValid |-> phy_if.RxActive)
    else $error("RxValid outside RxActive");

  a_rx_error_active: assert property (@(posedge phy_if.clk)
    disable iff (!phy_if.rst_n)
    phy_if.RxError |-> phy_if.RxActive)
    else $error("RxError outside RxActive");

  a_sie_rx_register_hold: assert property (@(posedge phy_if.clk)
    disable iff (!phy_if.rst_n)
    !phy_if.sie_clk_en |=>
      $stable({phy_if.DataOut,phy_if.RxValid,phy_if.RxActive,
               phy_if.RxError,phy_if.LineState,phy_if.rx_sop,
               phy_if.rx_eop,phy_if.rx_stuff_err,phy_if.rx_align_err,
               phy_if.rx_line_err,phy_if.rx_sync_err,phy_if.rx_bus_reset,
               phy_if.rx_eb_overflow}))
    else $error("RX SIE-facing output changed without sie_clk_en");

  a_eb_overflow_error: assert property (@(posedge phy_if.clk)
    disable iff (!phy_if.rst_n)
    phy_if.rx_eb_overflow && phy_if.RxActive |-> phy_if.RxError)
    else $error("RX elastic-buffer overflow without packet RxError");

  a_sie_stall_stable: assert property (@(posedge phy_if.clk)
    disable iff (!phy_if.rst_n)
    phy_if.sie_valid && !phy_if.sie_ready |=>
      phy_if.sie_valid &&
      $stable({phy_if.sie_data,phy_if.sie_sop,phy_if.sie_eop,
               phy_if.sof_packet,phy_if.usb_speed}))
    else $error("SIE changed valid byte or tags under backpressure");

  a_no_bus_contention: assert property (@(posedge phy_if.clk)
    disable iff (!phy_if.rst_n)
    !(bus_if.device_oe && phy_if.tx_valid))
    else $error("DUT TX and external peer drove simultaneously");

  a_local_tx_squelch: assert property (@(posedge phy_if.clk)
    disable iff (!phy_if.rst_n)
    phy_if.tx_valid |-> !phy_if.analog_enable)
    else $error("Testbench analog receiver enabled during local TX");

  a_hs_no_bus_reset: assert property (@(posedge phy_if.clk)
    disable iff (!phy_if.rst_n)
    phy_if.usb_speed==HS |-> !phy_if.rx_bus_reset)
    else $error("LS/FS bus-reset indication during HS");
endmodule
