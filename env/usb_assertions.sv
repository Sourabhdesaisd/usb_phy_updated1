// Checks applied only to traffic used by the nominal smoke tests.
module usb_assertions(usb_if vif);
  // Digital J/K never uses SE1 while actively transmitting.
  property no_tx_se1;
    @(negedge vif.clk) disable iff (!vif.rst_n)
      (vif.tx_valid === 1'b1) |-> (!$isunknown({vif.dp,vif.dm}) && {vif.dp,vif.dm} != 2'b11);
  endproperty
  a_no_tx_se1: assert property(no_tx_se1) else $error("USB TX drove SE1 or unknown pins");
  property known_tx_enable;
    @(negedge vif.clk) disable iff (!vif.rst_n) !$isunknown(vif.tx_valid);
  endproperty
  a_known_tx_enable: assert property(known_tx_enable) else $error("USB TX enable is unknown");
  // A byte presented at a stalled enabled edge must remain unchanged until
  // a later enabled handshake. Check every PHY clock while stalled.
  bit pending;
  logic [10:0] held;
  always @(posedge vif.clk or negedge vif.rst_n) begin
    if(!vif.rst_n) begin pending<=0; held<='0; vif.sie_violation_count<=0; end
    else begin
      if(pending && ({vif.sie_valid,vif.sie_data,vif.sie_sop,vif.sie_eop} !== held)) begin
        vif.sie_violation_count <= vif.sie_violation_count+1;
        if(!vif.diag_mode) $error("SIE data/valid/markers changed before an enabled handshake");
      end
      if(vif.sie_clk_en) begin
        if(vif.sie_valid && !vif.sie_ready && !pending) begin
          pending<=1; held<={vif.sie_valid,vif.sie_data,vif.sie_sop,vif.sie_eop};
        end else if(vif.sie_valid && vif.sie_ready) pending<=0;
      end
    end
  end
  // Registered SIE outputs are allowed to update only following an enabled edge.
  property rx_output_hold;
    @(posedge vif.clk) disable iff (!vif.rst_n)
      (!$past(vif.sie_clk_en) && $past(vif.rst_n)) |->
      $stable({vif.data_out,vif.rx_valid,vif.rx_active,vif.rx_error,
               vif.rx_sop,vif.rx_eop,vif.rx_stuff_err,vif.rx_align_err,
               vif.rx_line_err,vif.rx_sync_err,vif.rx_bus_reset,vif.line_state});
  endproperty
  a_rx_output_hold: assert property(rx_output_hold) else $error("RX SIE output changed without enable");
endmodule
