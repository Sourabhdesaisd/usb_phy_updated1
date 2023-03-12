

module usb_assertions(usb_if vif);

  // --------------------------------------------------------------------------
  // TX interface assertions
  // --------------------------------------------------------------------------

  property known_tx_enable;
    @(negedge vif.clk) disable iff (vif.rst_n !== 1'b1)
      !$isunknown(vif.tx_valid);
  endproperty

  a_known_tx_enable:
    assert property (known_tx_enable)
    else $error("USB TX tx_valid is unknown");


  property no_tx_se1;
    @(negedge vif.clk) disable iff (vif.rst_n !== 1'b1)
      (vif.tx_valid === 1'b1) |->
        (!$isunknown({vif.dp, vif.dm}) && ({vif.dp, vif.dm} != 2'b11));
  endproperty

  a_no_tx_se1:
    assert property (no_tx_se1)
    else $error("USB TX drove SE1 or unknown D+/D- while tx_valid was high");


  // --------------------------------------------------------------------------
  // SIE interface assertions
  // --------------------------------------------------------------------------

  property known_sie_controls;
    @(posedge vif.clk) disable iff (vif.rst_n !== 1'b1)
      !$isunknown({vif.sie_clk_en, vif.diag_mode});
  endproperty

  a_known_sie_controls:
    assert property (known_sie_controls)
    else $error("SIE clock enable or diagnostic mode is unknown");


  property known_sie_payload;
    @(posedge vif.clk) disable iff (vif.rst_n !== 1'b1)
      ((vif.sie_clk_en === 1'b1) && (vif.sie_valid === 1'b1)) |->
        !$isunknown({vif.sie_data, vif.sie_sop, vif.sie_eop, vif.sie_ready});
  endproperty

  a_known_sie_payload:
    assert property (known_sie_payload)
    else $error("SIE payload, packet marker, or READY is unknown while VALID is asserted");


  property markers_require_valid;
    @(posedge vif.clk) disable iff (vif.rst_n !== 1'b1)
      ((vif.sie_sop === 1'b1) || (vif.sie_eop === 1'b1)) |->
        (vif.sie_valid === 1'b1);
  endproperty

  a_markers_require_valid:
    assert property (markers_require_valid)
    else $error("SIE SOP/EOP asserted without SIE VALID");


  // --------------------------------------------------------------------------
  // SIE ready/valid stability checker
  // --------------------------------------------------------------------------
  // A transfer is accepted only on an enabled PHY-clock edge where
  // VALID && READY are both high.  Once VALID is presented and READY is low
  // at an enabled edge, VALID, DATA, SOP and EOP must remain stable until a
  // later enabled handshake.
  //
  // The checker observes every PHY clock while a transaction is pending,
  // which also catches a transient payload change between SIE enable pulses.
  // diag_mode is intended only for tests that deliberately violate the
  // interface; each stalled transaction is counted once in that mode.

  bit pending;
  bit violation_reported;
  bit diag_mode_q;
  logic [10:0] held_sie;
  logic [10:0] current_sie;

  // {VALID, DATA[7:0], SOP, EOP}
  always_comb begin
    current_sie = {
      vif.sie_valid,
      vif.sie_data,
      vif.sie_sop,
      vif.sie_eop
    };
  end

  always @(posedge vif.clk or negedge vif.rst_n) begin
    if (!vif.rst_n) begin
      pending             <= 1'b0;
      violation_reported  <= 1'b0;
      diag_mode_q         <= 1'b0;
      held_sie            <= '0;
      vif.sie_violation_count <= '0;
    end
    else begin
      diag_mode_q <= vif.diag_mode;

      // After an intentional negative-test window, discard the old stalled
      // transaction context.  Keep the cumulative violation count so the
      // test can check that its deliberate violation was detected.
      if ((diag_mode_q === 1'b1) && (vif.diag_mode === 1'b0)) begin
        pending            <= 1'b0;
        violation_reported <= 1'b0;
        held_sie           <= '0;
      end
      else begin
        // Check every PHY clock while a SIE transaction is stalled.
        if (pending && (current_sie !== held_sie) && !violation_reported) begin
          vif.sie_violation_count <= vif.sie_violation_count + 1;
          violation_reported <= 1'b1;

          if (vif.diag_mode !== 1'b1) begin
            $error("SIE VALID/DATA/SOP/EOP changed before an enabled handshake");
          end
        end

        // Only an enabled edge can accept or initially stall a SIE byte.
        if (vif.sie_clk_en === 1'b1) begin
          if ((vif.sie_valid === 1'b1) && (vif.sie_ready === 1'b1)) begin
            pending            <= 1'b0;
            violation_reported <= 1'b0;
            held_sie           <= '0;
          end
          else if ((vif.sie_valid === 1'b1) &&
                   (vif.sie_ready === 1'b0) &&
                   !pending) begin
            pending            <= 1'b1;
            held_sie           <= current_sie;
            violation_reported <= 1'b0;
          end
        end
      end
    end
  end


  // --------------------------------------------------------------------------
  // RX and link-status output assertions
  // --------------------------------------------------------------------------
  // The RX elastic-buffer SIE outputs, negotiated speed, and suspended status
  // are registered on sie_clk_en.  If the previous sampled PHY-clock edge did
  // not have sie_clk_en asserted, these outputs must be unchanged now.
  // The $past(rst_n) guard avoids using an uninitialized history value on the
  // first active sample after reset.

  property rx_and_link_outputs_hold_between_enables;
    @(posedge vif.clk) disable iff (vif.rst_n !== 1'b1)
      ((!$past(vif.sie_clk_en)) && $past(vif.rst_n)) |->
        $stable({
          vif.data_out,
          vif.rx_valid,
          vif.rx_active,
          vif.rx_error,
          vif.rx_sop,
          vif.rx_eop,
          vif.rx_stuff_err,
          vif.rx_align_err,
          vif.rx_line_err,
          vif.rx_sync_err,
          vif.rx_bus_reset,
          vif.line_state,
          vif.phy_speed,
          vif.suspended
        });
  endproperty

  a_rx_and_link_outputs_hold_between_enables:
    assert property (rx_and_link_outputs_hold_between_enables)
    else $error("SIE-facing RX/link output changed without a preceding SIE enable");


  property rx_markers_require_valid;
    @(posedge vif.clk) disable iff (vif.rst_n !== 1'b1)
      ((vif.rx_sop === 1'b1) || (vif.rx_eop === 1'b1)) |->
        (vif.rx_valid === 1'b1);
  endproperty

  a_rx_markers_require_valid:
    assert property (rx_markers_require_valid)
    else $error("RX SOP/EOP asserted without RXValid");


  property rx_valid_requires_active;
    @(posedge vif.clk) disable iff (vif.rst_n !== 1'b1)
      (vif.rx_valid === 1'b1) |-> (vif.rx_active === 1'b1);
  endproperty

  a_rx_valid_requires_active:
    assert property (rx_valid_requires_active)
    else $error("RXValid asserted while RxActive was low");


  property rx_error_requires_active;
    @(posedge vif.clk) disable iff (vif.rst_n !== 1'b1)
      (vif.rx_error === 1'b1) |-> (vif.rx_active === 1'b1);
  endproperty

  a_rx_error_requires_active:
    assert property (rx_error_requires_active)
    else $error("RxError asserted outside an active receive packet");


endmodule

