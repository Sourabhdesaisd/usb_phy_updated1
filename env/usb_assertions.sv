
// File: env/usb_assertions.sv
//
// USB 2.0 PHY assertions
//
// Checks:
// 1. TX must never drive SE1 during active transmission.
// 2. TX enable must always be known.
// 3. SIE data/valid/markers must remain stable while stalled.
// 4. SIE diagnostic violations are counted without terminating simulation.
// 5. Diagnostic-mode exit clears stale checker state.
// 6. RX registered outputs must remain stable without SIE clock enable.
//
// Diagnostic mode is used by intentional negative-test sequences.
// The violation counter is retained when diagnostic mode exits.

module usb_assertions(usb_if vif);

  // ------------------------------------------------------------
  // TX assertions
  // ------------------------------------------------------------

  // Digital J/K never uses SE1 while actively transmitting.

  property no_tx_se1;
    @(negedge vif.clk) disable iff (!vif.rst_n)
      (vif.tx_valid === 1'b1) |->
      (!$isunknown({vif.dp, vif.dm}) &&
       {vif.dp, vif.dm} != 2'b11);
  endproperty

  a_no_tx_se1:
    assert property(no_tx_se1)
    else $error("USB TX drove SE1 or unknown pins");


  // TX enable must never become unknown.

  property known_tx_enable;
    @(negedge vif.clk) disable iff (!vif.rst_n)
      !$isunknown(vif.tx_valid);
  endproperty

  a_known_tx_enable:
    assert property(known_tx_enable)
    else $error("USB TX enable is unknown");


  // ------------------------------------------------------------
  // SIE ready/valid handshake checker
  // ------------------------------------------------------------

  bit pending;
  bit violation_reported;
  bit diag_mode_q;

  logic [10:0] held;

  logic [10:0] current_sie;

  // SIE transaction:
  // {VALID, DATA[7:0], SOP, EOP} = 11 bits.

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

      held <= '0;

      // Reset cumulative violation counter.
      vif.sie_violation_count <= '0;

    end
    else begin

      // Remember diagnostic mode for edge detection.
      diag_mode_q <= vif.diag_mode;


      // ------------------------------------------------------
      // Diagnostic mode exit
      // ------------------------------------------------------
      //
      // Negative tests may intentionally change VALID/DATA/
      // SOP/EOP before a legal handshake.
      //
      // Such violations are counted while diag_mode is active.
      //
      // When diagnostic mode finishes, discard the previous
      // diagnostic transaction context and re-arm the checker.
      //
      // Do NOT clear the cumulative violation counter here.

      if (diag_mode_q && !vif.diag_mode) begin

        pending            <= 1'b0;
        violation_reported <= 1'b0;

        held <= '0;

      end
      else begin


        // ----------------------------------------------------
        // Check transaction stability
        // ----------------------------------------------------
        //
        // Once VALID is presented while READY is low at an
        // enabled edge, the complete transaction must remain
        // stable until a later enabled handshake.
        //
        // Monitor every PHY clock, not only enabled clocks.

        if (pending &&
            (current_sie !== held) &&
            !violation_reported) begin

          // Count one violation per stalled transaction.

          vif.sie_violation_count <=
              vif.sie_violation_count + 1'b1;

          violation_reported <= 1'b1;

          // Intentional negative-test violations must not
          // terminate the simulation.

          if (!vif.diag_mode) begin

            $error(
              "SIE data/valid/markers changed before an enabled handshake"
            );

          end

        end


        // ----------------------------------------------------
        // Enabled SIE handshake processing
        // ----------------------------------------------------

        if (vif.sie_clk_en === 1'b1) begin


          // ----------------------------------------------
          // Legal handshake
          // ----------------------------------------------
          //
          // VALID && READY at an enabled edge means that
          // the current transaction has been accepted.

          if ((vif.sie_valid === 1'b1) &&
              (vif.sie_ready === 1'b1)) begin

            pending <= 1'b0;

            held <= '0;

            violation_reported <= 1'b0;

          end


          // ----------------------------------------------
          // Stalled transaction
          // ----------------------------------------------
          //
          // Capture the first enabled edge where VALID=1
          // and READY=0.
          //
          // Subsequent changes are checked against this
          // captured transaction.

          else if ((vif.sie_valid === 1'b1) &&
                   (vif.sie_ready === 1'b0) &&
                   !pending) begin

            pending <= 1'b1;

            held <= current_sie;

            violation_reported <= 1'b0;

          end

        end

      end

    end

  end


  // ------------------------------------------------------------
  // RX output stability assertion
  // ------------------------------------------------------------
  //
  // Registered RX SIE outputs are allowed to update following
  // an enabled SIE clock edge.
  //
  // When the previous clock edge was not enabled, outputs
  // must remain stable.

  property rx_output_hold;

    @(posedge vif.clk) disable iff (!vif.rst_n)

      (!$past(vif.sie_clk_en) && $past(vif.rst_n)) |->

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
        vif.line_state
      });

  endproperty

  a_rx_output_hold:

    assert property(rx_output_hold)

    else $error(
      "RX SIE output changed without enable"
    );


endmodule

