// ============================================================
// PHY reset / clock-mode test
//
// Test:
//   usb_phy_reset_clock_mode_v2_test
//
// Requirements:
//   - Existing usb_phy_reset_inflight_test base class
//   - Existing usb_if observation taps:
//       phy01_eb_level
//       rx_eb_overflow
//   - Existing configure_speed(), packet(), send_tx(), send_rx()
//
// The selected USB_SPEED is treated as a fixed device
// capability throughout this run.
// ============================================================

class usb_phy_reset_clock_mode_v2_test
  extends usb_phy_reset_inflight_test;

  `uvm_component_utils(usb_phy_reset_clock_mode_v2_test)


  function new(string name, uvm_component parent);
    super.new(name, parent);
  endfunction


  // ----------------------------------------------------------
  // Check the normal SIE-enable cadence
  // ----------------------------------------------------------

  task check_sie_enable();

    int last_cycle;
    int seen;

    last_cycle = -1;
    seen       = 0;

    for (int cycle = 0; cycle < 96; cycle++) begin

      @(posedge vif.clk);

      if (vif.sie_clk_en === 1'b1) begin

        if (last_cycle >= 0 &&
            cycle - last_cycle != 8) begin

          `uvm_error(
            "PHY01_SIE_CLK",
            $sformatf(
              "Expected 8 PHY clocks between SIE enables; got %0d",
              cycle - last_cycle
            )
          )

        end

        last_cycle = cycle;
        seen++;

      end else if (vif.sie_clk_en !== 1'b0) begin

        `uvm_error(
          "PHY01_SIE_CLK",
          "sie_clk_en is unknown"
        )

      end

    end

    if (seen < 11) begin

      `uvm_error(
        "PHY01_SIE_CLK",
        $sformatf(
          "Only %0d SIE enables observed in 96 PHY clocks",
          seen
        )
      )

    end

    `uvm_info(
      "PHY01_SIE_CLK",
      $sformatf(
        "Observed %0d SIE enables in 96 PHY clocks",
        seen
      ),
      UVM_LOW
    )

  endtask


  // ----------------------------------------------------------
  // Check outputs while rst_n is asserted
  // ----------------------------------------------------------

  task check_reset_values();

    if (vif.tx_valid !== 1'b0) begin

      `uvm_error(
        "PHY01_RESET_TX",
        "tx_valid must be low during reset"
      )

    end

    if ({
          vif.rx_valid,
          vif.rx_active,
          vif.rx_error,
          vif.rx_sop,
          vif.rx_eop
        } !== 5'b00000) begin

      `uvm_error(
        "PHY01_RESET_RX",
        $sformatf(
          "RX outputs not cleared: valid=%b active=%b error=%b sop=%b eop=%b",
          vif.rx_valid,
          vif.rx_active,
          vif.rx_error,
          vif.rx_sop,
          vif.rx_eop
        )
      )

    end

    if ({
          vif.rx_stuff_err,
          vif.rx_align_err,
          vif.rx_line_err,
          vif.rx_sync_err,
          vif.rx_bus_reset,
          vif.rx_eb_overflow
        } !== 6'b000000) begin

      `uvm_error(
        "PHY01_RESET_STATUS",
        $sformatf(
          "RX status not cleared: stuff=%b align=%b line=%b sync=%b bus_reset=%b overflow=%b",
          vif.rx_stuff_err,
          vif.rx_align_err,
          vif.rx_line_err,
          vif.rx_sync_err,
          vif.rx_bus_reset,
          vif.rx_eb_overflow
        )
      )

    end

    `uvm_info(
      "PHY01_RESET_CHECK",
      "Checked TX enable, RX outputs and RX status during reset",
      UVM_LOW
    )

  endtask


  // ----------------------------------------------------------
  // Reset during peer-to-PHY RX traffic
  //
  // symbol_offset:
  //   Number of encoded peer symbols driven before reset.
  //
  // stall_sie:
  //   When set, stop SIE consumption so the test can check
  //   reset while the RX elastic buffer contains tokens.
  // ----------------------------------------------------------

  task reset_during_rx(
    int symbol_offset,
    bit stall_sie
  );

    usb_packet p;

    logic [1:0] bits[$];
    logic [1:0] idle;

    int cpb;
    int original_speed;

    original_speed = int'(vif.speed);

    cpb = usb_model::clocks_per_bit(vif.speed);

    p = packet(8'h55, 32);

    usb_model::encode(p, bits);

    idle = (vif.speed == HS)
         ? 2'b00
         : usb_model::symbol(vif.speed, 1);

    `uvm_info(
      "PHY01_RX_RESET",
      $sformatf(
        "Starting RX reset: speed=%0d symbol_offset=%0d stall_sie=%0b",
        vif.speed,
        symbol_offset,
        stall_sie
      ),
      UVM_LOW
    )

    // The intentionally interrupted packet must not be
    // committed to the normal packet scoreboard.

    vif.diag_mode = 1;
    env.sie.mon.fault_mode = 1;

    if (stall_sie)
      vif.sie_gate = 0;

    @(negedge vif.clk);

    for (
      int symbol = 0;
      symbol < symbol_offset && symbol < bits.size();
      symbol++
    ) begin

      {vif.analog_dp, vif.analog_dm} = bits[symbol];

      repeat (cpb)
        @(negedge vif.clk);

    end

    if (stall_sie &&
        vif.phy01_eb_level === 0) begin

      `uvm_error(
        "PHY01_QUEUED",
        "No elastic-buffer token was queued before reset"
      )

    end

    // Assert RTL reset during the selected packet position.

    vif.rst_n = 0;

    {vif.analog_dp, vif.analog_dm} = idle;

    repeat (20)
      @(negedge vif.clk);

    check_reset_values();

    vif.rst_n   = 1;
    vif.sie_gate = 1;

    repeat (80)
      @(negedge vif.clk);

    // Re-establish the same capability and, for HS, perform
    // the existing reset/chirp setup.
    //
    // This does not select a different capability.

    configure_speed(original_speed);

    repeat (4000)
      @(negedge vif.clk);

    if (vif.rx_active !== 1'b0 ||
        vif.rx_valid  !== 1'b0 ||
        vif.rx_error  !== 1'b0) begin

      `uvm_error(
        "PHY01_RX_STALE",
        $sformatf(
          "Unexpected RX state after reset: active=%b valid=%b error=%b",
          vif.rx_active,
          vif.rx_valid,
          vif.rx_error
        )
      )

    end

    vif.diag_mode = 0;
    env.sie.mon.fault_mode = 0;

    // This packet is checked by the existing scoreboard.

    send_rx(packet(8'h5a, 3));

    `uvm_info(
      "PHY01_RX_RECOVERY",
      $sformatf(
        "Clean RX recovery packet sent after reset at symbol %0d",
        symbol_offset
      ),
      UVM_LOW
    )

  endtask


  // ----------------------------------------------------------
  // Test sequence
  // ----------------------------------------------------------

  task run_phase(uvm_phase phase);

    int sync_len;
    int selected_speed;

    phase.raise_objection(this);

    initialize();

    selected_speed = int'(vif.speed);

    sync_len = (vif.speed == HS) ? 32 : 8;

    `uvm_info(
      "PHY01_START",
      $sformatf(
        "Reset/clock-mode test starting with fixed capability=%0d",
        selected_speed
      ),
      UVM_LOW
    )

    check_sie_enable();

    // Basic RTL reset.

    @(negedge vif.clk);

    vif.rst_n = 0;

    repeat (20)
      @(negedge vif.clk);

    check_reset_values();

    vif.rst_n = 1;

    repeat (80)
      @(negedge vif.clk);

    configure_speed(selected_speed);

    // Basic post-reset traffic.

    send_tx(packet(8'h55));
    send_rx(packet(8'h33, 2));

    // The inherited helper drives an intentionally
    // interrupted TX packet and then sends a clean,
    // scoreboard-checked recovery packet.

    reset_during_tx(1,            8'h00);
    reset_during_tx(sync_len + 3, 8'h00);
    reset_during_tx(sync_len + 8, 8'hfc);
    reset_during_tx(sync_len + 10, 8'h00);

    // RX reset at selected encoded-symbol positions.
    // These offsets are stimulus positions; waveform review
    // is still required before labeling an offset as an exact
    // internal pipeline boundary.

    reset_during_rx(2,              0);
    reset_during_rx(sync_len + 40,  0);
    reset_during_rx(sync_len + 256, 0);
    reset_during_rx(sync_len + 80,  1);

    if (int'(vif.speed) != selected_speed) begin

      `uvm_error(
        "PHY01_CAPABILITY",
        $sformatf(
          "Capability changed during test: initial=%0d final=%0d",
          selected_speed,
          int'(vif.speed)
        )
      )

    end

    `uvm_info(
      "PHY01_DONE",
      "Completed reset/clock-mode scenarios for the selected capability",
      UVM_LOW
    )

    phase.drop_objection(this);

  endtask

endclass
