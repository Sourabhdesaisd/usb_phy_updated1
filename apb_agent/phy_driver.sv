class phy_driver extends uvm_driver #(phy_transaction);

  `uvm_component_utils(phy_driver)

  // PHY virtual interface
  virtual usb_phy_if #(8) vif;

  // Agent configuration
  phy_agent_config cfg;

  // Number of SIE bytes accepted by the PHY
  int unsigned driven_transactions;

  // SOF indication is packet-level state. Keep it asserted for the complete
  // HS SOF packet and clear it only after the packet's EOP has completed.
  bit packet_sof;

  function new(string name = "phy_driver",
               uvm_component parent = null);
    super.new(name, parent);
    driven_transactions = 0;
    packet_sof           = 1'b0;
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);

    if (!uvm_config_db#(phy_agent_config)::get(this, "", "cfg", cfg))
      `uvm_fatal("PHY_DRV", "Failed to get phy_agent_config")

    if (cfg == null)
      `uvm_fatal("PHY_DRV", "PHY agent configuration is NULL")

    cfg.check_config();
    vif = cfg.vif;
  endfunction

  task run_phase(uvm_phase phase);
    phy_transaction req;

    drive_idle();
    wait_for_reset_release();

    `uvm_info("PHY_DRV",
      $sformatf("PHY driver started. Configured USB speed=%0d", cfg.speed),
      UVM_LOW)

    forever begin
      seq_item_port.get_next_item(req);

      if (req == null)
        `uvm_fatal("PHY_DRV", "Received NULL transaction")

      drive_transaction(req);
      seq_item_port.item_done();
    end
  endtask

  // All SIE outputs are driven on the falling edge of the PHY clock.
  // The DUT samples them on rising edges, so this avoids races with DUT RTL
  // and gives the byte a half-cycle setup time before the next sample.
  task drive_idle();
    @(negedge vif.clk);
    vif.usb_speed  = cfg.speed;
    vif.sof_packet = 1'b0;
    vif.sie_data   = '0;
    vif.sie_valid  = 1'b0;
    vif.sie_sop    = 1'b0;
    vif.sie_eop    = 1'b0;

    packet_sof     = 1'b0;
  endtask

  task wait_for_reset_release();
    @(posedge vif.clk);
    while (vif.rst_n !== 1'b1)
      @(posedge vif.clk);
  endtask

  // Clear all SIE TX inputs. Call only at a falling edge or while reset is
  // active, so these assignments cannot race the DUT's sampling edge.
  task clear_sie_inputs();
    vif.sie_valid  = 1'b0;
    vif.sie_sop    = 1'b0;
    vif.sie_eop    = 1'b0;
    vif.sie_data   = '0;
    vif.sof_packet = 1'b0;
    packet_sof     = 1'b0;
  endtask

  // Drive one byte and wait until it is accepted.
  //
  // The interface is direct SIE-to-PISO (no TX byte FIFO). The SIE source
  // must therefore obey the ready/valid rule exactly:
  //   1. Present DATA/tags with VALID on a falling edge.
  //   2. Hold all fields stable while VALID=1 and READY=0.
  //   3. Acceptance occurs on the rising edge for which SIE_CLK_EN and
  //      SIE_READY are both high.
  //   4. For a zero-gap transfer, present the next byte on the very next
  //      falling edge. Do not wait for another rising edge before updating.
  //
  // Driving at the falling edge after the accepted rising edge is important:
  // it lets the newly accepted byte reach the direct PISO input before the
  // following SIE byte boundary, while never changing data during a sampled
  // backpressure cycle.
  task drive_transaction(phy_transaction tr);
    int unsigned wait_count;
    int unsigned gap_wait;
    int unsigned timeout_cycles;

    if (tr.speed != cfg.speed) begin
      `uvm_fatal("PHY_DRV_SPEED",
        $sformatf("Transaction speed %0d does not match configured speed %0d",
                  tr.speed, cfg.speed))
    end

    if (tr.valid !== 1'b1)
      `uvm_fatal("PHY_DRV", "Invalid transaction: valid must be 1")

    // For a requested initial delay, drive VALID low first and keep it low
    // for exactly the requested number of complete PHY-clock periods.
    if (tr.delay_cycles != 0) begin
      @(negedge vif.clk);
      if (vif.rst_n !== 1'b1) begin
        clear_sie_inputs();
        wait_for_reset_release();
        return;
      end

      vif.sie_valid = 1'b0;
      vif.sie_sop   = 1'b0;
      vif.sie_eop   = 1'b0;

      repeat (tr.delay_cycles)
        @(negedge vif.clk);
    end
    else begin
      // This is also the byte-to-byte handoff edge. For a back-to-back byte,
      // VALID remains high and only DATA/tags are replaced here.
      @(negedge vif.clk);
    end

    if (vif.rst_n !== 1'b1) begin
      clear_sie_inputs();
      wait_for_reset_release();
      return;
    end

    // Start/update the current byte only on a falling edge. A continuous
    // transfer keeps VALID asserted; an initial/gapped transfer raises it.
    vif.sie_data = tr.data;
    vif.sie_sop  = tr.sop;
    vif.sie_eop  = tr.eop;

    if (tr.sop)
      packet_sof = tr.sof_packet;

    vif.sof_packet = packet_sof;
    vif.sie_valid  = 1'b1;

    // Check the values during the half-cycle before each possible SIE rising
    // edge. When both enables are high here, the following posedge is the
    // actual transfer edge (the PHY RTL samples old values at that posedge).
    wait_count = 0;
    forever begin
      // Evaluate the current half-cycle first. This is important for the
      // first byte, where the PISO pop/ready indication can already be high
      // on the falling edge that presents the byte.
      if (vif.rst_n !== 1'b1) begin
        clear_sie_inputs();
        wait_for_reset_release();
        return;
      end

      if ((vif.sie_clk_en === 1'b1) &&
          (vif.sie_ready  === 1'b1)) begin
        @(posedge vif.clk);
        break;
      end

      @(negedge vif.clk);
      wait_count++;
      if (wait_count >= 1000000) begin
        `uvm_fatal("PHY_DRV_TIMEOUT",
          $sformatf("Timeout waiting for SIE handshake: DATA=0x%02h SOP=%0b EOP=%0b VALID=%0b READY=%0b CLK_EN=%0b",
                    tr.data, tr.sop, tr.eop,
                    vif.sie_valid, vif.sie_ready, vif.sie_clk_en))
      end
    end

    // The byte has been accepted on the rising edge just observed.
    if (tr.eop) begin
      // Deassert VALID on the falling edge following the accepted final byte.
      // Keep SOF asserted until the complete physical EOP has left the PHY.
      @(negedge vif.clk);
      if (vif.rst_n !== 1'b1) begin
        clear_sie_inputs();
        wait_for_reset_release();
        return;
      end

      vif.sie_valid = 1'b0;
      vif.sie_sop   = 1'b0;
      vif.sie_eop   = 1'b0;

      // TX may already be active when the final SIE byte is accepted. Wait
      // until it is observed active and then until the PHY releases the bus.
      timeout_cycles = 0;
      while ((vif.tx_valid !== 1'b1) &&
             (vif.rst_n === 1'b1) &&
             (timeout_cycles < 1000000)) begin
        @(negedge vif.clk);
        timeout_cycles++;
      end

      if (vif.rst_n !== 1'b1) begin
        clear_sie_inputs();
        wait_for_reset_release();
        return;
      end

      if (vif.tx_valid !== 1'b1)
        `uvm_fatal("PHY_DRV_TIMEOUT", "TX never reached the USB bus")

      timeout_cycles = 0;
      while ((vif.tx_valid === 1'b1) &&
             (vif.rst_n === 1'b1) &&
             (timeout_cycles < 1000000)) begin
        @(negedge vif.clk);
        timeout_cycles++;
      end

      if (vif.rst_n !== 1'b1) begin
        clear_sie_inputs();
        wait_for_reset_release();
        return;
      end

      if (vif.tx_valid === 1'b1)
        `uvm_fatal("PHY_DRV_TIMEOUT", "TX packet never released the bus")

      vif.sof_packet = 1'b0;
      packet_sof = 1'b0;
    end
    else if (tr.valid_gap_cycles != 0) begin
      // A deliberate inter-byte gap is represented by VALID=0. Begin the
      // gap on the first falling edge after acceptance. The next transaction
      // waits for one more falling edge, so gap_wait is gap-1.
      @(negedge vif.clk);
      if (vif.rst_n !== 1'b1) begin
        clear_sie_inputs();
        wait_for_reset_release();
        return;
      end

      vif.sie_valid = 1'b0;
      vif.sie_sop   = 1'b0;
      vif.sie_eop   = 1'b0;

      gap_wait = tr.valid_gap_cycles - 1;
      repeat (gap_wait)
        @(negedge vif.clk);
    end
    driven_transactions++;

    `uvm_info("PHY_DRV",
      $sformatf("Accepted SIE transaction %0d: %s",
                driven_transactions, tr.convert2string()),
      UVM_MEDIUM)
  endtask

  function void report_phase(uvm_phase phase);
    super.report_phase(phase);

    `uvm_info("PHY_DRV_REPORT",
      $sformatf("Total accepted SIE transactions = %0d",
                driven_transactions),
      UVM_LOW)
  endfunction

endclass

