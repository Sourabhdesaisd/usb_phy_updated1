class phy_driver extends uvm_driver #(phy_transaction);

  `uvm_component_utils(phy_driver)

  // PHY virtual interface
  virtual usb_phy_if #(8) vif;

  // Agent configuration
  phy_agent_config cfg;

  // Accepted transaction counter
  int unsigned driven_transactions;
  bit packet_sof;

  // Tracks the SIE valid level last driven by this driver. This is needed
  // because the TX datapath is direct SIE-to-PISO (there is no TX FIFO).
  bit sie_valid_held;

  function new(string name = "phy_driver",
               uvm_component parent = null);
    super.new(name, parent);
    driven_transactions = 0;
    packet_sof           = 1'b0;
    sie_valid_held      = 1'b0;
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

      // Complete each item only after the corresponding SIE handshake.
      seq_item_port.item_done();
    end
  endtask

  // Initialize DUT inputs. No transaction is active during initialization.
  task drive_idle();
    @(vif.cb_drv);

    vif.cb_drv.usb_speed  <= cfg.speed;
    vif.cb_drv.sof_packet <= 1'b0;
    vif.cb_drv.sie_data   <= '0;
    vif.cb_drv.sie_valid  <= 1'b0;
    vif.cb_drv.sie_sop    <= 1'b0;
    vif.cb_drv.sie_eop    <= 1'b0;

    packet_sof      = 1'b0;
    sie_valid_held = 1'b0;
  endtask

  task wait_for_reset_release();
    @(vif.cb_drv);
    while (vif.cb_drv.rst_n !== 1'b1)
      @(vif.cb_drv);
  endtask

  // Drive one SIE byte and wait for the SIE clock-enable handshake.
  //
  // Important direct-PISO behavior:
  //   * For a zero-gap, non-EOP byte, VALID remains asserted after acceptance.
  //   * The next sequence item replaces DATA/SOP/EOP on the next PHY clock.
  //   * This avoids inserting a VALID-low bubble between consecutive bytes.
  //   * The actual transfer still occurs only when sie_clk_en && sie_ready.
  //   * For a requested nonzero gap, VALID is deasserted for the requested
  //     number of PHY clocks before the next byte is presented.
  task drive_transaction(phy_transaction tr);
    int unsigned wait_count;
    int unsigned gap_wait;

    if (tr.speed != cfg.speed) begin
      `uvm_fatal("PHY_DRV_SPEED",
        $sformatf("Transaction speed %0d does not match configured speed %0d",
                  tr.speed, cfg.speed))
    end

    if (tr.valid !== 1'b1)
      `uvm_fatal("PHY_DRV", "Invalid transaction: valid must be 1")

    // A deliberate first-byte delay or an inter-byte gap requires VALID low.
    // When there is no requested delay, do not drop VALID if the previous
    // non-EOP byte was accepted; update the byte fields while VALID stays high.
    if (tr.delay_cycles != 0) begin
      vif.cb_drv.sie_valid <= 1'b0;
      sie_valid_held = 1'b0;
      vif.cb_drv.sie_sop <= 1'b0;
      vif.cb_drv.sie_eop <= 1'b0;
      repeat (tr.delay_cycles)
        @(vif.cb_drv);
    end

    // Drive the next byte. For back-to-back zero-gap transfers, VALID remains
    // high and DATA/tags are replaced before the next SIE enable edge.
    @(vif.cb_drv);
    vif.cb_drv.sie_data <= tr.data;
    vif.cb_drv.sie_sop  <= tr.sop;
    vif.cb_drv.sie_eop  <= tr.eop;

    if (tr.sop)
      packet_sof = tr.sof_packet;

    vif.cb_drv.sof_packet <= packet_sof;
    vif.cb_drv.sie_valid  <= 1'b1;
    sie_valid_held = 1'b1;

    wait_count = 0;
    forever begin
      @(vif.cb_drv);
      wait_count++;

      if (vif.cb_drv.rst_n !== 1'b1) begin
        vif.cb_drv.sie_valid  <= 1'b0;
        vif.cb_drv.sie_sop    <= 1'b0;
        vif.cb_drv.sie_eop    <= 1'b0;
        vif.cb_drv.sof_packet <= 1'b0;
        packet_sof      = 1'b0;
        sie_valid_held = 1'b0;
        wait_for_reset_release();
        return;
      end

      // SIE transfer is qualified by the divided-clock enable.
      if (vif.cb_drv.sie_clk_en === 1'b1 &&
          vif.cb_drv.sie_ready  === 1'b1)
        break;

      if (wait_count >= 1000000) begin
        `uvm_fatal("PHY_DRV_TIMEOUT",
          $sformatf("Timeout waiting for SIE handshake: DATA=0x%02h SOP=%0b EOP=%0b VALID=%0b READY=%0b CLK_EN=%0b",
                    tr.data, tr.sop, tr.eop,
                    vif.cb_drv.sie_valid, vif.cb_drv.sie_ready,
                    vif.cb_drv.sie_clk_en))
      end
    end

    // The byte is accepted at this SIE enable edge.
    // Do not deassert VALID for a zero-gap non-final byte. Keeping it high
    // allows the next item to be presented without an artificial bubble.
    if (tr.eop) begin
      int unsigned timeout_cycles;

      vif.cb_drv.sie_valid <= 1'b0;
      vif.cb_drv.sie_sop   <= 1'b0;
      vif.cb_drv.sie_eop   <= 1'b0;
      sie_valid_held = 1'b0;

      // Keep SOF indication active until the physical packet/EOP completes.
      timeout_cycles = 0;
      while (vif.tx_valid !== 1'b1 && vif.rst_n === 1'b1 &&
             timeout_cycles < 1000000) begin
        @(vif.cb_drv);
        timeout_cycles++;
      end

      if (vif.rst_n !== 1'b1) begin
        vif.cb_drv.sof_packet <= 1'b0;
        packet_sof = 1'b0;
        wait_for_reset_release();
        return;
      end

      if (vif.tx_valid !== 1'b1)
        `uvm_fatal("PHY_DRV_TIMEOUT", "TX never reached the USB bus")

      timeout_cycles = 0;
      while (vif.tx_valid === 1'b1 && vif.rst_n === 1'b1 &&
             timeout_cycles < 1000000) begin
        @(vif.cb_drv);
        timeout_cycles++;
      end

      if (vif.rst_n !== 1'b1) begin
        vif.cb_drv.sof_packet <= 1'b0;
        packet_sof = 1'b0;
        wait_for_reset_release();
        return;
      end

      if (vif.tx_valid === 1'b1)
        `uvm_fatal("PHY_DRV_TIMEOUT", "TX packet never released the bus")

      vif.cb_drv.sof_packet <= 1'b0;
      packet_sof = 1'b0;
    end
    else if (tr.valid_gap_cycles != 0) begin
      // Intentional gap: deassert VALID only when the transaction requested
      // one. Account for the next task's drive edge so the requested gap is
      // not accidentally extended by one extra PHY clock.
      vif.cb_drv.sie_valid <= 1'b0;
      vif.cb_drv.sie_sop   <= 1'b0;
      vif.cb_drv.sie_eop   <= 1'b0;
      sie_valid_held = 1'b0;

      gap_wait = tr.valid_gap_cycles - 1;
      repeat (gap_wait)
        @(vif.cb_drv);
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

