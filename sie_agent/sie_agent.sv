// SIE UVM agent for the USB 2.0 PHY.
//
// Driver contract:
//   - Drive only on the falling edge of the PHY clock.
//   - Keep VALID/DATA/SOP/EOP stable until a clock-enable-qualified READY
//     handshake is sampled on a rising edge.
//   - READY is consumed only when sie_clk_en is asserted.
//   - gap_clks inserts an intentional PHY-clock gap between packet bytes.
//
// Monitor contract:
//   - TX accepted bytes are observed at the SIE handshake boundary.
//   - RX bytes are observed at the public SIE-facing outputs.
//   - Fault-mode observations are diagnostic records for negative tests; they
//     do not alter the normal TX/RX analysis transactions.

class sie_sequencer extends uvm_sequencer #(usb_packet);
  `uvm_component_utils(sie_sequencer)
  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction
endclass

class sie_driver extends uvm_driver #(usb_packet);
  `uvm_component_utils(sie_driver)

  virtual usb_if vif;
  uvm_analysis_port #(usb_packet) requested_ap;

  // Timeout is measured in PHY-clock cycles for each byte handshake.
  localparam int unsigned READY_TIMEOUT_CLKS = 500000;

  function new(string n, uvm_component p);
    super.new(n, p);
    requested_ap = new("requested_ap", this);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if (!uvm_config_db#(virtual usb_if)::get(this, "", "vif", vif))
      `uvm_fatal("NOVIF", "SIE driver has no virtual interface")
  endfunction

  task run_phase(uvm_phase phase);
    usb_packet p;
    int unsigned wait_cycles;
    bit accepted;

    forever begin
      seq_item_port.get_next_item(p);

      if (p == null)
        `uvm_fatal("NULL_ITEM", "SIE driver received a null packet")
      if (p.data.size() == 0)
        `uvm_fatal("EMPTY_PACKET", "SIE TX requires at least one byte")

      // Do not present a packet while reset is active or unknown.
      wait (vif.rst_n === 1'b1);

      foreach (p.data[i]) begin
        // All SIE stimulus changes are made away from the DUT sampling edge.
        @(negedge vif.clk);

        if (i > 0 && p.gap_clks != 0) begin
          vif.sie_valid = 1'b0;
          vif.sie_sop   = 1'b0;
          vif.sie_eop   = 1'b0;
          vif.sof       = 1'b0;
          repeat (p.gap_clks)
            @(negedge vif.clk);
        end

        vif.sie_data  = p.data[i];
        vif.sie_sop   = (i == 0);
        vif.sie_eop   = (i == (p.data.size() - 1));
        vif.sof       = p.sof;
        vif.sie_valid = 1'b1;

        // Capture the first presentation time before publishing the request.
        // This avoids analysis subscribers seeing an uninitialized timestamp.
        if (i == 0) begin
          p.present_cycle = vif.cycle_count;
          requested_ap.write(p);
        end

        wait_cycles = 0;
        accepted = 1'b0;

        // Keep the complete SIE beat unchanged until READY is sampled at a
        // SIE-enable edge. READY outside that edge is not a transfer.
        while (!accepted) begin
          @(posedge vif.clk);
          wait_cycles++;

          if (vif.rst_n !== 1'b1)
            `uvm_fatal("RESET_DURING_TX", "Reset asserted while an SIE byte was pending")

          if (vif.sie_clk_en === 1'b1) begin
            if (vif.sie_ready === 1'b1) begin
              accepted = 1'b1;
            end
            else if (vif.sie_ready !== 1'b0) begin
              `uvm_fatal("READY_X", "sie_ready is unknown at a SIE handshake edge")
            end
          end
          else if (vif.sie_clk_en !== 1'b0) begin
            `uvm_fatal("SIE_CLK_EN_X", "sie_clk_en is unknown while TX is active")
          end

          if (!accepted && wait_cycles >= READY_TIMEOUT_CLKS)
            `uvm_fatal("TX_TIMEOUT",
                       $sformatf("SIE byte %0d was not accepted within %0d PHY clocks",
                                 i, READY_TIMEOUT_CLKS))
        end
      end

      // Deassert the request after the final accepted byte. The PHY may still
      // be serializing the packet; send_tx() owns the separate wire-settling wait.
      @(negedge vif.clk);
      vif.sie_valid = 1'b0;
      vif.sie_sop   = 1'b0;
      vif.sie_eop   = 1'b0;
      vif.sof       = 1'b0;

      seq_item_port.item_done();
    end
  endtask
endclass

class sie_monitor extends uvm_monitor;
  `uvm_component_utils(sie_monitor)

  virtual usb_if vif;
  uvm_analysis_port #(usb_packet) tx_ap;
  uvm_analysis_port #(usb_packet) rx_ap;

  // Negative-test observation state. Tests explicitly clear and enable this
  // state around the fault stimulus they intend to characterize.
  bit fault_mode;
  bit saw_error, saw_stuff, saw_align, saw_line, saw_sync;
  bit saw_overflow, saw_active, saw_eop;
  int fault_active_rises;
  bit was_fault_active;
  byte unsigned fault_bytes[$];

  function new(string n, uvm_component p);
    super.new(n, p);
    tx_ap = new("tx_ap", this);
    rx_ap = new("rx_ap", this);
  endfunction

  function void clear_fault_observation();
    saw_error         = 1'b0;
    saw_stuff         = 1'b0;
    saw_align         = 1'b0;
    saw_line          = 1'b0;
    saw_sync          = 1'b0;
    saw_overflow      = 1'b0;
    saw_active        = 1'b0;
    saw_eop           = 1'b0;
    fault_active_rises = 0;
    was_fault_active  = 1'b0;
    fault_bytes.delete();
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if (!uvm_config_db#(virtual usb_if)::get(this, "", "vif", vif))
      `uvm_fatal("NOVIF", "SIE monitor has no virtual interface")
  endfunction

  task run_phase(uvm_phase phase);
    usb_packet tx;
    usb_packet rx;
    longint unsigned cycle;

    cycle = 0;
    tx = null;
    rx = null;

    forever begin
      @(posedge vif.clk);
      cycle++;

      if (vif.rst_n !== 1'b1 || vif.diag_mode === 1'b1) begin
        tx = null;
        rx = null;
        was_fault_active = 1'b0;
      end
      else if (vif.sie_clk_en === 1'b1) begin
        // TX: record only clock-enable-qualified handshakes.
        if (vif.sie_valid === 1'b1 && vif.sie_ready === 1'b1) begin
          if (vif.sie_sop === 1'b1) begin
            if (tx != null)
              `uvm_error("SIE_TX_SOP", "New SOP accepted before the previous TX packet ended")

            tx = usb_packet::type_id::create("observed_sie_tx");
            tx.speed = vif.phy_speed;
            tx.sof = vif.sof;
            tx.accept_cycle = cycle;
          end
          else if (tx == null) begin
            `uvm_error("SIE_TX_NO_SOP", "Accepted TX byte without an active packet/SOP")
          end

          if (tx != null) begin
            if ($isunknown({vif.sie_data, vif.sie_eop, vif.sof})) begin
              `uvm_error("SIE_TX_X", "Unknown TX payload or packet control at accepted handshake")
            end
            else begin
              tx.data.push_back(vif.sie_data);
              if (vif.sie_eop === 1'b1) begin
                tx.last_accept_cycle = cycle;
                tx_ap.write(tx);
                tx = null;
              end
            end
          end
        end
        else if ($isunknown({vif.sie_valid, vif.sie_ready})) begin
          `uvm_error("SIE_HANDSHAKE_X", "sie_valid or sie_ready is unknown at a SIE-enable edge")
        end

        // RX fault capture. Only capture status while the corresponding RX
        // transaction is active, except the separately stretched sync/overflow
        // indicators which can be observed at the SIE boundary.
        if (fault_mode) begin
          if (vif.rx_active === 1'b1 && !was_fault_active)
            fault_active_rises++;
          was_fault_active = (vif.rx_active === 1'b1);

          if (vif.rx_active === 1'b1) begin
            saw_active = 1'b1;
            if (vif.rx_error === 1'b1)     saw_error = 1'b1;
            if (vif.rx_stuff_err === 1'b1)  saw_stuff = 1'b1;
            if (vif.rx_align_err === 1'b1)  saw_align = 1'b1;
            if (vif.rx_line_err === 1'b1)   saw_line = 1'b1;
          end

          if (vif.rx_valid === 1'b1) begin
            fault_bytes.push_back(vif.data_out);
            if (vif.rx_eop === 1'b1)
              saw_eop = 1'b1;
          end

          if (vif.rx_sync_err === 1'b1)     saw_sync = 1'b1;
          if (vif.rx_eb_overflow === 1'b1)  saw_overflow = 1'b1;
          rx = null;
        end
        else begin
          was_fault_active = 1'b0;

          // RX: RxValid may have gaps inside a packet; RxActive identifies the
          // receive transaction and SOP/EOP identify the byte boundaries.
          if (vif.rx_valid === 1'b1) begin
            if (vif.rx_sop === 1'b1) begin
              if (rx != null)
                `uvm_error("SIE_RX_SOP", "New RX SOP observed before previous RX EOP")

              rx = usb_packet::type_id::create("observed_sie_rx");
              rx.speed = vif.phy_speed;
            end
            else if (rx == null) begin
              `uvm_error("SIE_RX_NO_SOP", "RX byte observed without an active packet/SOP")
            end

            if (rx != null) begin
              rx.data.push_back(vif.data_out);
              if (vif.rx_eop === 1'b1) begin
                rx_ap.write(rx);
                rx = null;
              end
            end
          end
          else if (vif.rx_valid !== 1'b0) begin
            `uvm_error("SIE_RX_VALID_X", "RxValid is unknown at the SIE observation edge")
          end

          if (vif.rx_error === 1'b1)
            `uvm_error("RX_ERROR", "Unexpected RxError during nominal traffic")
        end
      end
      else if (vif.sie_clk_en !== 1'b0) begin
        `uvm_error("SIE_CLK_EN_X", "sie_clk_en is unknown at the SIE monitor sampling edge")
      end
    end
  endtask
endclass

class sie_agent extends uvm_agent;
  `uvm_component_utils(sie_agent)

  sie_sequencer sqr;
  sie_driver drv;
  sie_monitor mon;

  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    sqr = sie_sequencer::type_id::create("sqr", this);
    drv = sie_driver::type_id::create("drv", this);
    mon = sie_monitor::type_id::create("mon", this);
  endfunction

  function void connect_phase(uvm_phase phase);
    super.connect_phase(phase);
    drv.seq_item_port.connect(sqr.seq_item_export);
  endfunction
endclass

