// ============================================================
// SIE sequencer
// ============================================================

class sie_sequencer extends uvm_sequencer #(usb_packet);

  `uvm_component_utils(sie_sequencer)

  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction

endclass


// ============================================================
// SIE TX driver
// ============================================================

class sie_driver extends uvm_driver #(usb_packet);

  `uvm_component_utils(sie_driver)

  virtual usb_if vif;

  uvm_analysis_port #(usb_packet) requested_ap;


  function new(string n, uvm_component p);

    super.new(n, p);

    requested_ap = new("requested_ap", this);

  endfunction


  function void build_phase(uvm_phase phase);

    super.build_phase(phase);

    if (!uvm_config_db#(virtual usb_if)::get(
          this,
          "",
          "vif",
          vif
        )) begin

      `uvm_fatal(
        "NOVIF",
        "SIE driver has no interface"
      )

    end

  endfunction


  task run_phase(uvm_phase phase);

    usb_packet p;

    int wait_cycles;

    forever begin

      seq_item_port.get_next_item(p);

      // Publish the requested packet to the scoreboard.

      requested_ap.write(p);

      if (p.data.size() == 0) begin

        `uvm_fatal(
          "EMPTY",
          "TX needs at least one byte"
        )

      end

      foreach (p.data[i]) begin

        @(negedge vif.clk);

        // Optional gap between bytes.

        if (i > 0 && p.gap_clks > 0) begin

          vif.sie_valid = 0;
          vif.sie_sop   = 0;
          vif.sie_eop   = 0;

          repeat (p.gap_clks)
            @(negedge vif.clk);

        end

        if (i == 0)
          p.present_cycle = vif.cycle_count;

        vif.sie_valid = 1;
        vif.sie_data  = p.data[i];

        vif.sie_sop = (i == 0);
        vif.sie_eop = (i == p.data.size() - 1);

        vif.sof = p.sof;

        wait_cycles = 0;

        // Count the transfer only on an enabled SIE edge
        // where reset is released and sie_ready is asserted.

        do begin

          @(posedge vif.clk);

          wait_cycles++;

          if (wait_cycles > 500000) begin

            `uvm_fatal(
              "TX_TIMEOUT",
              "SIE byte was not accepted"
            )

          end

        end while (
          !(vif.rst_n &&
            vif.sie_clk_en &&
            vif.sie_ready)
        );

      end

      @(negedge vif.clk);

      vif.sie_valid = 0;
      vif.sie_sop   = 0;
      vif.sie_eop   = 0;

      seq_item_port.item_done();

    end

  endtask

endclass


// ============================================================
// SIE monitor
//
// Observes:
//   - SIE-to-PHY accepted TX bytes
//   - PHY-to-SIE RX bytes and packet markers
//   - Individual RX error signals
//   - Internal combined rx_error verification tap
//
// Note:
//   vif.rx_error is no longer a phy_top output. It is connected
//   in top_tb.sv to the internal dut.RxError signal.
// ============================================================

class sie_monitor extends uvm_monitor;

  `uvm_component_utils(sie_monitor)

  virtual usb_if vif;

  uvm_analysis_port #(usb_packet) tx_ap;
  uvm_analysis_port #(usb_packet) rx_ap;


  // Fault-observation state used by the existing fault tests.

  bit fault_mode;

  bit saw_error;
  bit saw_stuff;
  bit saw_align;
  bit saw_line;
  bit saw_sync;
  bit saw_overflow;
  bit saw_active;
  bit saw_eop;

  int fault_active_rises;

  bit was_fault_active;

  byte unsigned fault_bytes[$];


  // ----------------------------------------------------------
  // Clear observations before a new fault scenario
  // ----------------------------------------------------------

  function void clear_fault_observation();

    saw_error    = 0;
    saw_stuff    = 0;
    saw_align    = 0;
    saw_line     = 0;
    saw_sync     = 0;
    saw_overflow = 0;
    saw_active   = 0;
    saw_eop      = 0;

    fault_active_rises = 0;
    was_fault_active   = 0;

    fault_bytes.delete();

  endfunction


  // ----------------------------------------------------------
  // Constructor
  // ----------------------------------------------------------

  function new(string n, uvm_component p);

    super.new(n, p);

    tx_ap = new("tx_ap", this);
    rx_ap = new("rx_ap", this);

  endfunction


  // ----------------------------------------------------------
  // Build phase
  // ----------------------------------------------------------

  function void build_phase(uvm_phase phase);

    super.build_phase(phase);

    if (!uvm_config_db#(virtual usb_if)::get(
          this,
          "",
          "vif",
          vif
        )) begin

      `uvm_fatal(
        "NOVIF",
        "SIE monitor has no interface"
      )

    end

  endfunction


  // ----------------------------------------------------------
  // Run phase
  // ----------------------------------------------------------

  task run_phase(uvm_phase phase);

    usb_packet tx;
    usb_packet rx;

    longint unsigned cycle;

    cycle = 0;

    forever begin

      @(posedge vif.clk);

      cycle++;

      // Reset and diagnostic traffic must not be collected
      // as ordinary scoreboard packets.

      if (!vif.rst_n || vif.diag_mode) begin

        tx = null;
        rx = null;

      end else if (vif.sie_clk_en) begin

        // ----------------------------------------------------
        // SIE-to-PHY accepted TX bytes
        // ----------------------------------------------------

        if (vif.sie_valid && vif.sie_ready) begin

          if (vif.sie_sop) begin

            if (tx != null) begin

              `uvm_error(
                "SIE",
                "SOP before preceding EOP"
              )

            end

            tx = usb_packet::type_id::create(
              "observed_tx"
            );

            // Use actual operating speed, not capability.
            //
            // An HS-capable device can operate at FS after
            // attach or chirp fallback.

            tx.speed = vif.phy_speed;

            tx.sof = vif.sof;

            tx.accept_cycle = cycle;

          end

          if (tx == null) begin

            `uvm_error(
              "SIE",
              "Accepted TX byte without SOP"
            )

          end else begin

            tx.data.push_back(vif.sie_data);

            if (vif.sie_eop) begin

              tx.last_accept_cycle = cycle;

              tx_ap.write(tx);

              tx = null;

            end

          end

        end


        // ----------------------------------------------------
        // PHY-to-SIE RX observation
        // ----------------------------------------------------

        if (fault_mode) begin

          // Count separate receive-active intervals during
          // a fault scenario.

          if (vif.rx_active && !was_fault_active)
            fault_active_rises++;

          was_fault_active = vif.rx_active;

          if (vif.rx_active)
            saw_active = 1;

          if (vif.rx_valid && vif.rx_eop)
            saw_eop = 1;

          if (vif.rx_valid)
            fault_bytes.push_back(vif.data_out);

          // Status signals can remain latched after a prior
          // packet. Attribute packet status to the current
          // active receive interval.

          if (vif.rx_active) begin

            // Internal combined error observation.
            if (vif.rx_error)
              saw_error = 1;

            // These individual status signals remain
            // phy_top outputs.

            if (vif.rx_stuff_err)
              saw_stuff = 1;

            if (vif.rx_align_err)
              saw_align = 1;

            if (vif.rx_line_err)
              saw_line = 1;

          end

          if (vif.rx_sync_err)
            saw_sync = 1;

          // Internal elastic-buffer overflow observation.

          if (vif.rx_eb_overflow)
            saw_overflow = 1;

          // Faulted traffic is handled by the fault test,
          // not published as an ordinary RX packet.

          rx = null;

        end else if (vif.rx_valid) begin

          // Normal packet assembly.

          if (vif.rx_sop) begin

            if (rx != null) begin

              `uvm_error(
                "RX",
                "SOP before preceding EOP"
              )

            end

            rx = usb_packet::type_id::create(
              "observed_rx"
            );

            // Use actual operating speed, not capability.

            rx.speed = vif.phy_speed;

          end

          if (rx == null) begin

            `uvm_error(
              "RX",
              "RX byte without SOP"
            )

          end else begin

            rx.data.push_back(vif.data_out);

            if (vif.rx_eop) begin

              rx_ap.write(rx);

              rx = null;

            end

          end

        end


        // During nominal traffic, the combined error tap
        // should not indicate an RX error.

        if (vif.rx_error && !fault_mode) begin

          `uvm_error(
            "RX_ERROR",
            "Unexpected internal RxError during nominal traffic"
          )

        end

      end

    end

  endtask

endclass


// ============================================================
// SIE agent
// ============================================================

class sie_agent extends uvm_agent;

  `uvm_component_utils(sie_agent)

  sie_sequencer sqr;
  sie_driver    drv;
  sie_monitor   mon;


  function new(string n, uvm_component p);

    super.new(n, p);

  endfunction


  function void build_phase(uvm_phase phase);

    super.build_phase(phase);

    sqr = sie_sequencer::type_id::create(
      "sqr",
      this
    );

    drv = sie_driver::type_id::create(
      "drv",
      this
    );

    mon = sie_monitor::type_id::create(
      "mon",
      this
    );

  endfunction


  function void connect_phase(uvm_phase phase);

    super.connect_phase(phase);

    drv.seq_item_port.connect(
      sqr.seq_item_export
    );

  endfunction

endclass
