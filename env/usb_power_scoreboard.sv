// USB 2.0 PHY power/speed-control scoreboard.
//
// This checker consumes only public top-level observations published by
// usb_power_monitor in usb_power_agent.sv. It never reads DUT FSM state or
// hierarchical internal signals. It checks interface invariants and measured
// output pulse widths; stimulus-specific timing (reset/chirp sequence order,
// suspend-entry window, host resume timing, and exact remote-wakeup idle start)
// is additionally checked by the directed power tests using their stimulus
// timestamps.
//
// Include this file after usb_power_agent.sv and before usb_env.sv.

`uvm_analysis_imp_decl(_pwr_scb)

class usb_power_scoreboard extends uvm_scoreboard;
  `uvm_component_utils(usb_power_scoreboard)

  // 480 MHz PHY clock: one clock is approximately 2.083333 ns.
  localparam longint unsigned CLK_HZ       = 480_000_000;
  localparam longint unsigned CLKS_PER_US  = 480;
  localparam longint unsigned CHIRP_MIN_CLKS = 1_000 * CLKS_PER_US;
  localparam longint unsigned RWK_MIN_CLKS   = 1_000 * CLKS_PER_US;
  localparam longint unsigned RWK_MAX_CLKS   = 15_000 * CLKS_PER_US;

  uvm_analysis_imp_pwr_scb #(usb_power_status, usb_power_scoreboard) power_imp;

  usb_power_status last_status;
  bit              have_last;

  bit              chirp_active;
  longint unsigned chirp_start_cycle;
  int unsigned     chirp_pulse_count;

  bit              resume_active;
  longint unsigned resume_start_cycle;
  int unsigned     resume_pulse_count;

  int unsigned     observation_count;
  int unsigned     error_count;

  function new(string name, uvm_component parent);
    super.new(name, parent);
    power_imp          = new("power_imp", this);
    last_status        = null;
    have_last          = 0;
    chirp_active       = 0;
    chirp_start_cycle  = 0;
    chirp_pulse_count  = 0;
    resume_active      = 0;
    resume_start_cycle = 0;
    resume_pulse_count = 0;
    observation_count  = 0;
    error_count        = 0;
  endfunction

  // Centralized error reporting keeps an explicit count for the final summary.
  function void power_error(string tag, string message);
    error_count++;
    `uvm_error(tag, message)
  endfunction

  // Analysis callback. usb_power_monitor publishes a new transaction only
  // when one or more observed interface signals change.
  function void write_pwr_scb(usb_power_status p);
    longint unsigned pulse_width;

    if (p == null) begin
      power_error("PWR_NULL_OBS", "Null power-status transaction received");
      return;
    end

    observation_count++;

    // Interface integrity: the monitor samples after reset release.
    if ($isunknown({p.capability_speed, p.phy_speed,
                    p.connect_en, p.hs_squelch, p.wakeup_req,
                    p.pu_en, p.hs_term_en, p.chirp_k_en,
                    p.resume_k_en, p.suspended, p.bus_reset,
                    p.tx_valid, p.cdr_strobe, p.rx_active,
                    p.analog_line})) begin
      power_error("PWR_IF_X",
        $sformatf("Unknown/Z on power interface at cycle %0d", p.cycle));
      // Do not make temporal decisions using an unknown snapshot.
      return;
    end

    if (have_last && (p.cycle < last_status.cycle)) begin
      power_error("PWR_TIME_ORDER",
        $sformatf("Power observation time moved backward: previous=%0d current=%0d",
                  last_status.cycle, p.cycle));
      return;
    end

    // The pull-up and HS termination controls are mutually exclusive.
    if ((p.pu_en === 1'b1) && (p.hs_term_en === 1'b1)) begin
      power_error("PWR_TERM_OVERLAP",
        $sformatf("Pull-up and HS termination both enabled at cycle %0d", p.cycle));
    end

    // A device without HS capability must never enable HS termination or
    // produce its HS device chirp.
    if ((p.capability_speed != HS) &&
        ((p.hs_term_en === 1'b1) || (p.chirp_k_en === 1'b1))) begin
      power_error("PWR_NON_HS_CONTROL",
        $sformatf("HS termination/chirp asserted for capability speed %0d at cycle %0d",
                  p.capability_speed, p.cycle));
    end

    // Runtime HS speed is legal only for an HS-capable device. The inverse
    // relation is intentionally not checked here because phy_speed is a
    // SIE-clock-registered status and can lag the analog termination controls.
    if ((p.phy_speed == HS) && (p.capability_speed != HS)) begin
      power_error("PWR_ILLEGAL_HS_SPEED",
        $sformatf("phy_speed became HS on non-HS-capable device at cycle %0d", p.cycle));
    end
    if ((p.phy_speed == LS) && (p.capability_speed != LS)) begin
      power_error("PWR_ILLEGAL_LS_SPEED",
        $sformatf("phy_speed became LS but capability is %0d at cycle %0d",
                  p.capability_speed, p.cycle));
    end

    // Device Chirp K control contract: pull-up on, HS termination off,
    // and the speed/power controller indicates reset/chirp activity.
    if (p.chirp_k_en === 1'b1) begin
      if (p.pu_en !== 1'b1 || p.hs_term_en !== 1'b0) begin
        power_error("PWR_CHIRP_CTRL",
          $sformatf("Invalid device Chirp-K pull-up/termination combination at cycle %0d", p.cycle));
      end
      if (p.capability_speed != HS) begin
        power_error("PWR_CHIRP_CAP",
          $sformatf("Device Chirp K without HS capability at cycle %0d", p.cycle));
      end
    end

    // A remote-wakeup K is generated with the FS pull-up/termination setup;
    // it is distinct from the host-driven resume K seen on analog_line.
    if (p.resume_k_en === 1'b1) begin
      // suspended is a SIE-clock-registered status and can lag the immediate
      // analog control outputs by up to one SIE clock. Do not compare it in
      // the same sample as resume_k_en.
      if (p.pu_en !== 1'b1 || p.hs_term_en !== 1'b0) begin
        power_error("PWR_REMOTE_WAKE_CTRL",
          $sformatf("Invalid remote-wakeup K pull-up/termination combination at cycle %0d", p.cycle));
      end
    end

    if (p.suspended === 1'b1) begin
      if (p.pu_en !== 1'b1 || p.hs_term_en !== 1'b0) begin
        power_error("PWR_SUSPEND_CTRL",
          $sformatf("Invalid termination/pull-up controls while suspended at cycle %0d", p.cycle));
      end
    end

    // bus_reset is an SIE-clock-registered status output in phy_top. It is
    // deliberately not compared cycle-by-cycle with the immediate analog
    // control outputs (pu_en/hs_term_en), which can change before bus_reset.

    // Disconnect/soft-disconnect must remove the externally controlled
    // pull-up/termination/chirp/resume outputs. phy_speed is a status value
    // and is not required to become zero.
    if (p.connect_en === 1'b0) begin
      // pu_en/hs_term_en/chirp/resume are immediate control outputs. The
      // suspended and bus_reset status ports are SIE-clock registered, so
      // their final deassertion may occur up to one SIE clock later.
      if (p.pu_en !== 1'b0 || p.hs_term_en !== 1'b0 ||
          p.chirp_k_en !== 1'b0 || p.resume_k_en !== 1'b0) begin
        power_error("PWR_DISCONNECT_OUTPUTS",
          $sformatf("Power outputs remain active after connect_en=0 at cycle %0d", p.cycle));
      end
    end

    // Measure the device-generated Chirp-K pulse at the public chirp_k_en
    // output. USB 2.0 requires at least 1 ms; the reset-to-chirp-end deadline
    // is checked by the reset/chirp directed testcase, which timestamps T0.
    if ((p.chirp_k_en === 1'b1) && !chirp_active) begin
      chirp_active      = 1;
      chirp_start_cycle = p.cycle;
    end
    else if ((p.chirp_k_en === 1'b0) && chirp_active) begin
      pulse_width = p.cycle - chirp_start_cycle;
      chirp_active = 0;
      chirp_pulse_count++;
      if (pulse_width < CHIRP_MIN_CLKS) begin
        power_error("PWR_CHIRP_WIDTH_MIN",
          $sformatf("Device Chirp K width %0d clocks (%0d us) is below 1 ms",
                    pulse_width, pulse_width / CLKS_PER_US));
      end
      else begin
        `uvm_info("PWR_CHIRP_WIDTH",
          $sformatf("Device Chirp K width=%0d clocks (%0d us)",
                    pulse_width, pulse_width / CLKS_PER_US), UVM_MEDIUM)
      end
    end

    // Measure device-generated remote-wakeup K. USB 2.0 requires 1..15 ms.
    if ((p.resume_k_en === 1'b1) && !resume_active) begin
      if (!have_last || last_status.suspended !== 1'b1) begin
        power_error("PWR_REMOTE_WAKE_ENTRY",
          $sformatf("Remote-wakeup K asserted without preceding suspended state at cycle %0d",
                    p.cycle));
      end
      // wakeup_req may be a pulse: the speed-control FSM latches its rising
      // edge in rwu_pend, so it need not remain high for the full K interval.
      resume_active      = 1;
      resume_start_cycle = p.cycle;
    end
    else if ((p.resume_k_en === 1'b0) && resume_active) begin
      pulse_width = p.cycle - resume_start_cycle;
      resume_active = 0;
      resume_pulse_count++;
      if ((pulse_width < RWK_MIN_CLKS) || (pulse_width > RWK_MAX_CLKS)) begin
        power_error("PWR_REMOTE_WAKE_WIDTH",
          $sformatf("Remote-wakeup K width=%0d clocks (%0d us), required 1..15 ms",
                    pulse_width, pulse_width / CLKS_PER_US));
      end
      else begin
        `uvm_info("PWR_REMOTE_WAKE_WIDTH",
          $sformatf("Remote-wakeup K width=%0d clocks (%0d us)",
                    pulse_width, pulse_width / CLKS_PER_US), UVM_MEDIUM)
      end
    end

    // Save the previous public observation field-by-field. usb_power_status
    // intentionally has no uvm_field_* automation, so a bare copy() would not
    // reliably preserve its members.
    if (last_status == null)
      last_status = usb_power_status::type_id::create("last_power_status");
    last_status.cycle            = p.cycle;
    last_status.capability_speed = p.capability_speed;
    last_status.phy_speed        = p.phy_speed;
    last_status.connect_en       = p.connect_en;
    last_status.hs_squelch       = p.hs_squelch;
    last_status.wakeup_req       = p.wakeup_req;
    last_status.pu_en            = p.pu_en;
    last_status.hs_term_en       = p.hs_term_en;
    last_status.chirp_k_en       = p.chirp_k_en;
    last_status.resume_k_en      = p.resume_k_en;
    last_status.suspended        = p.suspended;
    last_status.bus_reset        = p.bus_reset;
    last_status.tx_valid         = p.tx_valid;
    last_status.cdr_strobe       = p.cdr_strobe;
    last_status.rx_active        = p.rx_active;
    last_status.analog_line      = p.analog_line;
    have_last = 1;
  endfunction

  function void check_phase(uvm_phase phase);
    super.check_phase(phase);

    if (chirp_active) begin
      power_error("PWR_CHIRP_INCOMPLETE",
        "Simulation ended while chirp_k_en was still asserted; Chirp-K pulse was not closed");
    end

    if (resume_active) begin
      power_error("PWR_REMOTE_WAKE_INCOMPLETE",
        "Simulation ended while resume_k_en was still asserted; remote-wakeup pulse was not closed");
    end
  endfunction

  function void report_phase(uvm_phase phase);
    super.report_phase(phase);
    `uvm_info("PWR_SCB_SUMMARY",
      $sformatf("Power observations=%0d, Chirp-K pulses=%0d, remote-wakeup K pulses=%0d, checker errors=%0d",
                observation_count, chirp_pulse_count, resume_pulse_count, error_count),
      UVM_LOW)
  endfunction
endclass

