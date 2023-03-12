// USB 2.0 PHY power / reset / line-control UVM agent.
//
// DUT RTL is not modified. This agent drives only public phy_top inputs:
//   rst_n, connect_en, hs_squelch, wakeup_req, analog_dp, analog_dm.
//
// IMPORTANT OWNERSHIP:
//   - Use PWR_DRIVE_LINE only when the usb_peer agent is idle. Both agents
//     ultimately control the external line stimulus; do not run them together.
//   - analog_dp/analog_dm are the external host/AFE-side digital pin levels.
//   - This agent does not generate analog amplitudes, jitter, slew or eye
//     waveforms. Those require an AMS/electrical testbench.
//   - The monitor observes public interface pins only. It does not access DUT
//     FSM state or hierarchical internal RTL signals.

`ifndef USB_POWER_AGENT_SV
`define USB_POWER_AGENT_SV

// -----------------------------------------------------------------------------
// Power-agent operation types
// -----------------------------------------------------------------------------
typedef enum logic [2:0] {
  PWR_SET_CONNECT       = 3'd0,
  PWR_SET_HS_SQUELCH     = 3'd1,
  PWR_SET_WAKEUP         = 3'd2,
  PWR_PULSE_WAKEUP       = 3'd3,
  PWR_DRIVE_LINE         = 3'd4,
  PWR_RELEASE_LINE       = 3'd5,
  PWR_SET_PHY_RESET      = 3'd6,
  PWR_WAIT_CYCLES        = 3'd7
} usb_power_op_e;

// -----------------------------------------------------------------------------
// Power control sequence item
// -----------------------------------------------------------------------------
class usb_power_item extends uvm_sequence_item;
  `uvm_object_utils_begin(usb_power_item)
    `uvm_field_enum(usb_power_op_e, op, UVM_DEFAULT)
    `uvm_field_int(value, UVM_DEFAULT)
    `uvm_field_int(line_code, UVM_DEFAULT)
    `uvm_field_int(hold_cycles, UVM_DEFAULT)
  `uvm_object_utils_end

  rand usb_power_op_e op;
  rand bit            value;
  rand logic [1:0]    line_code;   // {D+,D-}: 00=SE0, 01/10=K/J, 11=SE1
  rand int unsigned  hold_cycles;

  constraint c_hold_cycles {
    hold_cycles inside {[0:10_000_000]};
  }

  constraint c_line_code {
    line_code inside {2'b00, 2'b01, 2'b10, 2'b11};
  }

  function new(string name = "usb_power_item");
    super.new(name);
    op          = PWR_WAIT_CYCLES;
    value       = 1'b0;
    line_code   = 2'b00;
    hold_cycles = 1;
  endfunction
endclass

// -----------------------------------------------------------------------------
// Public power/status observation transaction
// -----------------------------------------------------------------------------
class usb_power_status extends uvm_sequence_item;
  `uvm_object_utils(usb_power_status)

  longint unsigned cycle;
  speed_t          capability_speed;
  speed_t          phy_speed;

  logic connect_en;
  logic hs_squelch;
  logic wakeup_req;

  logic pu_en;
  logic hs_term_en;
  logic chirp_k_en;
  logic resume_k_en;
  logic suspended;
  logic bus_reset;

  logic tx_valid;
  logic cdr_strobe;
  logic rx_active;
  logic [1:0] analog_line;

  function new(string name = "usb_power_status");
    super.new(name);
  endfunction
endclass

// -----------------------------------------------------------------------------
// Power sequencer
// -----------------------------------------------------------------------------
class usb_power_sequencer extends uvm_sequencer #(usb_power_item);
  `uvm_component_utils(usb_power_sequencer)

  function new(string name = "usb_power_sequencer",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction
endclass

// -----------------------------------------------------------------------------
// Power driver
// -----------------------------------------------------------------------------
class usb_power_driver extends uvm_driver #(usb_power_item);
  `uvm_component_utils(usb_power_driver)

  virtual usb_if vif;

  function new(string name = "usb_power_driver",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);

    if (!uvm_config_db#(virtual usb_if)::get(this, "", "vif", vif)) begin
      `uvm_fatal("PWR_DRV_NOVIF",
        "usb_power_driver: virtual interface 'vif' was not configured")
    end
  endfunction

  // Return the physical J line code for the configured device capability.
  // LS reverses J/K relative to FS/HS.
  function automatic logic [1:0] get_idle_j_code();
    if (vif.speed == LS)
      return 2'b01;
    else
      return 2'b10;
  endfunction

  task automatic wait_phy_clocks(input int unsigned count);
    int unsigned n;
    for (n = 0; n < count; n++)
      @(negedge vif.clk);
  endtask

  task run_phase(uvm_phase phase);
    usb_power_item req;

    // Do not initialize DUT reset or power inputs here. top_tb owns safe
    // initialization; directed sequences explicitly change them afterward.
    forever begin
      seq_item_port.get_next_item(req);

      if (req == null) begin
        `uvm_error("PWR_DRV_NULL", "Received a null usb_power_item")
        seq_item_port.item_done();
      end
      else begin
        // Drive on the falling edge. The DUT samples controls on rising edges.
        @(negedge vif.clk);

        case (req.op)
          PWR_SET_CONNECT: begin
            vif.connect_en = req.value;
            `uvm_info("PWR_DRIVE",
              $sformatf("connect_en=%0b at cycle %0d",
                        req.value, vif.cycle_count), UVM_MEDIUM)
            wait_phy_clocks(req.hold_cycles);
          end

          PWR_SET_HS_SQUELCH: begin
            vif.hs_squelch = req.value;
            `uvm_info("PWR_DRIVE",
              $sformatf("hs_squelch=%0b (1=no HS signal) at cycle %0d",
                        req.value, vif.cycle_count), UVM_MEDIUM)
            wait_phy_clocks(req.hold_cycles);
          end

          PWR_SET_WAKEUP: begin
            vif.wakeup_req = req.value;
            `uvm_info("PWR_DRIVE",
              $sformatf("wakeup_req=%0b at cycle %0d",
                        req.value, vif.cycle_count), UVM_MEDIUM)
            wait_phy_clocks(req.hold_cycles);
          end

          PWR_PULSE_WAKEUP: begin
            // The speed-control FSM captures a rising edge and latches it.
            // A short pulse is sufficient; do not hold wakeup_req for the
            // complete 1..15 ms resume-K interval.
            vif.wakeup_req = 1'b1;
            wait_phy_clocks((req.hold_cycles == 0) ? 1 : req.hold_cycles);
            vif.wakeup_req = 1'b0;
            `uvm_info("PWR_DRIVE",
              $sformatf("wakeup_req pulse completed at cycle %0d",
                        vif.cycle_count), UVM_MEDIUM)
          end

          PWR_DRIVE_LINE: begin
            // Raw physical {D+,D-} levels. Examples for FS/HS-capable device:
            //   SE0=00, J=10, K=01. For LS, J/K are reversed.
            // The line remains at this level until another line operation.
            vif.analog_dp = req.line_code[1];
            vif.analog_dm = req.line_code[0];
            `uvm_info("PWR_LINE",
              $sformatf("Drive external line {DP,DM}=%b for requested %0d clocks (cycle %0d)",
                        req.line_code, req.hold_cycles, vif.cycle_count), UVM_MEDIUM)
            wait_phy_clocks(req.hold_cycles);
          end

          PWR_RELEASE_LINE: begin
            // Return the external line to device-capability-specific J.
            {vif.analog_dp, vif.analog_dm} = get_idle_j_code();
            `uvm_info("PWR_LINE",
              $sformatf("Release external stimulus to J={DP,DM}=%b at cycle %0d",
                        get_idle_j_code(), vif.cycle_count), UVM_MEDIUM)
            wait_phy_clocks(req.hold_cycles);
          end

          PWR_SET_PHY_RESET: begin
            // This is the chip-level active-low reset, NOT USB bus reset.
            // USB bus reset is generated with PWR_DRIVE_LINE using SE0.
            vif.rst_n = req.value;
            `uvm_info("PWR_RESET",
              $sformatf("rst_n=%0b at cycle %0d",
                        req.value, vif.cycle_count), UVM_MEDIUM)
            wait_phy_clocks(req.hold_cycles);
          end

          PWR_WAIT_CYCLES: begin
            wait_phy_clocks(req.hold_cycles);
          end

          default: begin
            `uvm_error("PWR_DRV_BAD_OP",
              $sformatf("Unsupported power operation %0d", req.op))
          end
        endcase

        seq_item_port.item_done();
      end
    end
  endtask
endclass

// -----------------------------------------------------------------------------
// Power monitor
// -----------------------------------------------------------------------------
class usb_power_monitor extends uvm_monitor;
  `uvm_component_utils(usb_power_monitor)

  virtual usb_if vif;
  uvm_analysis_port #(usb_power_status) ap;

  // Snapshot is 18 bits:
  // cap_speed[1:0], phy_speed[1:0], 3 inputs, 5 power outputs,
  // bus_reset, tx_valid, cdr_strobe, rx_active and analog DP/DM.
  logic [17:0] last_snapshot;
  bit          have_snapshot;
  longint unsigned sample_count;

  function new(string name = "usb_power_monitor",
               uvm_component parent = null);
    super.new(name, parent);
    ap             = new("ap", this);
    last_snapshot  = 'x;
    have_snapshot = 1'b0;
    sample_count  = 0;
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);

    if (!uvm_config_db#(virtual usb_if)::get(this, "", "vif", vif)) begin
      `uvm_fatal("PWR_MON_NOVIF",
        "usb_power_monitor: virtual interface 'vif' was not configured")
    end
  endfunction

  task run_phase(uvm_phase phase);
    usb_power_status tr;
    logic [17:0] current_snapshot;

    forever begin
      // Sample on the rising edge. Power-driver stimulus is changed on the
      // falling edge, leaving half a cycle of setup before DUT sampling.
      @(posedge vif.clk);
      sample_count++;

      if (vif.rst_n !== 1'b1) begin
        have_snapshot = 1'b0;
        last_snapshot = 'x;
      end
      else begin
        current_snapshot = {
          vif.speed,
          vif.phy_speed,
          vif.connect_en,
          vif.hs_squelch,
          vif.wakeup_req,
          vif.pu_en,
          vif.hs_term_en,
          vif.chirp_k_en,
          vif.resume_k_en,
          vif.suspended,
          vif.rx_bus_reset,
          vif.tx_valid,
          vif.cdr_strobe,
          vif.rx_active,
          vif.analog_dp,
          vif.analog_dm
        };

        // Publish the first valid sample and every subsequent transition.
        // This captures pulse start/end cycle boundaries without flooding the
        // analysis FIFOs with 480 million transactions per second.
        if (!have_snapshot || (current_snapshot !== last_snapshot)) begin
          tr = usb_power_status::type_id::create("power_status", this);

          tr.cycle            = vif.cycle_count;
          tr.capability_speed = vif.speed;
          tr.phy_speed        = vif.phy_speed;
          tr.connect_en       = vif.connect_en;
          tr.hs_squelch       = vif.hs_squelch;
          tr.wakeup_req       = vif.wakeup_req;
          tr.pu_en            = vif.pu_en;
          tr.hs_term_en       = vif.hs_term_en;
          tr.chirp_k_en       = vif.chirp_k_en;
          tr.resume_k_en      = vif.resume_k_en;
          tr.suspended        = vif.suspended;
          tr.bus_reset        = vif.rx_bus_reset;
          tr.tx_valid         = vif.tx_valid;
          tr.cdr_strobe       = vif.cdr_strobe;
          tr.rx_active        = vif.rx_active;
          tr.analog_line      = {vif.analog_dp, vif.analog_dm};

          ap.write(tr);
          last_snapshot = current_snapshot;
          have_snapshot = 1'b1;
        end
      end
    end
  endtask

  function void report_phase(uvm_phase phase);
    super.report_phase(phase);
    `uvm_info("PWR_MON_SUMMARY",
      $sformatf("Power monitor rising-edge samples=%0d", sample_count),
      UVM_LOW)
  endfunction
endclass

// -----------------------------------------------------------------------------
// Composite power agent
// -----------------------------------------------------------------------------
class usb_power_agent extends uvm_agent;
  `uvm_component_utils(usb_power_agent)

  usb_power_sequencer seqr;
  usb_power_driver    drv;
  usb_power_monitor   mon;

  function new(string name = "usb_power_agent",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    uvm_active_passive_enum is_active;

    super.build_phase(phase);
    is_active = UVM_ACTIVE;
    void'(uvm_config_db#(uvm_active_passive_enum)::get(
      this, "", "is_active", is_active));

    // Monitor is always present so all tests get power/status observation.
    mon = usb_power_monitor::type_id::create("mon", this);

    if (is_active == UVM_ACTIVE) begin
      seqr = usb_power_sequencer::type_id::create("seqr", this);
      drv  = usb_power_driver::type_id::create("drv", this);
    end
  endfunction

  function void connect_phase(uvm_phase phase);
    super.connect_phase(phase);
    if (get_is_active() == UVM_ACTIVE)
      drv.seq_item_port.connect(seqr.seq_item_export);
  endfunction
endclass

// -----------------------------------------------------------------------------
// Generic one-operation sequence. Directed tests set op/value/line_code and
// hold_cycles, then start this sequence on env.power.seqr.
// -----------------------------------------------------------------------------
class usb_power_op_seq extends uvm_sequence #(usb_power_item);
  `uvm_object_utils(usb_power_op_seq)

  usb_power_op_e op;
  bit            value;
  logic [1:0]    line_code;
  int unsigned   hold_cycles;

  function new(string name = "usb_power_op_seq");
    super.new(name);
    op          = PWR_WAIT_CYCLES;
    value       = 1'b0;
    line_code   = 2'b00;
    hold_cycles = 1;
  endfunction

  task body();
    usb_power_item req;
    req = usb_power_item::type_id::create("req");
    start_item(req);
    req.op          = op;
    req.value       = value;
    req.line_code   = line_code;
    req.hold_cycles = hold_cycles;
    finish_item(req);
  endtask
endclass

`endif // USB_POWER_AGENT_SV

