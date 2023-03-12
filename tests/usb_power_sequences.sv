

class usb_power_sequence_base extends uvm_sequence #(usb_power_item);
  `uvm_object_utils(usb_power_sequence_base)

  localparam int unsigned PHY_CLK_PER_US = 480;
  localparam logic [1:0] LINE_SE0  = 2'b00;
  localparam logic [1:0] FS_J      = 2'b10;
  localparam logic [1:0] FS_K      = 2'b01;
  localparam logic [1:0] LS_J      = 2'b01;
  localparam logic [1:0] LS_K      = 2'b10;
  localparam logic [1:0] HS_IDLE   = 2'b00;

  function new(string name="usb_power_sequence_base");
    super.new(name);
  endfunction

  // One operation on the power sequencer. The driver applies line_state on
  // the next negedge, updates only the controls whose drive_* flag is set,
  // holds the operation for duration_clks and completes the item.
  protected task send_power_op(
      input logic [1:0] line_state,
      input int unsigned duration_clks,
      input bit drive_connect = 1'b0,
      input bit connect_value = 1'b0,
      input bit drive_squelch = 1'b0,
      input bit squelch_value = 1'b1,
      input bit drive_wakeup = 1'b0,
      input bit wakeup_value = 1'b0
  );
    usb_power_item req;

    req = usb_power_item::type_id::create("power_req");
    start_item(req);
    req.line_state     = line_state;
    req.duration_clks  = duration_clks;
    req.drive_connect  = drive_connect;
    req.connect_value  = connect_value;
    req.drive_squelch  = drive_squelch;
    req.squelch_value  = squelch_value;
    req.drive_wakeup   = drive_wakeup;
    req.wakeup_value   = wakeup_value;
    finish_item(req);
  endtask
endclass

// Host reset signaling. USB 2.0 §7.1.7.5 requires at least 10 ms of SE0
// for a downstream-port reset (TDRST). Set reset_us=50000 only when modelling
// the root-port TDRSTR requirement; that requirement is system/hub level.
// The sequence can leave SE0 asserted so an HS-capable device's chirp and the
// following hub chirp sequence can be orchestrated explicitly by the test.
class usb_power_reset_se0_seq extends usb_power_sequence_base;
  `uvm_object_utils(usb_power_reset_se0_seq)

  int unsigned reset_us;
  bit release_after_reset;
  logic [1:0] release_line;
  int unsigned release_clks;

  function new(string name="usb_power_reset_se0_seq");
    super.new(name);
    reset_us            = 10_000;
    release_after_reset = 1'b0;
    release_line        = FS_J;
    release_clks        = 16;
  endfunction

  task body();
    if (reset_us < 10_000)
      `uvm_fatal("PWR_SEQ_RESET_ARG",
        $sformatf("reset_us=%0d is below USB downstream reset minimum 10000 us",reset_us))

    send_power_op(LINE_SE0, reset_us*PHY_CLK_PER_US,
                  1'b0,1'b0, 1'b1,1'b1, 1'b1,1'b0);

    if (release_after_reset)
      send_power_op(release_line, release_clks,
                    1'b0,1'b0, 1'b1,1'b1, 1'b1,1'b0);
  endtask
endclass

// Host-side HS detection chirp sequence following the device's Chirp K.
// USB 2.0 defines six alternating hub chirps K-J-K-J-K-J. The default 45 us
// pulse width is inside the 40..60 us chirp-K/J interval. FS-level J/K coding
// is used for this low-frequency reset handshake, even for an HS-capable DUT.
class usb_power_hs_hub_chirp_seq extends usb_power_sequence_base;
  `uvm_object_utils(usb_power_hs_hub_chirp_seq)

  int unsigned chirp_us;
  bit finish_at_hs_idle;

  function new(string name="usb_power_hs_hub_chirp_seq");
    super.new(name);
    chirp_us           = 45;
    finish_at_hs_idle  = 1'b1;
  endfunction

  task body();
    logic [1:0] chirp_line;

    if (chirp_us < 40 || chirp_us > 60)
      `uvm_fatal("PWR_SEQ_CHIRP_ARG",
        $sformatf("Hub chirp pulse must be 40..60 us; got %0d us",chirp_us))

    for (int unsigned i=0; i<6; i++) begin
      chirp_line = ((i % 2) == 0) ? FS_K : FS_J;
      // hs_squelch=0 means the AFE reports a signal present.
      send_power_op(chirp_line, chirp_us*PHY_CLK_PER_US,
                    1'b0,1'b0, 1'b1,1'b0, 1'b0,1'b0);
    end

    if (finish_at_hs_idle)
      send_power_op(HS_IDLE, 16,
                    1'b0,1'b0, 1'b1,1'b1, 1'b0,1'b0);
  endtask
endclass

// FS/LS idle interval used to test Suspend entry. The test must independently
// observe suspended and control outputs after the >3 ms idle requirement.
class usb_power_fs_ls_suspend_idle_seq extends usb_power_sequence_base;
  `uvm_object_utils(usb_power_fs_ls_suspend_idle_seq)

  speed_t speed;
  int unsigned idle_us;

  function new(string name="usb_power_fs_ls_suspend_idle_seq");
    super.new(name);
    speed   = FS;
    idle_us = 3_050;
  endfunction

  task body();
    logic [1:0] j_line;

    if (speed == HS)
      `uvm_fatal("PWR_SEQ_FSLS_SCOPE","Use usb_power_hs_suspend_idle_seq for HS")
    if (idle_us <= 3_000)
      `uvm_fatal("PWR_SEQ_SUSP_ARG","FS/LS idle test interval must exceed 3000 us")

    j_line = (speed == LS) ? LS_J : FS_J;
    send_power_op(j_line, idle_us*PHY_CLK_PER_US,
                  1'b0,1'b0, 1'b1,1'b1, 1'b0,1'b0);
  endtask
endclass

// HS idle -> FS termination reversion -> line sample window. A J presented
// during the 100..875 us TWTRSTHS window classifies the event as Suspend;
// SE0 in that window classifies it as Reset. This sequence chooses J.
class usb_power_hs_suspend_idle_seq extends usb_power_sequence_base;
  `uvm_object_utils(usb_power_hs_suspend_idle_seq)

  int unsigned hs_idle_us;
  int unsigned sample_delay_us;

  function new(string name="usb_power_hs_suspend_idle_seq");
    super.new(name);
    hs_idle_us      = 3_060;
    sample_delay_us = 200;
  endfunction

  task body();
    if (hs_idle_us < 3_000 || hs_idle_us > 3_125)
      `uvm_fatal("PWR_SEQ_HS_IDLE_ARG",
        $sformatf("HS idle/revert interval must be 3000..3125 us, got %0d",hs_idle_us))
    if (sample_delay_us < 100 || sample_delay_us > 875)
      `uvm_fatal("PWR_SEQ_SAMPLE_ARG",
        $sformatf("Post-revert sample delay must be 100..875 us, got %0d",sample_delay_us))

    // HS idle is represented by SE0 with HS terminations on and no HS signal.
    send_power_op(HS_IDLE, hs_idle_us*PHY_CLK_PER_US,
                  1'b0,1'b0, 1'b1,1'b1, 1'b0,1'b0);

    // After termination reversion, the FS J level is used for suspend detect.
    send_power_op(FS_J, sample_delay_us*PHY_CLK_PER_US,
                  1'b0,1'b0, 1'b1,1'b1, 1'b0,1'b0);
  endtask
endclass

// Host resume for an FS- or LS-suspended device. The host must drive resume
// for at least 20 ms. End-of-resume is the low-speed EOP: two LS bit times
// (2*320 = 640 PHY clocks) of SE0 followed by the speed-specific J state.
class usb_power_host_resume_fs_ls_seq extends usb_power_sequence_base;
  `uvm_object_utils(usb_power_host_resume_fs_ls_seq)

  speed_t suspended_speed;
  int unsigned resume_us;
  int unsigned final_j_clks;

  function new(string name="usb_power_host_resume_fs_ls_seq");
    super.new(name);
    suspended_speed = FS;
    resume_us       = 20_000;
    final_j_clks    = 16;
  endfunction

  task body();
    logic [1:0] k_line, j_line;

    if (suspended_speed == HS)
      `uvm_fatal("PWR_SEQ_RESUME_SCOPE","Use usb_power_host_resume_hs_seq for HS-suspended device")
    if (resume_us < 20_000)
      `uvm_fatal("PWR_SEQ_RESUME_ARG","Host resume signaling must be at least 20000 us")

    k_line = (suspended_speed == LS) ? LS_K : FS_K;
    j_line = (suspended_speed == LS) ? LS_J : FS_J;

    send_power_op(k_line, resume_us*PHY_CLK_PER_US,
                  1'b0,1'b0, 1'b1,1'b1, 1'b0,1'b0);
    send_power_op(LINE_SE0, 640,
                  1'b0,1'b0, 1'b1,1'b1, 1'b0,1'b0);
    send_power_op(j_line, final_j_clks,
                  1'b0,1'b0, 1'b1,1'b1, 1'b0,1'b0);
  endtask
endclass

// Host resume for a device that was HS before Suspend. The HS device has
// reverted to FS termination during Suspend, so the resume K is FS K. The
// host ends resume by transitioning to HS idle (SE0); it does not send the
// FS/LS SE0-then-J end-of-resume pattern. The DUT must restore HS within
// two low-speed bit times (640 PHY clocks) after the K-to-SE0 transition.
class usb_power_host_resume_hs_seq extends usb_power_sequence_base;
  `uvm_object_utils(usb_power_host_resume_hs_seq)

  int unsigned resume_us;
  int unsigned hs_idle_clks;

  function new(string name="usb_power_host_resume_hs_seq");
    super.new(name);
    resume_us     = 20_000;
    hs_idle_clks  = 640;
  endfunction

  task body();
    if (resume_us < 20_000)
      `uvm_fatal("PWR_SEQ_RESUME_ARG","Host resume signaling must be at least 20000 us")
    if (hs_idle_clks == 0 || hs_idle_clks > 640)
      `uvm_fatal("PWR_SEQ_HS_EOR_ARG","HS end-of-resume observation interval must be 1..640 clocks")

    // FS K during the low-frequency resume phase after HS termination revert.
    send_power_op(FS_K, resume_us*PHY_CLK_PER_US,
                  1'b0,1'b0, 1'b1,1'b1, 1'b0,1'b0);

    // HS idle is the transition from resume K to SE0/idle; no final FS J.
    send_power_op(HS_IDLE, hs_idle_clks,
                  1'b0,1'b0, 1'b1,1'b1, 1'b0,1'b0);
  endtask
endclass

// Pulse the device's remote-wakeup request input. The caller must first
// establish Suspend and independently verify that at least 5 ms of continuous
// bus idle has elapsed. The DUT, not this sequence, generates resume_k_en.
class usb_power_remote_wakeup_request_seq extends usb_power_sequence_base;
  `uvm_object_utils(usb_power_remote_wakeup_request_seq)

  logic [1:0] suspended_bus_line;
  int unsigned request_clks;

  function new(string name="usb_power_remote_wakeup_request_seq");
    super.new(name);
    suspended_bus_line = FS_J;
    request_clks       = 8;
  endfunction

  task body();
    if (request_clks == 0)
      `uvm_fatal("PWR_SEQ_RWK_ARG","request_clks must be nonzero")

    send_power_op(suspended_bus_line, request_clks,
                  1'b0,1'b0, 1'b0,1'b1, 1'b1,1'b1);
    send_power_op(suspended_bus_line, 1,
                  1'b0,1'b0, 1'b0,1'b1, 1'b1,1'b0);
  endtask
endclass

// Digital squelch-control sequence. This drives the AFE's logic-level
// hs_squelch indication only; it is not an analog amplitude or crossover test.
class usb_power_squelch_state_seq extends usb_power_sequence_base;
  `uvm_object_utils(usb_power_squelch_state_seq)

  logic [1:0] line_state;
  bit squelch_value;
  int unsigned hold_clks;

  function new(string name="usb_power_squelch_state_seq");
    super.new(name);
    line_state    = HS_IDLE;
    squelch_value = 1'b1;
    hold_clks     = 480;
  endfunction

  task body();
    send_power_op(line_state, hold_clks,
                  1'b0,1'b0, 1'b1,squelch_value, 1'b0,1'b0);
  endtask
endclass

// Disconnect/reconnect controls. These model the board/device-attach input;
// they do not model USB VBUS analog thresholds.
class usb_power_connect_control_seq extends usb_power_sequence_base;
  `uvm_object_utils(usb_power_connect_control_seq)

  bit connect_value;
  logic [1:0] line_state;

  function new(string name="usb_power_connect_control_seq");
    super.new(name);
    connect_value = 1'b1;
    line_state    = FS_J;
  endfunction

  task body();
    send_power_op(line_state, 1,
                  1'b1,connect_value, 1'b0,1'b1, 1'b0,1'b0);
  endtask
endclass

