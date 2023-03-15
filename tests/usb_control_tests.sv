// ============================================================
// USB PHY control tests
//
// Classes:
//   usb_phy_attach_chirp_integration_test
//   usb_phy_suspend_resume_wakeup_test
//   usb_phy_hs_test_modes_test
//   usb_phy_control_rx_drain_test
//
// This file uses the existing package timescale and environment.
// ============================================================


// ============================================================
// Attach, reset, chirp and fallback test
// ============================================================

class usb_phy_attach_chirp_integration_test extends usb_base_test;

  `uvm_component_utils(usb_phy_attach_chirp_integration_test)

  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction


  task bad_hub_chirp(int kind);

    int guard;
    int count;

    vif.diag_mode = 1;
    env.sie.mon.fault_mode = 1;

    @(negedge vif.clk);

    vif.rst_n      = 0;
    vif.connect_en = 0;
    vif.hs_squelch = 1;

    {vif.analog_dp, vif.analog_dm} = 2'b10;

    repeat (24)
      @(negedge vif.clk);

    vif.rst_n      = 1;
    vif.connect_en = 1;

    repeat (80)
      @(negedge vif.clk);

    {vif.analog_dp, vif.analog_dm} = 2'b00;

    guard = 0;

    while (vif.chirp_k_en !== 1'b1 &&
           guard < 480 * 20) begin
      @(negedge vif.clk);
      guard++;
    end

    if (vif.chirp_k_en !== 1'b1) begin
      `uvm_fatal(
        "BAD_CHIRP_START",
        "Device Chirp K did not start"
      )
    end

    guard = 0;

    while (vif.chirp_k_en === 1'b1 &&
           guard < 480 * 1500) begin
      @(negedge vif.clk);
      guard++;
    end

    if (vif.chirp_k_en !== 1'b0) begin
      `uvm_fatal(
        "BAD_CHIRP_END",
        "Device Chirp K did not stop"
      )
    end

    {vif.analog_dp, vif.analog_dm} = 2'b00;

    repeat (480 * 5)
      @(negedge vif.clk);

    count = (kind == 0) ? 3 :
            (kind == 1) ? 4 :
                          6;

    for (int i = 0; i < count; i++) begin

      if (kind == 1) begin
        {vif.analog_dp, vif.analog_dm} =
          (i % 2 == 0) ? 2'b10 : 2'b01;
      end else begin
        {vif.analog_dp, vif.analog_dm} =
          (i % 2 == 0) ? 2'b01 : 2'b10;
      end

      if (kind == 2)
        repeat (480) @(negedge vif.clk);
      else
        repeat (480 * 40) @(negedge vif.clk);

      if (vif.phy_speed === HS ||
          vif.hs_term_en === 1'b1) begin

        `uvm_error(
          "BAD_CHIRP_ACCEPT",
          $sformatf(
            "Invalid hub chirp sequence %0d caused HS entry",
            kind
          )
        )

      end

    end

    {vif.analog_dp, vif.analog_dm} = 2'b10;

    repeat (480 * 2100)
      @(negedge vif.clk);

    if (vif.phy_speed !== FS ||
        vif.pu_en !== 1'b1 ||
        vif.hs_term_en !== 1'b0) begin

      `uvm_error(
        "BAD_CHIRP_FALLBACK",
        $sformatf(
          "Invalid chirp sequence %0d did not result in FS fallback",
          kind
        )
      )

    end

    vif.diag_mode = 0;
    env.sie.mon.fault_mode = 0;

  endtask


  task run_phase(uvm_phase phase);

    int guard;

    realtime start_k;
    realtime end_k;
    realtime clk_start;
    realtime clk_period_ns;
    realtime chirp_duration_us;

    phase.raise_objection(this);

    initialize();

    if (vif.speed == HS) begin

      if (vif.phy_speed !== HS ||
          vif.pu_en !== 1'b0 ||
          vif.hs_term_en !== 1'b1) begin

        `uvm_error(
          "ATTACH_HS",
          "Successful initialization did not enter HS"
        )

      end

    end else begin

      if (vif.phy_speed !== vif.speed ||
          vif.pu_en !== 1'b1 ||
          vif.hs_term_en !== 1'b0) begin

        `uvm_error(
          "ATTACH_FSLS",
          "LS/FS attach state or operating speed is incorrect"
        )

      end

    end

    send_rx(packet(8'h35, 3));
    send_tx(packet(8'h69, 3));

    // LS/FS bus reset.

    if (vif.speed != HS) begin

      @(negedge vif.clk);

      {vif.analog_dp, vif.analog_dm} = 2'b00;

      repeat (480 * 5)
        @(negedge vif.clk);

      if (vif.rx_bus_reset !== 1'b1 ||
          vif.chirp_k_en !== 1'b0) begin

        `uvm_error(
          "FSLS_BUS_RESET",
          "Expected LS/FS bus reset without HS chirp"
        )

      end

      {vif.analog_dp, vif.analog_dm} =
        usb_model::symbol(vif.speed, 1);

      repeat (480 * 5)
        @(negedge vif.clk);

      if (vif.rx_bus_reset !== 1'b0 ||
          vif.phy_speed !== vif.speed) begin

        `uvm_error(
          "FSLS_RESET_RELEASE",
          "Bus reset did not clear or operating speed changed"
        )

      end

      send_rx(packet(8'h96, 3));

    end

    // HS chirp timing and no-response fallback.

    if (vif.speed == HS) begin

      vif.diag_mode = 1;
      env.sie.mon.fault_mode = 1;

      @(negedge vif.clk);

      vif.rst_n      = 0;
      vif.connect_en = 0;
      vif.hs_squelch = 1;

      {vif.analog_dp, vif.analog_dm} = 2'b10;

      repeat (24)
        @(negedge vif.clk);

      vif.rst_n      = 1;
      vif.connect_en = 1;

      repeat (80)
        @(negedge vif.clk);

      if (vif.phy_speed !== FS ||
          vif.pu_en !== 1'b1 ||
          vif.hs_term_en !== 1'b0) begin

        `uvm_error(
          "ATTACH_HS_CAP",
          "HS-capable device did not initially attach at FS"
        )

      end

      {vif.analog_dp, vif.analog_dm} = 2'b00;

      guard = 0;

      while (vif.chirp_k_en !== 1'b1 &&
             guard < 480 * 20) begin
        @(negedge vif.clk);
        guard++;
      end

      if (vif.chirp_k_en !== 1'b1) begin
        `uvm_fatal(
          "CHIRP_START",
          "Device Chirp K did not start after reset"
        )
      end

      start_k = $realtime;
      guard = 0;

      while (vif.chirp_k_en === 1'b1 &&
             guard < 480 * 1500) begin
        @(negedge vif.clk);
        guard++;
      end

      end_k = $realtime;

      if (vif.chirp_k_en !== 1'b0) begin
        `uvm_fatal(
          "CHIRP_END",
          "Device Chirp K did not stop"
        )
      end

      chirp_duration_us = (end_k - start_k) / 1us;

      @(negedge vif.clk);
      clk_start = $realtime;

      @(negedge vif.clk);
      clk_period_ns = ($realtime - clk_start) / 1ns;

      `uvm_info(
        "CHIRP_DIAG",
        $sformatf(
          "PHY clock period=%0.6f ns, chirp duration=%0.3f us, chirp clock count=%0d",
          clk_period_ns,
          chirp_duration_us,
          guard
        ),
        UVM_LOW
      )

      if (clk_period_ns < 2.073 ||
          clk_period_ns > 2.093) begin

        `uvm_error(
          "PHY_CLOCK",
          $sformatf(
            "Expected approximately 2.083 ns PHY clock period; measured %0.6f ns",
            clk_period_ns
          )
        )

      end

      if (chirp_duration_us < 1000.0 ||
          chirp_duration_us > 1300.0) begin

        `uvm_error(
          "CHIRP_DURATION",
          $sformatf(
            "Device K duration=%0.3f us; expected 1000 to 1300 us for this test",
            chirp_duration_us
          )
        )

      end

      {vif.analog_dp, vif.analog_dm} = 2'b10;

      repeat (480 * 2100)
        @(negedge vif.clk);

      if (vif.phy_speed !== FS ||
          vif.hs_term_en !== 1'b0 ||
          vif.pu_en !== 1'b1) begin

        `uvm_error(
          "CHIRP_FALLBACK",
          "No-response chirp did not return to FS"
        )

      end

      vif.diag_mode = 0;
      env.sie.mon.fault_mode = 0;

      bad_hub_chirp(0);
      bad_hub_chirp(1);
      bad_hub_chirp(2);

    end

    @(negedge vif.clk);

    vif.connect_en = 0;

    repeat (20)
      @(negedge vif.clk);

    if (vif.pu_en !== 1'b0 ||
        vif.hs_term_en !== 1'b0) begin

      `uvm_error(
        "DETACH",
        "Pull-up or HS termination was not released on disconnect"
      )

    end

    phase.drop_objection(this);

  endtask

endclass


// ============================================================
// Suspend, host resume and remote wakeup
// ============================================================

class usb_phy_suspend_resume_wakeup_test extends usb_base_test;

  `uvm_component_utils(usb_phy_suspend_resume_wakeup_test)

  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction


  task wait_suspend();

    int guard;

    if (vif.speed == HS) begin

      vif.hs_squelch = 1;
      {vif.analog_dp, vif.analog_dm} = 2'b00;

      guard = 0;

      while (vif.hs_term_en === 1'b1 &&
             guard < 480 * 3200) begin
        @(negedge vif.clk);
        guard++;
      end

      if (vif.hs_term_en !== 1'b0) begin
        `uvm_fatal(
          "HS_REVERT",
          "HS did not revert after the expected idle interval"
        )
      end

      {vif.analog_dp, vif.analog_dm} = 2'b10;

    end

    guard = 0;

    while (vif.suspended !== 1'b1 &&
           guard < 480 * 3300) begin
      @(negedge vif.clk);
      guard++;
    end

    if (vif.suspended !== 1'b1) begin
      `uvm_fatal(
        "SUSPEND",
        "Suspend did not assert within the test timeout"
      )
    end

  endtask


  task hold_resume_se0_and_check_hs(string scenario);

    realtime se0_start;
    realtime hs_seen_time;
    realtime elapsed_ns;

    bit hs_seen;

    se0_start    = $realtime;
    hs_seen_time = 0.0;
    elapsed_ns   = 0.0;
    hs_seen      = 0;

    if (vif.speed == HS) begin

      if (vif.hs_term_en !== 1'b0)
        `uvm_error(
          "HS_RESUME_START",
          $sformatf(
            "%s: expected HS termination disabled at K-to-SE0; hs_term_en=%b",
            scenario,
            vif.hs_term_en
          )
        )

      if (vif.pu_en !== 1'b1)
        `uvm_error(
          "HS_RESUME_PULLUP_START",
          $sformatf(
            "%s: expected FS pull-up enabled at K-to-SE0; pu_en=%b",
            scenario,
            vif.pu_en
          )
        )

    end

    for (int cycle = 1; cycle <= 640; cycle++) begin

      @(negedge vif.clk);

      if (vif.speed == HS &&
          !hs_seen &&
          vif.hs_term_en === 1'b1) begin

        hs_seen      = 1;
        hs_seen_time = $realtime;
        elapsed_ns   = (hs_seen_time - se0_start) / 1ns;

        `uvm_info(
          "HS_RESUME_TIMING",
          $sformatf(
            "%s: hs_term_en observed after %0.6f ns at PHY clock %0d",
            scenario,
            elapsed_ns,
            cycle
          ),
          UVM_LOW
        )

      end

    end

    if (vif.speed == HS) begin

      if (!hs_seen)
        `uvm_error(
          "HS_RESUME_DEADLINE",
          $sformatf(
            "%s: hs_term_en not observed within 640 clocks",
            scenario
          )
        )

      else if (elapsed_ns > 1333.334)
        `uvm_error(
          "HS_RESUME_LATE",
          $sformatf(
            "%s: hs_term_en observed after %0.6f ns",
            scenario,
            elapsed_ns
          )
        )

      else if (vif.hs_term_en !== 1'b1 ||
               vif.pu_en !== 1'b0)
        `uvm_error(
          "HS_RESUME_UNSTABLE",
          $sformatf(
            "%s: expected hs_term_en=1 and pu_en=0; got %b %b",
            scenario,
            vif.hs_term_en,
            vif.pu_en
          )
        )

      else
        `uvm_info(
          "HS_RESUME_PASS",
          $sformatf(
            "%s: HS termination observed after %0.6f ns",
            scenario,
            elapsed_ns
          ),
          UVM_LOW
        )

    end

  endtask


  // ----------------------------------------------------------
  // False resume and disconnect while suspended
  // ----------------------------------------------------------

  task check_false_resume_and_disconnect();

    logic [1:0] j_state;
    logic [1:0] k_state;

    int guard;

    j_state = (vif.speed == LS) ? 2'b01 : 2'b10;
    k_state = (vif.speed == LS) ? 2'b10 : 2'b01;

    `uvm_info(
      "FALSE_RESUME",
      $sformatf(
        "Starting false-resume scenario at speed=%0d",
        vif.speed
      ),
      UVM_LOW
    )

    wait_suspend();

    if (vif.suspended !== 1'b1) begin
      `uvm_fatal(
        "FALSE_RESUME_SETUP",
        "Device was not suspended before false-resume stimulus"
      )
    end

    // Host drives K until the controller leaves suspend.

    @(negedge vif.clk);

    {vif.analog_dp, vif.analog_dm} = k_state;

    guard = 0;

    while (vif.suspended !== 1'b0 &&
           guard < 480 * 20) begin
      @(negedge vif.clk);
      guard++;
    end

    if (vif.suspended !== 1'b0) begin
      `uvm_fatal(
        "FALSE_RESUME_K",
        "Qualified host K did not cause suspended to deassert"
      )
    end

    `uvm_info(
      "FALSE_RESUME_K",
      "Qualified host K detected; suspended deasserted",
      UVM_LOW
    )

    // Return to J without driving resume-ending SE0.

    @(negedge vif.clk);

    {vif.analog_dp, vif.analog_dm} = j_state;

    guard = 0;

    while (vif.suspended !== 1'b1 &&
           guard < 480 * 20) begin
      @(negedge vif.clk);
      guard++;
    end

    if (vif.suspended !== 1'b1) begin

      `uvm_error(
        "FALSE_RESUME_RETURN",
        "Device did not return to suspend after K returned to J"
      )

    end else begin

      `uvm_info(
        "FALSE_RESUME_PASS",
        "Device returned to suspend after false resume",
        UVM_LOW
      )

    end

    if (vif.resume_k_en !== 1'b0) begin

      `uvm_error(
        "FALSE_RESUME_DEVICE_DRIVE",
        "Device unexpectedly asserted resume_k_en"
      )

    end

    // Disconnect while suspended.

    @(negedge vif.clk);
    vif.connect_en = 1'b0;

    repeat (40)
      @(negedge vif.clk);

    if (vif.pu_en !== 1'b0 ||
        vif.hs_term_en !== 1'b0 ||
        vif.chirp_k_en !== 1'b0 ||
        vif.resume_k_en !== 1'b0) begin

      `uvm_error(
        "SUSPEND_DISCONNECT",
        $sformatf(
          "Controls not released: pu_en=%b hs_term_en=%b chirp_k_en=%b resume_k_en=%b",
          vif.pu_en,
          vif.hs_term_en,
          vif.chirp_k_en,
          vif.resume_k_en
        )
      )

    end else begin

      `uvm_info(
        "SUSPEND_DISCONNECT_PASS",
        "PHY control outputs released after disconnect",
        UVM_LOW
      )

    end

    // Reinitialize the same speed. For HS, configure_speed()
    // performs the existing reset/chirp initialization.

    configure_speed(speed_arg);

    // Confirm clean RX operation after reconnect.

    send_rx(packet(8'h96, 3));

  endtask


  task run_phase(uvm_phase phase);

    int guard;
    int rwu_phase_cycles;

    realtime idle_start;
    realtime k_start;
    realtime k_stop;

    logic [1:0] j;
    logic [1:0] k;

    phase.raise_objection(this);

    rwu_phase_cycles = 0;

    if ($value$plusargs("RWU_PHASE=%d", rwu_phase_cycles)) begin

      if (rwu_phase_cycles < 0 ||
          rwu_phase_cycles > 479)
        `uvm_fatal(
          "RWU_PHASE",
          $sformatf(
            "RWU_PHASE must be 0..479, got %0d",
            rwu_phase_cycles
          )
        )

    end

    `uvm_info(
      "RWU_PHASE",
      $sformatf(
        "Last-activity offset: %0d PHY clocks",
        rwu_phase_cycles
      ),
      UVM_LOW
    )

    initialize();

    j = (vif.speed == LS) ? 2'b01 : 2'b10;
    k = (vif.speed == LS) ? 2'b10 : 2'b01;

    // --------------------------------------------------------
    // Host-initiated resume
    // --------------------------------------------------------

    wait_suspend();

    @(negedge vif.clk);

    {vif.analog_dp, vif.analog_dm} = k;

    guard = 0;

    while (vif.suspended !== 1'b0 &&
           guard < 480 * 20) begin
      @(negedge vif.clk);
      guard++;
    end

    if (vif.suspended !== 1'b0) begin
      `uvm_fatal(
        "HOST_RESUME",
        "Host K did not wake the device"
      )
    end

    repeat (480 * 20000)
      @(negedge vif.clk);

    {vif.analog_dp, vif.analog_dm} = 2'b00;

    hold_resume_se0_and_check_hs("Host resume");

    if (vif.speed == HS) begin
      {vif.analog_dp, vif.analog_dm} = 2'b00;
      vif.hs_squelch = 1;
    end else begin
      {vif.analog_dp, vif.analog_dm} = j;
    end

    repeat (100)
      @(negedge vif.clk);

    if (vif.phy_speed !== vif.speed) begin

      `uvm_error(
        "RESUME_SPEED",
        "Previous operating speed was not restored after resume"
      )

    end

    send_rx(packet(8'h5a, 3));

    // --------------------------------------------------------
    // Remote wakeup
    // --------------------------------------------------------

    repeat (rwu_phase_cycles)
      @(negedge vif.clk);

    @(negedge vif.clk);

    if (vif.speed == HS)
      vif.hs_squelch = 0;
    else
      {vif.analog_dp, vif.analog_dm} = k;

    repeat (16)
      @(negedge vif.clk);

    if (vif.speed == HS)
      vif.hs_squelch = 1;
    else
      {vif.analog_dp, vif.analog_dm} = j;

    idle_start = $realtime;

    wait_suspend();

    @(negedge vif.clk);
    vif.wakeup_req = 1;

    @(negedge vif.clk);
    vif.wakeup_req = 0;

    guard = 0;

    while (vif.resume_k_en !== 1'b1 &&
           guard < 480 * 6000) begin
      @(negedge vif.clk);
      guard++;
    end

    if (vif.resume_k_en !== 1'b1) begin
      `uvm_fatal(
        "RWU_START",
        "Remote-wakeup K did not start"
      )
    end

    k_start = $realtime;

    vif.diag_mode = 1;

    // Existing strict 5 ms minimum check.
    // Constants rely on the existing 1 ps package time unit.

    if (k_start - idle_start < 5_000_000_000.0) begin

      `uvm_error(
        "RWU_EARLY",
        $sformatf(
          "Device K began %0.6f ms after driven idle boundary; minimum is 5 ms",
          (k_start - idle_start) / 1_000_000_000.0
        )
      )

    end

    if (vif.tx_valid !== 1'b1 ||
        {vif.dp, vif.dm} !== k) begin

      `uvm_error(
        "RWU_DRIVE",
        "Expected the device to drive resume K"
      )

    end

    {vif.analog_dp, vif.analog_dm} = k;

    guard = 0;

    while (vif.resume_k_en === 1'b1 &&
           guard < 480 * 16000) begin
      @(negedge vif.clk);
      guard++;
    end

    k_stop = $realtime;

    if (vif.resume_k_en !== 1'b0) begin
      `uvm_fatal(
        "RWU_END",
        "Remote-wakeup K did not end"
      )
    end

    if (k_stop - k_start < 1_000_000_000.0 ||
        k_stop - k_start > 15_000_000_000.0) begin

      `uvm_error(
        "RWU_WIDTH",
        $sformatf(
          "Remote-wakeup K duration %0.3f ms",
          (k_stop - k_start) / 1_000_000_000.0
        )
      )

    end

    `uvm_info(
      "RWU_TIMING",
      $sformatf(
        "Idle boundary to device K: %0.6f ms; K width: %0.3f ms",
        (k_start - idle_start) / 1_000_000_000.0,
        (k_stop - k_start) / 1_000_000_000.0
      ),
      UVM_LOW
    )

    // Model host takeover and continued resume.

    repeat (480 * 20000)
      @(negedge vif.clk);

    {vif.analog_dp, vif.analog_dm} = 2'b00;

    hold_resume_se0_and_check_hs("Remote wakeup resume");

    if (vif.speed == HS)
      {vif.analog_dp, vif.analog_dm} = 2'b00;
    else
      {vif.analog_dp, vif.analog_dm} = j;

    repeat (100)
      @(negedge vif.clk);

    vif.diag_mode = 0;

    if (vif.phy_speed !== vif.speed) begin

      `uvm_error(
        "RWU_SPEED",
        "Operating speed was not restored after remote wakeup"
      )

    end

    send_rx(packet(8'hc3, 3));

    // Added scenario.

    check_false_resume_and_disconnect();

    phase.drop_objection(this);

  endtask

endclass


// ============================================================
// HS test modes
// ============================================================

class usb_phy_hs_test_modes_test extends usb_base_test;

  `uvm_component_utils(usb_phy_hs_test_modes_test)

  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction


  task run_phase(uvm_phase phase);

    usb_wire_frame f;

    byte unsigned decoded[$];
    byte unsigned expected[$];

    string err;

    int guard;

    longint end_cycle;
    longint next_start;
    longint cycle;

    phase.raise_objection(this);

    initialize();

    if (vif.speed != HS) begin
      `uvm_fatal(
        "TESTMODE_SPEED",
        "Run this test with USB_SPEED=2"
      )
    end

    vif.diag_mode = 1;

    // Test_J and Test_K.

    for (int mode = 1; mode <= 2; mode++) begin

      @(negedge vif.clk);
      vif.test_sel = mode;

      repeat (30)
        @(negedge vif.clk);

      repeat (100) begin

        @(negedge vif.clk);

        if (
          vif.tx_valid !== 1'b1 ||
          {vif.dp, vif.dm} !==
            ((mode == 1) ? 2'b10 : 2'b01) ||
          vif.sie_ready !== 1'b0
        ) begin

          `uvm_error(
            "TEST_JK",
            $sformatf(
              "Incorrect Test_J/Test_K behavior for mode %0d",
              mode
            )
          )

        end

      end

    end

    // Test_SE0_NAK: PHY receive portion.

    @(negedge vif.clk);
    vif.test_sel = 3;

    repeat (80)
      @(negedge vif.clk);

    if (vif.tx_valid !== 1'b0 ||
        vif.suspended !== 1'b0) begin

      `uvm_error(
        "TEST_NAK",
        "PHY was not in the expected HS receive/idle state"
      )

    end

    vif.diag_mode = 0;

    send_rx(packet(8'h69, 3));

    vif.diag_mode = 1;

    // Test_Packet.

    @(negedge vif.clk);
    vif.test_sel = 4;

    expected.push_back(8'hc3);

    repeat (9)
      expected.push_back(8'h00);

    repeat (8)
      expected.push_back(8'haa);

    repeat (8)
      expected.push_back(8'hee);

    expected.push_back(8'hfe);

    repeat (11)
      expected.push_back(8'hff);

    expected.push_back(8'h7f);
    expected.push_back(8'hbf);
    expected.push_back(8'hdf);
    expected.push_back(8'hef);
    expected.push_back(8'hf7);
    expected.push_back(8'hfb);
    expected.push_back(8'hfd);

    expected.push_back(8'hfc);
    expected.push_back(8'h7e);
    expected.push_back(8'hbf);
    expected.push_back(8'hdf);
    expected.push_back(8'hef);
    expected.push_back(8'hf7);
    expected.push_back(8'hfb);
    expected.push_back(8'hfd);
    expected.push_back(8'h7e);

    expected.push_back(8'hb6);
    expected.push_back(8'hce);

    f = usb_wire_frame::type_id::create(
      "test_packet_frame"
    );

    f.speed = HS;

    guard = 0;

    while (vif.tx_valid !== 1'b1 &&
           guard < 10000) begin
      @(negedge vif.clk);
      guard++;
    end

    if (vif.tx_valid !== 1'b1) begin
      `uvm_fatal(
        "TEST_PKT",
        "Test_Packet did not start"
      )
    end

    guard = 0;
    cycle = 0;

    while (vif.tx_valid === 1'b1 &&
           guard < 10000) begin

      f.samples.push_back({vif.dp, vif.dm});

      @(negedge vif.clk);

      guard++;
      cycle++;

    end

    if (vif.tx_valid !== 1'b0) begin
      `uvm_fatal(
        "TEST_PKT",
        "First Test_Packet did not finish"
      )
    end

    err = usb_wire_decoder::decode(
      f,
      0,
      decoded
    );

    if (err != "") begin
      `uvm_error(
        "TEST_PKT_DECODE",
        err
      )
    end

    if (decoded.size() != expected.size()) begin

      `uvm_error(
        "TEST_PKT_COUNT",
        $sformatf(
          "Decoded %0d bytes; expected %0d",
          decoded.size(),
          expected.size()
        )
      )

    end else begin

      foreach (expected[i]) begin

        if (decoded[i] !== expected[i]) begin

          `uvm_error(
            "TEST_PKT_DATA",
            $sformatf(
              "Byte %0d expected=%02x actual=%02x",
              i,
              expected[i],
              decoded[i]
            )
          )

        end

      end

    end

    end_cycle = vif.cycle_count;

    guard = 0;

    while (vif.tx_valid !== 1'b1 &&
           guard < 10000) begin
      @(negedge vif.clk);
      guard++;
    end

    next_start = vif.cycle_count;

    if (vif.tx_valid !== 1'b1 ||
        next_start - end_cycle < 88) begin

      `uvm_error(
        "TEST_PKT_GAP",
        $sformatf(
          "Test_Packet repeat gap=%0d PHY clocks",
          next_start - end_cycle
        )
      )

    end

    @(negedge vif.clk);

    vif.rst_n      = 0;
    vif.connect_en = 0;
    vif.test_sel   = 0;

    repeat (24)
      @(negedge vif.clk);

    vif.rst_n = 1;

    phase.drop_objection(this);

  endtask

endclass


// ============================================================
// LS/FS receive stuffing-error drain test
// ============================================================

class usb_phy_control_rx_drain_test extends usb_fault_base;

  `uvm_component_utils(usb_phy_control_rx_drain_test)

  function new(string n, uvm_component p);
    super.new(n, p);
  endfunction


  task run_phase(uvm_phase phase);

    usb_packet p;

    logic [1:0] bits[$];
    logic [1:0] previous;
    logic [1:0] j;

    int ones;
    int choice;
    int cpb;
    int guard;
    int samples;

    phase.raise_objection(this);

    initialize();

    if (vif.speed == HS) begin
      `uvm_fatal(
        "DRAIN_SCOPE",
        "Run this test at LS or FS; HS EOP-like behavior differs"
      )
    end

    p = packet(8'hff, 16);

    usb_model::encode(p, bits);

    previous = bits[7];
    ones     = 1;
    choice   = -1;

    for (int i = 8; i < bits.size() - 3; i++) begin

      if (ones == 6) begin
        choice = i;
        break;
      end

      if (bits[i] === previous)
        ones++;
      else
        ones = 0;

      previous = bits[i];

    end

    if (choice < 0) begin
      `uvm_fatal(
        "DRAIN_SETUP",
        "No stuffed transition was found"
      )
    end

    if (bits[choice] === bits[choice - 1]) begin
      `uvm_fatal(
        "DRAIN_SETUP",
        "Expected stuffed transition is missing in the source packet"
      )
    end

    bits[choice] = bits[choice - 1];

    while (bits.size() > choice + 1)
      void'(bits.pop_back());

    cpb = usb_model::clocks_per_bit(vif.speed);

    j = usb_model::symbol(vif.speed, 1);

    env.sie.mon.clear_fault_observation();
    env.sie.mon.fault_mode = 1;

    foreach (bits[i]) begin

      @(negedge vif.clk);

      {vif.analog_dp, vif.analog_dm} = bits[i];

      repeat (cpb - 1)
        @(negedge vif.clk);

    end

    @(negedge vif.clk);

    {vif.analog_dp, vif.analog_dm} = bits[choice];

    guard = 0;

    while (vif.ctrl_drain !== 1'b1 &&
           guard < cpb * 6 + 100) begin
      @(negedge vif.clk);
      guard++;
    end

    if (vif.ctrl_drain !== 1'b1) begin
      `uvm_fatal(
        "DRAIN_ENTRY",
        "Stuffing violation did not enter drain"
      )
    end

    if (vif.ctrl_sync_search_en !== 1'b0) begin
      `uvm_error(
        "DRAIN_SEARCH",
        "SYNC search was enabled during drain"
      )
    end

    if (bits[choice] === j) begin
      `uvm_fatal(
        "DRAIN_SETUP",
        "Expected K before the idle-J sequence"
      )
    end

    @(negedge vif.clk);

    {vif.analog_dp, vif.analog_dm} = j;

    guard   = 0;
    samples = 0;

    while (vif.ctrl_drain === 1'b1 &&
           guard < cpb * 24) begin

      @(posedge vif.clk);

      if (vif.cdr_strobe === 1'b1 &&
          vif.ctrl_line_j === 1'b1)
        samples++;

      #1fs;

      if (samples < 16 &&
          vif.ctrl_drain !== 1'b1) begin

        `uvm_error(
          "DRAIN_EARLY",
          $sformatf(
            "Drain cleared after %0d recovered J samples",
            samples
          )
        )

      end

      guard++;

    end

    if (vif.ctrl_drain !== 1'b0) begin
      `uvm_fatal(
        "DRAIN_TIMEOUT",
        "Drain did not clear after idle J"
      )
    end

    if (samples != 16) begin

      `uvm_error(
        "DRAIN_BOUNDARY",
        $sformatf(
          "Expected 16 recovered J samples; observed %0d",
          samples
        )
      )

    end

    repeat (4000)
      @(negedge vif.clk);

    if (!env.sie.mon.saw_stuff ||
        !env.sie.mon.saw_error) begin

      `uvm_error(
        "DRAIN_STATUS",
        "Missing rx_stuff_err or RxError at receive end"
      )

    end

    env.sie.mon.fault_mode = 0;

    clean_recovery();

    phase.drop_objection(this);

  endtask

endclass
