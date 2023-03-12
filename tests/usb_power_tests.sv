

class usb_power_base_test extends usb_base_test;
  `uvm_component_utils(usb_power_base_test)

  localparam int unsigned CLKS_PER_US = 480;
  localparam logic [1:0] FS_J = 2'b10;
  localparam logic [1:0] FS_K = 2'b01;
  localparam logic [1:0] HS_IDLE = 2'b00;

  function new(string n, uvm_component p);
    super.new(n,p);
  endfunction

  task power_drive_line(input logic [1:0] line,
                        input int unsigned duration_us,
                        input bit set_squelch=0,
                        input logic squelch_value=1'b1);
    usb_power_drive_seq s;
    s=usb_power_drive_seq::type_id::create("power_line_seq");
    s.line_state=line;
    s.duration_clks=duration_us*CLKS_PER_US;
    s.drive_squelch=set_squelch;
    s.squelch_value=squelch_value;
    s.start(env.power.sqr);
  endtask

  task power_drive_clks(input logic [1:0] line,
                        input int unsigned duration_clks,
                        input bit set_squelch=0,
                        input logic squelch_value=1'b1);
    usb_power_drive_seq s;
    s=usb_power_drive_seq::type_id::create("power_line_clks_seq");
    s.line_state=line;
    s.duration_clks=duration_clks;
    s.drive_squelch=set_squelch;
    s.squelch_value=squelch_value;
    s.start(env.power.sqr);
  endtask

  task power_set_line_now(input logic [1:0] line);
    usb_power_drive_seq s;
    s=usb_power_drive_seq::type_id::create("power_line_now_seq");
    s.line_state=line;
    s.duration_clks=0;
    s.start(env.power.sqr);
  endtask

  task power_set_connect(input logic value);
    usb_power_drive_seq s;
    s=usb_power_drive_seq::type_id::create("power_connect_seq");
    s.line_state={vif.analog_dp,vif.analog_dm};
    s.duration_clks=0;
    s.drive_connect=1;
    s.connect_value=value;
    s.start(env.power.sqr);
  endtask

  task power_set_wakeup(input logic value);
    usb_power_drive_seq s;
    s=usb_power_drive_seq::type_id::create("power_wakeup_seq");
    s.line_state={vif.analog_dp,vif.analog_dm};
    s.duration_clks=0;
    s.drive_wakeup=1;
    s.wakeup_value=value;
    s.start(env.power.sqr);
  endtask

  task power_set_squelch(input logic value);
    usb_power_drive_seq s;
    s=usb_power_drive_seq::type_id::create("power_squelch_seq");
    s.line_state={vif.analog_dp,vif.analog_dm};
    s.duration_clks=0;
    s.drive_squelch=1;
    s.squelch_value=value;
    s.start(env.power.sqr);
  endtask

  task wait_phy_speed(input speed_t expected,
                      input int unsigned timeout_us,
                      input string tag);
    int unsigned n, limit;
    n=0; limit=timeout_us*CLKS_PER_US;
    while(vif.phy_speed !== expected && n<limit) begin
      @(negedge vif.clk); n++;
    end
    if(vif.phy_speed !== expected)
      `uvm_error("PWR_PHY_SPEED_TIMEOUT",
        $sformatf("%s expected phy_speed=%0d actual=%0d after %0d clocks",
                  tag,expected,vif.phy_speed,n))
  endtask

  task wait_suspended(input logic expected,
                      input int unsigned timeout_us,
                      input string tag);
    int unsigned n, limit;
    n=0; limit=timeout_us*CLKS_PER_US;
    while(vif.suspended !== expected && n<limit) begin
      @(negedge vif.clk); n++;
    end
    if(vif.suspended !== expected)
      `uvm_error("PWR_SUSPEND_TIMEOUT",
        $sformatf("%s expected suspended=%0b actual=%0b after %0d clocks",
                  tag,expected,vif.suspended,n))
  endtask

  task wait_chirp(input logic expected,
                  input int unsigned timeout_us,
                  input string tag);
    int unsigned n, limit;
    n=0; limit=timeout_us*CLKS_PER_US;
    while(vif.chirp_k_en !== expected && n<limit) begin
      @(negedge vif.clk); n++;
    end
    if(vif.chirp_k_en !== expected)
      `uvm_error("PWR_CHIRP_TIMEOUT",
        $sformatf("%s expected chirp_k_en=%0b actual=%0b",tag,expected,vif.chirp_k_en))
  endtask

  task wait_resume_k(input logic expected,
                     input int unsigned timeout_us,
                     input string tag);
    int unsigned n, limit;
    n=0; limit=timeout_us*CLKS_PER_US;
    while(vif.resume_k_en !== expected && n<limit) begin
      @(negedge vif.clk); n++;
    end
    if(vif.resume_k_en !== expected)
      `uvm_error("PWR_RWK_TIMEOUT",
        $sformatf("%s expected resume_k_en=%0b actual=%0b",tag,expected,vif.resume_k_en))
  endtask

  task check_power_known(string tag);
    if($isunknown({vif.phy_speed,vif.pu_en,vif.hs_term_en,
                   vif.chirp_k_en,vif.resume_k_en,vif.suspended}))
      `uvm_error("PWR_UNKNOWN",$sformatf("Unknown power output during %s",tag));
    if(vif.pu_en && vif.hs_term_en)
      `uvm_error("PWR_TERM_OVERLAP",$sformatf("Pull-up and HS termination enabled together during %s",tag));
    if(vif.chirp_k_en && (!vif.pu_en || vif.hs_term_en))
      `uvm_error("PWR_CHIRP_CTRL",$sformatf("Invalid pull-up/termination controls during chirp (%s)",tag));
    if(vif.resume_k_en && (!vif.pu_en || vif.hs_term_en))
      `uvm_error("PWR_RESUME_CTRL",$sformatf("Invalid pull-up/termination controls during resume K (%s)",tag));
    if(vif.suspended && (!vif.pu_en || vif.hs_term_en))
      `uvm_error("PWR_SUSP_CTRL",$sformatf("Invalid pull-up/termination controls while suspended (%s)",tag));
  endtask

  task wait_for_hs_reset_revert_and_sample();
    // In HS, continuous no-signal idle causes HS terminations to be removed
    // after TWTREV (3.0..3.125 ms). The PHY then samples the bus 100..875 us
    // later. Hold SE0 so this is recognized as a reset and starts device chirp.
    power_drive_line(HS_IDLE,3260,1'b1,1'b1);
    if(vif.hs_term_en !== 1'b0 || vif.pu_en !== 1'b1)
      `uvm_error("PWR_HS_REVERT","HS reset did not revert to FS termination before chirp detection");
    wait_chirp(1'b1,50,"HS reset device chirp start");
  endtask
endclass

// PHY-31: HS-capable device reset, own Chirp K, hub K/J sequence and HS entry.
class usb_phy_hs_reset_chirp_success_test extends usb_power_base_test;
  `uvm_component_utils(usb_phy_hs_reset_chirp_success_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction

  task run_phase(uvm_phase phase);
    longint unsigned chirp_start, chirp_end, chirp_clks;
    logic [1:0] host_line;
    phase.raise_objection(this);
    initialize();
    if(vif.speed !== HS || vif.phy_speed !== HS)
      `uvm_fatal("PHY31_SCOPE","Test requires an HS-capable device successfully negotiated to HS");

    wait_for_hs_reset_revert_and_sample();
    chirp_start=vif.cycle_count;
    while(vif.chirp_k_en === 1'b1) begin
      if(vif.pu_en !== 1'b1 || vif.hs_term_en !== 1'b0)
        `uvm_error("PHY31_CHIRP_CTRL","Device Chirp K requires pull-up enabled and HS terminations disabled");
      if({vif.dp,vif.dm} !== FS_K)
        `uvm_error("PHY31_CHIRP_POLARITY",$sformatf("Expected device chirp K line 01, got %b",{vif.dp,vif.dm}));
      @(negedge vif.clk);
    end
    chirp_end=vif.cycle_count;
    chirp_clks=chirp_end-chirp_start;
    if(chirp_clks < 1_000*CLKS_PER_US)
      `uvm_error("PHY31_CHIRP_MIN",$sformatf("Device chirp shorter than 1 ms: %0d clocks",chirp_clks));

    // Hub chirp K-J-K-J-K-J. Each state is held for 45 us (within the 40..60 us
    // hub chirp-bit range and well above the 2.5 us digital qualification).
    power_set_squelch(1'b0);
    for(int i=0;i<6;i++) begin
      host_line=((i%2)==0)?FS_K:FS_J;
      power_drive_line(host_line,45,1'b1,1'b0);
    end
    wait_phy_speed(HS,500,"successful chirp negotiation");
    if(vif.hs_term_en !== 1'b1 || vif.pu_en !== 1'b0)
      `uvm_error("PHY31_HS_TERMINATION","Successful chirp did not enable HS termination and remove pull-up");
    power_drive_line(HS_IDLE,5,1'b1,1'b1);
    check_power_known("HS after successful chirp");

    // Post-negotiation normal TX confirms that the packet datapath uses runtime HS.
    send_tx(packet(8'h55,4));
    phase.drop_objection(this);
  endtask
endclass

// PHY-32: no hub chirp after device chirp; device must fall back to FS.
class usb_phy_hs_chirp_timeout_fallback_test extends usb_power_base_test;
  `uvm_component_utils(usb_phy_hs_chirp_timeout_fallback_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    phase.raise_objection(this);
    initialize();
    if(vif.speed !== HS || vif.phy_speed !== HS)
      `uvm_fatal("PHY32_SCOPE","Test requires an HS-capable device negotiated to HS");
    wait_for_hs_reset_revert_and_sample();
    wait_chirp(1'b0,1500,"device chirp completion");
    // Do not send any hub K/J sequence. TWTFS timeout is 2 ms after own chirp.
    repeat(2100*CLKS_PER_US) @(negedge vif.clk);
    if(vif.phy_speed !== FS)
      `uvm_error("PHY32_FALLBACK_SPEED",$sformatf("Expected FS fallback, got phy_speed=%0d",vif.phy_speed));
    if(vif.hs_term_en !== 1'b0 || vif.pu_en !== 1'b1)
      `uvm_error("PHY32_FALLBACK_CTRL","Failed chirp negotiation must leave FS pull-up enabled and HS terminations disabled");
    power_drive_line(FS_J,5,1'b1,1'b1);
    wait_phy_speed(FS,20,"FS after failed HS negotiation");
    send_tx(packet(8'hA5,2));
    phase.drop_objection(this);
  endtask
endclass

// PHY-33: FS idle suspend and host resume (>=20 ms K, then 2-LS-bit EOR).
class usb_phy_fs_suspend_resume_directed_test extends usb_power_base_test;
  `uvm_component_utils(usb_phy_fs_suspend_resume_directed_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    phase.raise_objection(this);
    initialize();
    if(vif.phy_speed !== FS) `uvm_fatal("PHY33_SCOPE","Run with USB_SPEED=1");
    power_drive_line(FS_K,4);
    power_drive_line(FS_J,3150);
    wait_suspended(1'b1,100,"FS suspend after >3 ms idle");
    if(vif.phy_speed !== FS || vif.pu_en !== 1'b1 || vif.hs_term_en !== 1'b0)
      `uvm_error("PHY33_SUSP_STATE","FS suspend state/control outputs incorrect");
    check_power_known("FS suspend");

    power_drive_line(FS_K,20_000); // host resume K: minimum 20 ms (TDRSMDN)
    power_drive_line(2'b00,640); // K-to-SE0 EOR: two low-speed bit times
    power_drive_line(FS_J,10);
    wait_suspended(1'b0,50,"FS resume completion");
    if(vif.phy_speed !== FS || vif.pu_en !== 1'b1 || vif.hs_term_en !== 1'b0)
      `uvm_error("PHY33_RESUME_STATE","FS did not return to active FS after resume");
    send_rx(usb_packet_builder::data0(FS,4,3));
    phase.drop_objection(this);
  endtask
endclass

// PHY-34: HS suspend (HS idle -> FS termination revert -> J sample) and HS resume.
class usb_phy_hs_suspend_resume_directed_test extends usb_power_base_test;
  `uvm_component_utils(usb_phy_hs_suspend_resume_directed_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    longint unsigned se0_start, hs_restore_cycle, delta;
    int unsigned n;
    phase.raise_objection(this);
    initialize();
    if(vif.phy_speed !== HS) `uvm_fatal("PHY34_SCOPE","Run with USB_SPEED=2");

    power_drive_line(HS_IDLE,3060,1'b1,1'b1);
    if(vif.hs_term_en !== 1'b0 || vif.pu_en !== 1'b1)
      `uvm_error("PHY34_HS_REVERT","Expected HS termination revert after HS idle timeout");
    // During the 100..875 us post-revert sample window, present FS J.
    power_drive_line(FS_J,230,1'b1,1'b1);
    wait_suspended(1'b1,50,"HS-to-FS suspend classification");
    if(vif.phy_speed !== FS || vif.hs_term_en !== 1'b0 || vif.pu_en !== 1'b1)
      `uvm_error("PHY34_SUSP_STATE","HS-suspended device should expose FS termination/pull-up state");

    // Host resume K for >=20 ms, then K-to-SE0 termination. The HS device must restore
    // HS termination within 2 low-speed bit times (1.333 us).
    power_drive_line(FS_K,20_000,1'b1,1'b1); // host resume K >= 20 ms
    // Drive the K-to-SE0 transition with a zero-duration power-agent item so
    // the monitor can measure the return latency from the actual stimulus edge.
    @(negedge vif.clk); se0_start=vif.cycle_count;
    power_set_line_now(2'b00);
    n=0;
    while(vif.hs_term_en !== 1'b1 && n<700) begin @(negedge vif.clk); n++; end
    hs_restore_cycle=vif.cycle_count;
    delta=hs_restore_cycle-se0_start;
    if(vif.hs_term_en !== 1'b1 || vif.phy_speed !== HS)
      `uvm_error("PHY34_HS_RESTORE","HS termination/runtime speed did not return after resume end");
    if(delta>640)
      `uvm_error("PHY34_HS_RESTORE_TIME",$sformatf("HS restore exceeded 2 LS bit times: %0d clocks",delta));
    if(vif.suspended !== 1'b0)
      `uvm_error("PHY34_SUSP_CLEAR","suspended did not clear on HS resume completion");
    power_drive_line(HS_IDLE,5,1'b1,1'b1);
    check_power_known("HS resume completion");
    send_tx(packet(8'h5A,2));
    phase.drop_objection(this);
  endtask
endclass

// PHY-35: remote wakeup minimum idle and device K duration, FS device.
// This is intentionally a boundary test for the free-running 1 us timer phase.
class usb_phy_fs_remote_wakeup_min_idle_test extends usb_power_base_test;
  `uvm_component_utils(usb_phy_fs_remote_wakeup_min_idle_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    longint unsigned idle_start, rwu_start, rwu_end, idle_delta, rwu_delta;
    int unsigned n;
    phase.raise_objection(this);
    initialize();
    if(vif.phy_speed !== FS) `uvm_fatal("PHY35_SCOPE","Run with USB_SPEED=1");
    power_drive_line(FS_K,4);
    @(negedge vif.clk); idle_start=vif.cycle_count;
    power_drive_line(FS_J,3100);
    wait_suspended(1'b1,100,"FS suspend before remote wake request");
    power_set_wakeup(1'b1);
    n=0;
    while(vif.resume_k_en !== 1'b1 && n<3000*CLKS_PER_US) begin @(negedge vif.clk); n++; end
    if(vif.resume_k_en !== 1'b1) begin
      `uvm_error("PHY35_RWK_MISSING","resume_k_en did not assert after remote wake request");
    end else begin
      rwu_start=vif.cycle_count;
      idle_delta=rwu_start-idle_start;
      if(idle_delta < 5_000*CLKS_PER_US)
        `uvm_error("PHY35_RWK_IDLE_MIN",
          $sformatf("Remote wake K started before 5 ms idle: measured %0d clocks, required %0d",
                    idle_delta,5_000*CLKS_PER_US));
      if(vif.tx_valid !== 1'b1 || {vif.dp,vif.dm} !== FS_K)
        `uvm_error("PHY35_RWK_K_POLARITY","Remote wakeup must drive FS K with TX active");
      // Model the shared bus seen by the DUT receiver while its own driver
      // asserts K; otherwise the separate analog input would incorrectly stay J.
      power_set_line_now(FS_K);
      power_set_wakeup(1'b0);
      n=0;
      while(vif.resume_k_en === 1'b1 && n<16000*CLKS_PER_US) begin @(negedge vif.clk); n++; end
      rwu_end=vif.cycle_count;
      rwu_delta=rwu_end-rwu_start;
      if(vif.resume_k_en !== 1'b0)
        `uvm_error("PHY35_RWK_END","resume_k_en did not deassert within 16 ms");
      if(rwu_delta < 1_000*CLKS_PER_US || rwu_delta > 15_000*CLKS_PER_US)
        `uvm_error("PHY35_RWK_DURATION",$sformatf("Remote wake K duration %0d clocks outside 1..15 ms",rwu_delta));
    end
    // Host takes over, sends >=20 ms resume K, then terminates resume with EOR.
    power_drive_line(FS_K,20_000,1'b1,1'b1); // host takes over: resume K >= 20 ms
    power_drive_line(2'b00,640,1'b1,1'b1); // FS/LS EOR: 2 LS bit times
    power_drive_line(FS_J,10,1'b1,1'b1);
    wait_suspended(1'b0,50,"FS remote wake completion");
    check_power_known("FS remote wake completion");
    phase.drop_objection(this);
  endtask
endclass

// PHY-36: HS-suspended device remote wakeup. The device first reverts to FS
// terminations, enters suspend, drives FS K for remote wakeup, then restores HS
// after the host's K-to-SE0 end-of-resume transition.
class usb_phy_hs_remote_wakeup_test extends usb_power_base_test;
  `uvm_component_utils(usb_phy_hs_remote_wakeup_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    longint unsigned idle_start, rwu_start, rwu_end, idle_delta, rwu_delta, se0_start;
    int unsigned n;
    phase.raise_objection(this);
    initialize();
    if(vif.phy_speed !== HS) `uvm_fatal("PHY36_SCOPE","Run with USB_SPEED=2");

    // HS no-signal idle -> FS termination revert, then present FS J in the
    // post-revert sample window to classify the condition as Suspend.
    power_drive_line(HS_IDLE,3060,1'b1,1'b1);
    if(vif.hs_term_en !== 1'b0 || vif.pu_en !== 1'b1)
      `uvm_error("PHY36_HS_REVERT","Expected HS termination revert before suspend classification");
    @(negedge vif.clk); idle_start=vif.cycle_count;
    power_drive_line(FS_J,230,1'b1,1'b1);
    wait_suspended(1'b1,50,"HS suspend before remote wakeup");

    power_set_wakeup(1'b1);
    n=0;
    while(vif.resume_k_en !== 1'b1 && n<6000*CLKS_PER_US) begin
      @(negedge vif.clk); n++;
    end
    if(vif.resume_k_en !== 1'b1) begin
      `uvm_error("PHY36_RWK_MISSING","HS-suspended device did not generate remote-wakeup K");
    end else begin
      rwu_start=vif.cycle_count;
      idle_delta=rwu_start-idle_start;
      if(idle_delta < 5_000*CLKS_PER_US)
        `uvm_error("PHY36_RWK_IDLE_MIN",$sformatf("HS remote wake started before 5 ms bus idle: %0d clocks",idle_delta));
      if(vif.phy_speed !== FS || vif.tx_valid !== 1'b1 || {vif.dp,vif.dm} !== FS_K)
        `uvm_error("PHY36_RWK_SIGNAL","HS-suspended device must drive the FS K resume signal");
      power_set_line_now(FS_K); // resolved shared bus is K while device drives resume
      power_set_squelch(1'b0);
      power_set_wakeup(1'b0);
      n=0;
      while(vif.resume_k_en === 1'b1 && n<16_000*CLKS_PER_US) begin
        @(negedge vif.clk); n++;
      end
      rwu_end=vif.cycle_count;
      rwu_delta=rwu_end-rwu_start;
      if(vif.resume_k_en !== 1'b0)
        `uvm_error("PHY36_RWK_END","HS remote-wakeup K did not complete within 16 ms");
      if(rwu_delta < 1_000*CLKS_PER_US || rwu_delta > 15_000*CLKS_PER_US)
        `uvm_error("PHY36_RWK_DURATION",$sformatf("HS remote wake K duration %0d clocks outside 1..15 ms",rwu_delta));
    end

    // Hub takes over with >=20 ms K, then terminates HS resume with SE0. The previously-HS
    // device must return to HS within two low-speed bit times (640 PHY clocks).
    power_drive_line(FS_K,20_000,1'b1,1'b1); // host resume K >= 20 ms
    @(negedge vif.clk); se0_start=vif.cycle_count;
    power_set_line_now(2'b00);
    n=0;
    while(vif.hs_term_en !== 1'b1 && n<700) begin @(negedge vif.clk); n++; end
    if(vif.hs_term_en !== 1'b1 || vif.phy_speed !== HS)
      `uvm_error("PHY36_HS_RETURN","HS termination/speed not restored after HS remote wake resume end");
    if((vif.cycle_count-se0_start)>640)
      `uvm_error("PHY36_HS_RETURN_TIME","HS return exceeded 2 low-speed bit times");
    wait_suspended(1'b0,20,"HS remote wake complete");
    check_power_known("HS remote wake complete");
    phase.drop_objection(this);
  endtask
endclass

// PHY-37: HS squelch activity prevents false HS idle/revert; no analog voltage
// threshold is claimed by this digital-pin test.
class usb_phy_hs_squelch_idle_activity_test extends usb_power_base_test;
  `uvm_component_utils(usb_phy_hs_squelch_idle_activity_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    phase.raise_objection(this);
    initialize();
    if(vif.phy_speed !== HS) `uvm_fatal("PHY36_SCOPE","Run with USB_SPEED=2");
    // hs_squelch=0 means the external analog detector reports signal present.
    // Hold it low beyond the 3.05 ms HS idle timeout; HS must not revert.
    power_drive_line(HS_IDLE,3200,1'b0,1'b0);
    if(vif.phy_speed !== HS || vif.hs_term_en !== 1'b1 || vif.pu_en !== 1'b0)
      `uvm_error("PHY36_FALSE_REVERT","HS PHY reverted while hs_squelch indicated signal present");
    // Remove signal indication. HS idle timeout may now expire and the PHY
    // should revert to FS termination; drive FS J in the sample window => suspend.
    power_set_squelch(1'b1);
    power_drive_line(HS_IDLE,3060,1'b1,1'b1);
    if(vif.hs_term_en !== 1'b0 || vif.pu_en !== 1'b1)
      `uvm_error("PHY36_REVERT","HS did not revert when squelch indicated no signal");
    power_drive_line(FS_J,230,1'b1,1'b1);
    wait_suspended(1'b1,50,"HS squelch idle-to-suspend");
    phase.drop_objection(this);
  endtask
endclass

// PHY-38: HS CDR digital sampling path. This checks the exposed cdr_strobe
// diagnostic tap and successful byte recovery; it does NOT claim PLL/DLL lock
// or analog squelch threshold compliance (those require AFE/AMS interfaces).
class usb_phy_hs_cdr_sample_path_test extends usb_power_base_test;
  `uvm_component_utils(usb_phy_hs_cdr_sample_path_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    usb_packet p;
    int before_rx;
    phase.raise_objection(this);
    initialize();
    if(vif.phy_speed !== HS) `uvm_fatal("PHY37_SCOPE","Run with USB_SPEED=2");
    if(vif.cdr_strobe !== 1'b1)
      `uvm_error("PHY37_CDR_STROBE","HS retimer did not assert the observed recovered-bit strobe");
    before_rx=env.scb.rx_observed.size();
    p=usb_packet_builder::data0(HS,8,3);
    send_rx(p);
    if(env.scb.rx_observed.size()!=before_rx+1)
      `uvm_error("PHY37_RX_MISSING","HS CDR/RX path did not deliver the peer DATA0 packet to SIE");
    else begin
      if(env.scb.rx_observed[before_rx].data.size()!=p.data.size())
        `uvm_error("PHY37_RX_LENGTH","HS CDR/RX recovered packet length differs from peer packet");
      else foreach(p.data[i])
        if(env.scb.rx_observed[before_rx].data[i] !== p.data[i])
          `uvm_error("PHY37_RX_DATA",$sformatf("HS CDR/RX byte %0d expected=%02x actual=%02x",i,p.data[i],env.scb.rx_observed[before_rx].data[i]));
    end
    phase.drop_objection(this);
  endtask
endclass

// PHY-39: FS reset detection and reset release. The PHY must report the bus
// reset to the SIE-facing output while keeping the FS pull-up selected.
class usb_phy_fs_bus_reset_directed_test extends usb_power_base_test;
  `uvm_component_utils(usb_phy_fs_bus_reset_directed_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    phase.raise_objection(this);
    initialize();
    if(vif.phy_speed !== FS) `uvm_fatal("PHY39_SCOPE","Run with USB_SPEED=1");
    power_drive_line(2'b00,10_500,1'b1,1'b1);
    if(vif.rx_bus_reset !== 1'b1)
      `uvm_error("PHY39_RESET_ASSERT","FS reset was not reported at the SIE-facing rx_bus_reset output");
    if(vif.pu_en !== 1'b1 || vif.hs_term_en !== 1'b0 || vif.phy_speed !== FS)
      `uvm_error("PHY39_RESET_CTRL","FS reset changed the wrong termination/pull-up/speed controls");
    power_drive_line(FS_J,20,1'b1,1'b1);
    if(vif.rx_bus_reset !== 1'b0)
      `uvm_error("PHY39_RESET_RELEASE","rx_bus_reset remained asserted after SE0 release to J");
    wait_phy_speed(FS,20,"FS reset release");
    phase.drop_objection(this);
  endtask
endclass

// PHY-40: LS reset detection and reset release; LS uses the opposite J/K
// polarity from FS. The USB 2.0 reset signaling levels are still SE0.
class usb_phy_ls_bus_reset_directed_test extends usb_power_base_test;
  `uvm_component_utils(usb_phy_ls_bus_reset_directed_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    phase.raise_objection(this);
    initialize();
    if(vif.phy_speed !== LS) `uvm_fatal("PHY40_SCOPE","Run with USB_SPEED=0");
    power_drive_line(2'b00,10_500,1'b1,1'b1);
    if(vif.rx_bus_reset !== 1'b1)
      `uvm_error("PHY40_RESET_ASSERT","LS reset was not reported at the SIE-facing rx_bus_reset output");
    if(vif.pu_en !== 1'b1 || vif.hs_term_en !== 1'b0 || vif.phy_speed !== LS)
      `uvm_error("PHY40_RESET_CTRL","LS reset changed the wrong termination/pull-up/speed controls");
    power_drive_line(2'b01,20,1'b1,1'b1); // LS J = D- high
    if(vif.rx_bus_reset !== 1'b0)
      `uvm_error("PHY40_RESET_RELEASE","rx_bus_reset remained asserted after LS SE0 release to J");
    wait_phy_speed(LS,20,"LS reset release");
    phase.drop_objection(this);
  endtask
endclass

// PHY-41: LS suspend/resume polarity. This verifies swapped J/K coding,
// >=20 ms host resume K and the 2-low-speed-bit end-of-resume SE0.
class usb_phy_ls_suspend_resume_directed_test extends usb_power_base_test;
  `uvm_component_utils(usb_phy_ls_suspend_resume_directed_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    phase.raise_objection(this);
    initialize();
    if(vif.phy_speed !== LS) `uvm_fatal("PHY41_SCOPE","Run with USB_SPEED=0");
    power_drive_line(2'b10,4); // LS K
    power_drive_line(2'b01,3150); // LS J idle
    wait_suspended(1'b1,100,"LS suspend");
    if(vif.phy_speed !== LS || vif.pu_en !== 1'b1 || vif.hs_term_en !== 1'b0)
      `uvm_error("PHY41_SUSP_STATE","LS suspend controls or speed incorrect");
    power_drive_line(2'b10,20_000); // LS host resume K: minimum 20 ms (TDRSMDN)
    power_drive_line(2'b00,640); // EOR: two low-speed bit times
    power_drive_line(2'b01,10); // LS J
    wait_suspended(1'b0,50,"LS resume complete");
    if(vif.phy_speed !== LS)
      `uvm_error("PHY41_RESUME_SPEED","LS resume did not restore LS runtime speed");
    phase.drop_objection(this);
  endtask
endclass

// PHY-42: chirp detector sequence restart robustness with a short invalid gap.
// The 16-HS-bit gap is 33.3 ns; the architecture note calls this a recommended
// robustness case because the RTL invalid-state qualification is 100 ns.
// A failure is recorded as an architecture robustness issue, not automatically
// as a USB mandatory-timing violation.
class usb_phy_hs_chirp_16bit_gap_robustness_test extends usb_power_base_test;
  `uvm_component_utils(usb_phy_hs_chirp_16bit_gap_robustness_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    phase.raise_objection(this);
    initialize();
    if(vif.phy_speed !== HS) `uvm_fatal("PHY42_SCOPE","Run with USB_SPEED=2");
    wait_for_hs_reset_revert_and_sample();
    wait_chirp(1'b0,1500,"own chirp completion");
    power_set_squelch(1'b0);
    // Present a partial sequence K-J-K, then a 16-bit-time SE0 gap.
    power_drive_line(FS_K,45,1'b1,1'b0);
    power_drive_line(FS_J,45,1'b1,1'b0);
    power_drive_line(FS_K,45,1'b1,1'b0);
    power_drive_clks(2'b00,16,1'b1,1'b0); // exactly 16 HS bit times = 33.3 ns

    // Send only the nominal suffix J-K-J. If the 16-bit gap did not restart
    // the sequence detector, the partially accumulated K-J-K plus this suffix
    // can complete the 6-state pattern. If it did restart, the suffix alone
    // cannot complete the sequence. This is logged as a robustness observation.
    power_drive_line(FS_J,45,1'b1,1'b0);
    power_drive_line(FS_K,45,1'b1,1'b0);
    power_drive_line(FS_J,45,1'b1,1'b0);
    begin : WAIT_SHORT_GAP_RESULT
      int unsigned wait_clks;
      wait_clks=0;
      while(vif.phy_speed !== HS && wait_clks<500*CLKS_PER_US) begin
        @(negedge vif.clk); wait_clks++;
      end
      if(vif.phy_speed === HS)
        `uvm_warning("PHY42_SHORT_GAP_ACCEPTED","A chirp sequence completed using pre-gap K/J history across a 16-bit SE0 gap. Review against the architecture's recommended chirp-gap timer restart; this is not automatically a mandatory USB violation.")
      else begin
        `uvm_info("PHY42_SHORT_GAP_RESTART","The short invalid gap prevented the partial chirp history from completing the sequence",UVM_LOW)
        // Supply a fresh full K-J-K-J-K-J sequence to prove normal recovery.
        power_drive_line(FS_K,45,1'b1,1'b0);
        power_drive_line(FS_J,45,1'b1,1'b0);
        power_drive_line(FS_K,45,1'b1,1'b0);
        power_drive_line(FS_J,45,1'b1,1'b0);
        power_drive_line(FS_K,45,1'b1,1'b0);
        power_drive_line(FS_J,45,1'b1,1'b0);
        wait_phy_speed(HS,500,"fresh chirp sequence after 16-bit gap");
      end
    end
    power_drive_line(HS_IDLE,10,1'b1,1'b1);
    phase.drop_objection(this);
  endtask
endclass

// PHY-44: connect/VBUS removal must power down pull-up and HS termination.
class usb_phy_disconnect_powerdown_test extends usb_power_base_test;
  `uvm_component_utils(usb_phy_disconnect_powerdown_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    int unsigned n;
    phase.raise_objection(this);
    initialize();
    power_set_connect(1'b0);
    n=0;
    while((vif.pu_en !== 1'b0 || vif.hs_term_en !== 1'b0 ||
           vif.chirp_k_en !== 1'b0 || vif.resume_k_en !== 1'b0) && n<100) begin
      @(negedge vif.clk); n++;
    end
    if(vif.pu_en !== 1'b0 || vif.hs_term_en !== 1'b0 ||
       vif.chirp_k_en !== 1'b0 || vif.resume_k_en !== 1'b0)
      `uvm_error("PHY44_POWER_DOWN","connect_en=0 did not disable pull-up, HS termination and forced K controls");
    if(vif.suspended !== 1'b0)
      `uvm_error("PHY44_SUSPEND_CLEAR","Disconnect must clear suspended state");
    check_power_known("disconnect/off");
    phase.drop_objection(this);
  endtask
endclass

// PHY-43: constrained-random power-input activity while checking output
// invariants. Speed capability stays fixed for this simulation; changing it
// during a session would violate the top-level static usb_speed contract.
class usb_phy_power_random_invariant_test extends usb_power_base_test;
  `uvm_component_utils(usb_phy_power_random_invariant_test)
  function new(string n,uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    int count, choice, duration_us;
    logic [1:0] line;
    phase.raise_objection(this);
    initialize();
    count=100;
    if($value$plusargs("POWER_EVENTS=%d",count)) begin end
    if(count<1) `uvm_fatal("PHY38_COUNT","POWER_EVENTS must be positive");
    repeat(count) begin
      choice=$urandom_range(0,2);
      duration_us=$urandom_range(3,150);
      case(choice)
        0: line=(vif.phy_speed==LS)?2'b10:2'b01; // K
        1: line=(vif.phy_speed==HS)?HS_IDLE:((vif.phy_speed==LS)?2'b01:FS_J); // idle J / HS SE0
        default: line=2'b00; // SE0/reset candidate
      endcase
      power_drive_line(line,duration_us,1'b1,(line==HS_IDLE));
      check_power_known($sformatf("random event %0d",choice));
    end
    phase.drop_objection(this);
  endtask
endclass

