// USB 2.0 HS device test-mode verification.
// The testbench drives the already-decoded TEST_MODE selector directly because
// this repository contains a PHY, not the USB device control-transfer engine.

class usb_testmode_base_test extends usb_base_test;
  `uvm_component_utils(usb_testmode_base_test)

  function new(string n, uvm_component p);
    super.new(n,p);
  endfunction

  task require_hs(string test_name);
    if(vif.speed !== HS)
      `uvm_fatal("TM_SPEED",
        $sformatf("%s requires USB_SPEED=2 (HS); selected speed=%0d",test_name,vif.speed))
  endtask

  task wait_and_check_static_mode(
      input logic [2:0] selector,
      input logic [1:0] expected_pins,
      input string mode_name
  );
    bit found;
    int watchdog;
    int accepted_before;

    found=0;
    watchdog=0;
    @(negedge vif.clk);
    vif.test_sel=selector;

    while(!found && watchdog<100) begin
      @(negedge vif.clk);
      watchdog++;
      if(vif.tx_valid===1'b1 && {vif.dp,vif.dm}===expected_pins)
        found=1;
    end

    if(!found)
      `uvm_error("TM_STATIC_ENTRY",
        $sformatf("%s did not assert expected pins=%b with tx_valid=1",mode_name,expected_pins))

    if(!found)
      return;

    // Keep a valid SIE byte pending while the static test mode owns the pads.
    // Ready must remain low and the forced line state must not change.
    accepted_before=env.scb.tx_expected.size();
    vif.sie_valid=1'b1;
    vif.sie_data=8'h55;
    vif.sie_sop=1'b1;
    vif.sie_eop=1'b1;

    begin : CHECK_STATIC_WINDOW
      bit valid_error_seen, pin_error_seen, ready_error_seen;
      valid_error_seen=0;
      pin_error_seen=0;
      ready_error_seen=0;
      repeat(128) begin
        @(negedge vif.clk);
        if(vif.tx_valid !== 1'b1 && !valid_error_seen) begin
          `uvm_error("TM_STATIC_VALID",$sformatf("%s tx_valid dropped while test mode was active",mode_name))
          valid_error_seen=1;
        end
        if({vif.dp,vif.dm} !== expected_pins && !pin_error_seen) begin
          `uvm_error("TM_STATIC_POLARITY",
            $sformatf("%s expected DP/DM=%b got=%b",mode_name,expected_pins,{vif.dp,vif.dm}))
          pin_error_seen=1;
        end
        if(vif.sie_ready !== 1'b0 && !ready_error_seen) begin
          `uvm_error("TM_STATIC_READY",$sformatf("%s must hold sie_ready low",mode_name))
          ready_error_seen=1;
        end
      end
    end
    if(env.scb.tx_expected.size()!=accepted_before)
      `uvm_error("TM_STATIC_SIE_ACCEPTED","SIE byte was accepted while Test_J/Test_K owned the TX path")
  endtask

  task exit_test_mode_by_reset();
    // USB device test mode is retained until reset/power-cycle in the protocol
    // integration. Clear the testbench selector together with reset so the
    // selector is not re-applied after reset release.
    @(negedge vif.clk);
    vif.test_sel=3'd0;
    vif.sie_valid=1'b0;
    vif.sie_sop=1'b0;
    vif.sie_eop=1'b0;
    vif.rst_n=1'b0;
    repeat(8) @(negedge vif.clk);
    vif.rst_n=1'b1;
    repeat(20) @(negedge vif.clk);
    if(vif.tx_valid !== 1'b0)
      `uvm_error("TM_RESET_EXIT","TX_VALID did not return low after test-mode reset exit")
    if(vif.speed==HS && {vif.dp,vif.dm}!==2'b00)
      `uvm_error("TM_RESET_IDLE","HS line was not SE0 idle after test-mode reset exit")
  endtask
endclass

// Verify test_sel=0 preserves the normal SIE-to-wire path. This is the UVM
// counterpart of the RTL T1 selector-off identity check.
class usb_phy_test_mode_off_pass_through_test extends usb_base_test;
  `uvm_component_utils(usb_phy_test_mode_off_pass_through_test)
  function new(string n, uvm_component p); super.new(n,p); endfunction

  task run_phase(uvm_phase phase);
    int before_frames;
    phase.raise_objection(this);
    initialize();
    vif.test_sel=3'd0;
    before_frames=env.scb.tx_observed.size();
    send_tx(packet(8'h55,4));
    send_tx(packet(8'hFF,3));
    if(env.scb.tx_observed.size()!=before_frames+2)
      `uvm_error("TM_OFF_FRAME_COUNT","test_sel=0 did not preserve two normal TX frames")
    if(env.scb.tx_test_packet_observed.size()!=0)
      `uvm_error("TM_OFF_UNEXPECTED_TEST_PACKET","Test_Packet frames appeared while test_sel=0")
    env.cov.sample_testmode(int'(vif.speed),0);
    phase.drop_objection(this);
  endtask
endclass

// USB-PHY-TM-001: HS Test_J. Expected HS J = DP=1, DM=0.
class usb_phy_test_j_mode_test extends usb_testmode_base_test;
  `uvm_component_utils(usb_phy_test_j_mode_test)
  function new(string n, uvm_component p); super.new(n,p); endfunction

  task run_phase(uvm_phase phase);
    phase.raise_objection(this);
    initialize();
    require_hs("Test_J");
    wait_and_check_static_mode(3'd1,2'b10,"Test_J");
    env.cov.sample_testmode(int'(vif.speed),1);
    exit_test_mode_by_reset();
    phase.drop_objection(this);
  endtask
endclass

// USB-PHY-TM-002: HS Test_K. Expected HS K = DP=0, DM=1.
class usb_phy_test_k_mode_test extends usb_testmode_base_test;
  `uvm_component_utils(usb_phy_test_k_mode_test)
  function new(string n, uvm_component p); super.new(n,p); endfunction

  task run_phase(uvm_phase phase);
    phase.raise_objection(this);
    initialize();
    require_hs("Test_K");
    wait_and_check_static_mode(3'd2,2'b01,"Test_K");
    env.cov.sample_testmode(int'(vif.speed),2);
    exit_test_mode_by_reset();
    phase.drop_objection(this);
  endtask
endclass

// USB-PHY-TM-004: repeated 56-byte HS Test_Packet and inter-packet gap.
// The scoreboard checks each captured frame against the section 7.1.20 byte
// table, independently decodes the physical samples, checks all 522 symbols,
// and checks the minimum 88-HS-bit inter-packet gap.
class usb_phy_test_packet_mode_test extends usb_testmode_base_test;
  `uvm_component_utils(usb_phy_test_packet_mode_test)
  int watchdog;

  function new(string n, uvm_component p); super.new(n,p); endfunction

  task run_phase(uvm_phase phase);
    phase.raise_objection(this);
    initialize();
    require_hs("Test_Packet");

    env.scb.expected_test_packet_frames=3;
    if(env.scb.tx_expected.size()!=0)
      `uvm_fatal("TM_PKT_PRECONDITION","Unexpected SIE TX packet exists before Test_Packet entry")
    @(negedge vif.clk);
    vif.test_sel=3'd4;

    // Deliberately keep an SIE byte pending. Test_Packet's internal generator
    // must own the PISO while the real SIE sees ready low and is never accepted.
    watchdog=0;
    while(vif.tx_valid !== 1'b1 && watchdog<5000) begin
      @(negedge vif.clk);
      watchdog++;
    end
    if(watchdog>=5000)
      `uvm_error("TM_PKT_START_TIMEOUT","Test_Packet did not start")
    else begin
      vif.sie_valid=1'b1;
      vif.sie_data=8'h55;
      vif.sie_sop=1'b1;
      vif.sie_eop=1'b1;
    end

    watchdog=0;
    while(env.scb.tx_test_packet_observed.size()<3 && watchdog<10000) begin
      @(negedge vif.clk);
      watchdog++;
      if(vif.sie_ready !== 1'b0)
        `uvm_error("TM_PKT_SIE_READY","SIE ready must remain low while Test_Packet generator owns PISO")
    end

    if(env.scb.tx_test_packet_observed.size()<3)
      `uvm_error("TM_PKT_TIMEOUT",
        $sformatf("Expected 3 completed Test_Packet frames, observed %0d",
                  env.scb.tx_test_packet_observed.size()))
    else begin
      `uvm_info("TM_PKT_CAPTURE",
        $sformatf("Captured %0d repeated HS Test_Packet frames",
                  env.scb.tx_test_packet_observed.size()),UVM_LOW)
    end

    if(env.scb.tx_expected.size()!=0)
      `uvm_error("TM_PKT_SIE_ACCEPTED","External SIE byte was accepted while Test_Packet generator owned PISO")

    env.cov.sample_testmode(int'(vif.speed),4);
    exit_test_mode_by_reset();
    phase.drop_objection(this);
  endtask
endclass

// PHY-level portion of USB-PHY-TM-003.
// Test_SE0_NAK does not change the PHY TX datapath; the protocol/SIE layer must
// generate NAK for every valid IN token. This repository has no such protocol
// engine, so this test only proves selector 3 is electrically transparent.
class usb_phy_test_se0_nak_phy_transparent_test extends usb_testmode_base_test;
  `uvm_component_utils(usb_phy_test_se0_nak_phy_transparent_test)
  function new(string n, uvm_component p); super.new(n,p); endfunction

  task run_phase(uvm_phase phase);
    usb_packet p;
    int before_rx;
    phase.raise_objection(this);
    initialize();
    require_hs("Test_SE0_NAK PHY transparency");

    @(negedge vif.clk);
    vif.test_sel=3'd3;
    repeat(20) @(negedge vif.clk);

    if(vif.tx_valid!==1'b0 || {vif.dp,vif.dm}!==2'b00)
      `uvm_error("TM_SE0_NAK_PHY_IDLE",
        "Selector 3 must leave the idle HS PHY in its normal state")

    // Test_SE0_NAK leaves the PHY receive datapath active. Send a valid IN
    // token through the external peer/CDR path and verify the SIE sees it.
    before_rx=env.scb.rx_observed.size();
    p=usb_random_packet_factory::make_token(HS,USB_PID_IN,7'd5,4'd1);
    send_rx(p);
    if(env.scb.rx_observed.size()!=before_rx+1)
      `uvm_error("TM_SE0_NAK_RX_PASS","Valid HS IN token was not delivered through the PHY RX path")

    // A PHY-level test can serialize a NAK PID when the SIE explicitly asks
    // for it. It cannot autonomously decide to NAK an IN token without the
    // missing USB protocol/SIE response controller.
    p=packet(8'h5A); // NAK PID byte as an ordinary one-byte handshake packet.
    send_tx(p);
    env.cov.sample_testmode(int'(vif.speed),3);

    `uvm_warning("TM_SE0_NAK_PROTOCOL_GAP",
      "PHY RX transparency and explicit NAK-PID TX were checked. Automatic NAK response to every IN token remains blocked: no USB protocol/SIE controller exists in this PHY-only DUT.")

    phase.drop_objection(this);
  endtask
endclass

// Explicit blocker for the protocol-level portion of USB-PHY-TM-003.
// This must remain blocked rather than reporting a fabricated PASS.
class usb_phy_test_se0_nak_protocol_blocked_test extends uvm_test;
  `uvm_component_utils(usb_phy_test_se0_nak_protocol_blocked_test)
  function new(string n, uvm_component p); super.new(n,p); endfunction
  task run_phase(uvm_phase phase);
    `uvm_fatal("BLOCKED_TM_SE0_NAK",
      "Cannot verify automatic NAK for each IN token: this project has no USB protocol/SIE response controller or valid IN-token-to-NAK transaction path. PHY selector 3 is intentionally transparent.")
  endtask
endclass

// Verify selector 1/2/3/4 is ignored at LS and FS. Run separately with
// USB_SPEED=0 and USB_SPEED=1. Ordinary SIE TX must still work.
class usb_phy_test_modes_non_hs_ignored_test extends usb_base_test;
  `uvm_component_utils(usb_phy_test_modes_non_hs_ignored_test)
  function new(string n, uvm_component p); super.new(n,p); endfunction

  task run_phase(uvm_phase phase);
    logic [2:0] selector;
    usb_packet p;
    phase.raise_objection(this);
    initialize();
    if(vif.speed==HS)
      `uvm_fatal("TM_NON_HS_SPEED","Run with USB_SPEED=0 (LS) or USB_SPEED=1 (FS)")

    for(int i=0;i<4;i++) begin
      case(i)
        0: selector=3'd1;
        1: selector=3'd2;
        2: selector=3'd3;
        default: selector=3'd4;
      endcase
      @(negedge vif.clk);
      vif.test_sel=selector;
      repeat(16) @(negedge vif.clk);
      if(vif.tx_valid!==1'b0)
        `uvm_error("TM_NON_HS_FORCE","Test mode was incorrectly forced at LS/FS while idle")
      p=packet(byte'(8'h50+i),3,1);
      send_tx(p);
      env.cov.sample_testmode(int'(vif.speed),int'(selector));
    end

    @(negedge vif.clk);
    vif.test_sel=3'd0;
    phase.drop_objection(this);
  endtask
endclass

// Verify that a Test_J request made during a normal packet is deferred until
// the complete packet/EOP is finished. The normal frame remains score-boarded.
class usb_phy_test_mode_deferred_entry_test extends usb_testmode_base_test;
  `uvm_component_utils(usb_phy_test_mode_deferred_entry_test)
  function new(string n, uvm_component p); super.new(n,p); endfunction

  task run_phase(uvm_phase phase);
    usb_packet p;
    int before_frames, watchdog;
    phase.raise_objection(this);
    initialize();
    require_hs("Deferred Test_J entry");

    p=packet(8'h55,32,1);
    before_frames=env.scb.tx_observed.size();

    fork
      begin
        send_tx(p);
      end
      begin
        do @(negedge vif.clk); while(vif.tx_valid!==1'b1);
        repeat(16) @(negedge vif.clk);
        vif.test_sel=3'd1;
      end
    join

    watchdog=0;
    while(env.scb.tx_observed.size()<before_frames+1 && watchdog<1000) begin
      @(negedge vif.clk);
      watchdog++;
    end
    if(env.scb.tx_observed.size()!=before_frames+1)
      `uvm_error("TM_DEFERRED_FRAME","The packet active at the test-mode request was not captured as one complete normal frame")

    // Entry should occur after normal TX has released the line.
    wait_and_check_static_mode(3'd1,2'b10,"Deferred Test_J");
    env.cov.sample_testmode(int'(vif.speed),1);
    exit_test_mode_by_reset();
    phase.drop_objection(this);
  endtask
endclass

// Verify a Test_J request cannot interrupt the current packet or a second
// packet already being offered by the SIE. The second packet must also finish
// before the static mode takes ownership of the TX pins.
class usb_phy_test_mode_deferred_queued_sie_test extends usb_testmode_base_test;
  `uvm_component_utils(usb_phy_test_mode_deferred_queued_sie_test)
  function new(string n, uvm_component p); super.new(n,p); endfunction

  task send_tx_item_without_settle(usb_packet p);
    usb_packet_seq seq;
    seq=usb_packet_seq::type_id::create("back_to_back_tx_seq");
    seq.pkt=p;
    env.scb.expected_tx++;
    seq.start(env.sie.sqr);
  endtask

  task run_phase(uvm_phase phase);
    usb_packet p0,p1;
    int before_frames, watchdog;
    phase.raise_objection(this);
    initialize();
    require_hs("Deferred Test_J with queued SIE packet");

    p0=packet(8'h55,8,1);
    p1=packet(8'hAA,8,1);
    before_frames=env.scb.tx_observed.size();

    // First transaction's bytes are accepted; its physical EOP is still in
    // flight when the next SIE item is offered.
    send_tx_item_without_settle(p0);

    fork
      begin
        send_tx_item_without_settle(p1);
      end
      begin
        watchdog=0;
        while(!(vif.sie_valid===1'b1 && vif.tx_valid===1'b1) && watchdog<200) begin
          @(negedge vif.clk);
          watchdog++;
        end
        if(watchdog>=200)
          `uvm_error("TM_QUEUED_SIE_SETUP","Second SIE packet was not offered while first TX packet was active")
        else begin
          repeat(2) @(negedge vif.clk);
          vif.test_sel=3'd1;
        end
      end
    join

    watchdog=0;
    while(env.scb.tx_observed.size()<before_frames+2 && watchdog<2000) begin
      @(negedge vif.clk);
      watchdog++;
    end
    if(env.scb.tx_observed.size()!=before_frames+2)
      `uvm_error("TM_QUEUED_SIE_FRAMES",
        $sformatf("Expected both queued packets to complete; observed new frames=%0d",
                  env.scb.tx_observed.size()-before_frames))

    // Test_J may only become active after the second packet and EOP finish.
    wait_and_check_static_mode(3'd1,2'b10,"Queued-SIE deferred Test_J");
    env.cov.sample_testmode(int'(vif.speed),1);
    exit_test_mode_by_reset();
    phase.drop_objection(this);
  endtask
endclass

// Verify selector 4 requested during an ordinary SIE packet is deferred until
// that packet completes. The first normal frame remains in the normal TX queue;
// only the later internally generated Test_Packet enters the test-packet queue.
class usb_phy_test_packet_deferred_entry_test extends usb_testmode_base_test;
  `uvm_component_utils(usb_phy_test_packet_deferred_entry_test)
  function new(string n, uvm_component p); super.new(n,p); endfunction

  task run_phase(uvm_phase phase);
    usb_packet p;
    int before_normal_frames;
    int watchdog;

    phase.raise_objection(this);
    initialize();
    require_hs("Deferred Test_Packet entry");

    env.scb.expected_test_packet_frames=1;
    before_normal_frames=env.scb.tx_observed.size();
    p=packet(8'h55,32,1);

    fork
      begin
        send_tx(p);
      end
      begin
        watchdog=0;
        while(vif.tx_valid!==1'b1 && watchdog<2000) begin
          @(negedge vif.clk);
          watchdog++;
        end
        if(watchdog>=2000)
          `uvm_error("TM_PKT_DEFER_SETUP","Normal SIE packet did not start")
        else begin
          repeat(16) @(negedge vif.clk);
          vif.test_sel=3'd4;
        end
      end
    join

    watchdog=0;
    while(env.scb.tx_test_packet_observed.size()<1 && watchdog<3000) begin
      @(negedge vif.clk);
      watchdog++;
    end
    if(env.scb.tx_observed.size()!=before_normal_frames+1)
      `uvm_error("TM_PKT_DEFER_NORMAL_FRAME",
        "Normal packet active at selector request was not retained as a normal TX frame")
    if(env.scb.tx_test_packet_observed.size()<1)
      `uvm_error("TM_PKT_DEFER_TIMEOUT","Test_Packet did not start after normal TX completed")
    else begin
      // Remove the request after the first test packet completes. The packet
      // generator is in its inter-packet gap at this point, so it must not
      // launch a second repetition.
      @(negedge vif.clk);
      vif.test_sel=3'd0;
      repeat(200) @(negedge vif.clk);
      if(env.scb.tx_test_packet_observed.size()!=1)
        `uvm_error("TM_PKT_DEFER_REPEAT","Test_Packet repeated after selector was removed")
    end

    env.cov.sample_testmode(int'(vif.speed),4);
    exit_test_mode_by_reset();
    phase.drop_objection(this);
  endtask
endclass

// The currently active Test_Packet must finish if the selector is removed.
// Removal during S_SEND must suppress the next repetition, not truncate this one.
class usb_phy_test_packet_finishes_after_request_removed_test extends usb_testmode_base_test;
  `uvm_component_utils(usb_phy_test_packet_finishes_after_request_removed_test)
  function new(string n, uvm_component p); super.new(n,p); endfunction

  task run_phase(uvm_phase phase);
    int watchdog;
    phase.raise_objection(this);
    initialize();
    require_hs("Test_Packet finish after selector removal");

    env.scb.expected_test_packet_frames=1;
    @(negedge vif.clk);
    vif.test_sel=3'd4;

    watchdog=0;
    while(vif.tx_valid!==1'b1 && watchdog<5000) begin
      @(negedge vif.clk);
      watchdog++;
    end
    if(watchdog>=5000)
      `uvm_error("TM_PKT_START_TIMEOUT","Test_Packet did not start")
    else begin
      // Remove request after SYNC has begun. RTL must finish current packet.
      repeat(8) @(negedge vif.clk);
      vif.test_sel=3'd0;
    end

    watchdog=0;
    while(env.scb.tx_test_packet_observed.size()<1 && watchdog<2000) begin
      @(negedge vif.clk);
      watchdog++;
    end
    if(env.scb.tx_test_packet_observed.size()!=1)
      `uvm_error("TM_PKT_NOT_FINISHED","The in-progress Test_Packet did not complete after selector removal")

    // Wait longer than the normal minimum inter-packet gap. No second packet
    // should begin after the request has been removed.
    repeat(200) @(negedge vif.clk);
    if(env.scb.tx_test_packet_observed.size()!=1 || vif.tx_valid!==1'b0)
      `uvm_error("TM_PKT_RESTARTED","A second Test_Packet started after test_sel was removed")

    env.cov.sample_testmode(int'(vif.speed),4);
    exit_test_mode_by_reset();
    phase.drop_objection(this);
  endtask
endclass

// Selector values 5..7 are treated as off by this device PHY implementation.
class usb_phy_test_mode_reserved_selectors_test extends usb_testmode_base_test;
  `uvm_component_utils(usb_phy_test_mode_reserved_selectors_test)
  function new(string n, uvm_component p); super.new(n,p); endfunction

  task run_phase(uvm_phase phase);
    usb_packet p;
    phase.raise_objection(this);
    initialize();
    require_hs("Reserved test selectors");

    for(int sel=5;sel<=7;sel++) begin
      @(negedge vif.clk);
      vif.test_sel=3'(sel);
      repeat(16) @(negedge vif.clk);
      if(vif.tx_valid!==1'b0)
        `uvm_error("TM_RESERVED_FORCE",$sformatf("Reserved selector %0d forced TX_VALID",sel))
      p=packet(byte'(8'h60+sel),2,1);
      send_tx(p);
      env.cov.sample_testmode(int'(vif.speed),sel);
    end

    @(negedge vif.clk);
    vif.test_sel=3'd0;
    phase.drop_objection(this);
  endtask
endclass

