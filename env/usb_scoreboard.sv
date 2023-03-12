`uvm_analysis_imp_decl(_requested_tx)
`uvm_analysis_imp_decl(_sie_tx)
`uvm_analysis_imp_decl(_wire_tx)
`uvm_analysis_imp_decl(_peer_rx)
`uvm_analysis_imp_decl(_sie_rx)
`uvm_analysis_imp_decl(_power)

class usb_scoreboard extends uvm_scoreboard;
  `uvm_component_utils(usb_scoreboard)
  uvm_analysis_imp_requested_tx #(usb_packet,usb_scoreboard) requested_tx_imp;
  uvm_analysis_imp_sie_tx #(usb_packet,usb_scoreboard) sie_tx_imp;
  uvm_analysis_imp_wire_tx #(usb_wire_frame,usb_scoreboard) wire_tx_imp;
  uvm_analysis_imp_peer_rx #(usb_packet,usb_scoreboard) peer_rx_imp;
  uvm_analysis_imp_sie_rx #(usb_packet,usb_scoreboard) sie_rx_imp;
  uvm_analysis_imp_power #(usb_power_status,usb_scoreboard) power_imp;
  usb_power_status power_observed[$];
  int unsigned power_checked_samples;
  int unsigned power_chirp_assertions;
  int unsigned power_remote_wakeup_assertions;
  usb_packet tx_requested[$], tx_expected[$], rx_expected[$], rx_observed[$];
  usb_wire_frame tx_observed[$];
  usb_wire_frame tx_test_packet_observed[$];
  int expected_tx=0, expected_rx=0;
  int expected_test_packet_frames=0;
  int show_bytes=1;
  function new(string n,uvm_component p);
    super.new(n,p);
    requested_tx_imp=new("requested_tx_imp",this); sie_tx_imp=new("sie_tx_imp",this); wire_tx_imp=new("wire_tx_imp",this);
    peer_rx_imp=new("peer_rx_imp",this); sie_rx_imp=new("sie_rx_imp",this);
    power_imp=new("power_imp",this);
  endfunction
  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if ($value$plusargs("SCB_BYTES=%d",show_bytes)) begin end
  endfunction
  function void write_requested_tx(usb_packet p); tx_requested.push_back(p); endfunction
  function void write_sie_tx(usb_packet p); tx_expected.push_back(p); endfunction
  function void write_wire_tx(usb_wire_frame f);
    if(f.test_sel==3'd4)
      tx_test_packet_observed.push_back(f);
    else
      tx_observed.push_back(f);
  endfunction
  function void write_peer_rx(usb_packet p); rx_expected.push_back(p); endfunction
  function void write_sie_rx(usb_packet p); rx_observed.push_back(p); endfunction
  // Copy every field explicitly. usb_power_status does not use `uvm_field_*`
  // automation and does not override do_copy(), so uvm_object::copy() alone
  // would leave the copied fields at their default values.
  function automatic usb_power_status clone_power_status(usb_power_status p);
    usb_power_status q;
    q = usb_power_status::type_id::create("power_status_copy");
    q.cycle            = p.cycle;
    q.capability_speed = p.capability_speed;
    q.phy_speed        = p.phy_speed;
    q.connect_en       = p.connect_en;
    q.hs_squelch       = p.hs_squelch;
    q.wakeup_req       = p.wakeup_req;
    q.pu_en            = p.pu_en;
    q.hs_term_en       = p.hs_term_en;
    q.chirp_k_en       = p.chirp_k_en;
    q.resume_k_en      = p.resume_k_en;
    q.suspended        = p.suspended;
    q.bus_reset        = p.bus_reset;
    q.tx_valid         = p.tx_valid;
    q.cdr_strobe       = p.cdr_strobe;
    q.rx_active        = p.rx_active;
    q.analog_line      = p.analog_line;
    return q;
  endfunction

  function void write_power(usb_power_status p);
    power_observed.push_back(clone_power_status(p));
  endfunction

  // Check the observed top-level power-control history independently of the
  // directed tests. These are interface invariants, not checks of internal FSM
  // state or implementation-specific state encodings.
  function void check_power_history();
    usb_power_status p;
    usb_power_status prev;
    bit have_prev;

    power_checked_samples = 0;
    power_chirp_assertions = 0;
    power_remote_wakeup_assertions = 0;
    have_prev = 0;

    foreach (power_observed[i]) begin
      p = power_observed[i];
      power_checked_samples++;

      if (have_prev && p.cycle <= prev.cycle)
        `uvm_error("PWR_TIME_ORDER",
          $sformatf("Power monitor sample %0d is not cycle-monotonic: current=%0d previous=%0d",
                    i, p.cycle, prev.cycle))

      if ($isunknown({p.capability_speed, p.phy_speed, p.connect_en,
                      p.pu_en, p.hs_term_en, p.chirp_k_en,
                      p.resume_k_en, p.suspended, p.bus_reset})) begin
        `uvm_error("PWR_HISTORY_X",
          $sformatf("Unknown power/status value in saved sample %0d at cycle %0d",
                    i, p.cycle))
      end
      else begin
        // A device cannot advertise two different line-termination modes.
        if (p.pu_en && p.hs_term_en)
          `uvm_error("PWR_TERM_OVERLAP",
            $sformatf("Pull-up and HS termination are both enabled at cycle %0d", p.cycle))

        // phy_speed is the negotiated speed, whereas capability_speed is the
        // static device capability supplied at the top-level interface.
        case (p.capability_speed)
          LS: if (p.phy_speed !== LS)
                `uvm_error("PWR_LS_SPEED",
                  $sformatf("LS-capable device reported phy_speed=%0d at cycle %0d",
                            p.phy_speed, p.cycle))
          FS: if (p.phy_speed !== FS)
                `uvm_error("PWR_FS_SPEED",
                  $sformatf("FS-only device reported phy_speed=%0d at cycle %0d",
                            p.phy_speed, p.cycle))
          HS: if ((p.phy_speed !== FS) && (p.phy_speed !== HS))
                `uvm_error("PWR_HS_SPEED",
                  $sformatf("HS-capable device reported illegal runtime speed=%0d at cycle %0d",
                            p.phy_speed, p.cycle))
          default:
            `uvm_error("PWR_CAP_SPEED",
              $sformatf("Illegal capability speed=%0d at cycle %0d",
                        p.capability_speed, p.cycle))
        endcase

        // The HS terminations and the runtime speed must describe the same
        // electrical mode. For this PHY interface, HS means terminations on;
        // FS/LS means the HS terminations are off.
        if ((p.phy_speed == HS) && (p.hs_term_en !== 1'b1))
          `uvm_error("PWR_HS_TERM_MISSING",
            $sformatf("phy_speed=HS without HS terminations at cycle %0d", p.cycle))
        if ((p.phy_speed != HS) && (p.hs_term_en !== 1'b0))
          `uvm_error("PWR_HS_TERM_UNEXPECTED",
            $sformatf("HS terminations enabled while phy_speed=%0d at cycle %0d",
                      p.phy_speed, p.cycle))

        if (p.chirp_k_en) begin
          power_chirp_assertions++;
          if ((p.capability_speed != HS) || (p.phy_speed != FS) ||
              !p.pu_en || p.hs_term_en || p.resume_k_en || p.suspended)
            `uvm_error("PWR_CHIRP_STATE",
              $sformatf("Illegal chirp control combination at cycle %0d: cap=%0d phy=%0d pu=%0b hs_term=%0b resume=%0b suspended=%0b",
                        p.cycle, p.capability_speed, p.phy_speed, p.pu_en,
                        p.hs_term_en, p.resume_k_en, p.suspended))
        end

        if (p.resume_k_en) begin
          power_remote_wakeup_assertions++;
          if (!p.pu_en || p.hs_term_en || p.chirp_k_en || p.suspended ||
              (p.phy_speed == HS))
            `uvm_error("PWR_REMOTE_K_STATE",
              $sformatf("Illegal remote-wakeup K control combination at cycle %0d: phy=%0d pu=%0b hs_term=%0b chirp=%0b suspended=%0b",
                        p.cycle, p.phy_speed, p.pu_en, p.hs_term_en,
                        p.chirp_k_en, p.suspended))
        end

        if (p.suspended && (!p.pu_en || p.hs_term_en ||
                            p.chirp_k_en || p.resume_k_en))
          `uvm_error("PWR_SUSPEND_STATE",
            $sformatf("Invalid termination/control combination while suspended at cycle %0d",
                      p.cycle))

        if (p.chirp_k_en && p.resume_k_en)
          `uvm_error("PWR_K_SOURCE_OVERLAP",
            $sformatf("Chirp K and remote-wakeup K asserted together at cycle %0d", p.cycle))
      end

      prev = p;
      have_prev = 1;
    end
  endfunction

  // Independent copy of the USB 2.0 section 7.1.20 Test_Packet byte table.
  // PID + 53 data bytes + CRC16 = 56 bytes. CRC bytes are the specified B6 CE.
  function automatic bit [15:0] test_packet_crc16_reference(input byte unsigned payload[$]);
    bit [15:0] crc;
    bit mix;
    crc=16'hFFFF;
    foreach(payload[i]) begin
      for(int b=0;b<8;b++) begin
        mix=crc[0]^payload[i][b];
        crc=crc>>1;
        if(mix) crc=crc^16'hA001;
      end
    end
    return ~crc;
  endfunction

  function automatic usb_packet make_test_packet_reference();
    usb_packet p;
    p=usb_packet::type_id::create("test_packet_reference");
    p.speed=HS;
    p.sof=1'b0;
    p.data.push_back(8'hC3);
    repeat(9) p.data.push_back(8'h00);
    repeat(8) p.data.push_back(8'hAA);
    repeat(8) p.data.push_back(8'hEE);
    p.data.push_back(8'hFE);
    repeat(11) p.data.push_back(8'hFF);
    p.data.push_back(8'h7F);
    p.data.push_back(8'hBF);
    p.data.push_back(8'hDF);
    p.data.push_back(8'hEF);
    p.data.push_back(8'hF7);
    p.data.push_back(8'hFB);
    p.data.push_back(8'hFD);
    p.data.push_back(8'hFC);
    p.data.push_back(8'h7E);
    p.data.push_back(8'hBF);
    p.data.push_back(8'hDF);
    p.data.push_back(8'hEF);
    p.data.push_back(8'hF7);
    p.data.push_back(8'hFB);
    p.data.push_back(8'hFD);
    p.data.push_back(8'h7E);
    p.data.push_back(8'hB6);
    p.data.push_back(8'hCE);
    return p;
  endfunction
  // Independent physical-symbol reference for the HS Test_Packet.
  // This deliberately does not call usb_model::encode(), so the Test_Packet
  // checker does not share the normal TX reference encoder implementation.
  function automatic void make_test_packet_expected_symbols(
      input usb_packet p,
      ref logic [1:0] symbols[$]
  );
    bit raw_bits[$];
    bit j;
    int ones;

    symbols.delete();
    raw_bits.delete();

    // HS SYNC: 31 zero bits followed by one.
    for(int n=0;n<31;n++) raw_bits.push_back(1'b0);
    raw_bits.push_back(1'b1);

    // USB bytes are serialized least-significant bit first.
    foreach(p.data[i]) begin
      for(int b=0;b<8;b++)
        raw_bits.push_back(p.data[i][b]);
    end

    // HS starts the NRZI stream in J. A zero toggles J/K; a one holds it.
    // J={DP,DM}=10 and K={DP,DM}=01.
    j=1'b1;
    ones=0;
    foreach(raw_bits[i]) begin
      if(raw_bits[i]==1'b0)
        j=~j;

      symbols.push_back(j ? 2'b10 : 2'b01);

      if(raw_bits[i]) ones++;
      else             ones=0;

      if(ones==6) begin
        // The inserted stuffed zero toggles the NRZI line state.
        j=~j;
        symbols.push_back(j ? 2'b10 : 2'b01);
        ones=0;
      end
    end

    // Normal 8-bit HS EOP: eight symbols at the polarity opposite to the
    // final data symbol. Test_Packet is not SOF and must not use 40 symbols.
    repeat(8)
      symbols.push_back(j ? 2'b01 : 2'b10);
  endfunction

  function void check_phase(uvm_phase phase);
    logic [1:0] expected_bits[$]; byte unsigned decoded[$]; string decode_error; int cpb, n;
    usb_packet test_packet_ref; byte unsigned test_packet_decoded[$];
    logic [1:0] test_packet_symbols[$]; string test_packet_error;
    byte unsigned test_packet_payload[$];
    bit [15:0] test_packet_crc;
    longint unsigned gap_clks;
    super.check_phase(phase);
    `uvm_info("SCB_COUNTS",$sformatf("TX packets: planned=%0d requested=%0d accepted=%0d wire=%0d test_packet_frames=%0d; RX packets: planned=%0d sent=%0d observed=%0d",expected_tx,tx_requested.size(),tx_expected.size(),tx_observed.size(),tx_test_packet_observed.size(),expected_rx,rx_expected.size(),rx_observed.size()),UVM_LOW)
    if(tx_requested.size()!=expected_tx || tx_expected.size()!=expected_tx || tx_observed.size()!=expected_tx)
      `uvm_error("TX_COUNT",$sformatf("planned %0d, requested %0d, accepted %0d, wire frames %0d",expected_tx,tx_requested.size(),tx_expected.size(),tx_observed.size()))
    if(rx_expected.size()!=expected_rx || rx_observed.size()!=expected_rx)
      `uvm_error("RX_COUNT",$sformatf("planned %0d, peer sent %0d, received %0d",expected_rx,rx_expected.size(),rx_observed.size()))
    n=(tx_requested.size()<tx_expected.size())?tx_requested.size():tx_expected.size();
    for(int i=0;i<n;i++) begin
      `uvm_info("SCB_SIE_PACKET",$sformatf("TX packet=%0d expected bytes=%0d SIE accepted bytes=%0d",i,tx_requested[i].data.size(),tx_expected[i].data.size()),UVM_LOW)
      if(tx_requested[i].data.size()!=tx_expected[i].data.size())
        `uvm_error("SIE_COUNT",$sformatf("packet %0d requested %0d accepted %0d bytes",i,tx_requested[i].data.size(),tx_expected[i].data.size()))
      else for(int k=0;k<tx_requested[i].data.size();k++) begin
        if(show_bytes) `uvm_info("SCB_SIE_BYTE",$sformatf("TX packet=%0d byte=%0d expected=%02x actual=%02x %s",i,k,tx_requested[i].data[k],tx_expected[i].data[k],(tx_requested[i].data[k] === tx_expected[i].data[k])?"MATCH":"MISMATCH"),UVM_LOW)
        if(tx_requested[i].data[k] !== tx_expected[i].data[k])
          `uvm_error("SIE_DATA",$sformatf("packet %0d byte %0d requested %02x accepted %02x",i,k,tx_requested[i].data[k],tx_expected[i].data[k]))
      end
    end
    n=(tx_requested.size()<tx_observed.size())?tx_requested.size():tx_observed.size();
    for(int i=0;i<n;i++) begin
      decode_error=usb_wire_decoder::decode(tx_observed[i],tx_requested[i].sof,decoded);
      `uvm_info("SCB_TX_PACKET",$sformatf("TX packet=%0d speed=%0d expected bytes=%0d decoded bytes=%0d decode=%s",i,tx_requested[i].speed,tx_requested[i].data.size(),decoded.size(),(decode_error=="")?"OK":decode_error),UVM_LOW)
      if(decode_error!="") `uvm_error("TX_DECODE",$sformatf("packet %0d: %s",i,decode_error))
      else if(decoded.size()!=tx_requested[i].data.size())
        `uvm_error("TX_DECODE_COUNT",$sformatf("packet %0d decoded %0d bytes expected %0d",i,decoded.size(),tx_requested[i].data.size()))
      else for(int k=0;k<decoded.size();k++) begin
        if(show_bytes) `uvm_info("SCB_TX_BYTE",$sformatf("TX packet=%0d byte=%0d expected=%02x actual=%02x %s",i,k,tx_requested[i].data[k],decoded[k],(decoded[k] === tx_requested[i].data[k])?"MATCH":"MISMATCH"),UVM_LOW)
        if(decoded[k]!==tx_requested[i].data[k])
          `uvm_error("TX_DECODE_DATA",$sformatf("packet %0d byte %0d got %02x expected %02x",i,k,decoded[k],tx_requested[i].data[k]))
      end
      usb_model::encode(tx_requested[i],expected_bits);
      cpb=usb_model::clocks_per_bit(tx_requested[i].speed);
      `uvm_info("SCB_TX_WIRE",$sformatf("TX packet=%0d expected samples=%0d actual samples=%0d",i,expected_bits.size()*cpb,tx_observed[i].samples.size()),UVM_LOW)
      if(tx_observed[i].speed!=tx_requested[i].speed) `uvm_error("TX_SPEED","speed mismatch")
      if(tx_observed[i].samples.size()!=expected_bits.size()*cpb)
        `uvm_error("TX_LENGTH",$sformatf("packet %0d: got %0d clock samples expected %0d",i,tx_observed[i].samples.size(),expected_bits.size()*cpb))
      else begin
        for(int k=0;k<tx_observed[i].samples.size();k++) begin
          if(tx_observed[i].samples[k] !== expected_bits[k/cpb]) begin
            `uvm_error("TX_WIRE",$sformatf("packet %0d clock %0d symbol %0d got %b expected %b",i,k,k/cpb,tx_observed[i].samples[k],expected_bits[k/cpb]))
            break;
          end
        end
      end
    end
    // Test_Packet frames are generated inside phy_tx_top, not by the SIE driver.
    // They are therefore checked against the independent specification byte table,
    // not included in the ordinary requested/accepted TX packet counts.
    test_packet_ref=make_test_packet_reference();
    if(test_packet_ref.data.size()!=56)
      `uvm_error("TM_PKT_REF_COUNT",$sformatf("reference Test_Packet has %0d bytes, expected 56",test_packet_ref.data.size()))
    if(test_packet_ref.data.size()==56) begin
      for(int k=1;k<=53;k++)
        test_packet_payload.push_back(test_packet_ref.data[k]);
      test_packet_crc=test_packet_crc16_reference(test_packet_payload);
      if(test_packet_crc!==16'hCEB6)
        `uvm_error("TM_PKT_REF_CRC_CALC",$sformatf("independent Test_Packet CRC calculation=%04x, expected CEB6",test_packet_crc))
      if(test_packet_ref.data[54]!==test_packet_crc[7:0] || test_packet_ref.data[55]!==test_packet_crc[15:8])
        `uvm_error("TM_PKT_REF_CRC","reference Test_Packet CRC bytes do not match independent CRC16")
    end

    make_test_packet_expected_symbols(test_packet_ref,test_packet_symbols);
    if(test_packet_symbols.size()!=522)
      `uvm_error("TM_PKT_REF_SYMBOLS",$sformatf("reference Test_Packet has %0d symbols, expected 522",test_packet_symbols.size()))

    if(tx_test_packet_observed.size()!=expected_test_packet_frames)
      `uvm_error("TM_PKT_COUNT",$sformatf("expected %0d Test_Packet frames, observed %0d",expected_test_packet_frames,tx_test_packet_observed.size()))

    for(int i=0;i<tx_test_packet_observed.size();i++) begin
      if(tx_test_packet_observed[i].speed!=HS)
        `uvm_error("TM_PKT_SPEED",$sformatf("Test_Packet frame %0d was not HS",i))
      if(tx_test_packet_observed[i].test_sel!=3'd4)
        `uvm_error("TM_PKT_MODE",$sformatf("Test_Packet frame %0d selector metadata=%0d",i,tx_test_packet_observed[i].test_sel))

      test_packet_error=usb_wire_decoder::decode(tx_test_packet_observed[i],1'b0,test_packet_decoded);
      if(test_packet_error!="")
        `uvm_error("TM_PKT_DECODE",$sformatf("Test_Packet frame %0d decode failed: %s",i,test_packet_error))
      else if(test_packet_decoded.size()!=test_packet_ref.data.size())
        `uvm_error("TM_PKT_DECODE_COUNT",$sformatf("Test_Packet frame %0d decoded %0d bytes expected %0d",i,test_packet_decoded.size(),test_packet_ref.data.size()))
      else begin
        for(int k=0;k<test_packet_ref.data.size();k++) begin
          if(test_packet_decoded[k]!==test_packet_ref.data[k])
            `uvm_error("TM_PKT_DECODE_DATA",$sformatf("Test_Packet frame %0d byte %0d got %02x expected %02x",i,k,test_packet_decoded[k],test_packet_ref.data[k]))
        end
      end

      if(tx_test_packet_observed[i].samples.size()!=test_packet_symbols.size())
        `uvm_error("TM_PKT_LENGTH",$sformatf("Test_Packet frame %0d samples=%0d expected=522",i,tx_test_packet_observed[i].samples.size()))
      else begin
        for(int k=0;k<test_packet_symbols.size();k++) begin
          if(tx_test_packet_observed[i].samples[k]!==test_packet_symbols[k]) begin
            `uvm_error("TM_PKT_WIRE",$sformatf("Test_Packet frame %0d symbol %0d got %b expected %b",i,k,tx_test_packet_observed[i].samples[k],test_packet_symbols[k]))
            break;
          end
        end
      end

      if(i>0) begin
        if(tx_test_packet_observed[i].start_cycle <= tx_test_packet_observed[i-1].end_cycle)
          `uvm_error("TM_PKT_GAP_ORDER",$sformatf("Test_Packet frame %0d starts before previous frame ended",i))
        else begin
          gap_clks=tx_test_packet_observed[i].start_cycle-tx_test_packet_observed[i-1].end_cycle-1;
          if(gap_clks<88)
            `uvm_error("TM_PKT_GAP_MIN",$sformatf("Test_Packet gap %0d is below 88 HS bit times",gap_clks))
          if(gap_clks>60000)
            `uvm_error("TM_PKT_GAP_MAX",$sformatf("Test_Packet gap %0d exceeds 125 us at 480 MHz",gap_clks))
          `uvm_info("TM_PKT_GAP",$sformatf("Test_Packet frame %0d inter-packet gap=%0d HS bit times",i,gap_clks),UVM_LOW)
        end
      end
    end

    n=(rx_expected.size()<rx_observed.size())?rx_expected.size():rx_observed.size();
    for(int i=0;i<n;i++) begin
      `uvm_info("SCB_RX_PACKET",$sformatf("RX packet=%0d speed=%0d expected bytes=%0d actual bytes=%0d",i,rx_expected[i].speed,rx_expected[i].data.size(),rx_observed[i].data.size()),UVM_LOW)
      if(rx_expected[i].data.size()!=rx_observed[i].data.size())
        `uvm_error("RX_LENGTH",$sformatf("packet %0d expected %0d bytes got %0d",i,rx_expected[i].data.size(),rx_observed[i].data.size()))
      else for(int k=0;k<rx_expected[i].data.size();k++) begin
        if(show_bytes) `uvm_info("SCB_RX_BYTE",$sformatf("RX packet=%0d byte=%0d expected=%02x actual=%02x %s",i,k,rx_expected[i].data[k],rx_observed[i].data[k],(rx_expected[i].data[k] === rx_observed[i].data[k])?"MATCH":"MISMATCH"),UVM_LOW)
        if(rx_expected[i].data[k] !== rx_observed[i].data[k])
          `uvm_error("RX_DATA",$sformatf("packet %0d byte %0d expected %02x got %02x",i,k,rx_expected[i].data[k],rx_observed[i].data[k]))
      end
    end

    check_power_history();
  endfunction


  function void expect_loopback_rx(usb_packet p);

  usb_packet expected;

  expected = usb_packet::type_id::create(
      "loopback_expected_rx"
  );

  expected.speed = p.speed;
  expected.sof   = p.sof;

  foreach(p.data[i])
    expected.data.push_back(p.data[i]);

  rx_expected.push_back(expected);

  expected_rx++;

  `uvm_info("LOOPBACK_EXPECT",
    $sformatf(
      "Expected RX packet registered from TX input, bytes=%0d",
      expected.data.size()
    ),
    UVM_MEDIUM
  )

endfunction

  function void report_phase(uvm_phase phase);
    super.report_phase(phase);
    `uvm_info("PWR_SCB_COUNTS",
      $sformatf("power/status transitions=%0d checked=%0d chirp-active samples=%0d remote-wakeup-K samples=%0d",
                power_observed.size(), power_checked_samples,
                power_chirp_assertions, power_remote_wakeup_assertions),
      UVM_LOW)
  endfunction

endclass


