`uvm_analysis_imp_decl(_cov_tx)
`uvm_analysis_imp_decl(_cov_rx)

class usb_coverage extends uvm_subscriber #(usb_packet);
  `uvm_component_utils(usb_coverage)

  uvm_analysis_imp_cov_tx #(usb_packet, usb_coverage) tx_imp;
  uvm_analysis_imp_cov_rx #(usb_packet, usb_coverage) rx_imp;
  uvm_analysis_imp_power  #(usb_power_status, usb_coverage) power_imp;

  int unsigned power_sample_count;

  covergroup packet_cg with function sample(
      int speed, int direction, int length, bit sof,
      int pattern, int stuffing
  );
    option.per_instance = 1;

    cp_speed: coverpoint speed {
      bins ls = {0};
      bins fs = {1};
      bins hs = {2};
    }

    cp_direction: coverpoint direction {
      bins tx = {0};
      bins rx = {1};
    }

    cp_length: coverpoint length {
      bins one           = {1};
      bins short_packet  = {[2:16]};
      bins medium_packet = {[17:64]};
      bins long_packet   = {[65:256]};
      bins maximum       = {[257:1027]};
    }

    cp_sof: coverpoint sof;

    cp_pattern: coverpoint pattern {
      bins zero        = {0};
      bins ones        = {1};
      bins alternating = {2};
      bins other       = {3};
    }

    cp_stuff: coverpoint stuffing {
      bins none     = {0};
      bins internal = {1};
      bins trailing = {2};
    }

    speed_direction: cross cp_speed, cp_direction;
    traffic_cross: cross cp_speed, cp_length, cp_pattern, cp_stuff, cp_sof;
  endgroup

  covergroup testmode_cg with function sample(int speed, int selector);
    option.per_instance = 1;

    cp_tm_speed: coverpoint speed {
      bins ls = {0};
      bins fs = {1};
      bins hs = {2};
    }

    cp_tm_selector: coverpoint selector {
      bins off             = {0};
      bins test_j          = {1};
      bins test_k          = {2};
      bins test_se0_nak    = {3};
      bins test_packet     = {4};
      bins reserved_select = {[5:7]};
    }

    tm_speed_selector: cross cp_tm_speed, cp_tm_selector;
  endgroup

  // This covergroup is sampled from the power monitor's event stream. It
  // records the observed link/control combinations, not DUT internal states.
  covergroup power_cg with function sample(
      int cap_speed,
      int phy_speed,
      logic suspended,
      logic bus_reset,
      logic pu_en,
      logic hs_term_en,
      logic chirp_k_en,
      logic resume_k_en,
      logic hs_squelch,
      logic cdr_strobe,
      logic connect_en,
      logic wakeup_req,
      logic tx_valid,
      logic rx_active,
      logic [1:0] analog_line
  );
    option.per_instance = 1;

    cp_cap: coverpoint cap_speed {
      bins ls_capable = {0};
      bins fs_capable = {1};
      bins hs_capable = {2};
    }

    cp_phy: coverpoint phy_speed {
      bins ls = {0};
      bins fs = {1};
      bins hs = {2};
    }

    cp_suspended: coverpoint suspended {
      bins not_suspended = {0};
      bins suspended     = {1};
    }

    cp_reset: coverpoint bus_reset {
      bins reset_inactive = {0};
      bins reset_active   = {1};
    }

    cp_pullup: coverpoint pu_en {
      bins disabled = {0};
      bins enabled  = {1};
    }

    cp_hsterm: coverpoint hs_term_en {
      bins disabled = {0};
      bins enabled  = {1};
    }

    cp_chirp: coverpoint chirp_k_en {
      bins inactive = {0};
      bins active   = {1};
    }

    cp_resume: coverpoint resume_k_en {
      bins inactive = {0};
      bins active   = {1};
    }

    cp_squelch: coverpoint hs_squelch {
      bins envelope_detected = {0};
      bins no_hs_envelope    = {1};
    }

    cp_cdr_strobe: coverpoint cdr_strobe {
      bins low  = {0};
      bins high = {1};
    }

    cp_connect: coverpoint connect_en {
      bins disconnected = {0};
      bins connected    = {1};
    }

    cp_wakeup: coverpoint wakeup_req {
      bins not_requested = {0};
      bins requested     = {1};
    }

    cp_tx_valid: coverpoint tx_valid {
      bins idle = {0};
      bins busy = {1};
    }

    cp_rx_active: coverpoint rx_active {
      bins idle   = {0};
      bins active = {1};
    }

    cp_analog_line: coverpoint analog_line {
      bins se0     = {2'b00};
      bins code_01 = {2'b01};
      bins code_10 = {2'b10};
      bins se1     = {2'b11};
    }

    cap_phy: cross cp_cap, cp_phy;
    power_state: cross cp_phy, cp_suspended, cp_reset;
    termination_mode: cross cp_phy, cp_hsterm;
    k_source_overlap: cross cp_chirp, cp_resume;
    connection_pullup: cross cp_connect, cp_pullup;
    speed_line_state: cross cp_phy, cp_analog_line;
    activity_cross: cross cp_tx_valid, cp_rx_active;
  endgroup

  // Transition coverage uses successive event samples from usb_power_monitor.
  // The monitor emits a sample whenever one or more observed fields change.
  // These bins therefore show that important entry/exit events were exercised.
  covergroup power_transition_cg with function sample(
      int phy_speed,
      logic suspended,
      logic bus_reset,
      logic chirp_k_en,
      logic resume_k_en,
      logic pu_en,
      logic hs_term_en,
      logic connect_en
  );
    option.per_instance = 1;

    cp_speed_transition: coverpoint phy_speed {
      bins ls_to_fs = (0 => 1);
      bins fs_to_ls = (1 => 0);
      bins fs_to_hs = (1 => 2);
      bins hs_to_fs = (2 => 1);
    }

    cp_suspend_transition: coverpoint suspended {
      bins enter_suspend = (0 => 1);
      bins exit_suspend  = (1 => 0);
    }

    cp_reset_transition: coverpoint bus_reset {
      bins reset_assert   = (0 => 1);
      bins reset_deassert = (1 => 0);
    }

    cp_chirp_transition: coverpoint chirp_k_en {
      bins chirp_start = (0 => 1);
      bins chirp_end   = (1 => 0);
    }

    cp_resume_transition: coverpoint resume_k_en {
      bins resume_start = (0 => 1);
      bins resume_end   = (1 => 0);
    }

    cp_pullup_transition: coverpoint pu_en {
      bins pullup_enable  = (0 => 1);
      bins pullup_disable = (1 => 0);
    }

    cp_hsterm_transition: coverpoint hs_term_en {
      bins hsterm_enable  = (0 => 1);
      bins hsterm_disable = (1 => 0);
    }

    cp_connect_transition: coverpoint connect_en {
      bins attach   = (0 => 1);
      bins detach   = (1 => 0);
    }
  endgroup

  function new(string name, uvm_component parent);
    super.new(name, parent);

    tx_imp    = new("tx_imp", this);
    rx_imp    = new("rx_imp", this);
    power_imp = new("power_imp", this);

    packet_cg           = new();
    testmode_cg         = new();
    power_cg            = new();
    power_transition_cg = new();

    power_sample_count = 0;
  endfunction

  function int pattern(usb_packet p);
    if (p == null || p.data.size() == 0)
      return 3;

    case (p.data[0])
      8'h00:        return 0;
      8'hff:        return 1;
      8'h55, 8'haa: return 2;
      default:     return 3;
    endcase
  endfunction

  function int stuff_kind(usb_packet p);
    int ones;
    int status;

    // Preserve the existing checker convention: carry the final SYNC one
    // into the first payload bit when classifying consecutive-one runs.
    ones   = 1;
    status = 0;

    if (p == null)
      return 0;

    foreach (p.data[i]) begin
      for (int b = 0; b < 8; b++) begin
        if (p.data[i][b])
          ones++;
        else
          ones = 0;

        if (ones == 6) begin
          if ((i == p.data.size()-1) && (b == 7))
            return 2;
          status = 1;
          ones = 0;
        end
      end
    end

    return status;
  endfunction

  function void sample_testmode(int speed, int selector);
    testmode_cg.sample(speed, selector);
  endfunction

  function void write_power(usb_power_status p);
    if (p == null) begin
      `uvm_error("COV_PWR_NULL", "Null usb_power_status received by coverage")
      return;
    end

    power_sample_count++;

    power_cg.sample(
      int'(p.capability_speed),
      int'(p.phy_speed),
      p.suspended,
      p.bus_reset,
      p.pu_en,
      p.hs_term_en,
      p.chirp_k_en,
      p.resume_k_en,
      p.hs_squelch,
      p.cdr_strobe,
      p.connect_en,
      p.wakeup_req,
      p.tx_valid,
      p.rx_active,
      p.analog_line
    );

    power_transition_cg.sample(
      int'(p.phy_speed),
      p.suspended,
      p.bus_reset,
      p.chirp_k_en,
      p.resume_k_en,
      p.pu_en,
      p.hs_term_en,
      p.connect_en
    );
  endfunction

  function void write_cov_tx(usb_packet p);
    if (p == null) begin
      `uvm_error("COV_TX_NULL", "Null TX packet received by coverage")
      return;
    end
    packet_cg.sample(int'(p.speed), 0, p.data.size(), p.sof,
                     pattern(p), stuff_kind(p));
  endfunction

  function void write_cov_rx(usb_packet p);
    if (p == null) begin
      `uvm_error("COV_RX_NULL", "Null RX packet received by coverage")
      return;
    end
    packet_cg.sample(int'(p.speed), 1, p.data.size(), p.sof,
                     pattern(p), stuff_kind(p));
  endfunction

  function void write(usb_packet t);
    // The explicit TX/RX analysis implementations above own packet sampling.
  endfunction

  function void report_phase(uvm_phase phase);
    super.report_phase(phase);
    `uvm_info("COV_POWER_COUNT",
      $sformatf("Power/status event samples collected: %0d", power_sample_count),
      UVM_LOW)
  endfunction
endclass

