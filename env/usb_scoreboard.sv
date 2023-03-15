`uvm_analysis_imp_decl(_requested_tx)
`uvm_analysis_imp_decl(_sie_tx)
`uvm_analysis_imp_decl(_wire_tx)
`uvm_analysis_imp_decl(_peer_rx)
`uvm_analysis_imp_decl(_sie_rx)


class usb_scoreboard extends uvm_scoreboard;

  `uvm_component_utils(usb_scoreboard)

  // ------------------------------------------------------------
  // Analysis ports
  // ------------------------------------------------------------

  uvm_analysis_imp_requested_tx #(usb_packet, usb_scoreboard)
    requested_tx_imp;

  uvm_analysis_imp_sie_tx #(usb_packet, usb_scoreboard)
    sie_tx_imp;

  uvm_analysis_imp_wire_tx #(usb_wire_frame, usb_scoreboard)
    wire_tx_imp;

  uvm_analysis_imp_peer_rx #(usb_packet, usb_scoreboard)
    peer_rx_imp;

  uvm_analysis_imp_sie_rx #(usb_packet, usb_scoreboard)
    sie_rx_imp;


  // ------------------------------------------------------------
  // Packet and frame queues
  // ------------------------------------------------------------

  usb_packet tx_requested[$];
  usb_packet tx_expected[$];

  usb_packet rx_expected[$];
  usb_packet rx_observed[$];

  usb_wire_frame tx_observed[$];


  // Number of packets planned by the tests.
  int expected_tx = 0;
  int expected_rx = 0;

  // Set to 0 using +SCB_BYTES=0 to suppress matching-byte prints.
  int show_bytes = 1;


  // ------------------------------------------------------------
  // Constructor
  // ------------------------------------------------------------

  function new(string n, uvm_component p);

    super.new(n, p);

    requested_tx_imp = new("requested_tx_imp", this);
    sie_tx_imp       = new("sie_tx_imp", this);
    wire_tx_imp      = new("wire_tx_imp", this);
    peer_rx_imp      = new("peer_rx_imp", this);
    sie_rx_imp       = new("sie_rx_imp", this);

  endfunction


  // ------------------------------------------------------------
  // Build phase
  // ------------------------------------------------------------

  function void build_phase(uvm_phase phase);

    super.build_phase(phase);

    if ($value$plusargs("SCB_BYTES=%d", show_bytes)) begin
    end

  endfunction


  // ------------------------------------------------------------
  // Analysis write methods
  // ------------------------------------------------------------

  function void write_requested_tx(usb_packet p);
    tx_requested.push_back(p);
  endfunction

  function void write_sie_tx(usb_packet p);
    tx_expected.push_back(p);
  endfunction

  function void write_wire_tx(usb_wire_frame f);
    tx_observed.push_back(f);
  endfunction

  function void write_peer_rx(usb_packet p);
    rx_expected.push_back(p);
  endfunction

  function void write_sie_rx(usb_packet p);
    rx_observed.push_back(p);
  endfunction


  // ------------------------------------------------------------
  // Check phase
  // ------------------------------------------------------------

  function void check_phase(uvm_phase phase);

    logic [1:0] expected_bits[$];

    byte unsigned decoded[$];

    string decode_error;

    int cpb;
    int n;

    // RX packet counters.
    int rx_packets_compared;
    int rx_packets_matched;
    int rx_packets_mismatched;
    int rx_missing_packets;
    int rx_extra_packets;

    // RX byte counters.
    int rx_bytes_compared;
    int rx_bytes_matched;
    int rx_bytes_mismatched;
    int rx_missing_bytes;
    int rx_extra_bytes;

    int bytes_to_compare;

    bit packet_match;

    super.check_phase(phase);


    // Initialize summary counters.

    rx_packets_compared   = 0;
    rx_packets_matched    = 0;
    rx_packets_mismatched = 0;
    rx_missing_packets    = 0;
    rx_extra_packets      = 0;

    rx_bytes_compared     = 0;
    rx_bytes_matched      = 0;
    rx_bytes_mismatched   = 0;
    rx_missing_bytes      = 0;
    rx_extra_bytes        = 0;


    // ----------------------------------------------------------
    // Overall packet counts
    // ----------------------------------------------------------

    `uvm_info(
      "SCB_COUNTS",
      $sformatf(
        "TX packets: planned=%0d requested=%0d accepted=%0d wire=%0d; RX packets: planned=%0d sent=%0d observed=%0d",
        expected_tx,
        tx_requested.size(),
        tx_expected.size(),
        tx_observed.size(),
        expected_rx,
        rx_expected.size(),
        rx_observed.size()
      ),
      UVM_LOW
    )

    if (
      tx_requested.size() != expected_tx ||
      tx_expected.size()  != expected_tx ||
      tx_observed.size()  != expected_tx
    ) begin

      `uvm_error(
        "TX_COUNT",
        $sformatf(
          "planned %0d, requested %0d, accepted %0d, wire frames %0d",
          expected_tx,
          tx_requested.size(),
          tx_expected.size(),
          tx_observed.size()
        )
      )

    end


    if (
      rx_expected.size() != expected_rx ||
      rx_observed.size() != expected_rx
    ) begin

      `uvm_error(
        "RX_COUNT",
        $sformatf(
          "planned %0d, peer sent %0d, received %0d",
          expected_rx,
          rx_expected.size(),
          rx_observed.size()
        )
      )

    end


    // ----------------------------------------------------------
    // TX: compare requested packets with SIE-accepted packets
    // ----------------------------------------------------------

    n = (tx_requested.size() < tx_expected.size())
        ? tx_requested.size()
        : tx_expected.size();

    for (int i = 0; i < n; i++) begin

      `uvm_info(
        "SCB_SIE_PACKET",
        $sformatf(
          "TX packet=%0d expected bytes=%0d SIE accepted bytes=%0d",
          i,
          tx_requested[i].data.size(),
          tx_expected[i].data.size()
        ),
        UVM_LOW
      )

      if (
        tx_requested[i].data.size() !=
        tx_expected[i].data.size()
      ) begin

        `uvm_error(
          "SIE_COUNT",
          $sformatf(
            "packet %0d requested %0d accepted %0d bytes",
            i,
            tx_requested[i].data.size(),
            tx_expected[i].data.size()
          )
        )

      end else begin

        for (int k = 0; k < tx_requested[i].data.size(); k++) begin

          if (show_bytes) begin

            `uvm_info(
              "SCB_SIE_BYTE",
              $sformatf(
                "TX packet=%0d byte=%0d expected=%02x actual=%02x %s",
                i,
                k,
                tx_requested[i].data[k],
                tx_expected[i].data[k],
                (tx_requested[i].data[k] === tx_expected[i].data[k])
                  ? "MATCH"
                  : "MISMATCH"
              ),
              UVM_LOW
            )

          end

          if (
            tx_requested[i].data[k] !==
            tx_expected[i].data[k]
          ) begin

            `uvm_error(
              "SIE_DATA",
              $sformatf(
                "packet %0d byte %0d requested %02x accepted %02x",
                i,
                k,
                tx_requested[i].data[k],
                tx_expected[i].data[k]
              )
            )

          end

        end

      end

    end


    // ----------------------------------------------------------
    // TX: decode the observed wire frame and compare it with the
    // requested packet.
    // ----------------------------------------------------------

    n = (tx_requested.size() < tx_observed.size())
        ? tx_requested.size()
        : tx_observed.size();

    for (int i = 0; i < n; i++) begin

      decode_error = usb_wire_decoder::decode(
        tx_observed[i],
        tx_requested[i].sof,
        decoded
      );

      `uvm_info(
        "SCB_TX_PACKET",
        $sformatf(
          "TX packet=%0d speed=%0d expected bytes=%0d decoded bytes=%0d decode=%s",
          i,
          tx_requested[i].speed,
          tx_requested[i].data.size(),
          decoded.size(),
          (decode_error == "") ? "OK" : decode_error
        ),
        UVM_LOW
      )

      if (decode_error != "") begin

        `uvm_error(
          "TX_DECODE",
          $sformatf(
            "packet %0d: %s",
            i,
            decode_error
          )
        )

      end else if (
        decoded.size() != tx_requested[i].data.size()
      ) begin

        `uvm_error(
          "TX_DECODE_COUNT",
          $sformatf(
            "packet %0d decoded %0d bytes expected %0d",
            i,
            decoded.size(),
            tx_requested[i].data.size()
          )
        )

      end else begin

        for (int k = 0; k < decoded.size(); k++) begin

          if (show_bytes) begin

            `uvm_info(
              "SCB_TX_BYTE",
              $sformatf(
                "TX packet=%0d byte=%0d expected=%02x actual=%02x %s",
                i,
                k,
                tx_requested[i].data[k],
                decoded[k],
                (decoded[k] === tx_requested[i].data[k])
                  ? "MATCH"
                  : "MISMATCH"
              ),
              UVM_LOW
            )

          end

          if (decoded[k] !== tx_requested[i].data[k]) begin

            `uvm_error(
              "TX_DECODE_DATA",
              $sformatf(
                "packet %0d byte %0d got %02x expected %02x",
                i,
                k,
                decoded[k],
                tx_requested[i].data[k]
              )
            )

          end

        end

      end


      // Compare the full expected and observed TX wire samples.

      usb_model::encode(tx_requested[i], expected_bits);

      cpb = usb_model::clocks_per_bit(tx_requested[i].speed);

      `uvm_info(
        "SCB_TX_WIRE",
        $sformatf(
          "TX packet=%0d expected samples=%0d actual samples=%0d",
          i,
          expected_bits.size() * cpb,
          tx_observed[i].samples.size()
        ),
        UVM_LOW
      )

      if (tx_observed[i].speed != tx_requested[i].speed) begin

        `uvm_error(
          "TX_SPEED",
          "speed mismatch"
        )

      end

      if (
        tx_observed[i].samples.size() !=
        expected_bits.size() * cpb
      ) begin

        `uvm_error(
          "TX_LENGTH",
          $sformatf(
            "packet %0d: got %0d clock samples expected %0d",
            i,
            tx_observed[i].samples.size(),
            expected_bits.size() * cpb
          )
        )

      end else begin

        for (
          int k = 0;
          k < tx_observed[i].samples.size();
          k++
        ) begin

          if (
            tx_observed[i].samples[k] !==
            expected_bits[k / cpb]
          ) begin

            `uvm_error(
              "TX_WIRE",
              $sformatf(
                "packet %0d clock %0d symbol %0d got %b expected %b",
                i,
                k,
                k / cpb,
                tx_observed[i].samples[k],
                expected_bits[k / cpb]
              )
            )

            break;

          end

        end

      end

    end


    // ----------------------------------------------------------
    // RX: compare expected packets with observed packets.
    // Packets are paired by their queue index.
    // ----------------------------------------------------------

    n = (rx_expected.size() < rx_observed.size())
        ? rx_expected.size()
        : rx_observed.size();

    for (int i = 0; i < n; i++) begin

      packet_match = 1'b1;

      rx_packets_compared++;


      `uvm_info(
        "SCB_RX_PACKET",
        $sformatf(
          "RX packet=%0d speed=%0d expected bytes=%0d actual bytes=%0d",
          i,
          rx_expected[i].speed,
          rx_expected[i].data.size(),
          rx_observed[i].data.size()
        ),
        UVM_LOW
      )


      // Check for missing or extra bytes in this paired packet.

      if (
        rx_expected[i].data.size() !=
        rx_observed[i].data.size()
      ) begin

        packet_match = 1'b0;

        `uvm_error(
          "RX_LENGTH",
          $sformatf(
            "packet %0d expected %0d bytes got %0d",
            i,
            rx_expected[i].data.size(),
            rx_observed[i].data.size()
          )
        )

        if (
          rx_expected[i].data.size() >
          rx_observed[i].data.size()
        ) begin

          rx_missing_bytes +=
            rx_expected[i].data.size() -
            rx_observed[i].data.size();

        end else begin

          rx_extra_bytes +=
            rx_observed[i].data.size() -
            rx_expected[i].data.size();

        end

      end


      // Compare bytes present in both packets, even if the
      // lengths are different.

      bytes_to_compare =
        (rx_expected[i].data.size() <
         rx_observed[i].data.size())
          ? rx_expected[i].data.size()
          : rx_observed[i].data.size();


      for (int k = 0; k < bytes_to_compare; k++) begin

        rx_bytes_compared++;

        if (
          rx_expected[i].data[k] ===
          rx_observed[i].data[k]
        ) begin

          rx_bytes_matched++;

          if (show_bytes) begin

            `uvm_info(
              "SCB_RX_BYTE",
              $sformatf(
                "RX packet=%0d byte=%0d expected=%02x actual=%02x MATCH",
                i,
                k,
                rx_expected[i].data[k],
                rx_observed[i].data[k]
              ),
              UVM_LOW
            )

          end

        end else begin

          rx_bytes_mismatched++;

          packet_match = 1'b0;

          `uvm_error(
            "RX_DATA",
            $sformatf(
              "RX packet=%0d byte=%0d expected=%02x actual=%02x MISMATCH",
              i,
              k,
              rx_expected[i].data[k],
              rx_observed[i].data[k]
            )
          )

        end

      end


      // A packet matches only if its length and all compared
      // byte values match.

      if (packet_match) begin

        rx_packets_matched++;

        `uvm_info(
          "SCB_RX_RESULT",
          $sformatf(
            "RX packet %0d: MATCH",
            i
          ),
          UVM_LOW
        )

      end else begin

        rx_packets_mismatched++;

        `uvm_info(
          "SCB_RX_RESULT",
          $sformatf(
            "RX packet %0d: MISMATCH",
            i
          ),
          UVM_LOW
        )

      end

    end


    // Count whole packets that do not have a counterpart.

    if (rx_expected.size() > rx_observed.size()) begin

      rx_missing_packets =
        rx_expected.size() - rx_observed.size();

    end else begin

      rx_extra_packets =
        rx_observed.size() - rx_expected.size();

    end


    // ----------------------------------------------------------
    // RX summary report
    // ----------------------------------------------------------

    `uvm_info(
      "SCB_RX_SUMMARY",
      $sformatf(
        {
          "\n",
          "========== RX SCOREBOARD SUMMARY ==========\n",
          "Packets planned                 : %0d\n",
          "Peer expected packets recorded  : %0d\n",
          "Packets observed at SIE         : %0d\n",
          "Packets compared                : %0d\n",
          "Packets matched                 : %0d\n",
          "Packets mismatched              : %0d\n",
          "Packets missing                 : %0d\n",
          "Extra packets observed          : %0d\n",
          "-------------------------------------------\n",
          "Bytes compared                  : %0d\n",
          "Bytes matched                   : %0d\n",
          "Bytes mismatched                : %0d\n",
          "Missing bytes in paired packets : %0d\n",
          "Extra bytes in paired packets   : %0d\n",
          "==========================================="
        },
        expected_rx,
        rx_expected.size(),
        rx_observed.size(),
        rx_packets_compared,
        rx_packets_matched,
        rx_packets_mismatched,
        rx_missing_packets,
        rx_extra_packets,
        rx_bytes_compared,
        rx_bytes_matched,
        rx_bytes_mismatched,
        rx_missing_bytes,
        rx_extra_bytes
      ),
      UVM_LOW
    )

  endfunction

endclass
