`uvm_analysis_imp_decl(_requested_tx)
`uvm_analysis_imp_decl(_sie_tx)
`uvm_analysis_imp_decl(_wire_tx)
`uvm_analysis_imp_decl(_peer_rx)
`uvm_analysis_imp_decl(_sie_rx)

class usb_scoreboard extends uvm_scoreboard;
  `uvm_component_utils(usb_scoreboard)
  uvm_analysis_imp_requested_tx #(usb_packet,usb_scoreboard) requested_tx_imp;
  uvm_analysis_imp_sie_tx #(usb_packet,usb_scoreboard) sie_tx_imp;
  uvm_analysis_imp_wire_tx #(usb_wire_frame,usb_scoreboard) wire_tx_imp;
  uvm_analysis_imp_peer_rx #(usb_packet,usb_scoreboard) peer_rx_imp;
  uvm_analysis_imp_sie_rx #(usb_packet,usb_scoreboard) sie_rx_imp;
  usb_packet tx_requested[$], tx_expected[$], rx_expected[$], rx_observed[$];
  usb_wire_frame tx_observed[$];
  int expected_tx=0, expected_rx=0;
  int show_bytes=1;
  function new(string n,uvm_component p);
    super.new(n,p);
    requested_tx_imp=new("requested_tx_imp",this); sie_tx_imp=new("sie_tx_imp",this); wire_tx_imp=new("wire_tx_imp",this);
    peer_rx_imp=new("peer_rx_imp",this); sie_rx_imp=new("sie_rx_imp",this);
  endfunction
  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if ($value$plusargs("SCB_BYTES=%d",show_bytes)) begin end
  endfunction
  function void write_requested_tx(usb_packet p); tx_requested.push_back(p); endfunction
  function void write_sie_tx(usb_packet p); tx_expected.push_back(p); endfunction
  function void write_wire_tx(usb_wire_frame f); tx_observed.push_back(f); endfunction
  function void write_peer_rx(usb_packet p); rx_expected.push_back(p); endfunction
  function void write_sie_rx(usb_packet p); rx_observed.push_back(p); endfunction
  function void check_phase(uvm_phase phase);
    logic [1:0] expected_bits[$]; byte unsigned decoded[$]; string decode_error; int cpb, n;
    super.check_phase(phase);
    `uvm_info("SCB_COUNTS",$sformatf("TX packets: planned=%0d requested=%0d accepted=%0d wire=%0d; RX packets: planned=%0d sent=%0d observed=%0d",expected_tx,tx_requested.size(),tx_expected.size(),tx_observed.size(),expected_rx,rx_expected.size(),rx_observed.size()),UVM_LOW)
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

endclass
