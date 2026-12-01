// LS/FS: exercise packet dribble and byte-alignment reporting.
// HS: dribble is not a legal option in this BFM, so send a legal aligned HS
// packet and require the HS RX packet to be decoded. Missing HS RX is a FAIL.
class usb_phy_alignment_test extends usb_phy_base_test;
  `uvm_component_utils(usb_phy_alignment_test)

  function new(string name="usb_phy_alignment_test", uvm_component parent=null);
    super.new(name,parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    usb_slave_packet_seq packet;
    int period;
    int before_eop;

    phase.raise_objection(this);
    wait(env_cfg.phy_cfg.vif.rst_n===1'b1);
    period=env_cfg.usb_bfm_cfg.default_bit_time_cycles;
    env.scoreboard.require_expected_rx=1'b1;
    before_eop=env.scoreboard.rx_eop_count;
    repeat(period*10) @(posedge env_cfg.phy_cfg.vif.clk);

    packet=usb_slave_packet_seq::type_id::create("alignment_packet");
    packet.packet_speed=env_cfg.speed;
    packet.payload.push_back(8'h2d);
    packet.payload.push_back(8'h00); // Last bit zero clears stuffing run.
    if (env_cfg.speed==HS)
      packet.dribble_bits=0;
    else
      packet.dribble_bits=3;
    packet.start(env.usb_ag.sequencer);

    if (env_cfg.speed==HS) begin
      for (int t=0; t<256 && env.scoreboard.rx_eop_count==before_eop; t++)
        @(posedge env_cfg.phy_cfg.vif.clk);
      if (env.scoreboard.rx_eop_count!=before_eop+1)
        `uvm_error("ALIGN","Aligned HS peer packet was not decoded by DUT RX")
    end else begin
      for(int t=0;t<period*15 && env.scoreboard.rx_eop_count==before_eop;t++)
        @(posedge env_cfg.phy_cfg.vif.clk);
      // T_END reports the final alignment status after the last byte token.
      for(int t=0;t<32 && env.scoreboard.rx_align_error_count==0;t++)
        @(posedge env_cfg.phy_cfg.vif.clk);
      if(env.scoreboard.rx_eop_count!=before_eop+1 ||
         env.scoreboard.rx_align_error_count==0 ||
         env.scoreboard.rx_error_count!=0)
        `uvm_error("ALIGN","Expected intact packet and alignment status without RxError")
    end
    phase.drop_objection(this);
  endtask
endclass
