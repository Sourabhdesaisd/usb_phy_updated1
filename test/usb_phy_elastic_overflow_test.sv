// Stall the SIE clock-enable view while the peer sends a long packet at LS,
// FS or HS. At HS, missing receiver samples must remain a visible failure; do
// not silently skip the overflow/recovery checks.
class usb_phy_elastic_overflow_test extends usb_phy_base_test;
  `uvm_component_utils(usb_phy_elastic_overflow_test)

  function new(string name="usb_phy_elastic_overflow_test", uvm_component parent=null);
    super.new(name,parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    usb_slave_packet_seq packet;
    byte unsigned recovery[$];
    virtual usb_phy_if #(8) vif;
    int period, before_eop;
    phase.raise_objection(this);
    vif=env_cfg.phy_cfg.vif;
    wait(vif.rst_n===1'b1);
    // Do not skip HS. The peer still drives an HS packet and the overflow / 
    // recovery checks must report if the HS RX pipeline produces no data.
    period=env_cfg.usb_bfm_cfg.default_bit_time_cycles;
    env.scoreboard.expect_rx_error=1;
    repeat(period*10) @(posedge vif.clk);
    packet=usb_slave_packet_seq::type_id::create("overflow_packet");
    packet.packet_speed=env_cfg.speed;
    packet.score_packet=0; // The full buffer necessarily drops payload bytes.
    repeat(24) packet.payload.push_back(8'h2d);

    @(negedge vif.clk);
    vif.sie_clk_gate=1'b0;
    packet.start(env.usb_ag.sequencer);
    @(negedge vif.clk);
    vif.sie_clk_gate=1'b1;

    for(int t=0;t<period*10 &&
                    env.scoreboard.rx_eb_overflow_count==0;t++)
      @(posedge vif.clk);
    if(env.scoreboard.rx_eb_overflow_count!=1 ||
       env.scoreboard.rx_error_count!=1)
      `uvm_error("EB_OVF",$sformatf(
        "Expected one overflow and RxError; observed overflow=%0d RxError=%0d",
        env.scoreboard.rx_eb_overflow_count,env.scoreboard.rx_error_count))
    if(env.scoreboard.rx_byte_count>=packet.payload.size())
      `uvm_error("EB_OVF","Overflow claimed but no byte was dropped")

    // Verify the next packet clears the sticky overflow flag and is intact.
    env.scoreboard.expect_rx_error=0;
    env.scoreboard.require_expected_rx=1;
    before_eop=env.scoreboard.rx_eop_count;
    repeat(period*12) @(posedge vif.clk);
    recovery.push_back(8'h2d);
    recovery.push_back(8'h00);
    env.usb_ag.send_packet(recovery);
    for(int t=0;t<period*15 &&
                    env.scoreboard.rx_eop_count==before_eop;t++)
      @(posedge vif.clk);
    repeat(32) @(posedge vif.clk);
    if(env.scoreboard.rx_eop_count!=before_eop+1 ||
       env.scoreboard.rx_eb_overflow_count!=1 ||
       vif.rx_eb_overflow!==1'b0)
      `uvm_error("EB_OVF","No clean RX recovery after elastic-buffer overflow")
    phase.drop_objection(this);
  endtask
endclass
