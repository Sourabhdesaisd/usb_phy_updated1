// Independent peer wire oracle checks every NRZI symbol, stuffing bit and EOP.
// Run with USB_SPEED=0, 1 and 2. HS SOF selects the 40-symbol EOP.
class usb_phy_tx_corner_test extends usb_phy_base_test;
  `uvm_component_utils(usb_phy_tx_corner_test)
  int packets, bytes_checked;

  function new(string name="usb_phy_tx_corner_test", uvm_component parent=null);
    super.new(name,parent);
  endfunction

  task send_and_check(string label, byte unsigned data[$], bit sof=0);
    usb_directed_tx_seq seq;
    virtual usb_phy_if #(8) vif=env_cfg.phy_cfg.vif;
    seq=usb_directed_tx_seq::type_id::create("tx_corner_packet");
    seq.packet_speed=env_cfg.speed;
    seq.is_sof=sof;
    foreach(data[i]) seq.bytes.push_back(data[i]);
    packets++;
    bytes_checked+=data.size();
    `uvm_info("TX_CORNER",$sformatf("START %s speed=%s packet=%0d bytes=%0d SOF=%0b",
      label,env_cfg.speed.name(),packets,data.size(),sof),UVM_LOW)
    seq.start(env.phy_ag.sequencer);
    for(int t=0;t<1_000_000 &&
        (env.tx_wire_checker.packets_checked<packets ||
         env.scoreboard.serial_tx_bytes_checked<bytes_checked);t++)
      @(posedge vif.clk);
    if(env.tx_wire_checker.packets_checked!=packets ||
       env.scoreboard.serial_tx_bytes_checked!=bytes_checked)
      `uvm_error("TX_CORNER",$sformatf("%s expected packets=%0d bytes=%0d; wire=%0d scoreboard=%0d",
         label,packets,bytes_checked,env.tx_wire_checker.packets_checked,
         env.scoreboard.serial_tx_bytes_checked))
  endtask

  virtual task run_phase(uvm_phase phase);
    byte unsigned bytes[$];
    phase.raise_objection(this);
    wait(env_cfg.phy_cfg.vif.rst_n===1'b1);
    if(env.tx_wire_checker==null || env.scoreboard==null || env.phy_ag.sequencer==null)
      `uvm_fatal("TX_CORNER","Active SIE agent, scoreboard and wire peer required")
    packets=env.tx_wire_checker.packets_checked;
    bytes_checked=env.scoreboard.serial_tx_bytes_checked;
    bytes.push_back(8'h00);
    send_and_check("single zero byte",bytes);
    bytes.delete(); bytes.push_back(8'hff);
    send_and_check("single FF with trailing stuffed zero",bytes);
    bytes.delete(); bytes.push_back(8'hfc); bytes.push_back(8'hff);
    send_and_check("stuffing across byte boundary",bytes);
    bytes.delete(); bytes.push_back(8'h55); bytes.push_back(8'haa);
    bytes.push_back(8'h01); bytes.push_back(8'h80);
    send_and_check("alternating and end bit positions",bytes);
    bytes.delete();
    for(int i=0;i<32;i++)
      bytes.push_back(i%4==0 ? 8'hff : i%4==1 ? 8'h00 : i%4==2 ? 8'h7e : 8'h2d);
    send_and_check("thirty-two bytes with repeated stuffing",bytes);
    if(env_cfg.speed==HS) begin
      bytes.delete(); bytes.push_back(8'ha5); bytes.push_back(8'hff);
      send_and_check("HS forty-symbol SOF EOP",bytes,1);
      if(env.tx_wire_checker.long_eop_checked==0)
        `uvm_error("TX_CORNER","HS SOF EOP was not checked")
    end
    if(env.tx_wire_checker.stuffed_bits_checked==0)
      `uvm_error("TX_CORNER","No TX stuffed zero was checked")
    phase.drop_objection(this);
  endtask
endclass
