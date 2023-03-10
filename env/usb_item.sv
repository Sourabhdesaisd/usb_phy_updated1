class usb_packet extends uvm_sequence_item;
  `uvm_object_utils(usb_packet)
  byte unsigned data[$];
  speed_t speed;
  longint unsigned accept_cycle, last_accept_cycle, present_cycle;
  bit sof;
  int unsigned gap_clks;
  function new(string name="usb_packet"); super.new(name); endfunction
endclass

class usb_wire_frame extends uvm_sequence_item;
  `uvm_object_utils(usb_wire_frame)
  logic [1:0] samples[$];
  longint unsigned start_cycle, end_cycle;
  speed_t speed;
  logic [2:0] test_sel; // selector captured when this frame starts; 4=Test_Packet
  function new(string name="usb_wire_frame"); super.new(name); endfunction
endclass

