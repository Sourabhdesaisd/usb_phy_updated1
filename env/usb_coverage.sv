`uvm_analysis_imp_decl(_cov_tx)
`uvm_analysis_imp_decl(_cov_rx)
class usb_coverage extends uvm_subscriber #(usb_packet);
  `uvm_component_utils(usb_coverage)
  uvm_analysis_imp_cov_tx #(usb_packet,usb_coverage) tx_imp;
  uvm_analysis_imp_cov_rx #(usb_packet,usb_coverage) rx_imp;
  covergroup packet_cg with function sample(int speed, int direction, int length, bit sof, int pattern, int stuffing);
    option.per_instance=1;
    cp_speed: coverpoint speed {bins ls={0}; bins fs={1}; bins hs={2};}
    cp_direction: coverpoint direction {bins tx={0}; bins rx={1};}
    cp_length: coverpoint length {bins one={1}; bins short_packet={[2:16]}; bins medium_packet={[17:64]}; bins long_packet={[65:256]}; bins maximum={[257:1027]};}
    cp_sof: coverpoint sof;
    cp_pattern: coverpoint pattern {bins zero={0}; bins ones={1}; bins alternating={2}; bins other={3};}
    cp_stuff: coverpoint stuffing {bins none={0}; bins internal={1}; bins trailing={2};}
    speed_direction: cross cp_speed,cp_direction;
    traffic_cross: cross cp_speed,cp_length,cp_pattern,cp_stuff,cp_sof;
  endgroup
  covergroup testmode_cg with function sample(int speed, int selector);
    option.per_instance=1;
    cp_tm_speed: coverpoint speed { bins fs={1}; bins hs={2}; bins ls={0}; }
    cp_tm_selector: coverpoint selector {
      bins test_j={1}; bins test_k={2}; bins test_se0_nak={3};
      bins test_packet={4}; bins force_enable_reserved={[5:7]}; bins off={0};
    }
    tm_speed_selector: cross cp_tm_speed, cp_tm_selector;
  endgroup
  function new(string n,uvm_component p);
    super.new(n,p); tx_imp=new("tx_imp",this); rx_imp=new("rx_imp",this); packet_cg=new(); testmode_cg=new();
  endfunction
  function int pattern(usb_packet p);
    if(p.data.size()==0) return 3;
    case(p.data[0]) 8'h00:return 0; 8'hff:return 1; 8'h55,8'haa:return 2; default:return 3; endcase
  endfunction
  function int stuff_kind(usb_packet p);
    int ones=1, status=0;
    foreach(p.data[i]) for(int b=0;b<8;b++) begin
      if(p.data[i][b]) ones++; else ones=0;
      if(ones==6) begin
        if(i==p.data.size()-1 && b==7) return 2;
        status=1; ones=0;
      end
    end
    return status;
  endfunction
  function void sample_testmode(int speed, int selector); testmode_cg.sample(speed,selector); endfunction
  function void write_cov_tx(usb_packet p); packet_cg.sample(int'(p.speed),0,p.data.size(),p.sof,pattern(p),stuff_kind(p)); endfunction
  function void write_cov_rx(usb_packet p); packet_cg.sample(int'(p.speed),1,p.data.size(),p.sof,pattern(p),stuff_kind(p)); endfunction
  function void write(usb_packet t); endfunction
endclass

