`timescale 1ns/1ps
// CDR v8 unit-level behavioral and architecture checks.
// HS runs with phase-aligned incoming digital data; this does not prove
// independent-clock recovery, analog jitter tolerance, or USB compliance.
module cdr_v8_tb;
  logic clk=0,rst_n=0; always #1.041667 clk=~clk;
  logic [1:0] speed=1; logic dp=1,dm=0;
  wire dp_out,dm_out,cdr_strobe;
  int cycle=0,strobes=0,edges=0,checks=0,hs_cycles=0;
  logic dg_rst_n=0,dg_en=1,dg_dp=0,dg_dm=0;
  wire dg_dp_out,dg_dm_out;
  usb_fs_ls_sync_deglitch #(.DEGLITCH_CNT(3)) filter3(
    .clk(clk),.rst_n(dg_rst_n),.en(dg_en),.idle_dp(1'b0),.idle_dm(1'b0),
    .dp(dg_dp),.dm(dg_dm),.dp_sync(dg_dp_out),.dm_sync(dg_dm_out));
  usb_cdr_top dut(.clk(clk),.rst_n(rst_n),.speed(speed),.dp(dp),.dm(dm),
    .dp_out(dp_out),.dm_out(dm_out),.cdr_strobe(cdr_strobe));
  // Check phase counter and sample pipeline from the documented interface
  // between sub-blocks. Inputs are captured before the active clock edge;
  // outputs are checked after nonblocking assignments have settled.
  always @(posedge clk) begin : contract_checker
    logic en0, edge0, valid0, sample0, d0, m0;
    logic [8:0] count0, osr0;
    en0=dut.u_cdr_fs_ls.core_en;
    edge0=dut.u_cdr_fs_ls.edge_detect;
    valid0=dut.u_cdr_fs_ls.phase_valid;
    sample0=dut.u_cdr_fs_ls.sample_enable;
    count0=dut.u_cdr_fs_ls.phase_count;
    osr0=dut.u_cdr_fs_ls.osr;
    d0=dut.u_cdr_fs_ls.dp_sync; m0=dut.u_cdr_fs_ls.dm_sync;
    cycle++;
    #0.001;
    if(rst_n && speed!=2) begin
      if(en0) begin
        if(edge0) begin
          edges++;
          if(dut.u_cdr_fs_ls.phase_count !== 0 || dut.u_cdr_fs_ls.phase_valid !== 1)
            $fatal(1,"CDR phase did not restart on edge at cycle %0d",cycle);
        end else if(valid0) begin
          if(dut.u_cdr_fs_ls.phase_count !== ((count0==osr0-1)?0:count0+1))
            $fatal(1,"CDR phase count/wrap mismatch at cycle %0d",cycle);
        end
        if(dut.u_cdr_fs_ls.cdr_strobe !== sample0)
          $fatal(1,"CDR strobe not aligned with sample enable at cycle %0d",cycle);
        if(sample0 && {dp_out,dm_out} !== {d0,m0})
          $fatal(1,"CDR sampled data not aligned with strobe at cycle %0d",cycle);
        if(cdr_strobe) strobes++;
      end
      checks++;
    end
    if(!rst_n || speed!=2) hs_cycles=0;
    else begin
      hs_cycles++;
      if(hs_cycles>2 && cdr_strobe!==1'b1)
        $fatal(1,"HS retimer strobe must be high when HS selected");
    end
  end
  always @(negedge clk) begin
    #0.001;
    if(rst_n && speed==2 && hs_cycles>2 &&
       {dp_out,dm_out} !== {dut.u_cdr_hs.dp_ff,dut.u_cdr_hs.dm_ff})
      $fatal(1,"HS falling-edge retiming or mux mismatch");
  end
  task set_mode(logic [1:0] mode);
    @(negedge clk); rst_n=0; speed=mode;
    case(mode) 0:{dp,dm}=2'b01; 1:{dp,dm}=2'b10; default:{dp,dm}=2'b00; endcase
    repeat(8) @(negedge clk); rst_n=1; repeat(12) @(negedge clk);
  endtask
  task fsls_case(logic [1:0] mode, int cpb);
    int start_strobes, start_edges;
    set_mode(mode);
    if(cdr_strobe!==0) $fatal(1,"unexpected CDR strobe before first input edge");
    start_strobes=strobes; start_edges=edges;
    // J/K alternating with +/- one PHY clock of deterministic bit jitter.
    for(int n=0;n<12;n++) begin
      @(negedge clk); {dp,dm}=(n%2==0)?((mode==0)?2'b10:2'b01):((mode==0)?2'b01:2'b10);
      repeat(cpb+((n%2==0)?-1:1)-1) @(negedge clk);
    end
    // v8 says acquisition persists and strobe free-runs in idle.
    @(negedge clk); {dp,dm}=(mode==0)?2'b01:2'b10;
    repeat(4*cpb) @(negedge clk);
    if(strobes-start_strobes<12 || edges-start_edges<10)
      $fatal(1,"CDR insufficient acquisition/tracking events speed=%0d strobe=%0d edges=%0d",mode,strobes-start_strobes,edges-start_edges);
  endtask
  task speed_change_case();
    // Switch from LS to FS while idle; core_en must drop for one PHY cycle.
    @(negedge clk); speed=1; {dp,dm}=2'b10;
    #0.001;
    if(dut.u_cdr_fs_ls.core_en!==0) $fatal(1,"speed change did not disable LS/FS core");
    @(negedge clk); #0.001;
    if(dut.u_cdr_fs_ls.core_en!==1) $fatal(1,"LS/FS core did not re-enable after speed change");
    repeat(100) @(negedge clk);
  endtask
  task hs_case();
    set_mode(2);
    repeat(20) begin
      @(negedge clk); {dp,dm}=($urandom_range(1,0)?2'b10:2'b01);
      @(posedge clk); #0.001;
      if(cdr_strobe!==1) $fatal(1,"HS strobe missing");
    end
  endtask
  task pulse_filter(bit line_select, int width, bit should_pass);
    bit observed;
    observed=0;
    @(negedge clk); if(line_select) dg_dm=1; else dg_dp=1;
    for(int t=0;t<width;t++) begin
      @(negedge clk); if(line_select ? dg_dm_out : dg_dp_out) observed=1;
    end
    if(line_select) dg_dm=0; else dg_dp=0;
    repeat(12) begin
      @(negedge clk); if(line_select ? dg_dm_out : dg_dp_out) observed=1;
    end
    if(observed!=should_pass)
      $fatal(1,"N=3 deglitch line=%0d width=%0d observed=%0d expected=%0d",line_select,width,observed,should_pass);
  endtask
  task deglitch_case();
    @(negedge clk); dg_rst_n=1; repeat(8) @(negedge clk);
    for(int line=0;line<2;line++) begin
      pulse_filter(line,1,0); pulse_filter(line,2,0);
      pulse_filter(line,3,1); pulse_filter(line,8,1);
    end
    @(negedge clk); dg_en=0; repeat(4) @(negedge clk);
    if(dg_dp_out!==0 || dg_dm_out!==0) $fatal(1,"deglitch output not idle while disabled");
    dg_en=1;
  endtask
  initial begin
    deglitch_case(); fsls_case(1,40); fsls_case(0,320); speed_change_case(); hs_case();
    if(checks<100 || strobes<24) $fatal(1,"insufficient CDR checking activity");
    $display("CDR_V8_UNIT_PASS checks=%0d strobes=%0d edges=%0d",checks,strobes,edges);
    $finish;
  end
endmodule
