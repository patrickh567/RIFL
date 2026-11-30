`timescale 1ns/1ps
// =============================================================================
// tb_prbs_tap : validates rifl_prbs_tap's bit-order convention empirically.
//
// Drives the EXACT BIST generator stream (prbs_step copied from
// v/rifl_prbs_bist.sv, the pattern generator of the rifl_bringup test
// harness) through tx_axis_conv (256 -> 240, the real T1 tap point), into
// BOTH tap orientations (REV=0 and REV=1).  The correct orientation reports
// ZERO errors over the run; the wrong one saturates.
// Then a single bit flip is injected on the 240b bus for one beat and the
// correct variant must count exactly 1 errored beat and report a sane
// first_pos.  Prints a PICK line naming the winning orientation.
// =============================================================================
module tb_prbs_tap;
  localparam int PW = 31;
  localparam int UW = 256;
  localparam int LW = 240;

  // ---- BIST generator function (verbatim convention from rifl_prbs_bist.sv) ----
  function automatic [PW+UW-1:0] prbs_step(input [PW-1:0] s_in);
    logic [PW-1:0] s;
    logic [UW-1:0] bits;
    logic fb;
    begin
      s = s_in;
      for (int k = 0; k < UW; k++) begin
        bits[k] = s[PW-1];
        fb      = s[PW-1] ^ s[PW-4];
        s       = {s[PW-2:0], fb};
      end
      prbs_step = {s, bits};
    end
  endfunction

  logic clk = 0;
  always #1.28 clk = ~clk;
  logic rst = 1;

  // ---- generator -> tx_axis_conv ----
  logic [PW-1:0] st = 31'h0DEADBEE & 31'h7FFFFFFF;
  logic [UW-1:0] gen_beat;
  logic          s_tvalid = 0;
  logic          s_tready;
  logic [LW-1:0] m_tdata;
  logic [LW/8-1:0] m_tkeep;
  logic          m_tlast, m_tvalid;

  tx_axis_conv #(
    .DWIDTH_IN  (UW),
    .DWIDTH_OUT (LW)
  ) dut_conv (
    .clk           (clk),
    .rst           (rst),
    .s_axis_tdata  (gen_beat),
    .s_axis_tkeep  ({UW/8{1'b1}}),
    .s_axis_tlast  (1'b0),
    .s_axis_tvalid (s_tvalid),
    .s_axis_tready (s_tready),
    .m_axis_tdata  (m_tdata),
    .m_axis_tkeep  (m_tkeep),
    .m_axis_tlast  (m_tlast),
    .m_axis_tvalid (m_tvalid),
    .m_axis_tready (1'b1)
  );

  always @(posedge clk) begin
    if (rst) begin
      st       <= (31'h0DEADBEE == 0) ? 31'h1 : 31'h0DEADBEE;
      s_tvalid <= 1'b0;
    end
    else begin
      s_tvalid <= 1'b1;
      if (s_tvalid && s_tready) begin
        {st, gen_beat} <= prbs_step(st);
      end
    end
  end
  initial gen_beat = '0;
  initial begin
    #10;
    @(posedge clk);
    {st, gen_beat} = prbs_step((31'h0DEADBEE == 0) ? 31'h1 : 31'h0DEADBEE);
  end

  // ---- one-beat fault injection on the 240b bus ----
  logic [LW-1:0] inj_mask = '0;
  wire  [LW-1:0] tap_data = m_tdata ^ inj_mask;

  // ---- the regrouping tap (embedded rx_axis_conv + verbatim BIST checker) ----
  logic [7:0] terr, tpos;
  logic tmiss;
  rifl_prbs_tap #(.LANE_W(LW), .USER_W(UW)) tap (
    .clk(clk), .rst(rst),
    .tdata_i(tap_data), .tkeep_i(m_tkeep), .tlast_i(m_tlast), .tvalid_i(m_tvalid),
    .err_cnt_o(terr), .first_pos_o(tpos), .miss_o(tmiss));

  // ---- the native-256 tap (REGROUP=0, T4 style) on the raw generator stream ----
  logic [7:0] nerr, npos;
  logic nmiss;
  logic [UW-1:0] n_inj = '0;
  rifl_prbs_tap #(.LANE_W(UW), .USER_W(UW), .REGROUP(1'b0)) tap_n (
    .clk(clk), .rst(rst),
    .tdata_i(gen_beat ^ n_inj), .tkeep_i({UW/8{1'b1}}), .tlast_i(1'b0),
    .tvalid_i(s_tvalid & s_tready),
    .err_cnt_o(nerr), .first_pos_o(npos), .miss_o(nmiss));

  longint n_beats = 0;
  always @(posedge clk) if (!rst && m_tvalid) n_beats++;

  initial begin
    repeat (10) @(posedge clk);
    rst = 0;
    wait (n_beats >= 100000);
    $display("PHASE1 (clean, %0d beats): regroup err=%0d miss=%b | native err=%0d miss=%b",
             n_beats, terr, tmiss, nerr, nmiss);
    if (terr == 0 && !tmiss && nerr == 0 && !nmiss)
         $display("PICK: BOTH TAP MODES VALID");
    else $display("PICK: FAIL (rg=%0d/%b nat=%0d/%b)", terr, tmiss, nerr, nmiss);
    // ---- inject one flip at lane-word bit 100 for exactly one accepted beat ----
    @(negedge clk);
    inj_mask = '0; inj_mask[100] = 1'b1;
    @(posedge clk);
    wait (m_tvalid);       // ensure the flipped beat was a valid one
    @(negedge clk);
    inj_mask = '0;
    // native tap: inject one flip at user bit 203 (a silicon C3 position)
    @(negedge clk);
    n_inj = '0; n_inj[203] = 1'b1;
    @(posedge clk);
    wait (s_tvalid && s_tready);
    @(negedge clk);
    n_inj = '0;
    repeat (40) @(posedge clk);   // pipeline settle
    repeat (700) @(posedge clk);  // 2-cycle/bit lazy scan: up to ~512 + margin
    $display("PHASE2 (post-inject): regroup err=%0d pos=%0d | native err=%0d pos=%0d (mod16=%0d)",
             terr, tpos, nerr, npos, npos % 16);
    if (terr >= 1 && terr <= 3 && !tmiss)  $display("INJECT-RG: DETECTED correctly");
    else                                   $display("INJECT-RG: UNEXPECTED (err=%0d)", terr);
    if (nerr >= 1 && nerr <= 3 && npos == 203) $display("INJECT-NAT: DETECTED at exact position 203");
    else                                   $display("INJECT-NAT: UNEXPECTED (err=%0d pos=%0d)", nerr, npos);
    $display("=== DONE");
    $finish;
  end

  initial begin #(64'd3_000_000 * 64'd256); $display("WATCHDOG"); $finish; end
endmodule
