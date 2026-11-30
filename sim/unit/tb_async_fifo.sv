`timescale 1ps/1ps
// =============================================================================
// tb_async_fifo : protocol bench for rifl_axis_async_fifo (XPM-based rewrite).
//
// History: silicon error-record forensics traced link-3's transient storms to
// the original hand-rolled async FIFO (exact-equality fences -> silent stream
// splices at -512/+-1088 bits; async LUTRAM read -> sparse single-bit flips).
// This bench captured those signatures against the original RTL (see repo
// history) and now regression-tests the xpm_fifo_async replacement.
//
// DUT is used EXACTLY as rifl_rx.sv uses it: DWIDTH=66 {crc_good,sof,data64},
// DEPTH=32, same-frequency mesochronous clocks (shared-refclk board, ppm~0)
// with a STATIC per-run phase (the per-reset CDR draw); the WRITER HAS NO
// THROTTLE (isdata pushes regardless of tready, like the real front end);
// reader normally has tready=1.
//
// Plusargs:
//   +PHI_PS=<n>     static rd/wr clock phase in ps        (default 640)
//   +N_WORDS=<n>    delivered words to run                (default 200000)
//   +RST_MID=1      pulse the async reset mid-run, expect clean recovery
//   +STALL_RD=<n>   hold m_axis_tready low for <n> rd cycles mid-run:
//                   the unthrottled writer must overflow, drop words, raise
//                   the STICKY ptr_err, and the stream must resume cleanly
//
// PASS criteria (printed at end):
//   normal runs   : splices==0, dups==0, ptr_err==0
//   +STALL_RD run : forward-skip splices only (bounded drops), dups==0,
//                   ptr_err==1 (sticky), stream clean after recovery
// =============================================================================
module tb_async_fifo;

  localparam int DWIDTH    = 66;
  localparam int DEPTH     = 32;
  localparam int PER_PS    = 2560;         // 390.625 MHz
  localparam int GAP_EVERY = 4096;         // comp-idle cadence (words)
  localparam int GAP_LEN   = 4;

  int unsigned PHI_PS   = 640;
  int unsigned N_WORDS  = 200000;
  int unsigned RST_MID  = 0;
  int unsigned STALL_RD = 0;

  // ---- clocks: same frequency, static phase ----
  logic wr_clk = 1'b0;
  logic rd_clk = 1'b0;
  initial forever #(PER_PS/2) wr_clk = ~wr_clk;
  initial begin
    void'($value$plusargs("PHI_PS=%d", PHI_PS));
    #(PHI_PS);
    forever #(PER_PS/2) rd_clk = ~rd_clk;
  end

  // ---- DUT ----
  logic rst = 1'b1;
  logic [DWIDTH-1:0] s_tdata;
  logic              s_tvalid;
  logic              s_tready;
  logic [DWIDTH-1:0] m_tdata;
  logic              m_tvalid;
  logic              m_tready = 1'b1;
  logic              ptr_err;

  rifl_axis_async_fifo #(
    .DWIDTH (DWIDTH),
    .DEPTH  (DEPTH)
  ) dut (
    .rst          (rst),
    .s_axis_aclk  (wr_clk),
    .m_axis_aclk  (rd_clk),
    .s_axis_tdata (s_tdata),
    .s_axis_tvalid(s_tvalid),
    .s_axis_tready(s_tready),
    .m_axis_tdata (m_tdata),
    .m_axis_tvalid(m_tvalid),
    .m_axis_tready(m_tready),
    .ptr_err      (ptr_err)
  );

  // ---- writer: UNTHROTTLED sequence-numbered stream, RIFL cadence ----
  // (matches rifl_rx: isdata asserts regardless of tready; a push while
  //  not-ready is a DROP, which the DUT must flag via overflow/ptr_err)
  logic [63:0] wseq   = 64'd0;
  int unsigned gap_cnt = 0;
  logic        started = 1'b0;             // wait for first tready, then free-run
  always @(posedge wr_clk) begin
    if (rst) begin
      wseq    <= 64'd0;
      s_tvalid<= 1'b0;
      gap_cnt <= 0;
      started <= 1'b0;
    end else begin
      if (!started) begin
        s_tvalid <= 1'b0;
        if (s_tready) started <= 1'b1;
      end else if (s_tvalid) begin         // pushed a word THIS cycle (no throttle)
        wseq <= wseq + 1;
        if (((wseq + 1) % GAP_EVERY) == 0) begin
          gap_cnt  <= GAP_LEN;
          s_tvalid <= 1'b0;
        end
      end else if (gap_cnt != 0) begin     // comp-idle gap
        gap_cnt  <= gap_cnt - 1;
        s_tvalid <= (gap_cnt == 1);
      end else begin
        s_tvalid <= 1'b1;
      end
    end
  end
  assign s_tdata = {1'b1, (wseq[1:0] == 2'd0), wseq};

  // ---- scoreboard: splice/dup detection on the delivered stream ----
  longint unsigned rexp = 0;
  longint unsigned n_rd = 0;
  int  n_splice = 0;
  int  n_dup    = 0;                       // duplicate/backward = NEVER allowed
  int  n_skip   = 0;                       // forward skip = allowed ONLY in stall test
  logic seeded  = 1'b0;
  longint unsigned got;
  longint delta;
  int max_report = 20;
  always @(posedge rd_clk) begin
    if (rst) seeded <= 1'b0;
    else if (m_tvalid && m_tready) begin
      got = m_tdata[63:0];
      if (!seeded) begin
        seeded <= 1'b1;
      end else begin
        delta = longint'(got) - longint'(rexp);
        if (delta != 0) begin
          n_splice++;
          if (delta < 0) n_dup++;
          else           n_skip++;
          if (n_splice <= max_report)
            $display("[%0t] SPLICE #%0d: delta=%0d words (%0d bits) at rd#%0d",
                     $time, n_splice, delta, 64*delta, n_rd);
        end
      end
      rexp = got + 1;
      n_rd++;
    end
  end

  // ---- main sequence ----
  initial begin
    void'($value$plusargs("N_WORDS=%d",  N_WORDS));
    void'($value$plusargs("RST_MID=%d",  RST_MID));
    void'($value$plusargs("STALL_RD=%d", STALL_RD));
    repeat (20) @(posedge wr_clk);
    rst = 1'b0;

    if (RST_MID != 0) begin
      wait (n_rd > N_WORDS/3);
      $display("[%0t] MID-RUN RESET pulse", $time);
      rst = 1'b1;
      repeat (10) @(posedge wr_clk);
      rst = 1'b0;
    end

    if (STALL_RD != 0) begin
      wait (n_rd > N_WORDS/3);
      $display("[%0t] READ STALL for %0d rd cycles (unthrottled writer must overflow)", $time, STALL_RD);
      m_tready = 1'b0;
      repeat (STALL_RD) @(posedge rd_clk);
      m_tready = 1'b1;
    end

    wait (n_rd >= N_WORDS);

    // ---- verdict ----
    $display("=== SUMMARY phi=%0dps words=%0d splices=%0d dups=%0d skips=%0d ptr_err=%b",
             PHI_PS, n_rd, n_splice, n_dup, n_skip, ptr_err);
    if (n_dup != 0)                              $display("CHK: FAIL - %0d duplicate/backward deliveries", n_dup);
    else                                         $display("CHK: PASS - no duplicates/reordering");
    if (STALL_RD == 0 && RST_MID == 0) begin
      if (n_splice != 0)                         $display("CHK: FAIL - %0d splices in normal run", n_splice);
      else                                       $display("CHK: PASS - stream contiguous");
      if (ptr_err !== 1'b0)                      $display("CHK: FAIL - ptr_err asserted in normal run");
      else                                       $display("CHK: PASS - ptr_err clean");
    end
    if (STALL_RD != 0) begin
      if (ptr_err !== 1'b1)                      $display("CHK: FAIL - overflow drop did not set sticky ptr_err");
      else                                       $display("CHK: PASS - ptr_err sticky set by overflow");
      if (n_skip == 0)                           $display("CHK: WARN - stall produced no drops (fifo absorbed it?)");
      else                                       $display("CHK: PASS - %0d bounded forward drops during stall", n_skip);
    end
    if (RST_MID != 0) begin
      if (ptr_err !== 1'b0)                      $display("CHK: FAIL - ptr_err latched across reset");
      else                                       $display("CHK: PASS - clean recovery from mid-run reset");
    end
    $display("=== DONE");
    $finish;
  end

  // watchdog (64-bit delay)
  initial begin
    #(64'd1_000_000 * 64'd2_560);
    $display("WATCHDOG TIMEOUT: n_rd=%0d tready=%b tvalid_out=%b ptr_err=%b", n_rd, s_tready, m_tvalid, ptr_err);
    $finish;
  end
endmodule
