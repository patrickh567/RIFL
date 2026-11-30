// ---------------------------------------------------------------------------
// Two RIFL cores (A and B), four lanes each, joined at the transceiver WORD
// boundary: A's per-lane 64-bit transmit word becomes B's per-lane 64-bit
// receive word one transmit-clock period later, and vice versa.  No serialiser,
// no GTY model, no bit slip.
//
// Clocks.  Each core has its own transmit transceiver source clock; A's runs at
// 2.5600 ns and B's at 2.5602 ns (78 ppm apart), so the fixed-rate idle
// insertion in the clock-compensation block is exercised.  Because an optical
// loopback carries the far end's clock, each core's RECEIVE transceiver source
// clock is the peer's TRANSMIT source clock.  Everything below that -- the
// divide-by-1 transceiver user clocks, the divide-by-4 frame clocks, the user
// clock, the clock counters -- is produced by the project's own clock_buffer and
// clock_counter inside the core, unmodified.
//
// Resets.  tx_gt_clk_rst_i / rx_gt_clk_rst_i stand in for the transceiver
// wrapper's datapath resets that release the BUFG_GT dividers: both are held
// until the corresponding source clock is declared usable, the transmit one
// first and the receive one later (the recovered clock only exists after the
// peer is transmitting).  The core reset `rst` and `gt_rst` are the project's
// active-high core_reset and are released after both clock buffers are out of
// reset.  `tx_poweron_rst` inside the core then holds the frame datapath until
// all four lanes report alignment, exactly as on hardware.
//
// Receive check before user traffic (coreRev 39, 2026-10-20).  Each core's realignment request line
// comes out of the core and the bench models the alignment run: the helper's done drops for qrun_ns
// and the core's receive words are zeroed for qglitch clocks at the start of the run, so the run
// disturbs the lanes the way a phase move would.  Scenarios (+qtest=):
//   1  one lane of one direction (qflip_dir, qflip_lane) has a bit flipped every qflip_every words
//      from the core reset onward, until the receiving core's qfix_after-th realignment request.
//   2  after traffic runs, core A alone is reset for arst_len with its fibre dark at B (B's receive
//      words zero), then released; B stays up throughout.
//   0  nothing injected.
// +qual_en=0 turns the check off in both cores.  +early_traffic=1 starts the pattern sources at the
// core reset release, so the gate is what holds them back.
// ---------------------------------------------------------------------------
`timescale 1ps/1fs

module tb_rifl_pair;
  import prbs_pkg::*;

  localparam int NCH = 4;
  localparam int GW  = 64;
  localparam int UW  = 256;

  // ---- plusargs ------------------------------------------------------------
  int unsigned run_ps      = 60_000_000;  // simulated length, ps (60 us)
  // word-counter test (coreRev 36): traffic, stop, drain, compare; clear; traffic with one
  // injected word loss, stop, drain, compare.  wfault: 0 none; 1 a frame accepted at B with its
  // word marker cleared (models a damaged frame passing the check); 2 a word dropped at B after
  // the frame check (receive buffer write suppressed); 3 a word dropped at A's transmit hand-off
  // (the lane transmitter is shown no valid word while the distributor's buffer sees it taken).
  int unsigned wordtest = 0, wfault = 0, wfault_lane = 3;
  int unsigned wfault_ps = 3_000_000, phase1_ps = 4_000_000, phase2_ps = 10_000_000;
  int unsigned drain_ps = 3_000_000;      // wait after pausing traffic (and the bit-flip injector)
  int unsigned word_fail = 0;
  int unsigned fault_every = 0;           // flip one bit every N transmitted words (0 = off)
  int unsigned fault_lane  = 0;           // which lane
  int unsigned fault_dir   = 0;           // 0 = A->B, 1 = B->A
  int unsigned fault_bit   = 5;           // which bit of the 64-bit word
  int unsigned pkt_a       = 64, pkt_b = 64;
  int unsigned gap_a       = 0,  gap_b = 0;    // idle user clocks between packets
  int unsigned stall_pa    = 0,  stall_la = 0; // A receive-ready stall pattern
  int unsigned stall_pb    = 0,  stall_lb = 0;
  int unsigned seed_a      = 32'hDEADBEEF;     // A transmits this stream
  int unsigned seed_b      = 32'hDEADBEEF;     // B transmits this stream
  int unsigned dump_beats  = 0;                // dump A's delivered beats to a file
  string       dumpfile    = "a_rx_beats.txt";
  int unsigned dumpb_beats = 0;                // dump B's delivered beats to a file
  string       dumpfileb   = "b_rx_beats.txt";
  int unsigned stall_cyc_a = 0, stall_cyc_b = 0; // cycle stall lengths 1,2,3,5,6,7
  // transmit-side user-domain reset pulse, while traffic flows
  int unsigned urst_side   = 0;   // 0 = A, 1 = B, 2 = both
  int unsigned urst_at     = 0;   // ps after traffic start; 0 = no pulse
  int unsigned urst_len    = 1;   // length in user clocks
  int unsigned urst_rep    = 1;   // how many pulses
  int unsigned urst_gap    = 1_000_000; // ps between pulses
  int unsigned fault_delay_ps = 0; // delay from traffic start to arming the injector
  int unsigned fault_first    = 0; // 1 = flip the very first word after arming
  // adversarial check: delay between "both transmitters normal" and the start of
  // user traffic, so that "just after the normal state" and "just after traffic
  // starts" can be told apart.
  int unsigned traffic_delay_ps = 0;
  // receive check before user traffic (coreRev 39), see the header
  int unsigned qual_en       = 1;
  int unsigned qual_win      = 10;         // window, power of two of management clocks (10.24 us)
  int unsigned qtest         = 0;
  int unsigned qfix_after    = 2;
  int unsigned qflip_every   = 64;
  int unsigned qflip_lane    = 2;
  int unsigned qflip_dir     = 0;          // 0 = A->B (B realigns), 1 = B->A (A realigns)
  int unsigned qrun_ns       = 3000;
  int unsigned qglitch       = 40;
  int unsigned early_traffic = 0;
  int unsigned arst_at       = 10_000_000; // qtest 2: ps after traffic start
  int unsigned arst_len      = 5_000_000;  // qtest 2: ps
  int unsigned q_fail        = 0;
  // the check's signals per core
  logic [31:0] a_qst, b_qst;               // status words (management clock)
  logic a_realign, b_realign;              // realignment request lines out of the cores
  logic a_cal_done = 1'b1, b_cal_done = 1'b1;  // modeled alignment helper done
  logic a_rst_x = 1'b0, b_rst_x = 1'b0;    // extra per-core reset (qtest 2)
  logic a_dark = 1'b0, b_dark = 1'b0;      // that core's receive words forced to zero
  int unsigned a_nreq = 0, b_nreq = 0;     // realignment requests seen
  realtime a_req_t [$], b_req_t [$];
  realtime a_open_t = 0, b_open_t = 0;     // first gate opening
  // flips for qtest 1: active until the receiving core's qfix_after-th request
  wire qcor_a2b = (qtest == 1) && (qflip_dir == 0) && (b_nreq < qfix_after);
  wire qcor_b2a = (qtest == 1) && (qflip_dir == 1) && (a_nreq < qfix_after);
  int unsigned qa2b_cnt = 0, qb2a_cnt = 0;
  longint unsigned qa2b_flips = 0, qb2a_flips = 0;
  // modeled run disturbance: receive words zeroed for qglitch clocks of that receive word clock
  logic a_glt_tog = 1'b0, b_glt_tog = 1'b0, a_glt_d = 1'b0, b_glt_d = 1'b0;
  int unsigned a_glitch_n = 0, b_glitch_n = 0;

  // ---- clocks --------------------------------------------------------------
  // half periods in ps; timescale precision is 1 fs so 1280.1 ps is exact
  // half periods in femtoseconds, settable so the ppm offset can be removed
  int unsigned half_a_fs = 1_280_000;
  int unsigned half_b_fs = 1_280_100;
  real half_a, half_b;
  logic cfg_done = 1'b0;
  logic clk_a = 1'b0, clk_b = 1'b0, init_clk = 1'b0;
  initial begin wait (cfg_done); forever #(half_a) clk_a = ~clk_a; end
  initial begin wait (cfg_done); forever #(half_b) clk_b = ~clk_b; end
  always #5000      init_clk = ~init_clk;   // 100 MHz management clock

  // ---- resets --------------------------------------------------------------
  logic a_tx_bufrst = 1'b1, a_rx_bufrst = 1'b1;
  logic b_tx_bufrst = 1'b1, b_rx_bufrst = 1'b1;
  logic core_rst    = 1'b1;

  // ---- transceiver words ---------------------------------------------------
  logic [GW*NCH-1:0] a_tx_word, b_tx_word;   // out of each core
  logic [GW*NCH-1:0] a_rx_word, b_rx_word;   // into each core
  logic [GW*NCH-1:0] a2b_inj,   b2a_inj;     // after fault injection

  logic link_live = 1'b0;                    // gates the fault injector
  int unsigned a2b_cnt = 0, b2a_cnt = 0;
  longint unsigned a2b_faults = 0, b2a_faults = 0;

  // fault injector: flip one bit of one lane's word every `fault_every` words
  always_comb begin
    a2b_inj = a_tx_word;
    // fires on the LAST count, so the first flip is fault_every words after
    // traffic starts rather than on the very first word
    if (link_live && fault_every != 0 && fault_dir == 0 && a2b_cnt + 1 == fault_every)
      a2b_inj[fault_lane*GW + fault_bit] = ~a_tx_word[fault_lane*GW + fault_bit];
    // receive check qtest 1: one payload bit of the chosen lane, from the core reset onward
    if (qcor_a2b && qa2b_cnt == 0)
      a2b_inj[qflip_lane*GW + 17] = ~a_tx_word[qflip_lane*GW + 17];
  end
  always_comb begin
    b2a_inj = b_tx_word;
    if (link_live && fault_every != 0 && fault_dir == 1 && b2a_cnt + 1 == fault_every)
      b2a_inj[fault_lane*GW + fault_bit] = ~b_tx_word[fault_lane*GW + fault_bit];
    if (qcor_b2a && qb2a_cnt == 0)
      b2a_inj[qflip_lane*GW + 17] = ~b_tx_word[qflip_lane*GW + 17];
  end
  always_ff @(posedge clk_a) begin
    qa2b_cnt <= (qa2b_cnt + 1 >= qflip_every) ? 0 : qa2b_cnt + 1;
    if (qcor_a2b && qa2b_cnt == 0) qa2b_flips <= qa2b_flips + 1;
    // B receives on A's transmit clock: the modeled run's disturbance of B's receive words
    b_glt_d <= b_glt_tog;
    if (b_glt_tog != b_glt_d) b_glitch_n <= qglitch;
    else if (b_glitch_n != 0) b_glitch_n <= b_glitch_n - 1;
  end
  always_ff @(posedge clk_b) begin
    qb2a_cnt <= (qb2a_cnt + 1 >= qflip_every) ? 0 : qb2a_cnt + 1;
    if (qcor_b2a && qb2a_cnt == 0) qb2a_flips <= qb2a_flips + 1;
    a_glt_d <= a_glt_tog;
    if (a_glt_tog != a_glt_d) a_glitch_n <= qglitch;
    else if (a_glitch_n != 0) a_glitch_n <= a_glitch_n - 1;
  end
  always_ff @(posedge clk_a) begin
    if (!link_live || fault_every == 0) a2b_cnt <= (fault_first && fault_every != 0) ? fault_every - 1 : 0;
    else begin
      if (fault_dir == 0 && a2b_cnt + 1 == fault_every) a2b_faults <= a2b_faults + 1;
      a2b_cnt <= (a2b_cnt + 1 >= fault_every) ? 0 : a2b_cnt + 1;
    end
  end
  always_ff @(posedge clk_b) begin
    if (!link_live || fault_every == 0) b2a_cnt <= (fault_first && fault_every != 0) ? fault_every - 1 : 0;
    else begin
      if (fault_dir == 1 && b2a_cnt + 1 == fault_every) b2a_faults <= b2a_faults + 1;
      b2a_cnt <= (b2a_cnt + 1 >= fault_every) ? 0 : b2a_cnt + 1;
    end
  end

  // Wire latency, one transmit-clock period per stage, SEPARATELY SETTABLE PER
  // LANE so the four lanes can arrive with unequal delay the way four fibres of
  // unequal length do.  Stage 0 is the plain one-period hop the bench had
  // before, so all-zero skew reproduces the earlier behaviour exactly.  A's
  // transmit source clock is also B's receive source clock, so every stage is
  // an ordinary flop-to-flop hop on one clock and carries no race.
  localparam int SKD = 8;
  int unsigned skew_ab [NCH] = '{0,0,0,0};
  int unsigned skew_ba [NCH] = '{0,0,0,0};
  logic [GW-1:0] pab [NCH][SKD];
  logic [GW-1:0] pba [NCH][SKD];
  always_ff @(posedge clk_a) begin
    for (int L = 0; L < NCH; L++) begin
      pab[L][0] <= a2b_inj[L*GW +: GW];
      for (int k = 1; k < SKD; k++) pab[L][k] <= pab[L][k-1];
    end
  end
  always_ff @(posedge clk_b) begin
    for (int L = 0; L < NCH; L++) begin
      pba[L][0] <= b2a_inj[L*GW +: GW];
      for (int k = 1; k < SKD; k++) pba[L][k] <= pba[L][k-1];
    end
  end
  always_comb for (int L = 0; L < NCH; L++) begin
    // zero words: a dark fibre (qtest 2) or the start of a modeled alignment run
    b_rx_word[L*GW +: GW] = (b_dark || b_glitch_n != 0) ? {GW{1'b0}} : pab[L][skew_ab[L]];
    a_rx_word[L*GW +: GW] = (a_dark || a_glitch_n != 0) ? {GW{1'b0}} : pba[L][skew_ba[L]];
  end

  // ---- user interfaces -----------------------------------------------------
  logic a_usr_clk, b_usr_clk;
  logic [UW-1:0]   a_s_tdata, b_s_tdata, a_m_tdata, b_m_tdata;
  logic [UW/8-1:0] a_s_tkeep, b_s_tkeep, a_m_tkeep, b_m_tkeep;
  logic a_s_tlast, b_s_tlast, a_m_tlast, b_m_tlast;
  logic a_s_tvalid, b_s_tvalid, a_m_tvalid, b_m_tvalid;
  logic a_s_tready, b_s_tready, a_m_tready, b_m_tready;

  // ---- status --------------------------------------------------------------
  logic [NCH-1:0] a_rx_up, b_rx_up, a_rx_aligned, b_rx_aligned;
  logic [NCH-1:0] a_tx_normal, b_tx_normal, a_tx_retrans, b_tx_retrans;
  logic [NCH-1:0] a_tx_send_retrans, b_tx_send_retrans;
  logic [NCH-1:0] a_rx_error, b_rx_error, a_rx_retrans_req, b_rx_retrans_req;
  logic [NCH-1:0] a_ovf, b_ovf, a_drop, b_drop, a_sf_ovf, b_sf_ovf, a_gb_mm, b_gb_mm;
  logic a_comp, b_comp;
  logic a_dbg_usr_rst = 1'b0, b_dbg_usr_rst = 1'b0;
  // word accounting (coreRev 36): per-soak clear level (user clock domain) and the counter bus
  logic a_wclr = 1'b0, b_wclr = 1'b0;
  logic [511:0] a_wcnt, b_wcnt;
  // pause both pattern sources without restarting their sequences (sinks keep accepting)
  logic src_hold = 1'b0, a_hold_u = 1'b0, b_hold_u = 1'b0;
  logic a_src_tvalid, b_src_tvalid;

  // ---- the two cores -------------------------------------------------------
  `define CORE(NM, MYCLK, PEERCLK, TXB, RXB)                       \
    rifl_nogt #(                                                   \
       .N_CHANNEL(NCH), .GT_WIDTH(GW), .GT_INT_WIDTH(GW),          \
       .LANE_LINE_RATE(25), .ERROR_INJ(1'b0), .ERROR_SEED(64'b0),  \
       .CABLE_LENGTH(20), .USER_WIDTH(UW), .FRAME_WIDTH(256))      \
    NM``_core (                                                    \
       .tx_gt_src_clk_i (MYCLK),   .rx_gt_src_clk_i (PEERCLK)      \
      ,.tx_gt_clk_rst_i (TXB),     .rx_gt_clk_rst_i (RXB)          \
      ,.dbg_usr_rst_i   (NM``_dbg_usr_rst)                          \
      ,.cal_done_i(NM``_cal_done), .realign_req_o(NM``_realign)    \
      ,.init_clk(init_clk)                                         \
      ,.rst(core_rst | NM``_rst_x), .gt_rst(core_rst | NM``_rst_x) \
      ,.usr_clk(NM``_usr_clk)                                      \
      ,.tx_frame_clk_o(), .rx_frame_clk_o()                        \
      ,.tx_gt_clk_o(), .rx_gt_clk_o()                              \
      ,.gt_tx_word_o(NM``_tx_word), .gt_rx_word_i(NM``_rx_word)    \
      ,.s_axis_tdata (NM``_s_tdata),  .s_axis_tkeep (NM``_s_tkeep) \
      ,.s_axis_tlast (NM``_s_tlast),  .s_axis_tvalid(NM``_s_tvalid)\
      ,.s_axis_tready(NM``_s_tready)                               \
      ,.m_axis_tdata (NM``_m_tdata),  .m_axis_tkeep (NM``_m_tkeep) \
      ,.m_axis_tlast (NM``_m_tlast),  .m_axis_tvalid(NM``_m_tvalid)\
      ,.m_axis_tready(NM``_m_tready)                               \
      ,.ber_code(64'b0)                                            \
      ,.tx_state_init(), .tx_state_send_pause(), .tx_state_pause()  \
      ,.tx_state_send_retrans(NM``_tx_send_retrans)                \
      ,.tx_state_retrans(NM``_tx_retrans)                          \
      ,.tx_state_normal(NM``_tx_normal)                            \
      ,.rx_up(NM``_rx_up), .rx_aligned(NM``_rx_aligned)            \
      ,.rx_error(NM``_rx_error), .rx_pause_request()               \
      ,.rx_retrans_request(NM``_rx_retrans_req)                    \
      ,.local_fc(), .remote_fc(), .compensate(NM``_comp)           \
      ,.comp_locked(), .comp_type()                                \
      ,.rx_fifo_overflow(NM``_ovf)                                 \
      ,.tap_t1t3_dbg(), .tap_t2e_dbg(), .tap_t2p_dbg()             \
      ,.tap_misc_dbg()                                             \
      ,.fifo_drop_dbg(NM``_drop), .merge_slip_dbg()                \
      ,.sf_ovf_dbg(NM``_sf_ovf), .gb_mm_dbg(NM``_gb_mm)            \
      ,.sf_hwm_dbg()                                               \
      ,.gt_cal_dbg(), .gt_cal_retrig_en(1'b0)                      \
      ,.gt_bringup_v2_en(1'b0), .gt_bringup_status()               \
      ,.gt_bringup_flap_en(1'b0), .gt_bringup_status2()            \
      ,.word_cnt_clr(NM``_wclr), .lane_word_cnt_dbg(NM``_wcnt)     \
      ,.gt_realign_req(1'b0), .gt_rxreset_req(1'b0)                \
      ,.gt_cdrlock_dbg(), .gt_phaligndone_dbg()                    \
      ,.rx_qual_en(qual_en[0]), .rx_qual_win_log2(qual_win[4:0])  \
      ,.rx_qual_status(NM``_qst)                                   \
    );

  `CORE(a, clk_a, clk_b, a_tx_bufrst, a_rx_bufrst)
  `CORE(b, clk_b, clk_a, b_tx_bufrst, b_rx_bufrst)
  `undef CORE

  // ---- receive check (coreRev 39): modeled alignment runs ------------------
  // each request: the helper's done drops for qrun_ns and the receive words are zeroed for qglitch
  // clocks (requests are at least the check's hold-off apart, far longer than qrun_ns)
  always @(posedge a_realign) begin
    a_nreq++; a_req_t.push_back($realtime);
    $display("[%0t] A: realignment request %0d (check status %h)", $time, a_nreq, a_qst);
    a_glt_tog = ~a_glt_tog;
    a_cal_done = 1'b0;
    #(real'(qrun_ns) * 1000.0);
    a_cal_done = 1'b1;
  end
  always @(posedge b_realign) begin
    b_nreq++; b_req_t.push_back($realtime);
    $display("[%0t] B: realignment request %0d (check status %h)", $time, b_nreq, b_qst);
    b_glt_tog = ~b_glt_tog;
    b_cal_done = 1'b0;
    #(real'(qrun_ns) * 1000.0);
    b_cal_done = 1'b1;
  end
  // gate openings and closings, and the property the gate exists for: until both checks have passed
  // once, neither core's lane transmitters may send a single user word for the first time
  logic both_opened = 1'b0;
  logic a_gate_d = 1'b0, b_gate_d = 1'b0;
  always @(posedge init_clk) begin
    if (a_qst[31] != a_gate_d)
      $display("[%0t] A: gate %s (check status %h)", $time, a_qst[31] ? "open" : "closed", a_qst);
    if (b_qst[31] != b_gate_d)
      $display("[%0t] B: gate %s (check status %h)", $time, b_qst[31] ? "open" : "closed", b_qst);
    a_gate_d = a_qst[31]; b_gate_d = b_qst[31];
    if (a_qst[31] && a_open_t == 0) a_open_t = $realtime;
    if (b_qst[31] && b_open_t == 0) b_open_t = $realtime;
    if (a_open_t != 0 && b_open_t != 0) both_opened = 1'b1;
    if (!both_opened && !core_rst)
      for (int L = 0; L < NCH; L++) begin
        if (a_wcnt[(L*4+1)*32 +: 32] != 0 || b_wcnt[(L*4+1)*32 +: 32] != 0) begin
          $display("*** [%0t] lane %0d sent user words before both checks passed (A %0d, B %0d)",
                   $time, L, a_wcnt[(L*4+1)*32 +: 32], b_wcnt[(L*4+1)*32 +: 32]);
          q_fail++; both_opened = 1'b1;   // report once
        end
      end
  end

  // ---- user stream generators and checkers ---------------------------------
  logic traffic_en = 1'b0;
  logic a_gen_en, b_gen_en;
  // level into each user clock domain
  always_ff @(posedge a_usr_clk) a_gen_en <= traffic_en;
  always_ff @(posedge b_usr_clk) b_gen_en <= traffic_en;

  logic [63:0] a_sent, b_sent, a_recv, b_recv, a_wrong, b_wrong;
  logic a_stb, b_stb, a_bad, b_bad, a_acc, b_acc;
  logic [UW-1:0] a_exp, b_exp, a_expn, b_expn;
  logic [63:0] a_idxn, b_idxn;

  always_ff @(posedge a_usr_clk) a_hold_u <= src_hold;
  always_ff @(posedge b_usr_clk) b_hold_u <= src_hold;
  assign a_s_tvalid = a_src_tvalid & ~a_hold_u;
  assign b_s_tvalid = b_src_tvalid & ~b_hold_u;
  prbs_src u_src_a (.clk(a_usr_clk), .rst(1'b0), .en(a_gen_en), .seed(seed_a),
                    .pkt_beats(pkt_a), .gap(gap_a),
                    .tdata(a_s_tdata), .tkeep(a_s_tkeep), .tlast(a_s_tlast),
                    .tvalid(a_src_tvalid), .tready(a_s_tready & ~a_hold_u), .beats_accepted(a_sent));
  prbs_src u_src_b (.clk(b_usr_clk), .rst(1'b0), .en(b_gen_en), .seed(seed_b),
                    .pkt_beats(pkt_b), .gap(gap_b),
                    .tdata(b_s_tdata), .tkeep(b_s_tkeep), .tlast(b_s_tlast),
                    .tvalid(b_src_tvalid), .tready(b_s_tready & ~b_hold_u), .beats_accepted(b_sent));

  // A's sink checks the stream B transmitted, and vice versa
  prbs_sink u_snk_a (.clk(a_usr_clk), .rst(1'b0), .en(a_gen_en), .seed(seed_b),
                     .stall_period(stall_pa), .stall_len(stall_la),
                     .stall_cycle(stall_cyc_a != 0),
                     .tdata(a_m_tdata), .tkeep(a_m_tkeep), .tlast(a_m_tlast),
                     .tvalid(a_m_tvalid), .tready(a_m_tready),
                     .beats_received(a_recv), .beats_wrong(a_wrong),
                     .exp_data(a_exp), .beat_stb(a_stb), .beat_wrong(a_bad),
                     .acc_now(a_acc), .exp_now(a_expn), .idx_now(a_idxn));
  prbs_sink u_snk_b (.clk(b_usr_clk), .rst(1'b0), .en(b_gen_en), .seed(seed_a),
                     .stall_period(stall_pb), .stall_len(stall_lb),
                     .stall_cycle(stall_cyc_b != 0),
                     .tdata(b_m_tdata), .tkeep(b_m_tkeep), .tlast(b_m_tlast),
                     .tvalid(b_m_tvalid), .tready(b_m_tready),
                     .beats_received(b_recv), .beats_wrong(b_wrong),
                     .exp_data(b_exp), .beat_stb(b_stb), .beat_wrong(b_bad),
                     .acc_now(b_acc), .exp_now(b_expn), .idx_now(b_idxn));

  // ---- delivered-beat dump (A's receive port) ------------------------------
  integer fd = 0, fdb = 0;
  always_ff @(posedge a_usr_clk) begin
    if (dump_beats != 0 && fd != 0 && a_acc)
      $fdisplay(fd, "%0d %h %h", a_idxn, a_m_tdata, a_expn);
  end
  always_ff @(posedge b_usr_clk) begin
    if (dumpb_beats != 0 && fdb != 0 && b_acc)
      $fdisplay(fdb, "%0d %h %h", b_idxn, b_m_tdata, b_expn);
  end

  // ---- protocol event counters --------------------------------------------
  longint unsigned a_rxerr_ev [NCH], b_rxerr_ev [NCH];
  longint unsigned a_req_ev   [NCH], b_req_ev   [NCH];
  logic [NCH-1:0] a_rxerr_d, b_rxerr_d, a_req_d, b_req_d;
  always_ff @(posedge a_usr_clk) begin
    for (int i = 0; i < NCH; i++) begin
      if (a_rx_error[i] & ~a_rxerr_d[i]) a_rxerr_ev[i] <= a_rxerr_ev[i] + 1;
      if (a_rx_retrans_req[i] & ~a_req_d[i]) a_req_ev[i] <= a_req_ev[i] + 1;
    end
    a_rxerr_d <= a_rx_error; a_req_d <= a_rx_retrans_req;
  end
  always_ff @(posedge b_usr_clk) begin
    for (int i = 0; i < NCH; i++) begin
      if (b_rx_error[i] & ~b_rxerr_d[i]) b_rxerr_ev[i] <= b_rxerr_ev[i] + 1;
      if (b_rx_retrans_req[i] & ~b_req_d[i]) b_req_ev[i] <= b_req_ev[i] + 1;
    end
    b_rxerr_d <= b_rx_error; b_req_d <= b_rx_retrans_req;
  end

  // ---- clock-compensation insertion counters -------------------------------
  longint unsigned a_comp_n = 0, b_comp_n = 0;
  logic a_comp_d, b_comp_d;
  always_ff @(posedge a_usr_clk) begin
    if (a_comp & ~a_comp_d) a_comp_n <= a_comp_n + 1;
    a_comp_d <= a_comp;
  end
  always_ff @(posedge b_usr_clk) begin
    if (b_comp & ~b_comp_d) b_comp_n <= b_comp_n + 1;
    b_comp_d <= b_comp;
  end

  // ---- sequencing ----------------------------------------------------------
  realtime t_up_a, t_up_b, t_norm;
  realtime q2_rel_t = 0, q2_back_t = 0;
  logic [63:0] q2_recv_a0 = 0, q2_recv_b0 = 0;
  initial begin
    for (int i = 0; i < NCH; i++) begin
      a_rxerr_ev[i] = 0; b_rxerr_ev[i] = 0; a_req_ev[i] = 0; b_req_ev[i] = 0;
    end
    void'($value$plusargs("run_ps=%d",      run_ps));
    void'($value$plusargs("wordtest=%d",    wordtest));
    void'($value$plusargs("wfault=%d",      wfault));
    void'($value$plusargs("wfault_lane=%d", wfault_lane));
    void'($value$plusargs("wfault_ps=%d",   wfault_ps));
    void'($value$plusargs("phase1_ps=%d",   phase1_ps));
    void'($value$plusargs("phase2_ps=%d",   phase2_ps));
    void'($value$plusargs("drain_ps=%d",    drain_ps));
    void'($value$plusargs("fault_every=%d", fault_every));
    void'($value$plusargs("fault_lane=%d",  fault_lane));
    void'($value$plusargs("fault_dir=%d",   fault_dir));
    void'($value$plusargs("fault_bit=%d",   fault_bit));
    void'($value$plusargs("pkt_a=%d",       pkt_a));
    void'($value$plusargs("pkt_b=%d",       pkt_b));
    void'($value$plusargs("gap_a=%d",       gap_a));
    void'($value$plusargs("gap_b=%d",       gap_b));
    void'($value$plusargs("stall_pa=%d",    stall_pa));
    void'($value$plusargs("stall_la=%d",    stall_la));
    void'($value$plusargs("stall_pb=%d",    stall_pb));
    void'($value$plusargs("stall_lb=%d",    stall_lb));
    void'($value$plusargs("seed_a=%h",      seed_a));
    void'($value$plusargs("seed_b=%h",      seed_b));
    void'($value$plusargs("dump=%d",        dump_beats));
    void'($value$plusargs("dumpfile=%s",    dumpfile));
    void'($value$plusargs("dumpb=%d",       dumpb_beats));
    void'($value$plusargs("dumpfileb=%s",   dumpfileb));
    void'($value$plusargs("stall_cyc_a=%d", stall_cyc_a));
    void'($value$plusargs("stall_cyc_b=%d", stall_cyc_b));
    void'($value$plusargs("urst_side=%d",   urst_side));
    void'($value$plusargs("urst_at=%d",     urst_at));
    void'($value$plusargs("urst_len=%d",    urst_len));
    void'($value$plusargs("urst_rep=%d",    urst_rep));
    void'($value$plusargs("urst_gap=%d",    urst_gap));
    void'($value$plusargs("fault_delay_ps=%d", fault_delay_ps));
    void'($value$plusargs("fault_first=%d",    fault_first));
    void'($value$plusargs("traffic_delay_ps=%d", traffic_delay_ps));
    void'($value$plusargs("qual_en=%d",       qual_en));
    void'($value$plusargs("qual_win=%d",      qual_win));
    void'($value$plusargs("qtest=%d",         qtest));
    void'($value$plusargs("qfix_after=%d",    qfix_after));
    void'($value$plusargs("qflip_every=%d",   qflip_every));
    void'($value$plusargs("qflip_lane=%d",    qflip_lane));
    void'($value$plusargs("qflip_dir=%d",     qflip_dir));
    void'($value$plusargs("qrun_ns=%d",       qrun_ns));
    void'($value$plusargs("qglitch=%d",       qglitch));
    void'($value$plusargs("early_traffic=%d", early_traffic));
    void'($value$plusargs("arst_at=%d",       arst_at));
    void'($value$plusargs("arst_len=%d",      arst_len));
    $display("[cfg] receive check: qual_en=%0d window=2^%0d qtest=%0d fix_after=%0d flip_every=%0d lane=%0d dir=%0d run=%0d ns glitch=%0d early_traffic=%0d",
             qual_en, qual_win, qtest, qfix_after, qflip_every, qflip_lane, qflip_dir, qrun_ns, qglitch, early_traffic);
    void'($value$plusargs("skew_ab0=%d", skew_ab[0]));
    void'($value$plusargs("skew_ab1=%d", skew_ab[1]));
    void'($value$plusargs("skew_ab2=%d", skew_ab[2]));
    void'($value$plusargs("skew_ab3=%d", skew_ab[3]));
    void'($value$plusargs("skew_ba0=%d", skew_ba[0]));
    void'($value$plusargs("skew_ba1=%d", skew_ba[1]));
    void'($value$plusargs("skew_ba2=%d", skew_ba[2]));
    void'($value$plusargs("skew_ba3=%d", skew_ba[3]));
    $display("[cfg] per-lane word skew A->B %0d %0d %0d %0d, B->A %0d %0d %0d %0d",
             skew_ab[0], skew_ab[1], skew_ab[2], skew_ab[3],
             skew_ba[0], skew_ba[1], skew_ba[2], skew_ba[3]);
    void'($value$plusargs("half_a_fs=%d",   half_a_fs));
    void'($value$plusargs("half_b_fs=%d",   half_b_fs));
    half_a = real'(half_a_fs)/1000.0;   // ps
    half_b = real'(half_b_fs)/1000.0;
    $display("[cfg] transmit source clock half periods: A %0.4f ns, B %0.4f ns",
             half_a/1000.0, half_b/1000.0);
    if (dump_beats  != 0) fd  = $fopen(dumpfile,  "w");
    if (dumpb_beats != 0) fdb = $fopen(dumpfileb, "w");
    cfg_done = 1'b1;

    $display("[cfg] run_ps=%0d fault_every=%0d lane=%0d dir=%0d bit=%0d",
             run_ps, fault_every, fault_lane, fault_dir, fault_bit);
    $display("[cfg] pkt_a=%0d gap_a=%0d pkt_b=%0d gap_b=%0d stall_a=%0d/%0d stall_b=%0d/%0d",
             pkt_a, gap_a, pkt_b, gap_b, stall_pa, stall_la, stall_pb, stall_lb);

    // transceiver clock buffers out of reset (transmit first, then recovered)
    #200_000; a_tx_bufrst = 1'b0; b_tx_bufrst = 1'b0;
    #200_000; a_rx_bufrst = 1'b0; b_rx_bufrst = 1'b0;
    // core reset released once every divided clock is running
    #600_000; core_rst = 1'b0;
    $display("[%0t] core reset released", $time);
    if (early_traffic != 0) begin
      @(posedge a_usr_clk); traffic_en = 1'b1;
      $display("[%0t] user traffic enabled at the reset release (the gate must hold it)", $time);
    end

    fork
      begin wait (&a_rx_up); t_up_a = $realtime;
            $display("[%0t] A: all four lanes up", $time); end
      begin wait (&b_rx_up); t_up_b = $realtime;
            $display("[%0t] B: all four lanes up", $time); end
    join
    wait (&a_tx_normal && &b_tx_normal);
    t_norm = $realtime;
    $display("[%0t] both cores: all four lanes in the normal transmit state", $time);

    if (traffic_delay_ps != 0) begin
      #(traffic_delay_ps);
      $display("[%0t] waited %0d ps after the normal state before starting traffic",
               $time, traffic_delay_ps);
    end
    @(posedge a_usr_clk); traffic_en = 1'b1;
    $display("[%0t] user traffic enabled", $time);
    if (fault_delay_ps != 0) #(fault_delay_ps);
    link_live = 1'b1;
    $display("[%0t] fault injector armed", $time);

    // transmit-side user-domain reset pulse(s), mid-stream
    if (urst_at != 0) fork
      begin
        #(urst_at);
        for (int p = 0; p < urst_rep; p++) begin
          if (urst_side == 0 || urst_side == 2) begin
            @(posedge a_usr_clk); a_dbg_usr_rst = 1'b1;
            repeat (urst_len) @(posedge a_usr_clk);
            a_dbg_usr_rst = 1'b0;
          end
          if (urst_side == 1 || urst_side == 2) begin
            @(posedge b_usr_clk); b_dbg_usr_rst = 1'b1;
            repeat (urst_len) @(posedge b_usr_clk);
            b_dbg_usr_rst = 1'b0;
          end
          $display("[%0t] transmit-side user reset pulsed (side %0d, %0d user clocks)",
                   $time, urst_side, urst_len);
          if (p + 1 < urst_rep) #(urst_gap);
        end
      end
    join_none

    // receive check qtest 2: core A alone reset with its fibre dark at B, B stays up
    if (qtest == 2) fork
      begin
        #(arst_at);
        $display("[%0t] qtest 2: core A reset alone, its fibre dark at B", $time);
        b_dark = 1'b1; a_rst_x = 1'b1;
        #(arst_len);
        a_rst_x = 1'b0; b_dark = 1'b0;
        q2_rel_t = $realtime;
        $display("[%0t] qtest 2: core A released, its fibre lit again", $time);
        wait (a_qst[31] && b_qst[31] && &a_tx_normal && &b_tx_normal);
        q2_back_t = $realtime;
        q2_recv_a0 = a_recv; q2_recv_b0 = b_recv;
        $display("[%0t] qtest 2: both checks passed again, every lane normal (%0.1f ns after the release)",
                 $time, (q2_back_t - q2_rel_t)/1000.0);
      end
    join_none

    if (wordtest != 0) word_test();
    else #(run_ps);
    report();
    q_verdict();
    if (fd  != 0) $fclose(fd);
    if (fdb != 0) $fclose(fdb);
    $finish;
  end

  // watchdog (armed once the plusargs have been read)
  initial begin
    @(posedge cfg_done);
    #(2_000_000.0 + 4.0*real'(run_ps));
    $display("*** WATCHDOG: bring-up or run did not complete");
    report();
    q_fail++;
    q_verdict();
    $finish;
  end

  // ---- word-counter test -----------------------------------------------------
  // receive-buffer writes per lane (bench-only cross-check of the accepted-word counter)
  longint unsigned a_bufw [4], b_bufw [4];
  `define BUFW(NM, L) \
    always @(posedge NM``_core.tx_frame_clk) \
      if (NM``_core.genblk7[L].u_rifl_core.genblk1[0].u_rifl_rx.dwidth_conv_out_tvalid) NM``_bufw[L] <= NM``_bufw[L] + 1;
  `BUFW(a,0) `BUFW(a,1) `BUFW(a,2) `BUFW(a,3)
  `BUFW(b,0) `BUFW(b,1) `BUFW(b,2) `BUFW(b,3)
  `undef BUFW
  logic [63:0] wf_word;
  logic        wf_adm;
  `define WF1(L) begin \
    @(negedge b_core.rx_gt_clk iff (b_core.genblk7[L].u_rifl_core.genblk1[0].u_rifl_rx.isdata && \
                                    b_core.genblk7[L].u_rifl_core.genblk1[0].u_rifl_rx.sof_descrambler && \
                                    (|b_core.genblk7[L].u_rifl_core.genblk1[0].u_rifl_rx.descrambled_data[61:60]))); \
    wf_word = b_core.genblk7[L].u_rifl_core.genblk1[0].u_rifl_rx.descrambled_data; \
    wf_word[61:60] = 2'b00; \
    force b_core.genblk7[L].u_rifl_core.genblk1[0].u_rifl_rx.descrambled_data = wf_word; \
    @(negedge b_core.rx_gt_clk); \
    release b_core.genblk7[L].u_rifl_core.genblk1[0].u_rifl_rx.descrambled_data; \
    repeat (2) @(negedge b_core.rx_gt_clk); \
    wf_adm = b_core.genblk7[L].u_rifl_core.genblk1[0].u_rifl_rx.crc_good; \
  end
  `define WF2(L) begin \
    @(negedge b_core.tx_frame_clk iff (b_core.genblk7[L].u_rifl_core.genblk1[0].u_rifl_rx.dwidth_conv_out_tvalid)); \
    force b_core.genblk7[L].u_rifl_core.genblk1[0].u_rifl_rx.dwidth_conv_out_tvalid = 1'b0; \
    @(negedge b_core.tx_frame_clk); \
    release b_core.genblk7[L].u_rifl_core.genblk1[0].u_rifl_rx.dwidth_conv_out_tvalid; \
  end
  `define WF3(L) begin \
    @(negedge a_core.tx_frame_clk iff (a_core.genblk7[L].u_rifl_core.tx_lane_tvalid[0] && \
                                       a_core.genblk7[L].u_rifl_core.tx_lane_tready[0])); \
    force a_core.genblk7[L].u_rifl_core.tx_lane_tvalid = 1'b0; \
    @(negedge a_core.tx_frame_clk); \
    release a_core.genblk7[L].u_rifl_core.tx_lane_tvalid; \
    /* this signal is driven by a continuous assignment whose inputs stay constant under steady  */ \
    /* traffic, so the simulator would keep the released value; put the driver's value back now  */ \
    force a_core.genblk7[L].u_rifl_core.tx_lane_tvalid = a_core.genblk7[L].u_rifl_core.u_tx_spatial_cb.m_axis_tvalid_int[0] & \
                                                         a_core.genblk7[L].u_rifl_core.tx_lane_tready[0]; \
    release a_core.genblk7[L].u_rifl_core.tx_lane_tvalid; \
  end
  task automatic inject_word_fault();
    case (wfault)
      1: case (wfault_lane) 0: `WF1(0) 1: `WF1(1) 2: `WF1(2) default: `WF1(3) endcase
      2: case (wfault_lane) 0: `WF2(0) 1: `WF2(1) 2: `WF2(2) default: `WF2(3) endcase
      3: case (wfault_lane) 0: `WF3(0) 1: `WF3(1) 2: `WF3(2) default: `WF3(3) endcase
      default: ;
    endcase
    if (wfault != 0)
      $display("[%0t] word fault %0d injected on lane %0d%s", $time, wfault, wfault_lane,
               wfault == 1 ? (wf_adm ? " (the frame was accepted)" : " (WARNING: the frame was NOT accepted)") : "");
  endtask
  `undef WF1
  `undef WF2
  `undef WF3

  function automatic logic [31:0] wc(logic [511:0] bus, int lane, int k);
    return bus[(lane*4+k)*32 +: 32];
  endfunction
  // Compare one direction: the far core transmits, the near core receives.  Per lane:
  //   hand = handed to the far lane buffer - sent first time by the far lane
  //   wire = sent first time by the far lane - accepted as carrying a word by the near lane
  //   held = accepted by the near lane - taken by the near merge
  // With traffic stopped and drained, a clean link reads zero everywhere.  One lost word puts a
  // one in hand or wire on its lane, or (lost after the check) a one in held on its lane; in every
  // case the merge then waits at the end on that lane, and the lanes after it in the final
  // rotation each hold one word (held = 1 with nothing else).  So a held of one is a loss only
  // when hand and wire are zero on every lane, and then the lost lane is where the run of held
  // ones starts.
  function automatic int word_compare(string tag, logic [511:0] far_bus, logic [511:0] near_bus,
                                      longint unsigned bufw [4], int expect_kind, int expect_lane);
    int dhand [4], dwire [4], dheld [4], nh = 0, nw = 0, nheld = 0, start = -1, kind, lane, bad = 0;
    string verdict;
    for (int L = 0; L < 4; L++) begin
      dhand[L] = int'(wc(far_bus, L, 0) - wc(far_bus, L, 1));
      dwire[L] = int'(wc(far_bus, L, 1) - wc(near_bus, L, 2));
      dheld[L] = int'(wc(near_bus, L, 2) - wc(near_bus, L, 3));
      nh += (dhand[L] != 0); nw += (dwire[L] != 0); nheld += (dheld[L] != 0);
      $display("  %s lane %0d: handed %0d sent %0d | accepted %0d taken %0d | receive-buffer writes %0d | hand %0d wire %0d held %0d",
               tag, L, wc(far_bus, L, 0), wc(far_bus, L, 1), wc(near_bus, L, 2), wc(near_bus, L, 3), bufw[L],
               dhand[L], dwire[L], dheld[L]);
    end
    kind = 0; lane = -1;
    for (int L = 0; L < 4; L++) if (dhand[L] != 0) begin kind = 3; lane = L; end
    for (int L = 0; L < 4; L++) if (dwire[L] != 0) begin kind = 1; lane = L; end
    if (kind == 0 && nheld != 0) begin
      kind = 2;
      for (int L = 0; L < 4; L++) if (dheld[L] != 0 && dheld[(L+3)%4] == 0) start = L;
      lane = start;
    end
    verdict = kind == 0 ? "clean" : kind == 1 ? "lost between first send and acceptance" :
              kind == 2 ? "lost after acceptance" : "lost at the transmit hand-off";
    $display("  %s verdict: %s%s", tag, verdict, lane >= 0 ? $sformatf(" on lane %0d", lane) : "");
    if (kind != expect_kind || (kind != 0 && lane != expect_lane)) begin
      $display("  %s *** MISMATCH: expected kind %0d lane %0d", tag, expect_kind, expect_lane);
      bad = 1;
    end
    return bad;
  endfunction

  task automatic word_test();
    int fault_kind;
    // phase 1: clean traffic, stop, drain, compare
    #(phase1_ps);
    src_hold = 1'b1; link_live = 1'b0;   // no bit flips during the drain, so resends can finish
    #(drain_ps);
    $display("[%0t] phase 1 (clean traffic) stopped and drained", $time);
    word_fail += word_compare("phase1 A->B", a_wcnt, b_wcnt, b_bufw, 0, -1);
    word_fail += word_compare("phase1 B->A", b_wcnt, a_wcnt, a_bufw, 0, -1);
    // clear (a level of 1 us, as software holds it for milliseconds), check every counter reads zero
    @(posedge a_usr_clk); a_wclr = 1'b1; @(posedge b_usr_clk); b_wclr = 1'b1;
    #(1_000_000);
    @(posedge a_usr_clk); a_wclr = 1'b0; @(posedge b_usr_clk); b_wclr = 1'b0;
    #(500_000);
    if (a_wcnt != '0 || b_wcnt != '0) begin
      $display("  *** CLEAR FAILED: A %h B %h", a_wcnt, b_wcnt); word_fail++;
    end
    else $display("[%0t] clear: all 32 counters read zero", $time);
    for (int L = 0; L < 4; L++) begin a_bufw[L] = 0; b_bufw[L] = 0; end
    // phase 2: traffic with one injected loss
    src_hold = 1'b0; link_live = 1'b1;
    $display("[%0t] phase 2 traffic started", $time);
    fork
      begin #(wfault_ps); inject_word_fault(); end
      #(phase2_ps);
    join
    src_hold = 1'b1; link_live = 1'b0;
    #(drain_ps);
    $display("[%0t] phase 2 stopped and drained", $time);
    fault_kind = wfault;     // 1 wire-side, 2 after acceptance, 3 hand-off
    word_fail += word_compare("phase2 A->B", a_wcnt, b_wcnt, b_bufw,
                              (wfault == 0) ? 0 : fault_kind, (wfault == 0) ? -1 : int'(wfault_lane));
    word_fail += word_compare("phase2 B->A", b_wcnt, a_wcnt, a_bufw, 0, -1);
    // cross-check of the accepted-word counter against the receive-buffer writes it must equal
    for (int L = 0; L < 4; L++) begin
      longint unsigned want_b = wc(b_wcnt, L, 2) - ((wfault == 2 && L == wfault_lane) ? 1 : 0);
      if (b_bufw[L] != want_b) begin
        $display("  *** B lane %0d: receive-buffer writes %0d, expected %0d", L, b_bufw[L], want_b); word_fail++;
      end
      if (a_bufw[L] != wc(a_wcnt, L, 2)) begin
        $display("  *** A lane %0d: receive-buffer writes %0d, accepted %0d", L, a_bufw[L], wc(a_wcnt, L, 2)); word_fail++;
      end
    end
    $display("WORDTEST %s (wfault=%0d lane=%0d, %0d failures)", word_fail == 0 ? "PASS" : "FAIL",
             wfault, wfault_lane, word_fail);
  endtask

  // ---- receive check verdict (coreRev 39) ------------------------------------
  task automatic q_line(input string nm, input logic [31:0] st, input int unsigned nreq, input realtime topen);
    $display("check %s: gate %0d state %0d lanes with bad frames %b realignments %0d restarts %0d openings %0d | requests seen %0d | gate first open at %0.1f ns",
             nm, st[31], st[30:28], st[27:24], st[23:16], st[15:8], st[7:0], nreq, topen/1000.0);
  endtask
  task automatic q_spacing(input string nm, input realtime tq [$]);
    // requests at least the hold-off apart: 2^11 management clocks under SIM_SPEED_UP
    for (int i = 1; i < tq.size(); i++) begin
      $display("  %s request %0d -> %0d: %0.1f ns apart", nm, i, i+1, (tq[i]-tq[i-1])/1000.0);
      if (tq[i] - tq[i-1] < 2048.0*10000.0) begin $display("  *** closer than the hold-off"); q_fail++; end
    end
  endtask
  task automatic q_verdict();
    int unsigned rx_core_nreq, other_nreq;
    logic [31:0] rx_core_st;
    $display("================ RECEIVE CHECK ===============");
    q_line("A", a_qst, a_nreq, a_open_t);
    q_line("B", b_qst, b_nreq, b_open_t);
    q_spacing("A", a_req_t);
    q_spacing("B", b_req_t);
    $display("qtest 1 flips: A->B %0d, B->A %0d", qa2b_flips, qb2a_flips);
    if (qual_en == 0) begin
      if (a_nreq != 0 || b_nreq != 0) begin $display("*** requests with the check off"); q_fail++; end
      if (a_qst[30:28] != 3'd7 || b_qst[30:28] != 3'd7 || !a_qst[31] || !b_qst[31]) begin
        $display("*** check off but status not off-and-open"); q_fail++; end
    end
    else if (!a_qst[31] || !b_qst[31]) begin $display("*** a gate is still closed at the end"); q_fail++; end
    case (qtest)
      1: begin
        rx_core_nreq = (qflip_dir == 0) ? b_nreq : a_nreq;
        other_nreq   = (qflip_dir == 0) ? a_nreq : b_nreq;
        rx_core_st   = (qflip_dir == 0) ? b_qst : a_qst;
        if (rx_core_nreq != qfix_after) begin
          $display("*** receiving core made %0d requests, expected %0d", rx_core_nreq, qfix_after); q_fail++; end
        if (other_nreq != 0) begin $display("*** the clean direction's core made %0d requests", other_nreq); q_fail++; end
        if (rx_core_st[27:24] != 4'(1 << qflip_lane)) begin
          $display("*** recorded lanes %b, expected lane %0d", rx_core_st[27:24], qflip_lane); q_fail++; end
        if (a_wrong != 0 || b_wrong != 0 || a_recv == 0 || b_recv == 0) begin
          $display("*** traffic after the check not clean in both directions"); q_fail++; end
      end
      2: begin
        if (b_qst[23:16] != 0) begin $display("*** B realigned %0d times; its frames should never have been judged bad", b_qst[23:16]); q_fail++; end
        if (b_qst[7:0] != 2) begin $display("*** B's gate opened %0d times, expected 2", b_qst[7:0]); q_fail++; end
        if (a_qst[23:16] != 0) begin $display("*** A realigned %0d times after its reset", a_qst[23:16]); q_fail++; end
        if (q2_back_t == 0) begin $display("*** the link did not come back after A's reset"); q_fail++; end
        else if (a_recv <= q2_recv_a0 || b_recv <= q2_recv_b0) begin
          $display("*** no traffic delivered after the link came back (A %0d -> %0d, B %0d -> %0d)",
                   q2_recv_a0, a_recv, q2_recv_b0, b_recv); q_fail++; end
        else
          $display("after the link came back: A delivered %0d more beats, B %0d more (wrong beats across a reset are expected)",
                   a_recv - q2_recv_a0, b_recv - q2_recv_b0);
      end
      default: begin
        if (a_nreq != 0 || b_nreq != 0) begin $display("*** requests with nothing injected"); q_fail++; end
        if (a_wrong != 0 || b_wrong != 0 || a_recv == 0 || b_recv == 0) begin
          $display("*** traffic not clean in both directions"); q_fail++; end
      end
    endcase
    $display("RXQUAL %s (qtest=%0d qual_en=%0d early_traffic=%0d, %0d failures)",
             q_fail == 0 ? "PASS" : "FAIL", qtest, qual_en, early_traffic, q_fail);
    $display("==============================================");
  endtask

  task automatic report();
    $display("=================== RESULT ===================");
    $display("bring-up: A lanes up at %0.1f ns, B lanes up at %0.1f ns, both normal at %0.1f ns",
             t_up_a/1000.0, t_up_b/1000.0, t_norm/1000.0);
    $display("A->B : A accepted %0d beats, B delivered %0d beats, %0d wrong",
             a_sent, b_recv, b_wrong);
    $display("B->A : B accepted %0d beats, A delivered %0d beats, %0d wrong",
             b_sent, a_recv, a_wrong);
    $display("injected bit flips: A->B %0d, B->A %0d", a2b_faults, b2a_faults);
    $display("compensation insertions: A %0d, B %0d", a_comp_n, b_comp_n);
    $display("A status: rx_up=%b aligned=%b tx_normal=%b tx_retrans=%b rx_err=%b ovf=%b drop=%b sf_ovf=%b gb_mm=%b",
             a_rx_up, a_rx_aligned, a_tx_normal, a_tx_retrans, a_rx_error, a_ovf, a_drop, a_sf_ovf, a_gb_mm);
    $display("B status: rx_up=%b aligned=%b tx_normal=%b tx_retrans=%b rx_err=%b ovf=%b drop=%b sf_ovf=%b gb_mm=%b",
             b_rx_up, b_rx_aligned, b_tx_normal, b_tx_retrans, b_rx_error, b_ovf, b_drop, b_sf_ovf, b_gb_mm);
    for (int i = 0; i < NCH; i++)
      $display("lane %0d: A rx_error events %0d, A retrans requests %0d | B rx_error events %0d, B retrans requests %0d",
               i, a_rxerr_ev[i], a_req_ev[i], b_rxerr_ev[i], b_req_ev[i]);
    $display("==============================================");
  endtask
endmodule
