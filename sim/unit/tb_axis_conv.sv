`timescale 1ns/1ps
//=============================================================================
// tb_axis_conv.sv
//
// Exhaustive, self-checking bench for RIFL's AXI-Stream width converters
//     ip_repo/rtl/utils/tx_axis_conv.sv   (256 -> 240)
//     ip_repo/rtl/utils/rx_axis_conv.sv   (240 -> 256)
//
// Three independent checkers run at once:
//   CHK_TX  "TX240"  : 240b tap between tx_axis_conv and rx_axis_conv
//                      -> tx_axis_conv checked standalone against golden model
//   CHK_RT  "RT256"  : 256b output of the chained rx_axis_conv
//                      -> full round trip 256 -> 240 -> 256
//   CHK_RX  "RX256"  : 256b output of a second, TB-driven rx_axis_conv
//                      -> rx_axis_conv checked standalone against golden model
//
// GOLDEN MODEL (byte level).  A packet is a sequence of bytes.  On an AXIS beat
// the byte carried by tkeep[i] is tdata[8i+7:8i], and the MOST significant byte
// (tkeep[B-1]) is the EARLIEST byte in the stream -- this is the convention the
// converters use (tx packs s_axis_tdata[MSB:DWIDTH_UNIT] out first, keep is a
// run of ones anchored at the MSB).  A width converter must therefore emit the
// identical byte sequence, merely re-chunked into beats of the new width, with
// tlast on the final beat and a leading run of tkeep ones on it.  Anything else
// -- a dropped byte, a duplicated byte, a swapped 16b group, a single flipped
// bit -- is a miscompare and is reported with exact coordinates.
//
// Reported miscompare coordinates: (checker, test, packet id, L, K, beat,
// byte-in-beat, tdata bit index within that beat, got -> want).
//
// Run:  sim/run.sh axis_conv   [+MAXL=n] [+NRAND=n] [+SEED=n] [+QUICK=1]
//=============================================================================
module tb_axis_conv;

  // ----------------------------------------------------------------- widths
  localparam int WU = 256, BU = 32;   // user side (256b, 32 bytes/beat)
  localparam int WL = 240, BL = 30;   // link side (240b, 30 bytes/beat)

  localparam int CHK_TX = 0;
  localparam int CHK_RT = 1;
  localparam int CHK_RX = 2;
  string CHK_NAME [3] = '{"TX240", "RT256", "RX256"};
  int    CHK_B    [3] = '{BL, BU, BU};

  logic clk = 1'b0;
  logic rst = 1'b1;
  always #2.5 clk = ~clk;      // 200 MHz

  // -------------------------------------------------------------- TB knobs
  int MAXL      = 18;   // exhaustive packet length sweep 1..MAXL beats
  int NRAND     = 20000;
  int MAXREPORT = 80;   // cap on detailed miscompare lines
  int SEEDV     = 1;
  int QUICK     = 0;
  int GAP_PCT   = 0;    // % chance of a tvalid gap before a beat
  int BP_PCT    = 0;    // % chance tready is low on a cycle
  int pid       = 0;

  // ------------------------------------------------------------ DUT wiring
  logic [WU-1:0] u_tdata = '0; logic [BU-1:0] u_tkeep = '0;
  logic          u_tlast = 1'b0, u_tvalid = 1'b0, u_tready;
  logic [WL-1:0] l_tdata;      logic [BL-1:0] l_tkeep;
  logic          l_tlast, l_tvalid, l_tready;
  logic [WU-1:0] o_tdata;      logic [BU-1:0] o_tkeep;
  logic          o_tlast, o_tvalid; logic o_tready = 1'b1;

  logic [WL-1:0] s_tdata = '0; logic [BL-1:0] s_tkeep = '0;
  logic          s_tlast = 1'b0, s_tvalid = 1'b0, s_tready;
  logic [WU-1:0] p_tdata;      logic [BU-1:0] p_tkeep;
  logic          p_tlast, p_tvalid; logic p_tready = 1'b1;

  tx_axis_conv #(.DWIDTH_IN(WU), .DWIDTH_OUT(WL)) u_tx (
    .clk(clk), .rst(rst),
    .s_axis_tdata(u_tdata), .s_axis_tkeep(u_tkeep), .s_axis_tlast(u_tlast),
    .s_axis_tvalid(u_tvalid), .s_axis_tready(u_tready),
    .m_axis_tdata(l_tdata), .m_axis_tkeep(l_tkeep), .m_axis_tlast(l_tlast),
    .m_axis_tvalid(l_tvalid), .m_axis_tready(l_tready));

  rx_axis_conv #(.DWIDTH_IN(WL), .DWIDTH_OUT(WU)) u_rx (
    .clk(clk), .rst(rst),
    .s_axis_tdata(l_tdata), .s_axis_tkeep(l_tkeep), .s_axis_tlast(l_tlast),
    .s_axis_tvalid(l_tvalid), .s_axis_tready(l_tready),
    .m_axis_tdata(o_tdata), .m_axis_tkeep(o_tkeep), .m_axis_tlast(o_tlast),
    .m_axis_tvalid(o_tvalid), .m_axis_tready(o_tready));

  rx_axis_conv #(.DWIDTH_IN(WL), .DWIDTH_OUT(WU)) u_rxs (
    .clk(clk), .rst(rst),
    .s_axis_tdata(s_tdata), .s_axis_tkeep(s_tkeep), .s_axis_tlast(s_tlast),
    .s_axis_tvalid(s_tvalid), .s_axis_tready(s_tready),
    .m_axis_tdata(p_tdata), .m_axis_tkeep(p_tkeep), .m_axis_tlast(p_tlast),
    .m_axis_tvalid(p_tvalid), .m_axis_tready(p_tready));

  // --------------------------------------------------------- backpressure
  always @(negedge clk) begin
    if (rst) begin
      o_tready = 1'b1;
      p_tready = 1'b1;
    end
    else begin
      o_tready = (BP_PCT == 0) ? 1'b1 : (rndr(0,99) >= BP_PCT);
      p_tready = (BP_PCT == 0) ? 1'b1 : (rndr(0,99) >= BP_PCT);
    end
  end

  // ------------------------------------------------------------ scoreboard
  byte unsigned eb   [3][$];   // expected byte stream, flat, in order
  int           elen [3][$];   // expected packet length in bytes
  int           eL   [3][$];   // driven beats
  int           eK   [3][$];   // keep bytes on the driven final beat
  int           eid  [3][$];   // packet id
  int           eg   [3][$];   // walking-one source bit index, -1 if n/a
  string        etst [3][$];   // test name

  byte unsigned ob   [3][$];   // observed bytes of the in-flight packet
  int obeat [3] = '{0,0,0};
  int n_pkt [3] = '{0,0,0};
  int n_beat[3] = '{0,0,0};
  int n_err [3] = '{0,0,0};
  int n_prot[3] = '{0,0,0};    // protocol errors (bad tkeep / beat count)
  int nreport = 0;
  string fails [$];
  // context of the last successfully matched packet, per checker
  int    last_id [3] = '{-1,-1,-1};
  int    last_L  [3] = '{0,0,0};
  int    last_K  [3] = '{0,0,0};
  int    last_g  [3] = '{-1,-1,-1};
  string last_tn [3] = '{"none","none","none"};

  // phase coverage: value of the DUT gearbox counter on an accepted beat
  int cov_tx  [0:15];
  int cov_rx  [0:15];
  int cov_rxs [0:15];
  int cov_len [0:63];
  int cov_lenL[0:63];
  int cov_kU  [0:32];
  int cov_kL  [0:32];
  bit sb_hold = 1'b0;   // suppress the scoreboard while junk/reset is in flight

  // -------------------------------------------------------------- helpers
  // Separate PRNGs for payload and for handshake timing, so +SEED controls both
  // independently.  xsim 2019.1 has no $urandom seeding, hence the local LFSRs.
  int unsigned rlfsr = 32'h9E37_79B9;
  function automatic int unsigned rnd32();
    rlfsr = rlfsr ^ (rlfsr << 13);
    rlfsr = rlfsr ^ (rlfsr >> 17);
    rlfsr = rlfsr ^ (rlfsr << 5);
    rnd32 = rlfsr;
  endfunction
  function automatic int rndr(input int lo, input int hi);
    rndr = lo + int'(rnd32() % ((hi - lo) + 1));
  endfunction

  int unsigned lfsr = 32'h1234_5678;
  function automatic byte unsigned nextb();
    lfsr = lfsr ^ (lfsr << 13);
    lfsr = lfsr ^ (lfsr >> 17);
    lfsr = lfsr ^ (lfsr << 5);
    nextb = lfsr[7:0];
  endfunction

  function automatic int bpb(input int path);   // bytes per beat for a path
    bpb = (path == 0) ? BU : BL;
  endfunction

  byte unsigned P [$];         // packet under construction, stream order

  task automatic gen_incr(input int nbytes, input int seed);
    int i;
    P.delete();
    for (i = 0; i < nbytes; i++) P.push_back(byte'((seed + i) & 8'hFF));
  endtask

  task automatic gen_rand(input int nbytes);
    int i;
    P.delete();
    for (i = 0; i < nbytes; i++) P.push_back(nextb());
  endtask

  // all-zero packet with exactly one bit set, at stream bit index g
  // (g = 0 is the MSB of the first byte, i.e. tdata[255] of beat 0)
  task automatic gen_onehot(input int nbytes, input int g);
    int i;
    P.delete();
    for (i = 0; i < nbytes; i++) P.push_back(8'h00);
    P[g/8] = 8'h80 >> (g % 8);
  endtask

  task automatic push_exp(input int c, input int L, input int K,
                          input string tn, input int id, input int g);
    int i;
    for (i = 0; i < P.size(); i++) eb[c].push_back(P[i]);
    elen[c].push_back(P.size());
    eL  [c].push_back(L);
    eK  [c].push_back(K);
    eid [c].push_back(id);
    eg  [c].push_back(g);
    etst[c].push_back(tn);
  endtask

  // --------------------------------------------------------------- monitor
  task automatic mon_beat(input int c, input logic [WU-1:0] d,
                          input logic [BU-1:0] k, input bit last);
    int B, i, nk;
    logic [63:0] m64, t64;
    logic [BU-1:0] mask, expk, kk;
    B = CHK_B[c];
    n_beat[c]++;
    m64  = (64'd1 << B) - 64'd1;
    mask = m64[BU-1:0];
    kk   = k & mask;
    // harvest kept bytes, MSB byte first (MSB byte is earliest in the stream)
    nk = 0;
    for (i = B-1; i >= 0; i--)
      if (kk[i] === 1'b1) begin ob[c].push_back(d[8*i +: 8]); nk++; end
    // tkeep must be a leading (MSB-anchored) run of ones, and non-empty
    t64  = (64'd1 << (B-nk)) - 64'd1;
    expk = mask & ~t64[BU-1:0];
    if (kk !== expk) begin
      n_prot[c]++;
      rec_fail($sformatf("%s PROTOCOL: non-contiguous tkeep=%08h on beat %0d",
                         CHK_NAME[c], kk, obeat[c]));
    end
    if (nk == 0) begin
      n_prot[c]++;
      rec_fail($sformatf("%s PROTOCOL: beat %0d has tkeep==0 (empty beat)",
                         CHK_NAME[c], obeat[c]));
    end
    if (!last && (nk != B)) begin
      n_prot[c]++;
      rec_fail($sformatf("%s PROTOCOL: non-final beat %0d has partial tkeep=%08h",
                         CHK_NAME[c], obeat[c], kk));
    end
    obeat[c]++;
    if (last) check_pkt(c);
  endtask

  task automatic rec_fail(input string s);
    if (fails.size() < 400) fails.push_back(s);
    if (nreport < MAXREPORT) begin
      nreport++;
      $display("  FAIL: %s", s);
      if (nreport == MAXREPORT)
        $display("  ... further detailed miscompares suppressed ...");
    end
  endtask

  task automatic check_pkt(input int c);
    int B, n, L, K, id, g, i, j, b, bitp, expbeats, nmis;
    string tn;
    byte unsigned gb, obv;
    B = CHK_B[c];
    n_pkt[c]++;
    if (elen[c].size() == 0) begin
      string dump;
      n_err[c]++;
      dump = "";
      for (i = 0; i < ob[c].size() && i < 12; i++)
        dump = {dump, $sformatf(" %02h", ob[c][i])};
      rec_fail($sformatf("%s: UNEXPECTED extra packet at t=%0t : %0d beats %0d bytes [%s ] ; previous good packet was test=%s pkt=%0d L=%0d K=%0d src_bit=%0d",
                         CHK_NAME[c], $time, obeat[c], ob[c].size(), dump,
                         last_tn[c], last_id[c], last_L[c], last_K[c], last_g[c]));
      ob[c].delete(); obeat[c] = 0;
      return;
    end
    n  = elen[c].pop_front();
    L  = eL  [c].pop_front();
    K  = eK  [c].pop_front();
    id = eid [c].pop_front();
    g  = eg  [c].pop_front();
    tn = etst[c].pop_front();
    expbeats = (n + B - 1) / B;
    if (obeat[c] != expbeats) begin
      n_err[c]++;
      rec_fail($sformatf("%s test=%s pkt=%0d L=%0d K=%0d : beat count %0d, expected %0d",
                         CHK_NAME[c], tn, id, L, K, obeat[c], expbeats));
    end
    if (ob[c].size() != n) begin
      n_err[c]++;
      rec_fail($sformatf("%s test=%s pkt=%0d L=%0d K=%0d : byte count %0d, expected %0d",
                         CHK_NAME[c], tn, id, L, K, ob[c].size(), n));
    end
    nmis = 0;
    for (i = 0; i < n; i++) begin
      gb = eb[c].pop_front();
      if (i < ob[c].size()) begin
        obv = ob[c][i];
        if (obv !== gb) begin
          b    = i / B;          // beat index within the output packet
          j    = i % B;          // byte index within that beat
          nmis++;
          n_err[c]++;
          for (bitp = 0; bitp < 8; bitp++) begin
            if (obv[bitp] !== gb[bitp]) begin
              rec_fail($sformatf("%s test=%s pkt=%0d L=%0d K=%0d src_bit=%0d : beat %0d byte %0d tdata[%0d] got %0d want %0d (byte got %02h want %02h, stream bit %0d)",
                        CHK_NAME[c], tn, id, L, K, g,
                        b, j, 8*(B-1-j)+bitp, obv[bitp], gb[bitp],
                        obv, gb, 8*i + (7-bitp)));
            end
          end
        end
      end
    end
    ob[c].delete();
    obeat[c] = 0;
    last_tn[c] = tn; last_id[c] = id; last_L[c] = L; last_K[c] = K; last_g[c] = g;
  endtask

  task automatic hit(ref int cov[0:15], input logic [3:0] v);
    if (^v !== 1'bx) cov[int'(v)] = cov[int'(v)] + 1;
  endtask

  always @(posedge clk) if (!rst && !sb_hold) begin
    if (l_tvalid && l_tready) begin
      mon_beat(CHK_TX, {16'b0, l_tdata}, {2'b0, l_tkeep}, l_tlast);
      hit(cov_tx, u_tx.cnt);
      hit(cov_rx, u_rx.cnt);
    end
    if (o_tvalid && o_tready)
      mon_beat(CHK_RT, o_tdata, o_tkeep, o_tlast);
    if (s_tvalid && s_tready)
      hit(cov_rxs, u_rxs.cnt);
    if (p_tvalid && p_tready)
      mon_beat(CHK_RX, p_tdata, p_tkeep, p_tlast);
  end

  // ---------------------------------------------------------------- driver
  int stall;

  // drive one 256b user beat, block until it is accepted
  task automatic beat_u(input logic [WU-1:0] d, input logic [BU-1:0] k, input bit last);
    if (GAP_PCT > 0 && (rndr(0,99) < GAP_PCT)) begin
      @(negedge clk);
      u_tvalid = 1'b0; u_tlast = 1'b0;
      repeat (rndr(0,2)) @(negedge clk);
    end
    stall = 0;
    forever begin
      @(negedge clk);
      u_tvalid = 1'b1; u_tdata = d; u_tkeep = k; u_tlast = last;
      #1;
      if (u_tready === 1'b1) break;
      stall++;
      if (stall > 5000) begin
        $display("FATAL: tx_axis_conv s_axis_tready stuck low for 5000 cycles");
        $finish;
      end
    end
  endtask

  // drive one 240b link beat into the standalone rx_axis_conv
  task automatic beat_l(input logic [WL-1:0] d, input logic [BL-1:0] k, input bit last);
    if (GAP_PCT > 0 && (rndr(0,99) < GAP_PCT)) begin
      @(negedge clk);
      s_tvalid = 1'b0; s_tlast = 1'b0;
      repeat (rndr(0,2)) @(negedge clk);
    end
    stall = 0;
    forever begin
      @(negedge clk);
      s_tvalid = 1'b1; s_tdata = d; s_tkeep = k; s_tlast = last;
      #1;
      if (s_tready === 1'b1) break;
      stall++;
      if (stall > 5000) begin
        $display("FATAL: rx_axis_conv s_axis_tready stuck low for 5000 cycles");
        $finish;
      end
    end
  endtask

  // send P[] as L beats on the 256b user path; final beat carries K bytes
  task automatic send_u(input int L, input int K, input string tn, input int id, input int g);
    int b, jj, nb;
    logic [WU-1:0] d;
    logic [BU-1:0] k;
    push_exp(CHK_TX, L, K, tn, id, g);
    push_exp(CHK_RT, L, K, tn, id, g);
    cov_len[(L > 63) ? 63 : L] = cov_len[(L > 63) ? 63 : L] + 1;
    cov_kU[K] = cov_kU[K] + 1;
    for (b = 0; b < L; b++) begin
      nb = (b == L-1) ? K : BU;
      d = '0; k = '0;
      for (jj = 0; jj < nb; jj++) begin
        d[8*(BU-1-jj) +: 8] = P[b*BU + jj];
        k[BU-1-jj]          = 1'b1;
      end
      beat_u(d, k, (b == L-1));
    end
  endtask

  // send P[] as L beats on the 240b link path; final beat carries K bytes
  task automatic send_l(input int L, input int K, input string tn, input int id, input int g);
    int b, jj, nb;
    logic [WL-1:0] d;
    logic [BL-1:0] k;
    push_exp(CHK_RX, L, K, tn, id, g);
    cov_kL[K] = cov_kL[K] + 1;
    cov_lenL[(L > 63) ? 63 : L] = cov_lenL[(L > 63) ? 63 : L] + 1;
    for (b = 0; b < L; b++) begin
      nb = (b == L-1) ? K : BL;
      d = '0; k = '0;
      for (jj = 0; jj < nb; jj++) begin
        d[8*(BL-1-jj) +: 8] = P[b*BL + jj];
        k[BL-1-jj]          = 1'b1;
      end
      beat_l(d, k, (b == L-1));
    end
  endtask

  task automatic send_pkt(input int path, input int L, input int K,
                          input string tn, input int id, input int g);
    if (path == 0) send_u(L, K, tn, id, g);
    else           send_l(L, K, tn, id, g);
  endtask

  task automatic idle_u(input int n);
    @(negedge clk); u_tvalid = 1'b0; u_tlast = 1'b0;
    repeat (n) @(negedge clk);
  endtask

  task automatic idle_l(input int n);
    @(negedge clk); s_tvalid = 1'b0; s_tlast = 1'b0;
    repeat (n) @(negedge clk);
  endtask

  // Both interfaces must drop tvalid on the SAME negedge: dropping one a cycle
  // later re-presents its last (tlast) beat for another clock and the DUT
  // legitimately accepts it a second time.
  task automatic quiesce();
    @(negedge clk);
    u_tvalid = 1'b0; u_tlast = 1'b0;
    s_tvalid = 1'b0; s_tlast = 1'b0;
    repeat (200) @(negedge clk);
  endtask

  // ----------------------------------------------------------------- tests
  // A: every (length, final-keep) combination, structured data
  task automatic test_struct(input int path, input int maxl);
    int L, K, B, nb;
    B = bpb(path);
    for (L = 1; L <= maxl; L++)
      for (K = 1; K <= B; K++) begin
        nb = B*(L-1) + K;
        gen_incr(nb, (L*7 + K*13) & 8'hFF);
        send_pkt(path, L, K, "struct", pid++, -1);
      end
  endtask

  // B: walking one over every bit of every full-width packet, L = 1..maxl
  task automatic test_walk1_full(input int path, input int maxl);
    int L, B, nb, g;
    B = bpb(path);
    for (L = 1; L <= maxl; L++) begin
      nb = B*L;
      for (g = 0; g < 8*nb; g++) begin
        gen_onehot(nb, g);
        send_pkt(path, L, B, "walk1_full", pid++, g);
      end
    end
  endtask

  // E: walking one over every bit, every final-keep, short packets
  task automatic test_walk1_short(input int path, input int maxl);
    int L, K, B, nb, g;
    B = bpb(path);
    for (L = 1; L <= maxl; L++)
      for (K = 1; K <= B; K++) begin
        nb = B*(L-1) + K;
        for (g = 0; g < 8*nb; g++) begin
          gen_onehot(nb, g);
          send_pkt(path, L, K, "walk1_short", pid++, g);
        end
      end
  endtask

  // C: walking one restricted to the last two beats, every final-keep,
  //    over the full length sweep (this is where the tail/EOP logic lives)
  task automatic test_walk1_tail(input int path, input int maxl);
    int L, K, B, nb, g, g0;
    B = bpb(path);
    for (L = 1; L <= maxl; L++)
      for (K = 1; K <= B; K++) begin
        nb = B*(L-1) + K;
        g0 = (nb > 2*B) ? 8*(nb - 2*B) : 0;
        for (g = g0; g < 8*nb; g++) begin
          gen_onehot(nb, g);
          send_pkt(path, L, K, "walk1_tail", pid++, g);
        end
      end
  endtask

  // ---- resync / reset stages -------------------------------------------
  task automatic clear_sb();
    int c;
    for (c = 0; c < 3; c++) begin
      eb[c].delete(); elen[c].delete(); eL[c].delete(); eK[c].delete();
      eid[c].delete(); eg[c].delete(); etst[c].delete();
      ob[c].delete(); obeat[c] = 0;
    end
  endtask

  // drive j beats of a packet; if terminate=0 the packet is simply abandoned
  task automatic junk_prefix(input int path, input int j, input bit terminate);
    int b, jj;
    logic [WU-1:0] du; logic [BU-1:0] ku;
    logic [WL-1:0] dl; logic [BL-1:0] kl;
    for (b = 0; b < j; b++) begin
      if (path == 0) begin
        for (jj = 0; jj < BU; jj++) du[8*(BU-1-jj) +: 8] = nextb();
        ku = '1;
        beat_u(du, ku, terminate && (b == j-1));
      end
      else begin
        for (jj = 0; jj < BL; jj++) dl[8*(BL-1-jj) +: 8] = nextb();
        kl = '1;
        beat_l(dl, kl, terminate && (b == j-1));
      end
    end
  endtask

  task automatic verify_burst(input int path, input string tn);
    int L, K, B;
    B = bpb(path);
    for (L = 1; L <= 18; L++) begin
      K = ((L*5) % B) + 1;
      gen_rand(B*(L-1) + K);
      send_pkt(path, L, K, tn, pid++, -1);
    end
    quiesce();
  endtask

  // Does the gearbox come back to a KNOWN phase?  Three ways of getting the
  // converter into an arbitrary internal phase, each followed by a burst of
  // ordinary packets that must still be bit exact:
  //   mode 0 : j beats then abandoned (no tlast), short reset
  //   mode 1 : j beats then abandoned, long idle, then reset
  //   mode 2 : j beats terminated as a normal packet, NO reset at all
  //   mode 3 : reset pulsed WHILE beats are streaming (the real bring-up case:
  //            RIFL drives rx_axis_conv's rst from tx_frame_rst, so the RX
  //            gearbox can be released at an arbitrary point in the stream);
  //            the stream is then properly terminated and must leave a clean
  //            phase behind for the following packets
  task automatic test_resync(input int path, input int maxj);
    int j, mode, jj;
    for (j = 0; j <= maxj; j++)
      for (mode = 0; mode < 4; mode++) begin
        sb_hold = 1'b1;
        jj = (mode == 2 && j == 0) ? 1 : j;
        if (mode == 3) begin
          fork
            junk_prefix(path, 64, 1'b1);          // 64 beats, properly terminated
            begin                                  // reset pulse inside the stream
              repeat (4 + j) @(negedge clk);
              rst = 1'b1;
              repeat (2 + (j % 4)) @(negedge clk);
              rst = 1'b0;
            end
          join
        end
        else
          junk_prefix(path, jj, (mode == 2));
        @(negedge clk);
        u_tvalid = 1'b0; u_tlast = 1'b0; s_tvalid = 1'b0; s_tlast = 1'b0;
        if (mode == 0) begin
          repeat (3) @(negedge clk);
          rst = 1'b1; repeat (1 + (j % 5)) @(negedge clk); rst = 1'b0;
          repeat (10) @(negedge clk);
        end
        else if (mode == 1) begin
          repeat (40) @(negedge clk);
          rst = 1'b1; repeat (4) @(negedge clk); rst = 1'b0;
          repeat (10) @(negedge clk);
        end
        else begin   // modes 2 and 3: no post-stream reset at all
          repeat (40) @(negedge clk);
        end
        clear_sb();
        sb_hold = 1'b0;
        verify_burst(path, $sformatf("resync_m%0d_j%0d", mode, j));
      end
  endtask

  // D: randomised soak, random lengths / keeps / data
  task automatic test_random(input int path, input int n);
    int i, L, K, B, nb;
    B = bpb(path);
    for (i = 0; i < n; i++) begin
      L  = rndr(1,16);
      K  = rndr(1,B);
      nb = B*(L-1) + K;
      gen_rand(nb);
      send_pkt(path, L, K, "random", pid++, -1);
    end
  endtask

  // ------------------------------------------------------------- reporting
  task automatic phase_report(input string nm, ref int cov[0:15]);
    int i, miss;
    string s;
    s = "";
    miss = 0;
    for (i = 0; i < 16; i++) begin
      if (cov[i] == 0) begin s = {s, $sformatf(" %0d:MISS", i)}; miss++; end
    end
    if (miss == 0) $display("  phase coverage %s : all 16 gearbox phases hit", nm);
    else           $display("  phase coverage %s : %0d MISSING ->%s", nm, miss, s);
  endtask

  int stage;
  int total_err;

  initial begin
    int i;
    void'($value$plusargs("MAXL=%d",  MAXL));
    void'($value$plusargs("NRAND=%d", NRAND));
    void'($value$plusargs("SEED=%d",  SEEDV));
    void'($value$plusargs("QUICK=%d", QUICK));
    void'($value$plusargs("MAXREPORT=%d", MAXREPORT));
    lfsr  = 32'h1234_5678 + SEEDV;                 // payload PRNG
    rlfsr = 32'h9E37_79B9 ^ (SEEDV * 32'h85EB_CA6B); // handshake-timing PRNG
    if (rlfsr == 0) rlfsr = 32'hDEAD_BEEF;
    for (i = 0; i < 16; i++) begin cov_tx[i]=0; cov_rx[i]=0; cov_rxs[i]=0; end
    for (i = 0; i < 64; i++) begin cov_len[i]=0; cov_lenL[i]=0; end
    for (i = 0; i <= 32; i++) begin cov_kU[i]=0; cov_kL[i]=0; end

    $display("=== tb_axis_conv : RIFL 256<->240 AXIS gearbox bit-conservation bench ===");
    $display("MAXL=%0d NRAND=%0d SEED=%0d QUICK=%0d", MAXL, NRAND, SEEDV, QUICK);

    rst = 1'b1;
    repeat (20) @(negedge clk);
    rst = 1'b0;
    repeat (10) @(negedge clk);

    // ---- stage 1: structural sweep, four handshake regimes -------------
    for (stage = 0; stage < 4; stage++) begin
      GAP_PCT = (stage[0]) ? 30 : 0;
      BP_PCT  = (stage[1]) ? 35 : 0;
      $display("[%0t] stage struct  gap=%0d%% bp=%0d%%", $time, GAP_PCT, BP_PCT);
      test_struct(0, MAXL);
      quiesce();
      test_struct(1, MAXL);
      quiesce();
    end

    // ---- stage 2: walking one across every bit, full-width packets -----
    GAP_PCT = 0; BP_PCT = 0;
    $display("[%0t] stage walk1_full (all bits, L=1..%0d, back to back)", $time, MAXL);
    test_walk1_full(0, MAXL);
    quiesce();
    test_walk1_full(1, MAXL);
    quiesce();

    // ---- stage 3: walking one across every bit, every partial keep -----
    $display("[%0t] stage walk1_short (all bits, all K, L=1..%0d)", $time, (QUICK?2:4));
    test_walk1_short(0, QUICK ? 2 : 4);
    quiesce();
    test_walk1_short(1, QUICK ? 2 : 4);
    quiesce();

    // ---- stage 4: walking one in the tail, every length, every keep ----
    $display("[%0t] stage walk1_tail (last 2 beats, all K, L=1..%0d)", $time, (QUICK?6:MAXL));
    test_walk1_tail(0, QUICK ? 6 : MAXL);
    quiesce();
    test_walk1_tail(1, QUICK ? 6 : MAXL);
    quiesce();

    // ---- stage 5: walking one again, this time with gaps+backpressure --
    GAP_PCT = 25; BP_PCT = 30;
    $display("[%0t] stage walk1_full+stress (L=1..%0d, gap=%0d%% bp=%0d%%)",
             $time, (QUICK?4:8), GAP_PCT, BP_PCT);
    test_walk1_full(0, QUICK ? 4 : 8);
    quiesce();
    test_walk1_full(1, QUICK ? 4 : 8);
    quiesce();

    // ---- stage 6: randomised soak --------------------------------------
    for (stage = 0; stage < 3; stage++) begin
      GAP_PCT = (stage == 0) ? 0 : ((stage == 1) ? 40 : 15);
      BP_PCT  = (stage == 0) ? 0 : ((stage == 1) ? 15 : 45);
      $display("[%0t] stage random  gap=%0d%% bp=%0d%% n=%0d", $time, GAP_PCT, BP_PCT, NRAND);
      test_random(0, NRAND);
      quiesce();
      test_random(1, NRAND);
      quiesce();
    end

    // ---- stage 7: phase resync after abandoned packets / resets --------
    for (stage = 0; stage < 2; stage++) begin
      GAP_PCT = (stage == 0) ? 0 : 30;
      BP_PCT  = (stage == 0) ? 0 : 30;
      $display("[%0t] stage resync (junk prefix 0..%0d beats x 4 modes) gap=%0d%% bp=%0d%%",
               $time, MAXL, GAP_PCT, BP_PCT);
      test_resync(0, MAXL);
      test_resync(1, MAXL);
    end

    GAP_PCT = 0; BP_PCT = 0;
    quiesce();

    // ------------------------------------------------------------ summary
    $display("");
    $display("=== SUMMARY ===");
    total_err = 0;
    for (i = 0; i < 3; i++) begin
      total_err = total_err + n_err[i] + n_prot[i];
      $display("  %s : packets=%0d beats=%0d  data_errors=%0d protocol_errors=%0d  leftover_expected=%0d",
               CHK_NAME[i], n_pkt[i], n_beat[i], n_err[i], n_prot[i], elen[i].size());
      if (elen[i].size() != 0) begin
        total_err = total_err + elen[i].size();
        rec_fail($sformatf("%s: %0d expected packets never arrived", CHK_NAME[i], elen[i].size()));
      end
      if (ob[i].size() != 0) begin
        total_err = total_err + 1;
        rec_fail($sformatf("%s: %0d observed bytes left in a packet with no tlast",
                           CHK_NAME[i], ob[i].size()));
      end
    end
    phase_report("tx_axis_conv    (u_tx.cnt) ", cov_tx);
    phase_report("rx_axis_conv    (u_rx.cnt) ", cov_rx);
    phase_report("rx_axis_conv solo(u_rxs.cnt)", cov_rxs);
    $write("  packet lengths exercised, 256b side (beats):");
    for (i = 1; i < 64; i++) if (cov_len[i]  != 0) $write(" %0d", i);
    $write("\n");
    $write("  packet lengths exercised, 240b side (beats):");
    for (i = 1; i < 64; i++) if (cov_lenL[i] != 0) $write(" %0d", i);
    $write("\n");
    $display("  final-beat keep bytes exercised, 256b side: %0d..%0d, 240b side: %0d..%0d",
             first_nz(cov_kU), last_nz(cov_kU), first_nz(cov_kL), last_nz(cov_kL));
    $display("  total packets driven = %0d", pid);
    if (total_err == 0)
      $display("RESULT: PASS  (all %0d packets byte- and bit-exact on all three checkers)", pid);
    else
      $display("RESULT: FAIL  (%0d errors, %0d recorded failure lines)", total_err, fails.size());
    $finish;
  end

  function automatic int first_nz(ref int a[0:32]);
    int i;
    first_nz = -1;
    for (i = 0; i <= 32; i++) if (a[i] != 0) begin first_nz = i; return i; end
  endfunction

  function automatic int last_nz(ref int a[0:32]);
    int i;
    last_nz = -1;
    for (i = 0; i <= 32; i++) if (a[i] != 0) last_nz = i;
  endfunction

endmodule
