//MIT License
//
//Copyright (c) 2026 Patrick
//
//Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions:
//
//The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.
//
//THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
//
`timescale 1ns/1ps
// =============================================================================
// rifl_bringup_ctrl : autonomous receive bring-up controller ("bring-up v2",
// v3 adds intermittent-loss detection and bounded escalation).
//
// Requirement: either end of a link may be reset at any time and the link must
// come up on its own.  Measured cause of the bring-up failures: the wizard's
// receive reset sequence never waits for the partner's signal (the transceiver
// lock indicator asserts on a dark fibre), so the buffer-bypass phase alignment
// can be performed blind; a slave lane whose hand-off relationship moves when the
// real signal arrives then delivers wrongly sampled data, and nothing re-runs the
// alignment (the legacy 42 ms retry is disarmed by that lane's own alignment
// events).  Links whose receiver started on a live transmitter never failed.
//
// Method (project owner's sequence, made link-wide because the generated wizard
// core has one reset controller and one alignment helper for the four lanes):
//   1. WAIT_PROOF : wait for the MASTER lane's up-filter.  The master has no
//                   hand-off, so its alignment proves the partner is transmitting
//                   on all four fibres (they share one transmit clock and reset).
//                   Fallback: if no proof arrives within 2^PROOF_TO_LOG2 cycles,
//                   reset anyway (a blind reset is harmless; the link keeps probing).
//   2. RESET      : ALWAYS (proof or fallback) pulse the wizard's link-wide receive
//                   datapath reset.  The transmitter and the partner are untouched,
//                   so the two ends cannot ping-pong.  From the pulse until the hold
//                   expires the alignment helper is held in reset so that the
//                   untrustworthy lock indicator cannot start the alignment early.
//   3. HOLD       : after receive-reset-done rises, keep the helper held for
//                   2^HOLD_LOG2 cycles (>= the datasheet CDR lock time), then release
//                   it; the release re-arms the helper (the same mechanism as the
//                   natural second run) and the alignment runs on acquired loops.
//   4. CHECK      : after calibration-done, all four lanes must be up CONTINUOUSLY
//                   for 2^STABLE_LOG2 cycles within a 2^CHECK_LOG2 window.  Yes ->
//                   GOOD.  No -> RESET again (a failure, see 7).  A lane that keeps
//                   losing alignment faster than the stability window cannot pass.
//   5. GOOD, continuous loss : if all-up is lost for longer than 2^LOSS_LOG2 cycles
//                   (longer than any protocol pause or single eviction/re-lock), go
//                   back to WAIT_PROOF: the master re-aligns by itself when the
//                   partner returns, which is the proof, and the slaves are
//                   recalibrated live.  If the MASTER was down too, this is a partner
//                   outage and is not a failure of ours; if the master stayed up,
//                   one of our own lanes stayed down and it counts as a failure (7).
//   6. GOOD, intermittent loss (v3) : count falls of the link-up signal (the AND of
//                   the four up flags; a fall = some lane's aligner evicted).  One
//                   count is forgotten every 2^FLAP_LEAK_LOG2 cycles.  When the
//                   count reaches FLAP_N, treat it as a lost link: WAIT_PROOF ->
//                   RESET (the master is normally still up, so the reset follows at
//                   once), and count it as a failure (7).  A healthy link produced
//                   zero falls in 130,000 measured lane-seconds; a lane sampling its
//                   data wrongly after a partner interruption produced hundreds to
//                   tens of thousands in 8 s while never being down for the 42 ms the
//                   continuous filter needs.  Gated by flap_en so deliberate
//                   error-injection runs can disarm it (bucket held at zero while
//                   disarmed, so arming starts clean).
//   7. Escalation : every failure of our own (CHECK time-out, calibration time-out,
//                   reset-done time-out, intermittent-loss trigger, single-lane
//                   continuous loss) increments one consecutive-failure count.  It is
//                   never cleared by a momentary all-up; it decays by one per
//                   2^DECAY_LOG2 cycles spent in GOOD, and is cleared by the link
//                   reset or by disabling the controller.  At RETRY_CAP the sticky
//                   "exhausted" flag is set and the controller enters SLOW.
//   SLOW          : reset every 2^SLOW_LOG2 cycles; the reset's CHECK promotes a
//                   healed link to GOOD (with the failure count still at the cap, so
//                   the next failure returns it here at once).  There is deliberately
//                   no reset-free exit: a lane evicting slower than the cadence would
//                   otherwise be promoted to GOOD, trip the flap counter, and return
//                   here without ever receiving the reset that cures it.  Never stop
//                   trying.
//   8. Realignment after every reset (coreRev 40, project owner 2026-10-22: "whenever we
//                   reset, let's automatically realign after").  Gated by realign_en.  Two
//                   events count as a reset:
//                   (a) this controller's own bring-up passing CHECK: after the link reset,
//                       a loss or intermittent-loss reset, or a SLOW-cadence reset;
//                   (b) in GOOD, a fall of the MASTER lane's up flag while no alignment run
//                       is in progress.  When the partner is released from its reset, its
//                       transceiver reset takes all four of our lanes down, master
//                       included, usually for less than the 42 ms loss filter, so nothing
//                       redid the alignment (measured on hardware: link 3 after link 2's
//                       reset, every lane's up-fall count +1 per release).
//                   A master fall while an alignment run is in progress is that run's own
//                   disturbance, not a reset: it is ignored and counted.  A run is in
//                   progress from any request (this controller's, or ext_req_i: software or
//                   the receive check) until 2^ALIGN_HOLD_LOG2 cycles have passed and every
//                   lane is up with alignment-done high.  A fall of a slave lane alone is
//                   not a reset; the intermittent-loss rule (6) still handles those.
//                   Sequence: RL_PEND keeps every GOOD rule running (loss filter, flap
//                   count, decay) and waits until all four lanes have been up continuously
//                   for 2^STABLE_LOG2 cycles, alignment-done is high and no run is in
//                   progress; REALIGN requests one alignment run (the run the software
//                   request starts; nothing is reset) and waits for alignment-done to fall
//                   (no fall within 2^RSTDONE_TO_LOG2 = the request started no run: counted,
//                   then CHECK); RL_RUN waits for it to rise again (none within
//                   2^CAL_TO_LOG2 = a failure, as a calibration time-out, 7); then CHECK
//                   once more, then GOOD.  None of these states is GOOD, and the receive
//                   check keeps the gate closed while the controller is not in GOOD, so the
//                   run never happens under user data.
//                   Counting: the run's own falls happen in REALIGN/RL_RUN and reach
//                   neither the flap count nor and_falls.  The outage's fall is counted as
//                   before, and the flap count is NOT cleared by the CHECK after this
//                   realignment (only a fresh bring-up clears it), so repeated partner
//                   outages still reach the intermittent-loss trigger.  With realign_en
//                   low the controller behaves exactly as at coreRev 39.
//
// Everything here runs on the free-running init clock (100 MHz).  All inputs are
// levels already synchronised into that domain by the wrapper.  Inert when en=0
// (outputs held low) so the legacy behaviour is available for A/B on one image.
//
// Timings at 100 MHz with the defaults: hold 2.62 ms, check window 42 ms with
// 10.5 ms stability, proof fallback 42 ms, reset-done timeout 10.5 ms, cal timeout
// 10.5 ms, loss filter 42 ms, slow cadence 1.34 s, flap threshold 4 with one count
// forgotten per 2.68 s, failure-count decay one per 10.7 s in GOOD, alignment run
// in progress at least 10.5 ms after its request.
// =============================================================================
module rifl_bringup_ctrl #(
    parameter int N_LANE           = 4,
    parameter int MASTER_IDX       = 1,
    parameter int HOLD_LOG2        = 18,
    parameter int CHECK_LOG2       = 22,
    parameter int STABLE_LOG2      = 20,   // continuous all-up required to pass CHECK
    parameter int PROOF_TO_LOG2    = 22,   // 42 ms: after a BLIND calibration the whole link (master included) is dead and no proof can arrive (measured rev28); a short fallback = the legacy retry's period, now on a link that cannot starve it
    parameter int RSTDONE_TO_LOG2  = 20,
    parameter int CAL_TO_LOG2      = 20,
    parameter int LOSS_LOG2        = 22,
    parameter int SLOW_LOG2        = 27,
    parameter int FLAP_N           = 4,    // link-up falls that count as a loss (<= 255)
    parameter int FLAP_LEAK_LOG2   = 28,   // one fall forgotten per 2^28 cycles (2.68 s)
    parameter int DECAY_LOG2       = 30,   // consecutive-failure count decays one per 2^30 cycles (10.7 s) in GOOD
    parameter int RETRY_CAP        = 8,    // <= 31
    parameter int ALIGN_HOLD_LOG2  = 20    // an alignment run counts as in progress at least 2^20 cycles (10.5 ms) after its request (8)
)(
    input  logic              clk,
    input  logic              rst,             // link (gt_init) reset, init_clk domain
    input  logic              en,              // CSR level; 0 = inert
    input  logic              flap_en,         // CSR level; 0 = intermittent-loss trigger disarmed (falls still counted in and_falls)
    input  logic              realign_en,      // CSR level (coreRev 40); 1 = realign after every reset (8), 0 = the coreRev 39 behaviour
    input  logic              ext_req_i,       // 1-cycle pulse: software or the receive check requested an alignment run (8)
    input  logic              rst_rx_done_i,   // wizard receive-reset-done (level, synced)
    input  logic              cal_done_i,      // buffer-bypass RX done (level, synced)
    input  logic [N_LANE-1:0] up_i,            // per-lane rx_up (levels, synced)
    output logic              rx_dp_reset_o,   // 1-cycle pulse to gtwiz_reset_rx_datapath_in
    output logic              helper_hold_o,   // level: hold the buffbypass RX helper in reset
    output logic              realign_o,       // 1-cycle pulse: request one alignment run (8)
    output logic [31:0]       status_o,        // {chk_fail[7:0], en, all_up, master_up, exhausted, fallbacks[7:0], resets[7:0], state[3:0]}
    output logic [31:0]       status2_o,       // {flap_trig[7:0], loss_trig[7:0], consec_fail[4:0], and_falls[10:0]}
    output logic [31:0]       status3_o        // (8) {realign_en, run in progress, run time-outs[1:0], requests with no run[3:0],
                                               //      ignored master falls[7:0], realignments after an outage[7:0],
                                               //      realignments after a bring-up[7:0]}
);
    typedef enum logic [3:0] {
        S_IDLE = 4'd0, S_WAIT_PROOF = 4'd1, S_RESET = 4'd2, S_WAIT_FALL = 4'd3,
        S_WAIT_RISE = 4'd4, S_HOLD = 4'd5, S_WAIT_CAL = 4'd6, S_CHECK = 4'd7,
        S_GOOD = 4'd8, S_SLOW = 4'd9, S_RL_PEND = 4'd10, S_REALIGN = 4'd11, S_RL_RUN = 4'd12
    } state_t;
    state_t state = S_IDLE;

    // per-state timer width: one more than the largest bit any time-out tests
    localparam int TM1 = (SLOW_LOG2 > PROOF_TO_LOG2) ? SLOW_LOG2 : PROOF_TO_LOG2;
    localparam int TM2 = (CHECK_LOG2 > LOSS_LOG2) ? CHECK_LOG2 : LOSS_LOG2;
    localparam int TM3 = (RSTDONE_TO_LOG2 > CAL_TO_LOG2) ? RSTDONE_TO_LOG2 : CAL_TO_LOG2;
    localparam int TM4 = (TM1 > TM2) ? TM1 : TM2;
    localparam int TM5 = (TM3 > HOLD_LOG2) ? TM3 : HOLD_LOG2;
    localparam int TW  = ((TM4 > TM5) ? TM4 : TM5) + 1;
    localparam int SW  = STABLE_LOG2 + 1;

    logic [TW-1:0]             t = '0;                    // per-state timer
    logic [SW-1:0]             stb = '0;                  // continuous all-up counter (CHECK, RL_PEND)
    logic [FLAP_LEAK_LOG2-1:0] lk = '0;                   // leak divider (GOOD)
    logic [DECAY_LOG2-1:0]     dk = '0;                   // decay divider (GOOD)
    logic [7:0]                bucket = '0;               // link-up falls, leaky (GOOD, armed)
    logic [7:0]                resets = '0, fallbacks = '0, chk_fail = '0, flap_trig = '0, loss_trig = '0;
    logic [10:0]               and_falls = '0;            // link-up falls seen in GOOD/RL_PEND/CHECK/SLOW since link reset (saturating)
    logic [4:0]                consec_fail = '0;
    logic                      exhausted = 1'b0;
    logic                      all_up_q = 1'b0;
    // realignment after every reset (8)
    logic                      master_up_q = 1'b0;
    logic                      rl_post = 1'b0;            // this CHECK follows our own realignment
    logic                      rl_outage = 1'b0;          // the pending realignment follows a partner outage (else a bring-up)
    logic                      run_busy = 1'b0;           // an alignment run from any source is in progress
    logic [ALIGN_HOLD_LOG2:0]  rb_t = '0;                 // its minimum duration
    logic [7:0]                rl_n_bring = '0, rl_n_outage = '0, rl_n_ignored = '0;
    logic [3:0]                rl_n_norun = '0;
    logic [1:0]                rl_n_runto = '0;

    wire master_up  = up_i[MASTER_IDX];
    wire all_up     = &up_i;
    wire fall       = all_up_q & ~all_up;                 // some lane's aligner evicted
    wire master_fall = master_up_q & ~master_up;          // the master lane's aligner evicted (8)
    wire hold_done  = t[HOLD_LOG2];
    wire chk_to     = t[CHECK_LOG2];
    wire proof_to   = t[PROOF_TO_LOG2];
    wire rd_to      = t[RSTDONE_TO_LOG2];
    wire cal_to     = t[CAL_TO_LOG2];
    wire loss_to    = t[LOSS_LOG2];
    wire slow_to    = t[SLOW_LOG2];
    wire chk_stable = stb[STABLE_LOG2];
    wire leak_tick  = &lk;                                // one-cycle pulse per 2^FLAP_LEAK_LOG2 cycles
    wire decay_tick = &dk;                                // one-cycle pulse per 2^DECAY_LOG2 cycles
    wire flap_fire  = flap_en & (bucket >= FLAP_N[7:0]);
    wire cap_hit    = (consec_fail + 1 >= RETRY_CAP);

    function automatic logic [7:0] sat8(input logic [7:0] v);
        sat8 = (v == 8'hFF) ? v : v + 8'd1;
    endfunction
    function automatic logic [10:0] sat11(input logic [10:0] v);
        sat11 = (v == 11'h7FF) ? v : v + 11'd1;
    endfunction

    // continuous all-up counter: counts only in CHECK (and RL_PEND, 8) and restarts on
    // every cycle in which some lane is down; zero in every other state.  Independent of
    // `t`, which keeps driving CHECK's time-out.  CHECK -> RL_PEND keeps the count, so a
    // bring-up's realignment is requested at once.
    always_ff @(posedge clk) begin
        if (rst | ~en)                                                  stb <= '0;
        else if ((state != S_CHECK && state != S_RL_PEND) || ~all_up)   stb <= '0;
        else if (~&stb)                                                 stb <= stb + 1'b1;
    end

    // an alignment run is in progress (8): set by every request, ours or ext_req_i; cleared
    // once 2^ALIGN_HOLD_LOG2 cycles have passed and every lane is up with alignment-done high
    always_ff @(posedge clk) begin
        if (rst) begin run_busy <= 1'b0; rb_t <= '0; end
        else if (ext_req_i | realign_o) begin run_busy <= 1'b1; rb_t <= '0; end
        else if (run_busy) begin
            if (~rb_t[ALIGN_HOLD_LOG2])        rb_t <= rb_t + 1'b1;
            else if (all_up & cal_done_i)      run_busy <= 1'b0;
        end
    end

    always_ff @(posedge clk) begin
        all_up_q <= all_up;
        master_up_q <= master_up;
        if (rst) begin
            state <= S_IDLE; t <= '0; rx_dp_reset_o <= 1'b0; helper_hold_o <= 1'b0; realign_o <= 1'b0;
            resets <= '0; fallbacks <= '0; chk_fail <= '0; consec_fail <= '0; exhausted <= 1'b0;
            bucket <= '0; lk <= '0; dk <= '0; flap_trig <= '0; loss_trig <= '0; and_falls <= '0;
            rl_post <= 1'b0; rl_outage <= 1'b0;
            rl_n_bring <= '0; rl_n_outage <= '0; rl_n_ignored <= '0; rl_n_norun <= '0; rl_n_runto <= '0;
        end
        else if (~en) begin
            // inert; the retry budget and its sticky flag are cleared so a stale
            // count cannot exhaust the link on re-enable; the event counters keep
            // the epoch's history
            state <= S_IDLE; t <= '0; rx_dp_reset_o <= 1'b0; helper_hold_o <= 1'b0; realign_o <= 1'b0;
            consec_fail <= '0; exhausted <= 1'b0; bucket <= '0; lk <= '0; dk <= '0;
            rl_post <= 1'b0; rl_outage <= 1'b0;
        end
        else begin
            rx_dp_reset_o <= 1'b0;
            realign_o <= 1'b0;
            t <= t + 1'b1;
            case (state)
                S_IDLE: begin
                    helper_hold_o <= 1'b0;
                    if (rst_rx_done_i) begin state <= S_WAIT_PROOF; t <= '0; end
                end
                S_WAIT_PROOF: begin
                    helper_hold_o <= 1'b0;
                    if (master_up) begin
                        state <= S_RESET; t <= '0;
                    end
                    else if (proof_to) begin
                        fallbacks <= sat8(fallbacks);
                        state <= S_RESET; t <= '0;
                    end
                end
                S_RESET: begin
                    // hold the helper for the whole reset sequence so its only run
                    // is the one after the hold expires
                    helper_hold_o <= 1'b1;
                    rx_dp_reset_o <= 1'b1;
                    resets <= sat8(resets);
                    rl_post <= 1'b0;                // a fresh bring-up (8)
                    state <= S_WAIT_FALL; t <= '0;
                end
                S_WAIT_FALL: begin
                    if (~rst_rx_done_i) begin state <= S_WAIT_RISE; t <= '0; end
                    else if (rd_to) begin
                        if (cap_hit) begin exhausted <= 1'b1; state <= S_SLOW; t <= '0; end
                        else begin consec_fail <= consec_fail + 1'b1; state <= S_RESET; t <= '0; end
                    end
                end
                S_WAIT_RISE: begin
                    if (rst_rx_done_i)  begin state <= S_HOLD; t <= '0; end
                    else if (rd_to) begin
                        if (cap_hit) begin exhausted <= 1'b1; state <= S_SLOW; t <= '0; end
                        else begin consec_fail <= consec_fail + 1'b1; state <= S_RESET; t <= '0; end
                    end
                end
                S_HOLD: begin
                    if (hold_done) begin
                        helper_hold_o <= 1'b0;      // release -> helper re-arms and runs
                        state <= S_WAIT_CAL; t <= '0;
                    end
                end
                S_WAIT_CAL: begin
                    if (cal_done_i) begin state <= S_CHECK; t <= '0; end
                    else if (cal_to) begin
                        if (cap_hit) begin exhausted <= 1'b1; state <= S_SLOW; t <= '0; end
                        else begin consec_fail <= consec_fail + 1'b1; state <= S_RESET; t <= '0; end
                    end
                end
                S_CHECK: begin
                    if (fall) and_falls <= sat11(and_falls);
                    if (chk_stable) begin
                        // consec_fail is deliberately NOT cleared here: a lane that
                        // flaps slowly enough to pass this window must still be able
                        // to reach the cap through the GOOD-state trigger.  A fresh
                        // bring-up starts the GOOD-state counts clean; the CHECK after
                        // our own realignment keeps them (8).
                        if (~rl_post) begin bucket <= '0; lk <= '0; dk <= '0; end
                        rl_post <= 1'b0; t <= '0;
                        if (realign_en & ~rl_post) begin rl_outage <= 1'b0; state <= S_RL_PEND; end
                        else state <= S_GOOD;
                    end
                    else if (chk_to) begin
                        chk_fail <= sat8(chk_fail);
                        if (cap_hit) begin exhausted <= 1'b1; state <= S_SLOW; t <= '0; end
                        else begin consec_fail <= consec_fail + 1'b1; state <= S_RESET; t <= '0; end
                    end
                end
                S_SLOW: begin
                    if (fall) and_falls <= sat11(and_falls);
                    if (slow_to) begin state <= S_RESET; t <= '0; end
                end
                S_GOOD, S_RL_PEND: begin
                    // RL_PEND (8) is GOOD with a realignment pending: every rule below runs
                    // in both, and a loss or flap reset overrides the realignment
                    dk <= dk + 1'b1;
                    if (fall) and_falls <= sat11(and_falls);
                    if (state == S_GOOD && master_fall) begin
                        if (run_busy)        rl_n_ignored <= sat8(rl_n_ignored);   // a run's own disturbance
                        else if (realign_en) begin rl_outage <= 1'b1; state <= S_RL_PEND; end
                    end
                    if (state == S_RL_PEND) begin
                        if (~realign_en) state <= S_GOOD;
                        else if (chk_stable & all_up & cal_done_i & ~run_busy & ~flap_fire) begin
                            realign_o <= 1'b1;
                            if (rl_outage) rl_n_outage <= sat8(rl_n_outage);
                            else           rl_n_bring  <= sat8(rl_n_bring);
                            state <= S_REALIGN; t <= '0;
                        end
                    end
                    // leaky bucket of link-up falls, armed only; held at zero while
                    // disarmed so arming starts clean.  A fall and a leak in the same
                    // cycle cancel.
                    if (~flap_en) begin bucket <= '0; lk <= '0; end
                    else begin
                        lk <= lk + 1'b1;
                        if (fall & ~leak_tick & (bucket != 8'hFF))    bucket <= bucket + 1'b1;
                        else if (~fall & leak_tick & (bucket != '0))  bucket <= bucket - 1'b1;
                    end
                    if (flap_fire) begin
                        flap_trig <= sat8(flap_trig);
                        bucket <= '0;
                        if (cap_hit) begin exhausted <= 1'b1; state <= S_SLOW; t <= '0; end
                        else begin consec_fail <= consec_fail + 1'b1; state <= S_WAIT_PROOF; t <= '0; end
                    end
                    else begin
                        if (decay_tick & (consec_fail != '0)) consec_fail <= consec_fail - 1'b1;
                        if (all_up) t <= '0;                          // loss filter runs only while not all-up
                        else if (loss_to) begin
                            loss_trig <= sat8(loss_trig);
                            if (~master_up) begin
                                // partner outage: not our failure
                                state <= S_WAIT_PROOF; t <= '0;
                            end
                            else if (cap_hit) begin exhausted <= 1'b1; state <= S_SLOW; t <= '0; end
                            else begin consec_fail <= consec_fail + 1'b1; state <= S_WAIT_PROOF; t <= '0; end
                        end
                    end
                end
                S_REALIGN: begin
                    // (8) the run starts within a few cycles of the request: alignment-done falls
                    if (~cal_done_i) begin state <= S_RL_RUN; t <= '0; end
                    else if (rd_to) begin
                        // the request started no run: counted; check the link and go on
                        if (rl_n_norun != 4'hF) rl_n_norun <= rl_n_norun + 4'd1;
                        rl_post <= 1'b1; state <= S_CHECK; t <= '0;
                    end
                end
                S_RL_RUN: begin
                    // (8) the run ends when alignment-done rises again
                    if (cal_done_i) begin rl_post <= 1'b1; state <= S_CHECK; t <= '0; end
                    else if (cal_to) begin
                        if (rl_n_runto != 2'h3) rl_n_runto <= rl_n_runto + 2'd1;
                        if (cap_hit) begin exhausted <= 1'b1; state <= S_SLOW; t <= '0; end
                        else begin consec_fail <= consec_fail + 1'b1; state <= S_RESET; t <= '0; end
                    end
                end
                default: begin state <= S_IDLE; t <= '0; end
            endcase
        end
    end

    assign status_o  = {chk_fail, en, all_up, master_up, exhausted, fallbacks, resets, state};
    assign status2_o = {flap_trig, loss_trig, consec_fail, and_falls};
    assign status3_o = {realign_en, run_busy, rl_n_runto, rl_n_norun, rl_n_ignored, rl_n_outage, rl_n_bring};
endmodule
