`timescale 1ns/1ps
// Scenarios for rifl_bringup_ctrl (v3) against a behavioural model of the wizard
// and the lanes.  Timing parameters are scaled down but keep the production
// ORDERING relations: STABLE < CHECK window, LEAK > LOSS filter, DECAY > LEAK,
// RETRY_CAP = 8 (production, so the 5-bit failure count is genuinely exercised).
//
// Model (one clocked process, one driver per signal): receive-reset-done is low
// while `wiz_hold` (the link reset) is set, rises 10 cycles after release, falls
// 5 cycles after a reset pulse and rises 100 later; the alignment helper's done
// rises 20 cycles after its release (or after reset-done rising while not held)
// unless `cal_stuck`, and is low while held or while reset-done is low; lanes
// become present 30 cycles after (partner transmitting & reset-done & cal-done);
// the master (lane 1) is up whenever present; a slave is up only after a LIVE
// calibration and while its lane_ok knob is set; a flapping lane is additionally
// low for flap_low cycles out of every flap_period cycles.  Resets are counted in
// the clocked process only; scenarios compare against a captured baseline.
//
// Known-equivalent mutants (documented so the residual gap is not mistaken for
// missing coverage): removing the flap_en term from flap_fire is equivalent because
// the bucket is held at zero while disarmed (X3 still passes); saturation of
// flap_trig/loss_trig at 255 and and_falls at 2047 is not reached by any scenario.
//
// Realignment after every reset (coreRev 40, rule 8 in the controller): every scenario
// above R1 runs with realign_en=0 and must behave exactly as before; the monitor fails
// the run if the controller requests a run while it is off.  R1..R9 run with it on.
// Alignment-run model: a request (the controller's, or the bench's own ext_req
// standing in for software or the receive check) reaches the helper 8 cycles later;
// the helper accepts it only when idle (not held, reset-done high, alignment-done
// high, no run going), drops alignment-done (so the lanes drop with it) and raises it
// again RL_LEN cycles later; rl_ignore = the helper ignores starts, rl_stuck = a run
// that never ends.
module tb_bringup_ctrl;
    localparam int HOLD=6, CHECK=9, STABLE=5, PROOF=12, RDTO=10, CALTO=10, LOSS=9, SLOW=12,
                   FLAPN=4, LEAK=11, DECAY=13, CAP=8, ALH=6, RL_LEN=40;
    logic clk=0; always #5 clk=~clk;
    logic rst=1, en=0, flap_en=1;
    logic realign_en=0, ext_req=0, rl_o; logic [31:0] st3;
    logic rst_rx_done=0, cal_done=0; logic [3:0] up=0;
    logic dp_reset, hold; logic [31:0] st, st2;
    rifl_bringup_ctrl #(.N_LANE(4),.MASTER_IDX(1),.HOLD_LOG2(HOLD),.CHECK_LOG2(CHECK),.STABLE_LOG2(STABLE),
        .PROOF_TO_LOG2(PROOF),.RSTDONE_TO_LOG2(RDTO),.CAL_TO_LOG2(CALTO),.LOSS_LOG2(LOSS),.SLOW_LOG2(SLOW),
        .FLAP_N(FLAPN),.FLAP_LEAK_LOG2(LEAK),.DECAY_LOG2(DECAY),.RETRY_CAP(CAP),.ALIGN_HOLD_LOG2(ALH)) dut (
        .clk(clk),.rst(rst),.en(en),.flap_en(flap_en),.realign_en(realign_en),.ext_req_i(ext_req),
        .rst_rx_done_i(rst_rx_done),.cal_done_i(cal_done),.up_i(up),
        .rx_dp_reset_o(dp_reset),.helper_hold_o(hold),.realign_o(rl_o),.status_o(st),.status2_o(st2),.status3_o(st3));
    wire [3:0] state = st[3:0]; wire [7:0] resets = st[11:4]; wire [7:0] fallbacks = st[19:12];
    wire exhausted = st[20]; wire [7:0] chk_fail = st[31:24];
    wire [10:0] and_falls = st2[10:0]; wire [4:0] consec_fail = st2[15:11]; wire [7:0] loss_trig = st2[23:16]; wire [7:0] flap_trig = st2[31:24];
    wire [7:0] rl_bring = st3[7:0], rl_outage = st3[15:8], rl_ignored = st3[23:16];
    wire [3:0] rl_norun = st3[27:24]; wire [1:0] rl_runto = st3[29:28]; wire run_busy_st = st3[30];
    localparam logic [3:0] ST_IDLE=0, ST_WAIT_PROOF=1, ST_RESET=2, ST_HOLD=5, ST_CHECK=7, ST_GOOD=8, ST_SLOW=9,
                           ST_RL_PEND=10, ST_REALIGN=11, ST_RL_RUN=12;

    // ---- second, quiescent instance (S14: a controller whose lanes never fall) ----
    logic rstB=1, wizB_hold=1; logic rdB=0, cdB=0; logic [3:0] upB=4'h0;
    logic dpB, holdB; logic [31:0] stB, st2B;
    rifl_bringup_ctrl #(.N_LANE(4),.MASTER_IDX(1),.HOLD_LOG2(HOLD),.CHECK_LOG2(CHECK),.STABLE_LOG2(STABLE),
        .PROOF_TO_LOG2(PROOF),.RSTDONE_TO_LOG2(RDTO),.CAL_TO_LOG2(CALTO),.LOSS_LOG2(LOSS),.SLOW_LOG2(SLOW),
        .FLAP_N(FLAPN),.FLAP_LEAK_LOG2(LEAK),.DECAY_LOG2(DECAY),.RETRY_CAP(CAP),.ALIGN_HOLD_LOG2(ALH)) dutB (
        .clk(clk),.rst(rstB),.en(1'b1),.flap_en(1'b1),.realign_en(1'b0),.ext_req_i(1'b0),
        .rst_rx_done_i(rdB),.cal_done_i(cdB),.up_i(upB),
        .rx_dp_reset_o(dpB),.helper_hold_o(holdB),.realign_o(),.status_o(stB),.status2_o(st2B),.status3_o());
    int rdB_fall=0, rdB_rise=0, cdB_cnt=0, wizB_rel=0; logic holdB_d=0, rdB_d=0;
    always @(posedge clk) begin
        holdB_d <= holdB; rdB_d <= rdB;
        if (wizB_hold) begin rdB <= 0; wizB_rel <= 10; rdB_fall <= 0; rdB_rise <= 0; end
        else if (wizB_rel > 0) begin wizB_rel <= wizB_rel-1; if (wizB_rel==1) rdB <= 1; end
        else begin
            if (rdB_fall > 0) begin rdB_fall <= rdB_fall-1; if (rdB_fall==1) begin rdB <= 0; rdB_rise <= 100; end end
            if (rdB_rise > 0) begin rdB_rise <= rdB_rise-1; if (rdB_rise==1) rdB <= 1; end
            if (dpB) rdB_fall <= 5;
        end
        if (holdB | ~rdB) begin cdB <= 0; cdB_cnt <= 0; end
        else if ((holdB_d & ~holdB) | (rdB & ~rdB_d)) cdB_cnt <= 20;
        else if (cdB_cnt > 0) begin cdB_cnt <= cdB_cnt-1; if (cdB_cnt==1) cdB <= 1; end
        upB <= (rdB & cdB) ? 4'hF : 4'h0;
    end

    // ---- environment model for the DUT ----
    logic partner_tx = 0;                 // partner transmitting
    logic wiz_hold = 1;                   // link reset: holds reset-done low; release -> rises 10 cycles later
    logic cal_stuck = 0;                  // calibration never completes
    logic [3:0] lane_ok = 4'hF;           // slave lanes come up after a live cal?
    int flap_period [4] = '{0,0,0,0};     // 0 = not flapping
    int flap_low    [4] = '{0,0,0,0};
    logic live_cal = 0;
    int pulses = 0;                       // written ONLY here
    int rd_fall = 0, rd_rise = 0, cal_cnt = 0, up_cnt = 0, wiz_rel = 0;
    logic held_d = 0, rd_d = 0, present = 0;
    int fcnt [4] = '{0,0,0,0}; logic [3:0] flow = 0;
    logic rl_ignore = 0, rl_stuck = 0, in_run = 0; logic [7:0] req_dly = 0;
    int runs = 0;                         // alignment runs started by a request, written ONLY here
    wire run_start = req_dly[7];
    always @(posedge clk) begin
        if (dp_reset) pulses <= pulses + 1;
        held_d <= hold; rd_d <= rst_rx_done;
        req_dly <= {req_dly[6:0], rl_o | ext_req};
        // wizard
        if (wiz_hold) begin rst_rx_done <= 0; wiz_rel <= 10; rd_fall <= 0; rd_rise <= 0; end
        else if (wiz_rel > 0) begin wiz_rel <= wiz_rel-1; if (wiz_rel==1) rst_rx_done <= 1; end
        else begin
            if (rd_fall > 0) begin rd_fall <= rd_fall-1; if (rd_fall==1) begin rst_rx_done <= 0; rd_rise <= 100; end end
            if (rd_rise > 0) begin rd_rise <= rd_rise-1; if (rd_rise==1) rst_rx_done <= 1; end
            if (dp_reset) rd_fall <= 5;
        end
        // helper
        if (hold | ~rst_rx_done) begin cal_done <= 0; cal_cnt <= 0; in_run <= 0; end
        else if ((held_d & ~hold) | (rst_rx_done & ~rd_d)) cal_cnt <= 20;
        else if (run_start & cal_done & (cal_cnt == 0) & ~rl_ignore) begin cal_done <= 0; cal_cnt <= RL_LEN; in_run <= 1; runs <= runs + 1; end
        else if (cal_cnt > 0) begin
            cal_cnt <= cal_cnt-1;
            if (cal_cnt==1 && !cal_stuck && !(in_run && rl_stuck)) begin cal_done <= 1; live_cal <= partner_tx; in_run <= 0; end
        end
        // lanes present 30 cycles after signal & reset-done & cal-done
        if (~(partner_tx & rst_rx_done & cal_done)) begin present <= 0; up_cnt <= 0; end
        else if (up_cnt < 30) begin up_cnt <= up_cnt+1; if (up_cnt==29) present <= 1; end
        // flapping + up flags
        for (int k = 0; k < 4; k++) begin
            if (flap_period[k] == 0) begin fcnt[k] <= 0; flow[k] <= 0; end
            else begin fcnt[k] <= (fcnt[k]+1 >= flap_period[k]) ? 0 : fcnt[k]+1; flow[k] <= (fcnt[k] < flap_low[k]); end
            up[k] <= present & ((k == 1) ? 1'b1 : (live_cal & lane_ok[k])) & ~flow[k];
        end
    end

`ifdef EQUIV_V39
    // ---- lockstep comparison with the coreRev 39 controller, from the start until realign_en is first
    // set: same inputs, every output compared every cycle.  Compile the coreRev 39 controller (last changed
    // in commit e97ff83 of github.com/patrickh567/RIFL, which is fec87c4 in the bring-up repository, where
    // the core lives under common/RIFL) renamed:
    //   git show e97ff83:ip_repo/rtl/utils/rifl_bringup_ctrl.sv |
    //     sed 's/^module rifl_bringup_ctrl /module rifl_bringup_ctrl_v39 /' > rifl_bringup_ctrl_v39.sv
    //   xvlog -sv -d EQUIV_V39 rifl_bringup_ctrl_v39.sv <controller> tb_bringup_ctrl.sv ----
    logic dp_v39, hold_v39; logic [31:0] st_v39, st2_v39;
    rifl_bringup_ctrl_v39 #(.N_LANE(4),.MASTER_IDX(1),.HOLD_LOG2(HOLD),.CHECK_LOG2(CHECK),.STABLE_LOG2(STABLE),
        .PROOF_TO_LOG2(PROOF),.RSTDONE_TO_LOG2(RDTO),.CAL_TO_LOG2(CALTO),.LOSS_LOG2(LOSS),.SLOW_LOG2(SLOW),
        .FLAP_N(FLAPN),.FLAP_LEAK_LOG2(LEAK),.DECAY_LOG2(DECAY),.RETRY_CAP(CAP)) dut_v39 (
        .clk(clk),.rst(rst),.en(en),.flap_en(flap_en),.rst_rx_done_i(rst_rx_done),.cal_done_i(cal_done),.up_i(up),
        .rx_dp_reset_o(dp_v39),.helper_hold_o(hold_v39),.status_o(st_v39),.status2_o(st2_v39));
    logic eq_on = 1; int eq_cycles = 0;
    always @(posedge clk) begin
        if (realign_en && eq_on) begin eq_on <= 0; $display("EQUIV PASS: identical to coreRev 39 for %0d cycles with realign_en=0", eq_cycles); end
        else if (eq_on) begin
            eq_cycles <= eq_cycles + 1;
            if ({dp_v39, hold_v39, st_v39, st2_v39} !== {dp_reset, hold, st, st2}) begin
                $display("FAIL EQUIV at cycle %0d: coreRev 39 dp=%b hold=%b st=%h st2=%h, now dp=%b hold=%b st=%h st2=%h",
                         eq_cycles, dp_v39, hold_v39, st_v39, st2_v39, dp_reset, hold, st, st2);
                $finish;
            end
        end
    end
`endif

    // ---- realignment monitor (coreRev 40): requests only while on, with the helper released,
    // alignment-done high and no other run in progress; after a request, GOOD only once the run is
    // over and every lane has been up for the stability window ----
    int rl_pulses = 0, upcnt = 0; logic rl_inflight = 0, vclr = 0; logic [15:0] visited = 0;
    always @(posedge clk) begin
        upcnt <= (&up) ? upcnt + 1 : 0;
        if (vclr) visited <= 0; else visited[state] <= 1'b1;
        if (rl_o) begin
            rl_pulses <= rl_pulses + 1; rl_inflight <= 1;
            if (!realign_en) begin $display("FAIL monitor: realignment requested while realign_en=0"); $finish; end
            if (hold)        begin $display("FAIL monitor: realignment requested while the helper is held"); $finish; end
            if (!cal_done)   begin $display("FAIL monitor: realignment requested while alignment-done is low"); $finish; end
            if (run_busy_st) begin $display("FAIL monitor: realignment requested while another run is in progress"); $finish; end
        end
        else if (rl_inflight && state == ST_GOOD) begin
            rl_inflight <= 0;
            if (in_run || !cal_done || upcnt < (1<<STABLE)) begin
                $display("FAIL monitor: GOOD after a realignment request with the run going=%0d, done=%0d, %0d cycles all-up", in_run, cal_done, upcnt);
                $finish;
            end
        end
    end

    task automatic wait_state(input logic [3:0] s, input int maxcyc, input string who);
        int n; n = 0;
        while (state !== s && n < maxcyc) begin @(posedge clk); n++; end
        if (state !== s) begin $display("FAIL %s: state %0d not reached (at %0d) within %0d cycles", who, s, state, maxcyc); $finish; end
    endtask
    task automatic wait_cf0(input int maxcyc, input string who);      // wait for the failure count to decay to zero
        int n; n = 0;
        while (consec_fail !== 0 && n < maxcyc) begin @(posedge clk); n++; end
        if (consec_fail !== 0) begin $display("FAIL %s: consec_fail=%0d did not decay within %0d cycles", who, consec_fail, maxcyc); $finish; end
    endtask
    task automatic expect_eq(input int got, input int exp, input string what);
        if (got !== exp) begin $display("FAIL %s: got %0d expected %0d", what, got, exp); $finish; end
    endtask
    task automatic heal_on_next_cal(input int lane);       // clear the flap when the recalibration completes
        @(posedge cal_done); #1 flap_period[lane] = 0; flap_low[lane] = 0;
    endtask
    task automatic short_drop(input int cycles);          // whole-link drop shorter than the loss filter
        #1 partner_tx = 0; repeat(cycles) @(posedge clk); #1 partner_tx = 1;
    endtask
    task automatic link_reset(input logic tx);            // link reset; wizard's first sequence completes 10 cycles after release
        #1 rst = 1; wiz_hold = 1; partner_tx = tx; cal_stuck = 0; lane_ok = 4'hF;
        for (int k = 0; k < 4; k++) begin flap_period[k] = 0; flap_low[k] = 0; end
        repeat(5) @(posedge clk); #1 rst = 0; wiz_hold = 0;
        // every counter and flag must be clear after the link reset
        expect_eq(resets, 0, "post-reset resets"); expect_eq(fallbacks, 0, "post-reset fallbacks");
        expect_eq(chk_fail, 0, "post-reset chk_fail"); expect_eq(exhausted, 0, "post-reset exhausted");
        expect_eq(flap_trig, 0, "post-reset flap_trig"); expect_eq(loss_trig, 0, "post-reset loss_trig");
        expect_eq(and_falls, 0, "post-reset and_falls"); expect_eq(consec_fail, 0, "post-reset consec_fail");
        expect_eq(st3[30:0], 0, "post-reset realignment counters and run-in-progress");
    endtask
    task automatic assert_no_pulse_for(input int cycles, input string who);
        int p; p = pulses; repeat(cycles) @(posedge clk);
        if (pulses != p) begin $display("FAIL %s: unexpected reset pulse", who); $finish; end
    endtask

    int p0, f0, n, k0, rn0, b0, o0, i0;
    initial begin
        repeat(5) @(posedge clk); #1 rst=0; wiz_hold=0; rstB=0; wizB_hold=0; en=1;
        // ---------- 1: partner already transmitting ----------
        #1 partner_tx=1;
        wait_state(ST_GOOD, 4000, "1");
        expect_eq(pulses, 1, "1 resets"); expect_eq(consec_fail, 0, "1 consec_fail");
        $display("PHASE1 PASS: live partner -> one reset -> GOOD");
        // ---------- 4: partner bounce longer than the loss filter (master down: not our failure) ----------
        p0 = pulses;
        #1 partner_tx=0; repeat(700) @(posedge clk);                    // > loss filter (512)
        expect_eq(state, ST_WAIT_PROOF, "4 state after loss");
        #1 partner_tx=1;
        wait_state(ST_GOOD, 4000, "4");
        expect_eq(pulses, p0+1, "4 resets"); expect_eq(loss_trig, 1, "4 loss_trig"); expect_eq(flap_trig, 0, "4 flap_trig");
        expect_eq(consec_fail, 0, "4 consec_fail (partner outage does not count)");
        repeat(2) begin #1 partner_tx=0; repeat(700) @(posedge clk); #1 partner_tx=1; wait_state(ST_GOOD, 4000, "4b"); end
        expect_eq(consec_fail, 0, "4b consec_fail after 3 partner bounces"); expect_eq(exhausted, 0, "4b exhausted");
        $display("PHASE4 PASS: partner bounces -> loss trigger -> reset -> GOOD, no escalation");
        // ---------- 5: short drop (one fall) ----------
        p0 = pulses; f0 = and_falls;
        short_drop(100); repeat(200) @(posedge clk);
        expect_eq(state, ST_GOOD, "5 state"); expect_eq(pulses, p0, "5 resets"); expect_eq(flap_trig, 0, "5 flap_trig");
        expect_eq(and_falls, f0+1, "5 and_falls");
        $display("PHASE5 PASS: short drop ignored");
        // ---------- S11: isolated falls spaced beyond the leak ----------
        p0 = pulses;
        repeat(6) begin short_drop(10); repeat((1<<LEAK)+60) @(posedge clk); end   // 6 falls, > leak period apart
        expect_eq(state, ST_GOOD, "S11 state"); expect_eq(pulses, p0, "S11 resets"); expect_eq(flap_trig, 0, "S11 flap_trig");
        $display("PHASE S11 PASS: 6 isolated falls, no trigger");
        // ---------- X1: threshold pinned at FLAP_N, first leak one full period after GOOD entry ----------
        // fresh GOOD entry (bucket, leak divider cleared) via a partner bounce
        #1 partner_tx=0; repeat(700) @(posedge clk); #1 partner_tx=1; wait_state(ST_GOOD, 4000, "X1 entry");
        p0 = pulses; f0 = flap_trig; k0 = consec_fail;
        repeat(FLAPN-1) begin short_drop(10); repeat(90) @(posedge clk); end     // FLAP_N-1 falls early in the leak period
        expect_eq(flap_trig, f0, "X1 no trigger at FLAP_N-1"); expect_eq(state, ST_GOOD, "X1 state");
        repeat((1<<LEAK) - 100*(FLAPN-1) - 150) @(posedge clk);                  // just before the first leak
        expect_eq(flap_trig, f0, "X1 still no trigger"); expect_eq(pulses, p0, "X1 no reset");
        short_drop(10);                                                            // the FLAP_N-th fall
        wait_state(ST_RESET, 200, "X1 trigger at FLAP_N");
        expect_eq(flap_trig, f0+1, "X1 flap_trig");
        wait_state(ST_GOOD, 4000, "X1 recover"); expect_eq(consec_fail, k0+1, "X1 consec_fail");
        $display("PHASE X1 PASS: trigger exactly at FLAP_N falls inside one leak period");
        // ---------- X2: bucket restarts from zero on GOOD entry after a loss ----------
        p0 = pulses; f0 = flap_trig;
        repeat(FLAPN-2) begin short_drop(10); repeat(90) @(posedge clk); end     // bucket FLAP_N-2
        #1 partner_tx=0; repeat(700) @(posedge clk); #1 partner_tx=1;              // loss (all lanes) -> reset -> GOOD
        wait_state(ST_GOOD, 4000, "X2 entry");
        short_drop(10); repeat(300) @(posedge clk);                                // one fall must not trigger
        expect_eq(flap_trig, f0, "X2 no trigger: bucket was cleared on GOOD entry"); expect_eq(state, ST_GOOD, "X2 state");
        $display("PHASE X2 PASS: bucket cleared on GOOD entry");
        wait_cf0(3*(1<<DECAY)+100, "decay after X2");
        // ---------- S8: medium flapper (gaps > stability window) healed by the recalibration, two lanes ----------
        p0 = pulses; f0 = flap_trig;
        #1 flap_period[2] = 100; flap_low[2] = 4;
        wait_state(ST_RESET, 2000, "S8a trigger");
        heal_on_next_cal(2);
        wait_state(ST_GOOD, 4000, "S8a");
        expect_eq(pulses, p0+1, "S8a resets"); expect_eq(flap_trig, f0+1, "S8a flap_trig"); expect_eq(exhausted, 0, "S8a exhausted");
        #1 flap_period[0] = 100; flap_low[0] = 4;
        wait_state(ST_RESET, 2000, "S8b trigger");
        heal_on_next_cal(0);
        wait_state(ST_GOOD, 4000, "S8b");
        expect_eq(pulses, p0+2, "S8b resets"); expect_eq(flap_trig, f0+2, "S8b flap_trig"); expect_eq(consec_fail, 2, "S8b consec_fail");
        $display("PHASE S8 PASS: two healed flap triggers");
        // ---------- X4: helper hold released when disabled mid-sequence ----------
        #1 en=0; repeat(20) @(posedge clk); expect_eq(state, ST_IDLE, "X4 idle");
        #1 en=1;                                                                   // re-arm: proof reset follows
        wait_state(ST_HOLD, 2000, "X4 hold"); expect_eq(hold, 1, "X4 hold asserted");
        #1 en=0; repeat(30) @(posedge clk); expect_eq(hold, 0, "X4 hold released on disable");
        #1 en=1; wait_state(ST_GOOD, 4000, "X4 recover");
        $display("PHASE X4 PASS: helper hold released on disable");
        // ---------- S15: enable toggle clears the retry budget and the sticky flag ----------
        #1 flap_period[3] = 100; flap_low[3] = 4;
        wait_state(ST_RESET, 2000, "S15 trigger"); heal_on_next_cal(3); wait_state(ST_GOOD, 4000, "S15 good");
        if (consec_fail == 0) begin $display("FAIL S15 setup: consec_fail is 0"); $finish; end
        #1 en=0; repeat(20) @(posedge clk); #1 en=1;
        expect_eq(consec_fail, 0, "S15 consec_fail cleared by disable"); expect_eq(exhausted, 0, "S15 exhausted");
        wait_state(ST_GOOD, 4000, "S15 recover");
        $display("PHASE S15 PASS: enable toggle cleared the retry budget");
        // ---------- X3: disarmed trigger counts but never fires; arming starts clean ----------
        p0 = pulses; f0 = flap_trig; k0 = and_falls;
        #1 flap_en=0; flap_period[2] = 100; flap_low[2] = 4;
        repeat(6*(1<<LEAK)) @(posedge clk);
        expect_eq(pulses, p0, "X3 no reset while disarmed"); expect_eq(flap_trig, f0, "X3 no trigger while disarmed");
        expect_eq(state, ST_GOOD, "X3 state"); if (and_falls <= k0+50) begin $display("FAIL X3 and_falls not counting: %0d", and_falls); $finish; end
        #1 flap_en=1;
        assert_no_pulse_for(250, "X3 arming must not fire on a stale bucket");   // FLAP_N falls take ~400 cycles
        wait_state(ST_RESET, 2000, "X3 trigger after arming");
        heal_on_next_cal(2); wait_state(ST_GOOD, 4000, "X3 recover");
        $display("PHASE X3 PASS: disarmed = observe only; arming starts from an empty bucket");
        // ---------- X8: the flap trigger obeys the proof discipline ----------
        wait_cf0(3*(1<<DECAY)+100, "decay before X8");
        p0 = pulses; f0 = fallbacks;
        repeat(FLAPN-1) begin short_drop(10); repeat(90) @(posedge clk); end
        #1 partner_tx=0;                                                           // FLAP_N-th fall = the partner going dark
        wait_state(ST_WAIT_PROOF, 200, "X8 wait_proof");
        assert_no_pulse_for(3000, "X8 no reset without proof");
        wait_state(ST_RESET, 2*(1<<PROOF), "X8 fallback reset"); expect_eq(fallbacks, f0+1, "X8 fallbacks");
        #1 partner_tx=1; wait_state(ST_GOOD, 8000, "X8 recover");
        $display("PHASE X8 PASS: flap trigger waited for proof, then the fallback");
        // ---------- S9: never-healing medium flapper -> cap, SLOW, bounded cadence; X6: budget survives SLOW->GOOD ----------
        wait_cf0(3*(1<<DECAY)+100, "decay before S9");
        p0 = pulses; f0 = flap_trig;
        #1 flap_period[3] = 100; flap_low[3] = 4;
        wait_state(ST_SLOW, 40000, "S9 slow");
        expect_eq(exhausted, 1, "S9 exhausted"); expect_eq(consec_fail, CAP-1, "S9 consec_fail at cap");
        expect_eq(pulses, p0+(CAP-1), "S9 resets before the cap"); expect_eq(flap_trig, f0+CAP, "S9 flap triggers");
        p0 = pulses; repeat(3*(1<<SLOW)) @(posedge clk);
        if (pulses - p0 > 4 || pulses - p0 < 2) begin $display("FAIL S9 cadence: %0d resets in 3 slow periods", pulses-p0); $finish; end
        $display("PHASE S9 PASS: cap -> SLOW, bounded cadence (%0d resets in 3 slow periods)", pulses-p0);
        // X6: heal in SLOW: promoted by exactly one cadence reset through CHECK, budget kept at the cap
        wait_state(ST_SLOW, 3*(1<<SLOW), "X6 in slow");
        #1 flap_period[3] = 0; flap_low[3] = 0;
        p0 = pulses;
        wait_state(ST_GOOD, 2*(1<<SLOW), "X6 heal");
        expect_eq(pulses, p0+1, "X6 exactly one cadence reset to leave SLOW");
        expect_eq(exhausted, 1, "X6 exhausted sticky"); expect_eq(consec_fail, CAP-1, "X6 budget survived the promotion");
        p0 = pulses;
        f0 = flap_trig;
        #1 flap_period[3] = 100; flap_low[3] = 4;                                  // the very first trigger hits the cap
        wait_state(ST_SLOW, 4000, "X6 re-slow"); expect_eq(pulses, p0, "X6 no reset before SLOW"); expect_eq(flap_trig, f0+1, "X6 one trigger");
        $display("PHASE X6 PASS: budget survives SLOW->GOOD; stable exit taken");
        // X5: exhausted sticky through CHECK->GOOD (heal during the slow-cadence reset)
        wait_state(ST_RESET, 2*(1<<SLOW), "X5 slow reset"); heal_on_next_cal(3);
        wait_state(ST_CHECK, 2000, "X5 check"); wait_state(ST_GOOD, 4000, "X5 good");
        expect_eq(exhausted, 1, "X5 exhausted sticky through CHECK->GOOD");
        $display("PHASE X5 PASS: exhausted sticky through CHECK->GOOD");
        // decay restores the budget: CAP-1 ticks
        wait_cf0((CAP+1)*(1<<DECAY), "decay after X5"); expect_eq(state, ST_GOOD, "decay state");
        $display("PHASE3 PASS: retry budget decayed to zero in GOOD");
        // ---------- S17: slow oscillating lane (down > loss filter, up > stability) escalates ----------
        p0 = pulses;
        #1 flap_period[0] = 1400; flap_low[0] = 700;                               // master stays up: counts as our failure
        wait_state(ST_SLOW, 40000, "S17 slow"); expect_eq(exhausted, 1, "S17 exhausted");
        if (loss_trig < CAP) begin $display("FAIL S17: loss_trig=%0d", loss_trig); $finish; end
        p0 = pulses; repeat(3*(1<<SLOW)) @(posedge clk);
        if (pulses - p0 > 4) begin $display("FAIL S17 cadence: %0d resets in 3 slow periods", pulses-p0); $finish; end
        #1 flap_period[0] = 0; flap_low[0] = 0;
        wait_state(ST_GOOD, 3*(1<<SLOW), "S17 heal");
        $display("PHASE S17 PASS: slow oscillation escalates to the slow cadence");
        // ---------- S12: fast flapper from a link reset (gaps < stability window) ----------
        link_reset(1);
        #1 flap_period[0] = 20; flap_low[0] = 2;
        wait_state(ST_SLOW, 8*((1<<CHECK)+400)+4000, "S12 slow");
        expect_eq(chk_fail, CAP, "S12 CHECK time-outs"); expect_eq(flap_trig, 0, "S12 flap_trig (never reached GOOD)");
        if (and_falls < 20) begin $display("FAIL S12 and_falls: got %0d", and_falls); $finish; end
        $display("PHASE S12 PASS: fast flapper never passes CHECK, times out to the cap");
        // ---------- S16: dead slave lane after a live calibration ----------
        link_reset(1); #1 lane_ok[2] = 0;
        wait_state(ST_SLOW, 8*((1<<CHECK)+400)+4000, "S16 slow"); expect_eq(chk_fail, CAP, "S16 CHECK time-outs");
        #1 lane_ok[2] = 1;
        wait_state(ST_GOOD, 3*(1<<SLOW), "S16 heal");
        $display("PHASE S16 PASS: dead slave lane -> cap; recovers on the slow-cadence reset");
        // ---------- S18: calibration never completes ----------
        link_reset(1); #1 cal_stuck = 1;
        wait_state(ST_SLOW, 8*((1<<CALTO)+(1<<HOLD)+400)+4000, "S18 slow"); expect_eq(exhausted, 1, "S18 exhausted");
        #1 cal_stuck = 0;
        wait_state(ST_GOOD, 3*(1<<SLOW), "S18 heal");
        $display("PHASE S18 PASS: stuck calibration escalates to the slow cadence");
        // ---------- 2: partner dark at link reset, then transmitting ----------
        link_reset(0);
        repeat(300) @(posedge clk); expect_eq(state, ST_WAIT_PROOF, "2 waiting while dark");
        #1 partner_tx=1;
        wait_state(ST_GOOD, 4000, "2"); expect_eq(resets, 1, "2 resets");
        $display("PHASE2 PASS: dark then live -> proof -> one reset -> GOOD");
        // ---------- 7: partner never transmits ----------
        link_reset(0);
        repeat(3*(1<<PROOF)) @(posedge clk);
        if (resets < 1 || fallbacks < 1) begin $display("FAIL 7: no fallback resets (resets=%0d fallbacks=%0d)", resets, fallbacks); $finish; end
        wait_state(ST_SLOW, 10*((1<<PROOF)+(1<<CHECK)), "7 slow");
        p0 = pulses; repeat(3*(1<<SLOW)) @(posedge clk);
        if (pulses - p0 < 2) begin $display("FAIL 7: stopped trying in SLOW (%0d resets)", pulses-p0); $finish; end
        #1 partner_tx=1;
        wait_state(ST_GOOD, 2*(1<<SLOW)+4000, "7 recover");
        $display("PHASE7 PASS: dark partner -> fallback resets, cap, slow cadence, no deadlock; partner returns -> GOOD");
        // ================= realignment after every reset (coreRev 40), realign_en=1 =================
        // ---------- R1: link reset, partner live: one realignment before GOOD ----------
        #1 realign_en = 1;
        link_reset(1);
        p0 = pulses; n = rl_pulses; rn0 = runs;
        #1 vclr = 1; @(posedge clk); #1 vclr = 0;
        wait_state(ST_GOOD, 6000, "R1");
        expect_eq(pulses, p0+1, "R1 one receive reset"); expect_eq(rl_pulses, n+1, "R1 one realignment request");
        expect_eq(runs, rn0+1, "R1 the helper ran once"); expect_eq(rl_bring, 1, "R1 bring-up realignments");
        expect_eq(rl_outage, 0, "R1 outage realignments"); expect_eq(and_falls, 0, "R1 and_falls (the run's own falls are not counted)");
        expect_eq(visited[ST_RL_PEND] & visited[ST_REALIGN] & visited[ST_RL_RUN], 1, "R1 passed through the realignment states");
        $display("PHASE R1 PASS: bring-up -> CHECK -> one realignment -> CHECK -> GOOD");
        // ---------- R2: partner outage shorter than the loss filter: one realignment, no receive reset ----------
        p0 = pulses; n = rl_pulses; f0 = and_falls; o0 = rl_outage; b0 = rl_bring; rn0 = runs;
        short_drop(100);
        expect_eq(state, ST_RL_PEND, "R2 pending while the partner is back but not yet stable");
        wait_state(ST_GOOD, 4000, "R2");
        expect_eq(pulses, p0, "R2 no receive reset"); expect_eq(rl_pulses, n+1, "R2 one request"); expect_eq(runs, rn0+1, "R2 one run");
        expect_eq(rl_outage, o0+1, "R2 outage realignments"); expect_eq(rl_bring, b0, "R2 bring-up realignments");
        expect_eq(and_falls, f0+1, "R2 and_falls (the outage's fall only)");
        $display("PHASE R2 PASS: short partner outage -> realignment -> GOOD, no receive reset");
        // ---------- R3: a run from software or the receive check: its master fall is ignored ----------
        n = rl_pulses; i0 = rl_ignored; f0 = and_falls; rn0 = runs;
        #1 vclr = 1; @(posedge clk); #1 vclr = 0;
        #1 ext_req = 1; @(posedge clk); #1 ext_req = 0;
        repeat(3) @(posedge clk); expect_eq(run_busy_st, 1, "R3 run in progress");
        repeat(400) @(posedge clk);
        expect_eq(state, ST_GOOD, "R3 state");
        expect_eq(visited[ST_RL_PEND] | visited[ST_REALIGN] | visited[ST_RL_RUN] | visited[ST_CHECK], 0, "R3 never left GOOD");
        expect_eq(rl_pulses, n, "R3 no request"); expect_eq(runs, rn0+1, "R3 the external run happened");
        expect_eq(rl_ignored, i0+1, "R3 ignored master falls"); expect_eq(and_falls, f0+1, "R3 and_falls (counted in GOOD, as before)");
        expect_eq(run_busy_st, 0, "R3 run no longer in progress");
        $display("PHASE R3 PASS: an external run's own disturbance is not taken for a reset");
        // ---------- R4: a request that starts no run ----------
        p0 = pulses; o0 = rl_outage; rn0 = runs;
        #1 rl_ignore = 1;
        short_drop(100);
        wait_state(ST_REALIGN, 2000, "R4 request");
        wait_state(ST_GOOD, 4000, "R4");
        #1 rl_ignore = 0;
        expect_eq(rl_norun, 1, "R4 requests with no run"); expect_eq(pulses, p0, "R4 no receive reset"); expect_eq(runs, rn0, "R4 no run");
        expect_eq(rl_outage, o0+1, "R4 outage realignments");
        $display("PHASE R4 PASS: a request that started no run is counted and the link goes on");
        // ---------- R5: a run that never ends is a failure: receive reset, then a realigned bring-up ----------
        // R2, R3 and R4 each left one fall in the flap count (an outage's realignment does not clear it, and
        // the bench's external run is not disarmed); let it leak to zero first, or the next outage is the
        // FLAP_N-th fall and the intermittent-loss reset comes before the realignment
        repeat(4*(1<<LEAK)) @(posedge clk);
        p0 = pulses; o0 = rl_outage; b0 = rl_bring; k0 = consec_fail;
        #1 rl_stuck = 1;
        short_drop(100);
        wait_state(ST_RL_RUN, 2000, "R5 run");
        wait_state(ST_RESET, 2000, "R5 time-out -> reset");
        #1 rl_stuck = 0;
        wait_state(ST_GOOD, 6000, "R5");
        expect_eq(rl_runto, 1, "R5 run time-outs"); expect_eq(consec_fail, k0+1, "R5 consec_fail");
        expect_eq(pulses, p0+1, "R5 one receive reset"); expect_eq(rl_outage, o0+1, "R5 outage realignments");
        expect_eq(rl_bring, b0+1, "R5 bring-up realignments");
        $display("PHASE R5 PASS: a run that never ends -> failure -> receive reset -> realigned bring-up");
        // ---------- R6: repeated outages still reach the intermittent-loss trigger ----------
        p0 = pulses; f0 = flap_trig; o0 = rl_outage; b0 = rl_bring;
        repeat(FLAPN-1) begin short_drop(10); wait_state(ST_GOOD, 2000, "R6 realigned"); repeat(20) @(posedge clk); end
        expect_eq(flap_trig, f0, "R6 no trigger at FLAP_N-1"); expect_eq(rl_outage, o0+FLAPN-1, "R6 outage realignments");
        short_drop(10);
        wait_state(ST_RESET, 2000, "R6 trigger at FLAP_N");
        expect_eq(flap_trig, f0+1, "R6 flap_trig");
        wait_state(ST_GOOD, 6000, "R6 recover");
        expect_eq(pulses, p0+1, "R6 one receive reset"); expect_eq(rl_bring, b0+1, "R6 bring-up realignment");
        $display("PHASE R6 PASS: the realignment after an outage does not clear the flap count");
        // ---------- R7: outage longer than the loss filter: the loss rule wins, then the bring-up realigns ----------
        p0 = pulses; o0 = rl_outage; b0 = rl_bring; f0 = loss_trig; k0 = consec_fail;
        #1 partner_tx=0; repeat(700) @(posedge clk);
        expect_eq(state, ST_WAIT_PROOF, "R7 loss rule fired in the pending state");
        #1 partner_tx=1;
        wait_state(ST_GOOD, 6000, "R7");
        expect_eq(loss_trig, f0+1, "R7 loss_trig"); expect_eq(consec_fail, k0, "R7 consec_fail (partner outage)");
        expect_eq(pulses, p0+1, "R7 one receive reset"); expect_eq(rl_outage, o0, "R7 no outage realignment");
        expect_eq(rl_bring, b0+1, "R7 bring-up realignment");
        $display("PHASE R7 PASS: long outage -> loss rule -> receive reset -> realigned bring-up");
        // ---------- R8: a run from software while the realignment is pending: the request waits for it ----------
        n = rl_pulses; o0 = rl_outage; rn0 = runs;
        short_drop(100);
        expect_eq(state, ST_RL_PEND, "R8 pending");
        #1 ext_req = 1; @(posedge clk); #1 ext_req = 0;
        wait_state(ST_GOOD, 4000, "R8");
        expect_eq(rl_pulses, n+1, "R8 one request"); expect_eq(runs, rn0+2, "R8 the external run and ours");
        expect_eq(rl_outage, o0+1, "R8 outage realignments");
        $display("PHASE R8 PASS: the pending realignment waited for the run in progress");
        // ---------- R9: switched off while pending: back to GOOD with no request ----------
        n = rl_pulses; o0 = rl_outage;
        short_drop(100);
        expect_eq(state, ST_RL_PEND, "R9 pending");
        #1 realign_en = 0; repeat(3) @(posedge clk);
        expect_eq(state, ST_GOOD, "R9 back to GOOD");
        repeat(300) @(posedge clk);
        expect_eq(state, ST_GOOD, "R9 stays in GOOD"); expect_eq(rl_pulses, n, "R9 no request"); expect_eq(rl_outage, o0, "R9 outage realignments");
        expect_eq(st3[31], 0, "R9 status shows off");
        #1 realign_en = 1; repeat(2) @(posedge clk); expect_eq(st3[31], 1, "R9 status shows on");
        #1 realign_en = 0;
        $display("PHASE R9 PASS: switching it off while pending returns to GOOD without a request");
        // ---------- 6: enable low ----------
        #1 en=0; p0 = pulses; repeat(2000) @(posedge clk);
        if (pulses != p0 || hold !== 0 || state !== ST_IDLE) begin $display("FAIL 6: not inert when disabled"); $finish; end
        $display("PHASE6 PASS: disabled -> inert");
        // ---------- S14: quiescent second instance (its lanes never fall) stayed in GOOD ----------
        expect_eq(stB[3:0], ST_GOOD, "S14 B state"); expect_eq(stB[11:4], 1, "S14 B resets"); expect_eq(st2B[31:16], 0, "S14 B triggers");
        $display("PHASE S14 PASS: quiescent instance stayed in GOOD with one reset");
        $display("=== DONE: ALL PASS"); $finish;
    end
    initial begin #80000000; $display("WATCHDOG"); $finish; end
endmodule
