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
// rifl_cal_retrig : guaranteed-second-calibration trigger for the RX
// buffer-bypass phase alignment (the 9.1 cure, visibility-proven at coreRev 22).
//
// Measured facts this encodes (rev22 CAL sweep): the protective element on the
// healthy links is a SECOND calibration run landing after both ends of the
// loopback pair are fully transmitting; link 3 races the sequencing that
// produces it and loses ~40% of the time, and every dirty/stuck reset sits in
// that single-run population.  The CDR-lock indicator is high on every reset
// (good and bad draws alike) so it cannot be the trigger; TIME can: the
// accidental second runs land in the several-ms window and have a perfect
// record.  A bad draw currently has no exit until CORE_RESET (the RTL's 42 ms
// datapath-reset retry produces no re-calibration on silicon).
//
// Behavior (init_clk, free-running; fully inert when en=0):
//   1. Arm on the first calibration completion (or on a timeout if it never
//      completes -- the calibration-wedged case must not disarm the cure).
//   2. After DELAY (~10 ms), assert the helper's start_user input for
//      PULSE_LEN cycles -- the guaranteed second run.
//   3. After each pulse wait CHECK (~42 ms); if the link is good, stop; else
//      pulse again, up to MAX_ATTEMPTS total pulses, then give up (leave the
//      epoch to CORE_RESET as today).
//
// start_o is a PULSE_LEN-cycle level: the buffbypass helper samples its
// start_user input in the recovered-clock domain with no synchronizer, so the
// long level guarantees capture; the helper's round trip is far longer than
// the level, so one level = at most one run.  Re-arms on rst (each epoch).
// =============================================================================
module rifl_cal_retrig #(
    parameter int DELAY_LOG2   = 20,  // ~10.5 ms @100 MHz before the guaranteed run
    parameter int CHECK_LOG2   = 22,  // ~42 ms settle before each health check
    parameter int ARM_TO_LOG2  = 23,  // ~84 ms: arm anyway if first cal never completes
    parameter int MAX_ATTEMPTS = 6,   // total pulse budget per epoch
    parameter int PULSE_LEN    = 64
)(
    input  logic clk,
    input  logic rst,
    input  logic en,
    input  logic cal_done_i,    // bypass_rx_done, raw (foreign domain; synced here)
    input  logic link_good_i,   // rx good (init-domain level)
    output logic start_o = 1'b0
);
    (* ASYNC_REG = "TRUE" *) logic [2:0] done_sync = '0;
    logic done_d = 1'b0;
    always_ff @(posedge clk) begin
        done_sync <= {done_sync[1:0], cal_done_i};
        done_d    <= done_sync[2];
    end
    wire done_rise = done_sync[2] & ~done_d;

    localparam int CW = ARM_TO_LOG2 + 1;
    typedef enum logic [2:0] {ARM, DELAY, PULSE, CHECK, DONE} st_t;
    st_t st = ARM;
    logic [CW-1:0] cnt = '0;
    logic [$clog2(MAX_ATTEMPTS+1)-1:0] attempts = '0;

    always_ff @(posedge clk) begin
        if (rst || !en) begin
            st       <= ARM;
            cnt      <= '0;
            attempts <= '0;
            start_o  <= 1'b0;
        end
        else begin
            cnt <= cnt + 1'b1;
            case (st)
                ARM: begin
                    start_o <= 1'b0;
                    if (done_rise || cnt[ARM_TO_LOG2]) begin
                        st  <= DELAY;
                        cnt <= '0;
                    end
                end
                DELAY: if (cnt[DELAY_LOG2]) begin
                    st  <= PULSE;
                    cnt <= '0;
                end
                PULSE: begin
                    start_o <= 1'b1;
                    if (cnt == PULSE_LEN-1) begin
                        start_o  <= 1'b0;
                        attempts <= attempts + 1'b1;
                        st       <= CHECK;
                        cnt      <= '0;
                    end
                end
                CHECK: if (cnt[CHECK_LOG2]) begin
                    cnt <= '0;
                    if (link_good_i)
                        st <= DONE;
                    else if (attempts >= MAX_ATTEMPTS)
                        st <= DONE;
                    else
                        st <= PULSE;
                end
                DONE: start_o <= 1'b0;
            endcase
        end
    end
endmodule
