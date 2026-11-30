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
// rifl_rx_qualify : receive check before user traffic (coreRev 39, 2026-10-20).
//
// Requirement (project owner, 2026-10-20): after a reset, while the transmitters send only idle and
// pause frames, check the frames this link receives.  If any are bad, realign the receiver, and keep
// realigning until they are clean.  Only then let user data through.
//
// How user data is held back: while gate_open_o is low, every lane's transmitter is told that its
// receiver is not up, so it keeps sending pause frames.  The far end answers pause frames with idle
// frames and sends no user data, and this end sends none either.  The check therefore holds off the
// partner's data as well as this end's, with nothing changed at the partner.
//
// What counts as a bad frame is decided per lane in the frame checker (vcode_val.sv, qual_bad).  Each
// bad frame arrives here as a level at least 16 recovered-clock cycles long, already synchronised.
//
// Sequence, per link (the four lanes together, because one realignment covers all four):
//   DOWN   : gate closed.  Wait until every lane is up, the alignment helper reports done, and the
//            bring-up controller (when enabled) has finished its own bring-up (hold_i low).  The
//            controller's check needs every lane up continuously for 10.5 ms; a realignment inside
//            that check could make it time out and reset the receive side, so this check never
//            runs until the controller is done, and an exhausted controller keeps the gate closed.
//   SETTLE : both must hold for 2^SETTLE_LOG2 clocks; then the bad-frame record is cleared and the
//            window starts.  Anything dropping returns to DOWN and counts as a restart.
//   WATCH  : the window, 2^win_log2 clocks.  A bad frame on any lane ends it: the lanes are recorded
//            and one realignment is requested.  A lane dropping with no bad frame returns to DOWN and
//            counts as a restart.  A window with no bad frame opens the gate.
//   ALIGN  : one realignment request (the same alignment run the software request starts), then a
//            fixed 2^HOLDOFF_LOG2 clocks, longer than a run, before DOWN.  Requests are therefore at
//            least that far apart, and the run's own disturbance is never judged.
//   OPEN   : gate open, normal operation.  If any lane's up flag drops, the gate closes and the
//            sequence starts again from DOWN, so the check also runs when the far end has reset.
// There is no attempt limit: a link that keeps producing bad frames keeps being realigned and stays
// gated; the realignment count in the status word shows it.
// en = 0: gate open, no requests, state reads OFF; the counters keep their values.
//
// Timings at 100 MHz with the defaults: settle 164 us, hold-off 10.5 ms.  The window comes from the
// caller (the project harness defaults it to 2^24 clocks, 168 ms).
// Everything runs on the free-running management clock; the caller synchronises every input.
// =============================================================================
module rifl_rx_qualify #(
    parameter int N_LANE       = 4,
    parameter int SETTLE_LOG2  = 14,
    parameter int HOLDOFF_LOG2 = 20,
    parameter int MIN_WIN_LOG2 = 12    // shortest window accepted; smaller win_log2 values read as this
)(
    input  logic              clk,
    input  logic              rst,          // core reset, management clock domain
    input  logic              en,           // level; 0 = no gating and no requests
    input  logic [4:0]        win_log2,     // level; the window is 2^win_log2 clocks
    input  logic [N_LANE-1:0] up_i,         // per-lane up flags (synchronised)
    input  logic              cal_done_i,   // alignment helper done (synchronised)
    input  logic              hold_i,       // 1 = the bring-up controller is enabled and not yet done
    input  logic [N_LANE-1:0] bad_i,        // per-lane bad-frame levels (synchronised)
    output logic              realign_o,    // realignment request level, high 7 clocks per request
    output logic              gate_open_o,  // 1 = user data may flow
    output logic              aligning_o,   // 1 from a request until its hold-off has expired
    output logic [31:0]       status_o      // {gate open, state[2:0], lanes with bad frames in the last
                                            //  failed window[3:0], realignments[7:0], restarts[7:0],
                                            //  gate openings[7:0]}; counters saturate
);
    typedef enum logic [2:0] {
        Q_DOWN = 3'd0, Q_SETTLE = 3'd1, Q_WATCH = 3'd2, Q_ALIGN = 3'd3, Q_OPEN = 3'd4, Q_OFF = 3'd7
    } state_t;
    state_t state = Q_OFF;

    logic [31:0]       t = '0;                       // per-state timer
    logic [N_LANE-1:0] seen = '0;                    // lanes with a bad frame in this window
    logic [3:0]        bad_lanes = '0;               // lanes recorded when the last failed window ended
    logic [7:0]        n_realign = '0, n_restart = '0, n_open = '0;
    logic [2:0]        req_t = '0;                   // request level timer
    logic              gate = 1'b0;

    wire              ready    = (&up_i) & cal_done_i & ~hold_i;
    wire [4:0]        wl       = (win_log2 < 5'(MIN_WIN_LOG2)) ? 5'(MIN_WIN_LOG2) : win_log2;
    wire              win_done = t[wl];
    wire [N_LANE-1:0] seen_now = seen | bad_i;

    function automatic logic [7:0] sat8(input logic [7:0] v);
        sat8 = (v == 8'hFF) ? v : v + 8'd1;
    endfunction

    always_ff @(posedge clk) begin
        if (rst) begin
            state <= Q_OFF; t <= '0; seen <= '0; bad_lanes <= '0; gate <= 1'b0; req_t <= '0;
            n_realign <= '0; n_restart <= '0; n_open <= '0;
        end
        else if (~en) begin
            state <= Q_OFF; t <= '0; seen <= '0; gate <= 1'b1; req_t <= '0;
        end
        else begin
            t <= t + 1'b1;
            if (|req_t) req_t <= req_t - 1'b1;
            case (state)
                Q_OFF: begin
                    // just enabled (or out of reset): close the gate and start from DOWN
                    gate <= 1'b0; state <= Q_DOWN; t <= '0;
                end
                Q_DOWN: begin
                    gate <= 1'b0;
                    if (ready) begin state <= Q_SETTLE; t <= '0; end
                end
                Q_SETTLE: begin
                    if (~ready) begin
                        n_restart <= sat8(n_restart); state <= Q_DOWN; t <= '0;
                    end
                    else if (t[SETTLE_LOG2]) begin
                        seen <= '0; state <= Q_WATCH; t <= '0;
                    end
                end
                Q_WATCH: begin
                    seen <= seen_now;
                    // a bad frame wins over a lane dropping in the same clock: a lane whose frames are
                    // bad enough to lose its alignment is exactly the case that needs the realignment
                    if (|seen_now) begin
                        bad_lanes <= 4'(seen_now);
                        n_realign <= sat8(n_realign);
                        req_t <= '1;
                        state <= Q_ALIGN; t <= '0;
                    end
                    else if (~ready) begin
                        n_restart <= sat8(n_restart); state <= Q_DOWN; t <= '0;
                    end
                    else if (win_done) begin
                        gate <= 1'b1; n_open <= sat8(n_open); state <= Q_OPEN; t <= '0;
                    end
                end
                Q_ALIGN: begin
                    if (t[HOLDOFF_LOG2]) begin state <= Q_DOWN; t <= '0; end
                end
                Q_OPEN: begin
                    if (~&up_i) begin gate <= 1'b0; state <= Q_DOWN; t <= '0; end
                end
                default: begin gate <= 1'b0; state <= Q_DOWN; t <= '0; end
            endcase
        end
    end

    assign realign_o   = |req_t;
    assign gate_open_o = gate;
    assign aligning_o  = (state == Q_ALIGN);
    assign status_o    = {gate, state, bad_lanes, n_realign, n_restart, n_open};
endmodule
