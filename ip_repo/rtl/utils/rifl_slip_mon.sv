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
// rifl_slip_mon : merge-input cadence-phase monitor (C3 bisection instrument).
//
// The rx temporal merge (rx_temporal_cb / slow2fast_buffer) samples each lane's
// frame-wide stream at one designated clk_cnt phase.  Correctness rests on an
// UNCHECKED invariant: the producer's beat cadence holds a constant phase
// relationship to the consumer's clk_cnt.  This monitor measures that invariant
// directly: it records at which clk_cnt phase the lane's data is observed to
// change, and pulses slip_o whenever a change lands on a different phase than
// the previous change (the reference re-arms, so a single cadence step counts
// once; oscillation counts every step).  With locked clocks a healthy soak
// must produce ZERO events.
//
// Watches a SLICE-bit slice of the data (plus tvalid): any real beat change
// flips a 16-bit slice with probability 1 - 2^-16, so misses are negligible
// over a soak while the compare stays a trivial cone at usr_clk rate.
// Input isolation register first, same discipline as the PRBS taps: the
// monitor must not load the hot merge-input nets with anything but one flop.
// =============================================================================
module rifl_slip_mon #
(
    parameter int DWIDTH    = 240,
    parameter int CNT_WIDTH = 2,
    parameter int SLICE     = 16
)
(
    input  logic                 clk,
    input  logic                 rst,
    input  logic [CNT_WIDTH-1:0] clk_cnt,
    input  logic [DWIDTH-1:0]    tdata_i,
    input  logic                 tvalid_i,
    output logic                 slip_o = 1'b0   // 1-cycle pulse per phase deviation
);
    //input isolation
    logic [SLICE-1:0]     d_r  = '0, d_rr = '0;
    logic                 v_r  = 1'b0;
    logic [CNT_WIDTH-1:0] ph_r = '0;
    always_ff @(posedge clk) begin
        d_r  <= tdata_i[SLICE-1:0];
        v_r  <= tvalid_i;
        ph_r <= clk_cnt;
        d_rr <= d_r;
    end

    //change detect, phase-tagged (constant pipeline offset is absorbed into the reference)
    logic                 changed_r = 1'b0;
    logic [CNT_WIDTH-1:0] ph_d = '0;
    always_ff @(posedge clk) begin
        changed_r <= v_r && (d_r != d_rr);
        ph_d      <= ph_r;
    end

    logic                 have_ref = 1'b0;
    logic [CNT_WIDTH-1:0] ref_ph = '0;
    always_ff @(posedge clk) begin
        if (rst) begin
            have_ref <= 1'b0;
            slip_o   <= 1'b0;
        end
        else begin
            slip_o <= 1'b0;
            if (changed_r) begin
                if (!have_ref) begin
                    have_ref <= 1'b1;
                    ref_ph   <= ph_d;
                end
                else if (ph_d != ref_ph) begin
                    slip_o <= 1'b1;
                    ref_ph <= ph_d;
                end
            end
        end
    end
endmodule
