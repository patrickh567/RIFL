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
// rifl_prbs_tap : in-datapath PRBS-31 integrity tap (C3 bisection instrument).
//
// The BIST traffic is PRBS-31, so integrity is checkable at any stage -- but
// the 240b lane stream is NOT a flat re-serialization of the user stream:
// tx_axis_conv packs {prev_low240, cur_high240} with a 16-bit sliding window,
// interleaving two serial segments per word (verified empirically: no flat
// orientation/polynomial convention passes on the lane stream).  So this tap
// reconstructs the 256b user stream first by EMBEDDING rx_axis_conv -- the
// exhaustively-exonerated inverse converter -- and then applies the verbatim,
// silicon-proven BIST recurrence convention (bit[0] earliest; history = prev
// beat's top 31 bits; taps gk-28 -> hist[gk+3], gk-31 -> hist[gk]).
//
// The tap is a pure monitor: it must never backpressure.  rx_axis_conv in the
// widening direction keeps s_axis_tready high when its consumer is always
// ready (validated in sim/unit/tb_prbs_tap.sv); a miss flag guards the claim.
//
// Outputs are quasi-static (saturating count + first-error position): safe
// to sample across domains with a plain array synchronizer.
// =============================================================================
module rifl_prbs_tap #
(
    parameter int LANE_W = 240,
    parameter int USER_W = 256,
    parameter bit REGROUP = 1'b1   // 0: stream is already USER_W user beats (native BIST convention)
)
(
    input  logic                clk,
    input  logic                rst,
    input  logic [LANE_W-1:0]   tdata_i,
    input  logic [LANE_W/8-1:0] tkeep_i,
    input  logic                tlast_i,
    input  logic                tvalid_i,        // qualified accepted beat at the tap point
    output logic [7:0]          err_cnt_o   = 8'd0,
    output logic [7:0]          first_pos_o = 8'hFF, // user-beat bit index of first error (FF = none)
    output logic                miss_o      = 1'b0   // sticky: regrouper not-ready (tap blind spot)
);
    localparam int PW = 31;
    localparam int PRIME = 8;

    //input isolation stage: the tap must not load the datapath's hot qualifier nets
    //with the regrouper's 240-wide CE/D cones (doing so dragged real datapath
    //endpoints negative).  One flop boundary; pure one-beat delay for a monitor.
    logic [LANE_W-1:0]   in_tdata_r;
    logic [LANE_W/8-1:0] in_tkeep_r;
    logic                in_tlast_r;
    logic                in_tvalid_r = 1'b0;
    always_ff @(posedge clk) begin
        if (rst)
            in_tvalid_r <= 1'b0;
        else
            in_tvalid_r <= tvalid_i;
        in_tdata_r <= tdata_i;
        in_tkeep_r <= tkeep_i;
        in_tlast_r <= tlast_i;
    end

    // ---- regrouper (lane stream -> user-beat stream), bypassed for native taps ----
    logic [USER_W-1:0]   u_tdata;
    logic [USER_W/8-1:0] u_tkeep;
    logic                u_tlast, u_tvalid, r_tready;

    generate
    if (REGROUP) begin: g_regroup
        rx_axis_conv #(
            .DWIDTH_IN  (LANE_W),
            .DWIDTH_OUT (USER_W)
        ) u_regroup (
            .clk           (clk),
            .rst           (rst),
            .s_axis_tdata  (in_tdata_r),
            .s_axis_tkeep  (in_tkeep_r),
            .s_axis_tlast  (in_tlast_r),
            .s_axis_tvalid (in_tvalid_r),
            .s_axis_tready (r_tready),
            .m_axis_tdata  (u_tdata),
            .m_axis_tkeep  (u_tkeep),
            .m_axis_tlast  (u_tlast),
            .m_axis_tvalid (u_tvalid),
            .m_axis_tready (1'b1)
        );
    end
    else begin: g_native
        //stream is already USER_W-wide user beats in the BIST convention
        assign u_tdata  = USER_W'(in_tdata_r);
        assign u_tkeep  = '1;
        assign u_tlast  = in_tlast_r;
        assign u_tvalid = in_tvalid_r;
        assign r_tready = 1'b1;
    end
    endgenerate

    always_ff @(posedge clk) begin
        if (rst)
            miss_o <= 1'b0;
        else if (in_tvalid_r && !r_tready)
            miss_o <= 1'b1;
    end

    //timing stage: the regrouper's output comes off its internal barrel mux; register
    //it before the 256-wide recurrence cone so the checker never shares a cycle with
    //the mux (the combined path missed 390MHz by ~0.2-0.3ns).  Pure one-beat delay.
    logic [USER_W-1:0] u_tdata_r;
    logic              u_tvalid_r = 1'b0;
    always_ff @(posedge clk) begin
        if (rst)
            u_tvalid_r <= 1'b0;
        else begin
            u_tvalid_r <= u_tvalid;
            u_tdata_r  <= u_tdata;
        end
    end

    // ---- verbatim BIST recurrence on the reconstructed user beats ----
    logic [PW-1:0]     hist_r = '0;              // prev user beat bits [USER_W-1 : USER_W-31]
    logic [USER_W-1:0] err_vec;
    generate
        for (genvar gk = 0; gk < USER_W; gk++) begin: g_recur
            wire tap28 = (gk >= 28) ? u_tdata_r[gk-28] : hist_r[gk+3];
            wire tap31 = (gk >= 31) ? u_tdata_r[gk-31] : hist_r[gk];
            assign err_vec[gk] = u_tdata_r[gk] ^ tap28 ^ tap31;
        end
    endgenerate

    // ---- prime + shallow pipeline (mirrors rifl_prbs_bist) ----
    logic [3:0]             prime_r = PRIME[3:0];
    logic                   p1_v = 1'b0, p2_v = 1'b0;
    logic [USER_W-1:0]      p1_vec, p1_vec_d;
    logic [(USER_W/16)-1:0] p2_grp;

    always_ff @(posedge clk) begin
        if (rst) begin
            hist_r  <= '0;
            prime_r <= PRIME[3:0];
            p1_v    <= 1'b0;
            p2_v    <= 1'b0;
        end
        else begin
            if (u_tvalid_r) begin
                hist_r <= u_tdata_r[USER_W-1 -: PW];
                if (prime_r != 4'd0) prime_r <= prime_r - 4'd1;
            end
            p1_v <= u_tvalid_r && (prime_r == 4'd0);
            if (u_tvalid_r) p1_vec <= err_vec;
            if (p1_v)     p1_vec_d <= p1_vec;
            p2_v <= p1_v;
            if (p1_v)
                for (int g = 0; g < USER_W/16; g++)
                    p2_grp[g] <= |p1_vec[g*16 +: 16];
        end
    end

    // ---- count + first-error position (lazy 1-bit/cycle scan of a static vector) ----
    logic [USER_W-1:0] fv_r;
    logic              fv_have = 1'b0, scan_done = 1'b0;
    logic [7:0]        scan_i = 8'd0;
    logic              fv_bit_r = 1'b0, scan_ph = 1'b0;   // 2-cycle scan: read, then act

    always_ff @(posedge clk) begin
        if (rst) begin
            err_cnt_o   <= 8'd0;
            first_pos_o <= 8'hFF;
            fv_have     <= 1'b0;
            scan_done   <= 1'b0;
            scan_i      <= 8'd0;
        end
        else begin
            if (p2_v && (|p2_grp)) begin
                if (err_cnt_o != 8'hFF) err_cnt_o <= err_cnt_o + 8'd1;
                if (!fv_have) begin
                    fv_r    <= p1_vec_d;
                    fv_have <= 1'b1;
                end
            end
            if (fv_have && !scan_done) begin
                //2-cycle step: register the wide vector read, act on it next cycle
                scan_ph <= ~scan_ph;
                if (!scan_ph)
                    fv_bit_r <= fv_r[scan_i];
                else begin
                    if (fv_bit_r) begin
                        first_pos_o <= scan_i;
                        scan_done   <= 1'b1;
                    end
                    else if (scan_i == USER_W-1)
                        scan_done <= 1'b1;
                    else
                        scan_i <= scan_i + 8'd1;
                end
            end
        end
    end
endmodule
