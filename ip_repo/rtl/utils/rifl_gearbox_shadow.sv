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
// rifl_gearbox_shadow : lockstep shadow-copy divergence detector for
// rx_dwidth_conv (C3 bisection instrument).
//
// Instantiates a second rx_dwidth_conv fed by a one-flop-delayed copy of the
// primary's inputs (including rst and the free-running clk_cnt, so the shadow
// experiences exactly the primary's t-1 world), and compares the shadow's
// outputs against the primary's outputs delayed by the same one flop.  The
// gearbox is deterministic: after reset/data_sof re-lock, the two copies must
// match cycle-for-cycle forever.  Any mismatch pulse means the sampled stage
// itself produced different data from identical inputs — something simulation
// of one copy can never show.
//
// Mismatch definition: tvalid disagreement always counts; data/keep/last
// disagreement counts only when both copies claim valid (idle-bus X noise on
// a never-validated word cannot fire it).
//
// Pure monitor: adds one flop of load to the primary's input/output nets and
// nothing else.  Compare cone is pipelined (16-bit group XORs, then OR) so the
// instrument never sets the pace at gt-clock rate.
// =============================================================================
module rifl_gearbox_shadow #
(
    parameter int DWIDTH = 64,
    parameter int FRAME_WIDTH = 256,
    parameter int PAYLOAD_WIDTH = 240,
    parameter int CNT_WIDTH = 1
)
(
    input  logic clk,
    input  logic rst,
    input  logic [CNT_WIDTH-1:0] clk_cnt,
    //primary's inputs (tapped)
    input  logic [DWIDTH-1:0] din,
    input  logic data_sof,
    input  logic crc_good,
    input  logic din_valid,
    //primary's outputs (tapped)
    input  logic [PAYLOAD_WIDTH-1:0]   prim_tdata,
    input  logic [PAYLOAD_WIDTH/8-1:0] prim_tkeep,
    input  logic                       prim_tlast,
    input  logic                       prim_tvalid,
    output logic mismatch_o = 1'b0   // 1-cycle pulse per divergent cycle
);
    //one-flop delay of the entire primary input world (isolation + alignment)
    logic [DWIDTH-1:0]    din_r = '0;
    logic                 sof_r = 1'b0, crc_r = 1'b0, vld_r = 1'b0, rst_r = 1'b1;
    logic [CNT_WIDTH-1:0] cnt_r = '0;
    always_ff @(posedge clk) begin
        din_r <= din;
        sof_r <= data_sof;
        crc_r <= crc_good;
        vld_r <= din_valid;
        cnt_r <= clk_cnt;
        rst_r <= rst;
    end

    //shadow copy lives in the t-1 world
    logic [PAYLOAD_WIDTH-1:0]   sh_tdata;
    logic [PAYLOAD_WIDTH/8-1:0] sh_tkeep;
    logic                       sh_tlast, sh_tvalid;
    rx_dwidth_conv #(
        .DWIDTH        (DWIDTH),
        .FRAME_WIDTH   (FRAME_WIDTH),
        .PAYLOAD_WIDTH (PAYLOAD_WIDTH),
        .CNT_WIDTH     (CNT_WIDTH)
    ) u_shadow (
        .clk       (clk),
        .rst       (rst_r),
        .clk_cnt   (cnt_r),
        .din       (din_r),
        .data_sof  (sof_r),
        .crc_good  (crc_r),
        .din_valid (vld_r),
        .dwidth_conv_out_tdata  (sh_tdata),
        .dwidth_conv_out_tkeep  (sh_tkeep),
        .dwidth_conv_out_tlast  (sh_tlast),
        .dwidth_conv_out_tvalid (sh_tvalid)
    );

    //primary outputs delayed one flop to re-align with the shadow
    logic [PAYLOAD_WIDTH-1:0]   pr_tdata_r = '0;
    logic [PAYLOAD_WIDTH/8-1:0] pr_tkeep_r = '0;
    logic                       pr_tlast_r = 1'b0, pr_tvalid_r = 1'b0;
    always_ff @(posedge clk) begin
        pr_tdata_r  <= prim_tdata;
        pr_tkeep_r  <= prim_tkeep;
        pr_tlast_r  <= prim_tlast;
        pr_tvalid_r <= prim_tvalid;
    end

    //pipelined compare: stage 1 registers 16-bit group ORs, stage 2 reduces
    localparam int NGRP = (PAYLOAD_WIDTH + PAYLOAD_WIDTH/8 + 2 + 15) / 16;
    logic [PAYLOAD_WIDTH + PAYLOAD_WIDTH/8 + 1:0] diff_vec;
    assign diff_vec = {pr_tvalid_r ^ sh_tvalid,
                       (pr_tvalid_r & sh_tvalid) ? {pr_tlast_r ^ sh_tlast,
                                                    pr_tkeep_r ^ sh_tkeep,
                                                    pr_tdata_r ^ sh_tdata}
                                                 : {(PAYLOAD_WIDTH + PAYLOAD_WIDTH/8 + 1){1'b0}}};
    logic [NGRP-1:0] grp_r = '0;
    always_ff @(posedge clk) begin
        for (int g = 0; g < NGRP; g++)
            grp_r[g] <= |diff_vec[g*16 +: 16];
        mismatch_o <= |grp_r;
    end
endmodule
