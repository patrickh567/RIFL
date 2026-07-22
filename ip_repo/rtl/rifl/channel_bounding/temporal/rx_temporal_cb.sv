//MIT License
//
//Author: Qianfeng (Clark) Shen;Contact: qianfeng.shen@gmail.com
//
//Copyright (c) 2021 swift-link
//
//Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions:
//
//The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.
//
//THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
//
`timescale 1ns / 1ps
module rx_temporal_cb # (
    parameter int DWIDTH = 128,
    parameter int RATIO = 2
)
(
    input logic clk,
    input logic rst,
    input logic [$clog2(RATIO)-1:0] clk_cnt,
    input logic [DWIDTH-1:0] s_axis_tdata[RATIO-1:0],
    input logic [DWIDTH/8-1:0] s_axis_tkeep[RATIO-1:0],
    input logic s_axis_tlast[RATIO-1:0],
    input logic s_axis_tvalid[RATIO-1:0],
    output logic s_axis_tready[RATIO-1:0],
    output logic [DWIDTH-1:0] m_axis_tdata,
    output logic [DWIDTH/8-1:0] m_axis_tkeep,
    output logic m_axis_tlast,
    output logic m_axis_tvalid,
    input logic m_axis_tready
);
    logic [RATIO-1:0] state_onehot = 1'b1;

    // -----------------------------------------------------------------------------------------
    // Deterministic first-group gate (kills the per-reset lane-rotation lottery on link-3).
    //
    // Root cause of the lottery: the merge assembles one 256b word from lane0..lane(RATIO-1)
    // beats by rotating state_onehot on the m_axis handshake, seeded to lane-0 at rst.  Seeding
    // lane-0 at rst is by itself fine (the pointer cannot rotate before the first valid beat, so
    // lane-0 always wins the first accepted beat).  The problem is UPSTREAM PHASE SKEW: the four
    // per-lane slow streams (rifl_core_rx_tvalid[i], each out of its own rifl_core /
    // rx_dwidth_conv / rifl_axis_sync_fifo, released from its own rx_frame_rst + link alignment)
    // do NOT necessarily go valid on the SAME clk_cnt group boundary.  Each slow2fast_buffer
    // presents beat-0 via its Door-B passthrough on the shared free-running clk_cnt==0 edge; if
    // lane-k's slow stream is still invalid on the clk_cnt==0 edge that lanes {0..k-1,k+1..} fire
    // on, lane-k's beat-0 lands one group LATER, so the merge pairs beat-0 of some lanes with
    // beat-1 of others => a fixed CYCLIC ROTATION of the assembled word.  Drawn per reset (~5%).
    //
    // Fix: hold the pointer at lane-0 and refuse to start rotating (i.e. refuse to accept the
    // group's beat-0) until ALL RATIO lanes are simultaneously presenting a valid beat at a
    // group boundary.  Once all lanes are co-valid at clk_cnt==GRP_START_IDX, they are — by the
    // buffers' shared Door-B latch — the four beats of the SAME group, in lane order.  From that
    // instant the pointer and the buffers advance in lockstep on the shared m_axis handshake, so
    // the alignment is frozen in for the life of the link.  This makes the assembled lane order a
    // fixed function of the data/group boundary, identical every reset, with no dependence on the
    // reset-release-vs-counter phase.
    localparam bit [$clog2(RATIO)-1:0] GRP_START_IDX = 0; // == slow2fast_buffer SAMPLE_EDGE_IDX

    logic all_lanes_ready;      // every lane simultaneously presenting a beat (group is complete)
    logic bonded = 1'b0;        // set once the first fully-aligned group has been admitted

    logic [DWIDTH-1:0] int_tdata[RATIO-1:0];
    logic [DWIDTH/8-1:0] int_tkeep[RATIO-1:0];
    logic int_tlast[RATIO-1:0];
    logic int_tvalid[RATIO-1:0];

    logic [DWIDTH-1:0] buffer_tdata[RATIO-1:0];
    logic [DWIDTH/8-1:0] buffer_tkeep[RATIO-1:0];
    logic buffer_tlast[RATIO-1:0];
    logic buffer_tvalid[RATIO-1:0];
    logic buffer_tready[RATIO-1:0];

    // group is aligned iff every per-lane buffer is presenting a valid beat at the same time
    always_comb begin
        all_lanes_ready = 1'b1;
        for (int j = 0; j < RATIO; j++)
            all_lanes_ready = all_lanes_ready & buffer_tvalid[j];
    end

    // Bonding latch: assert once, at a group boundary, when all lanes are first co-valid.  After
    // that the datapath runs exactly as the original design.  Held through link life; cleared
    // only by rst so a re-alignment re-runs the gate deterministically.
    always_ff @(posedge clk) begin
        if (rst)
            bonded <= 1'b0;
        else if (all_lanes_ready & (clk_cnt == GRP_START_IDX))
            bonded <= 1'b1;
    end

    always_ff @(posedge clk) begin
        if (rst)
            state_onehot <= 1'b1;
        // gate the very first rotation on the aligned-group event; identical to original once bonded
        else if (bonded & m_axis_tready & m_axis_tvalid)
            state_onehot <= {state_onehot[RATIO-2:0],state_onehot[RATIO-1]};
    end

    genvar i;

    for (i = 0; i < RATIO; i++) begin
        slow2fast_buffer #(
            .DWIDTH        (DWIDTH),
            .RATIO         (RATIO)
        ) u_slow2fast_buffer(
        	.clk           (clk),
            .rst           (rst),
            .clk_cnt       (clk_cnt),
            .s_axis_tdata  (s_axis_tdata[i]),
            .s_axis_tkeep  (s_axis_tkeep[i]),
            .s_axis_tlast  (s_axis_tlast[i]),
            .s_axis_tvalid (s_axis_tvalid[i]),
            .s_axis_tready (s_axis_tready[i]),
            .m_axis_tdata  (buffer_tdata[i]),
            .m_axis_tkeep  (buffer_tkeep[i]),
            .m_axis_tlast  (buffer_tlast[i]),
            .m_axis_tvalid (buffer_tvalid[i]),
            .m_axis_tready (buffer_tready[i])
        );
        // Nothing is drained or emitted until the first fully-aligned group is admitted (bonded).
        // This holds every lane's beat-0 in place until all lanes are co-valid, so the merge can
        // never accept a beat-0 from some lanes paired with a beat-1 from others (the rotation).
        // After bonded this is identical to the original mask.
        assign buffer_tready[i] = m_axis_tready & state_onehot[i] & bonded;
        assign int_tdata[i] = buffer_tdata[i] & {DWIDTH{state_onehot[i]}};
        assign int_tkeep[i] = buffer_tkeep[i] & {DWIDTH/8{state_onehot[i]}};
        assign int_tlast[i] = buffer_tlast[i] & state_onehot[i];
        assign int_tvalid[i] = buffer_tvalid[i] & state_onehot[i] & bonded;
    end
    always_comb begin
        m_axis_tdata = int_tdata[0];
        m_axis_tkeep = int_tkeep[0];
        m_axis_tlast = int_tlast[0];
        m_axis_tvalid = int_tvalid[0];
        for (int i = 1; i < RATIO; i++) begin
            m_axis_tdata = m_axis_tdata | int_tdata[i];
            m_axis_tkeep = m_axis_tkeep | int_tkeep[i];
            m_axis_tlast = m_axis_tlast | int_tlast[i];
            m_axis_tvalid = m_axis_tvalid | int_tvalid[i];
        end
    end
endmodule