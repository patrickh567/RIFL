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
//Polynomial should use the normal representation
`timescale 1ns/1ps
module vcode_val #
(
    parameter int FRAME_WIDTH = 256,
    parameter int DWIDTH = 64,
    parameter int CRC_WIDTH = 12,
    parameter int CRC_POLY = 12'h02f,
    parameter int FRAME_ID_WIDTH = 8
)
(
    input logic clk,
    input logic rst,
    input logic sof,
    input logic rx_up,
    input logic [DWIDTH-1:0] data_in,
    (* keep = "true" *) output logic crc_good_out = 1'b0,
    (* keep = "true" *) output logic rx_error = 1'b0,
    (* keep = "true" *) output logic isdata = 1'b0,
    //bad-frame level for the receive check before user traffic (coreRev 39); see the block at the end
    output logic qual_bad = 1'b0
);
    localparam bit [FRAME_ID_WIDTH-1:0] ROLLBACK_CYCLES = 'd16;

    logic [DWIDTH-1:0] data_int;
    logic [CRC_WIDTH-1:0] crc_golden;

    (* keep = "true" *) logic [FRAME_ID_WIDTH-1:0] frame_id;
    (* keep = "true" *) logic [FRAME_ID_WIDTH-1:0] frame_id_threshold = ROLLBACK_CYCLES;

    logic [CRC_WIDTH-1:0] crc_int_in, crc_int_out;
    (* keep = "true" *) logic [CRC_WIDTH-1:0] crc_previous;
    logic crc_good;
    //bad-frame detector inputs (coreRev 39), driven inside the frame-width branches below
    logic q_tail, q_ctl;

    always_comb begin
        crc_int_in = crc_previous;
        for (int i = 0; i < DWIDTH; i++) begin
            crc_int_out[0] = crc_int_in[CRC_WIDTH-1] ^ data_int[DWIDTH-1-i];
            for (int j = 1; j < CRC_WIDTH; j++) begin
                crc_int_out[j] = crc_int_in[j-1];
                if (CRC_POLY[j])
                    crc_int_out[j] = crc_int_out[j] ^ crc_int_out[0];
            end
            crc_int_in = crc_int_out;
        end
    end

    if (FRAME_WIDTH == DWIDTH) begin
        always_ff @(posedge clk) begin
            if (rst) begin
                frame_id <= {FRAME_ID_WIDTH{1'b0}};
                frame_id_threshold <= ROLLBACK_CYCLES;
                rx_error <= 1'b0;
            end
            else if (rx_up) begin
                if (crc_good && data_in[DWIDTH-1-:2] == 2'b01)
                    frame_id <= frame_id + 1'b1;
                else if (~crc_good)
                    frame_id <= frame_id_threshold - ROLLBACK_CYCLES;
                if (~crc_good)
                    rx_error <= 1'b1;
                else if (frame_id_threshold === (frame_id + 1'b1) && crc_good)
                    rx_error <= 1'b0;
                if (frame_id_threshold == frame_id && crc_good && data_in[DWIDTH-1-:2] == 2'b01)
                    frame_id_threshold <= frame_id_threshold + 1'b1;
            end
        end
        always_ff @(posedge clk) begin
            if (rst)
                crc_good_out <= 1'b0;
            else
            //one cycle for descrambler
                crc_good_out <= frame_id_threshold == frame_id && crc_good && data_in[DWIDTH-1-:2] == 2'b01;
        end
        always_ff @(posedge clk) begin
            if (rst)
                isdata <= 1'b0;
            else if (~rx_up)
                isdata <= 1'b0;
            else
                isdata <= data_in[DWIDTH-1-:2] == 2'b01 ? 1'b1 : 1'b0;
        end
        assign crc_previous = {CRC_WIDTH{1'b0}};
        assign data_int = {data_in[DWIDTH-1:CRC_WIDTH],{CRC_WIDTH{1'b0}}};

        assign crc_good = ~(|(crc_golden ^ crc_int_out ^ frame_id));
        assign crc_golden = data_in[CRC_WIDTH-1:0];
        //bad-frame detector inputs: every cycle is a whole frame, judged while up
        assign q_tail = rx_up;
        assign q_ctl = data_in[DWIDTH-1-:2] != 2'b01;
    end
    else begin
        localparam int CNT_WIDTH = $clog2(FRAME_WIDTH/DWIDTH) == 0 ? 1 : $clog2(FRAME_WIDTH/DWIDTH);
        localparam bit [CNT_WIDTH-1:0] TAIL_CNT = (1 << $clog2(FRAME_WIDTH/DWIDTH)) - 1;
        (* keep = "true" *) logic [CNT_WIDTH-1:0] cnt = {CNT_WIDTH{1'b0}};
        always_ff @(posedge clk) begin
            if (rst)
                cnt <= 'b0;
            else if (sof & rx_up)
                cnt <= 'b1;
            else if (|cnt)
                cnt <= cnt + 1'b1;
        end
        always_ff @(posedge clk) begin
            if (rst)
                isdata <= 1'b0;
            else if (sof & rx_up)
                isdata <= data_in[DWIDTH-1-:2] == 2'b01 ? 1'b1 : 1'b0;
            else if (cnt == 'b0)
                isdata <= 1'b0;
        end
        always_ff @(posedge clk) begin
            if (rst)
                crc_previous <= {CRC_WIDTH{1'b0}};
            else if (cnt == TAIL_CNT)
                crc_previous <= {CRC_WIDTH{1'b0}};
            else if ((|cnt) || (sof & rx_up))
                crc_previous <= crc_int_out;
        end
        always_ff @(posedge clk) begin
            if (rst) begin
                frame_id <= {FRAME_ID_WIDTH{1'b0}};
                frame_id_threshold <= ROLLBACK_CYCLES;
                rx_error <= 1'b0;
            end
            else if (cnt == TAIL_CNT) begin
                if (crc_good & isdata)
                    frame_id <= frame_id + 1'b1;
                else if (~crc_good)
                    frame_id <= frame_id_threshold - ROLLBACK_CYCLES;
                if (~crc_good)
                    rx_error <= 1'b1;
                else if ((frame_id_threshold == frame_id + 1'b1) && crc_good)
                    rx_error <= 1'b0;
                if (frame_id_threshold == frame_id && crc_good && isdata)
                    frame_id_threshold <= frame_id_threshold + 1'b1;
            end
        end
        always_ff @(posedge clk) begin
            if (rst)
                crc_good_out <= 1'b0;
            else if (cnt == TAIL_CNT)
            //one cycle for descrambler
                crc_good_out <= frame_id_threshold == frame_id && crc_good;
            else
                crc_good_out <= 1'b0;
        end
        assign data_int = (cnt == TAIL_CNT) ? {data_in[DWIDTH-1:CRC_WIDTH],{CRC_WIDTH{1'b0}}} : data_in;

        assign crc_golden = data_in[CRC_WIDTH-1:0];
        assign crc_good = ~(|(crc_golden ^ crc_int_out ^ frame_id));
        //bad-frame detector inputs: the frame's last word (a frame that started while up), and whether
        //the frame is an idle/pause frame rather than one carrying a word
        assign q_tail = cnt == TAIL_CNT;
        assign q_ctl = ~isdata;
    end

//bad-frame detector for the receive check before user traffic (coreRev 39, 2026-10-20).
//Judges every frame received while this lane is up, for rifl_rx_qualify.sv, without using the frame-
//numbering state above, so it stays correct when that state is stale: when the far end resets, its
//frame numbers restart at zero, and this receiver's expectation does not.  On an intact frame the
//received check code differs from the one computed here only in the low FRAME_ID_WIDTH bits, which
//carry the sender's frame number.  So:
//  - a difference in any higher bit is corruption, on any frame;
//  - idle and pause frames do not advance the sender's frame number, so on them the low-bit difference
//    must repeat from one frame to the next; a change is corruption.
//The reference for the second rule is learned from each idle or pause frame whose higher bits are
//clean, and forgotten while this lane is not up.  The difference is registered at the frame's last
//word and judged one clock later, so the check-code logic gains one load no deeper than its existing
//ones.  Each bad frame holds qual_bad high for 16 clocks, long enough for the 100 MHz management clock
//to sample it; back-to-back bad frames keep it high.  Observe-only: nothing in this module and nothing
//in the retransmission protocol uses it.
    localparam logic [CRC_WIDTH-1:0] Q_HI = {CRC_WIDTH{1'b1}} << FRAME_ID_WIDTH;  //zero when FRAME_ID_WIDTH >= CRC_WIDTH
    logic                 q_tail_r = 1'b0;
    logic                 q_ctl_r = 1'b0;
    logic [CRC_WIDTH-1:0] q_syn = {CRC_WIDTH{1'b0}};
    logic [CRC_WIDTH-1:0] q_ref = {CRC_WIDTH{1'b0}};
    logic                 q_ref_vld = 1'b0;
    logic [4:0]           q_hold = 5'd0;
    logic                 q_hi_bad, q_bad;
    assign q_hi_bad = |(q_syn & Q_HI);
    assign q_bad = q_tail_r & (q_hi_bad | (q_ctl_r & q_ref_vld & ((q_syn & ~Q_HI) != q_ref)));
    always_ff @(posedge clk) begin
        q_tail_r <= q_tail;
        if (q_tail) begin
            q_syn <= crc_golden ^ crc_int_out;
            q_ctl_r <= q_ctl;
        end
        if (rst | ~rx_up)
            q_ref_vld <= 1'b0;
        else if (q_tail_r & q_ctl_r & ~q_hi_bad) begin
            q_ref <= q_syn & ~Q_HI;
            q_ref_vld <= 1'b1;
        end
        if (rst)
            q_hold <= 5'd0;
        else if (q_bad)
            q_hold <= 5'd16;
        else if (|q_hold)
            q_hold <= q_hold - 1'b1;
        //registered so the synchronizer that takes it samples a flop
        qual_bad <= |q_hold;
    end
endmodule