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
`timescale 1ns/1ps
module clock_buffer #
(
    parameter bit [2:0] GT_RATIO = 1'b1,
    parameter bit [2:0] FRAME_RATIO = 1'b1
)
(
    input logic src_clk,
    input logic rst,
    output logic usrclk,
    output logic usrclk2,
    output logic usrclk3,
    output logic usrclk_active,
    //synchronized CE/CLR for this GT-source clock group, exported so a co-source BUFG_GT in the
    //parent (usr_clk_bufg) can join the SAME BUFG_GT_SYNC and phase-align to these dividers.
    output logic clr_sync_o,
    output logic ce_sync_o
);
    localparam bit [2:0] GT_DIV_CODE = GT_RATIO - 1'b1;
    localparam bit [2:0] FRAME_DIV_CODE = FRAME_RATIO - 1'b1;

    (* ASYNC_REG = "TRUE" *) logic usrclk_active_meta = 1'b0;
    (* ASYNC_REG = "TRUE" *) logic usrclk_active_sync = 1'b0;

    //Synchronize CE/CLR to the shared GT source clock so every co-source BUFG_GT divider is
    //released on the SAME src_clk edge -> the /FRAME_RATIO clock (usrclk3=frame_clk) comes up
    //phase-deterministic vs the /1 clocks on every reset, retiring the per-reset phase lottery.
    //UG572-sanctioned topology; replaces the illegal constant CE / raw async CLR.  clr_sync_o/
    //ce_sync_o are threaded to usr_clk_bufg in the parent so it joins the same aligned group.
    logic clr_sync;
    logic ce_sync;
    BUFG_GT_SYNC bufg_sync_inst (
        .CESYNC  (ce_sync),
        .CLRSYNC (clr_sync),
        .CE      (1'b1),
        .CLK     (src_clk),
        .CLR     (rst)
    );
    assign clr_sync_o = clr_sync;
    assign ce_sync_o  = ce_sync;

    BUFG_GT bufg_inst1 (
        .CE(ce_sync),
        .CEMASK(1'b0),
        .CLR(clr_sync),
        .CLRMASK(1'b0),
        .DIV(3'b0),
        .I(src_clk),
        .O(usrclk)
    );
    BUFG_GT bufg_inst2 (
        .CE(ce_sync),
        .CEMASK(1'b0),
        .CLR(clr_sync),
        .CLRMASK(1'b0),
        .DIV(GT_DIV_CODE),
        .I(src_clk),
        .O(usrclk2)
    );
    BUFG_GT bufg_inst3 (
        .CE(ce_sync),
        .CEMASK(1'b0),
        .CLR(clr_sync),
        .CLRMASK(1'b0),
        .DIV(FRAME_DIV_CODE),
        .I(src_clk),
        .O(usrclk3)
    );

    //Active handshake stays on the raw async rst (a fabric reset).  CLRSYNC is a DEDICATED
    //clock-network output that can only reach BUFG_GT.CLR pins -- driving these SLICE FF resets
    //from clr_sync makes the net unroutable (Route 35-54).  clr_sync drives ONLY BUFG_GT.CLR.
    always_ff @(posedge usrclk2, posedge rst) begin
        if (rst) begin
            usrclk_active_meta <= 1'b0;
            usrclk_active_sync <= 1'b0;
        end
        else begin
            usrclk_active_meta <= 1'b1;
            usrclk_active_sync <= usrclk_active_meta;
        end
    end

    assign usrclk_active = usrclk_active_sync;
endmodule

