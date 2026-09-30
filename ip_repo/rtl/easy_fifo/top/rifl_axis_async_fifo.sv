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
// =============================================================================
// REWRITTEN around xpm_fifo_async (2026-08).  Silicon forensics on the VU47P
// bring-up traced link-3's transient error storms to this FIFO's original
// hand-rolled core: exact-equality empty/full fences let any pointer
// displacement turn into a silent free-running reader (perfect PRBS stream
// splices at -512/+-1088 bits, matching 8/17-word lags in the 32-deep ring),
// and the unregistered asynchronous LUTRAM read port exposed downstream
// sampling to read-during-write (the sparse fixed-position single-bit flips).
// The Xilinx XPM primitive provides hardened gray-code CDC, a registered FWFT
// read path (no async read exposure), magnitude-consistent status, and
// built-in overflow/underflow instrumentation.
//
// Interface is unchanged except the ptr_err output: sticky
// overflow-or-underflow, i.e. "this FIFO saw an interface-integrity event";
// cleared only by rst.  rifl_rx escalates its rising edge into the held
// rx_error (far-end retransmit) and ORs it into the CSR overflow sticky.
// =============================================================================
module rifl_axis_async_fifo #
(
    parameter int DWIDTH = 32,
    parameter int DEPTH = 16
)
(
    input logic rst,       //write-domain reset (synchronous to s_axis_aclk, or asynchronous)
    input logic rd_rst,    //read-domain reset (synchronous to m_axis_aclk); 2026-09-30, was the write-domain rst
    input logic s_axis_aclk,
    input logic m_axis_aclk,
    input logic [DWIDTH-1:0] s_axis_tdata = {DWIDTH{1'b0}},
    input logic s_axis_tvalid,
    output logic s_axis_tready,
    output logic [DWIDTH-1:0] m_axis_tdata,
    output logic m_axis_tvalid,
    input logic m_axis_tready,
    //sticky fifo-integrity flag: overflow (write-side, upstream has no throttle)
    //or underflow (read-side; structurally prevented, belt-and-braces)
    output logic ptr_err
);
    //xpm_fifo_async requires FIFO_WRITE_DEPTH >= 16
    localparam int XPM_DEPTH = DEPTH < 16 ? 16 : DEPTH;

    //xpm rst must be synchronous to wr_clk; synchronize the async global reset
    (* ASYNC_REG = "TRUE" *) logic rst_wr_meta = 1'b1;
    (* ASYNC_REG = "TRUE" *) logic rst_wr      = 1'b1;
    always_ff @(posedge s_axis_aclk or posedge rst) begin
        if (rst) begin
            rst_wr_meta <= 1'b1;
            rst_wr      <= 1'b1;
        end
        else begin
            rst_wr_meta <= 1'b0;
            rst_wr      <= rst_wr_meta;
        end
    end
    //read-domain copy for the underflow sticky clear
    (* ASYNC_REG = "TRUE" *) logic rst_rd_meta = 1'b1;
    (* ASYNC_REG = "TRUE" *) logic rst_rd      = 1'b1;
    always_ff @(posedge m_axis_aclk or posedge rd_rst) begin
        if (rd_rst) begin
            rst_rd_meta <= 1'b1;
            rst_rd      <= 1'b1;
        end
        else begin
            rst_rd_meta <= 1'b0;
            rst_rd      <= rst_rd_meta;
        end
    end

    logic wr_full, wr_rst_busy, rd_rst_busy;
    logic data_valid, overflow, underflow;
    logic wr_en, rd_en;

    //wr_en while full is safe with the XPM (write ignored + overflow flag), but it
    //must not assert during reset-busy
    assign wr_en         = s_axis_tvalid & ~wr_rst_busy & ~rst_wr;
    assign s_axis_tready = ~wr_full & ~wr_rst_busy & ~rst_wr;

    //FWFT: dout/data_valid present the head word; rd_en pops it.  Gate rd_en with
    //data_valid so underflow can never fire from normal operation.
    assign m_axis_tvalid = data_valid & ~rd_rst_busy & ~rst_rd;
    assign rd_en         = m_axis_tready & m_axis_tvalid;

    xpm_fifo_async #(
        .CDC_SYNC_STAGES     (3),
        .DOUT_RESET_VALUE    ("0"),
        .ECC_MODE            ("no_ecc"),
        .FIFO_MEMORY_TYPE    ("distributed"),
        .FIFO_READ_LATENCY   (0),                 //required for fwft
        .FIFO_WRITE_DEPTH    (XPM_DEPTH),
        .FULL_RESET_VALUE    (1),
        .PROG_EMPTY_THRESH   (5),
        .PROG_FULL_THRESH    (XPM_DEPTH-5),
        .RD_DATA_COUNT_WIDTH ($clog2(XPM_DEPTH)+1),
        .READ_DATA_WIDTH     (DWIDTH),
        .READ_MODE           ("fwft"),
        .RELATED_CLOCKS      (0),
        .USE_ADV_FEATURES    ("1101"),            //bit0 overflow, bit8 underflow, bit12 data_valid
        .WAKEUP_TIME         (0),
        .WRITE_DATA_WIDTH    (DWIDTH),
        .WR_DATA_COUNT_WIDTH ($clog2(XPM_DEPTH)+1)
    ) u_xpm_fifo_async (
        .rst           (rst_wr),
        .wr_clk        (s_axis_aclk),
        .wr_en         (wr_en),
        .din           (s_axis_tdata),
        .full          (wr_full),
        .overflow      (overflow),
        .wr_rst_busy   (wr_rst_busy),
        .prog_full     (),
        .wr_data_count (),
        .almost_full   (),
        .wr_ack        (),
        .rd_clk        (m_axis_aclk),
        .rd_en         (rd_en),
        .dout          (m_axis_tdata),
        .empty         (),
        .data_valid    (data_valid),
        .underflow     (underflow),
        .rd_rst_busy   (rd_rst_busy),
        .prog_empty    (),
        .rd_data_count (),
        .almost_empty  (),
        .sleep         (1'b0),
        .injectsbiterr (1'b0),
        .injectdbiterr (1'b0),
        .sbiterr       (),
        .dbiterr       ()
    );

    //sticky integrity flags, each in its own domain; observe-only level OR
    logic ovf_sticky = 1'b0;
    logic unf_sticky = 1'b0;
    always_ff @(posedge s_axis_aclk) begin
        if (rst_wr)
            ovf_sticky <= 1'b0;
        else if (overflow)
            ovf_sticky <= 1'b1;
    end
    always_ff @(posedge m_axis_aclk) begin
        if (rst_rd)
            unf_sticky <= 1'b0;
        else if (underflow)
            unf_sticky <= 1'b1;
    end
    assign ptr_err = ovf_sticky | unf_sticky;
endmodule
