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
module rifl_rx # 
(
    parameter int FRAME_WIDTH = 256,
    parameter int PAYLOAD_WIDTH = 240,
    parameter int GT_WIDTH = 64,
    parameter int CNT_WIDTH = 2,
    parameter int CRC_WIDTH = 12,
    parameter int CRC_POLY = 12'h02f,
    parameter int FRAME_ID_WIDTH = 8,
    parameter int SCRAMBLER_N1 = 13,
    parameter int SCRAMBLER_N2 = 33,
    parameter int FRAME_FREQ = 100
)
(
    input logic tx_frame_clk,
    input logic tx_gt_clk,
    input logic rx_gt_clk,
    input logic rst,
    input logic tx_frame_rst,
    input logic tx_gt_rst,
    input logic rx_gt_rst,
    input logic [CNT_WIDTH-1:0] clk_cnt,
    input logic [GT_WIDTH-1:0] gt_rx_data,
//user data interface (packed)
    output logic [PAYLOAD_WIDTH-1:0] rx_lane_tdata,
    output logic [PAYLOAD_WIDTH/8-1:0] rx_lane_tkeep,
    output logic rx_lane_tlast,
    output logic rx_lane_tvalid,
    input logic rx_lane_tready,
//event flags
    output logic rx_aligned_tx,
    output logic rx_aligned_rx,
    output logic rx_up,
    output logic rx_error,
    output logic pause_req,
    output logic retrans_req,
    //flow control
    output logic local_fc,
    output logic remote_fc,
//async-FIFO overflow (sticky ppm-drop indicator, observe-only)
    output logic rx_async_fifo_overflow,
//lane-FIFO write-side drop event (isdata beat arriving while the elastic buffer
//cannot accept -- the silent post-CRC loss path; observe-only, tx_frame domain)
    output logic fifo_drop_dbg,
//sync-FIFO overfill event (gearbox beat offered while the depth-128 rx user buffer
//is full: wr_en is unconditional so this corrupts silently; tx_frame domain)
    output logic sf_ovf_dbg,
//sync-FIFO occupancy high watermark since reset (quasi-static; tx_frame domain)
    output logic [7:0] sf_hwm_dbg,
//gearbox shadow-copy mismatch event (lockstep divergence detector; tx_frame domain)
    output logic gb_mm_dbg,
//C3 bisection tap T2: PRBS-31 integrity of this lane just after rx_dwidth_conv
//(post-descrambler, pre-sync-FIFO).  {miss, err_cnt[7:0], first_pos[7:0]} @tx_gt_clk.
    output logic [16:0] tap2_dbg,
//word accounting (2026-10-14): frames the frame checker accepted that carry a word, counted as
//they enter the clock-crossing buffer.  rx_gt_clk domain, wraps; word_cnt_clr_rx is a level
//already synchronized into rx_gt_clk.
    input logic word_cnt_clr_rx,
    output logic [31:0] word_acc_cnt,
//receive check before user traffic (coreRev 39): bad-frame level from the frame checker, at least
//16 rx_gt_clk cycles per bad frame (vcode_val.sv); rx_gt_clk domain, registered
    output logic qual_bad_dbg
);
    localparam int BUFFER_DEPTH = 1 << (FRAME_ID_WIDTH+1);
    localparam int PAUSE_ON_VAL = 2*BUFFER_DEPTH/3;
    localparam int PAUSE_OFF_VAL = BUFFER_DEPTH/3;
    //add an output buffer for frequency more than 200MHz
    localparam bit RX_BUFFER_REG = FRAME_FREQ >= 200 ? 1'b1 : 1'b0;

//control signals
    logic rx_up_rx, rx_up_tx;
    logic rx_error_tx, rx_error_rx;
    logic pause_req_tx, pause_req_rx;
    logic retrans_req_tx, retrans_req_rx;

//rx aligner
    logic [GT_WIDTH-1:0] gt_rx_data_aligned;
    logic sof_aligner;
//verification code validation
    logic crc_good, isdata;
//descrambler
    logic sof_descrambler;
    logic [GT_WIDTH-1:0] descrambled_data;
//datawidth converter
    logic [GT_WIDTH+1:0] dwidth_conv_in;
    logic dwidth_conv_in_vld;
    logic [PAYLOAD_WIDTH-1:0] dwidth_conv_out_tdata;
    logic [PAYLOAD_WIDTH/8-1:0] dwidth_conv_out_tkeep;
    logic dwidth_conv_out_tlast;
    logic dwidth_conv_out_tvalid;
//rx user buffer
    logic [$clog2(BUFFER_DEPTH):0] rxbuffer_cnt;

//debug
    logic s_ready;
//async-FIFO overflow detect (observe the otherwise-open write-side ready)
    logic afifo_tready;
    logic afifo_overflow;
//overflow -> bad-frame escalation: the frame checker sits UPSTREAM of this FIFO, so a
//write-while-full drop is invisible to it -- escalate the drop into the same held
//rx_error level so the far end retransmits the lost data (frame-id resync machinery
//then recovers exactly as for a CRC-bad frame).
    logic rx_error_vcode;
    logic [5:0] ovf_err_hold;
//async-FIFO pointer-excursion flag (HARDENED 2026-08): sticky from the fifo's own
//magnitude fences (the silent -512/+-1088-bit splice mechanism, silicon-diagnosed).
//Synced into rx_gt_clk for the escalation edge-detect; observe-only level for the CSR.
    logic afifo_ptr_err;
    (* ASYNC_REG = "TRUE" *) logic afifo_ptr_err_meta = 1'b0;
    (* ASYNC_REG = "TRUE" *) logic afifo_ptr_err_sync = 1'b0;
    logic afifo_ptr_err_sync_d = 1'b0;

    rx_aligner #(
        .DWIDTH        (GT_WIDTH),
        .FRAME_WIDTH   (FRAME_WIDTH)
    ) u_rx_aligner(
        .rst                 (rx_gt_rst),
        .clk                 (rx_gt_clk),
        .rxdata_unaligned_in (gt_rx_data),
        .rxdata_aligned_out  (gt_rx_data_aligned),
        .sof                 (sof_aligner),
	    .rx_up               (rx_up_rx),
        .rx_aligned          (rx_aligned_rx)
    );

    vcode_val #(
        .FRAME_WIDTH     (FRAME_WIDTH),
        .DWIDTH          (GT_WIDTH),
        .CRC_WIDTH       (CRC_WIDTH),
        .CRC_POLY        (CRC_POLY),
        .FRAME_ID_WIDTH  (FRAME_ID_WIDTH)
    ) u_vcode_val(
        .clk          (rx_gt_clk),
        .rst          (rx_gt_rst),
        .sof          (sof_aligner),
        .rx_up        (rx_up_rx),
        .data_in      (gt_rx_data_aligned),
        .crc_good_out (crc_good),
        .rx_error     (rx_error_vcode),
        .isdata       (isdata),
        .qual_bad     (qual_bad_dbg)
    );

    rifl_scramble_cntrl #(
        .FRAME_WIDTH (FRAME_WIDTH),
        .DWIDTH      (GT_WIDTH),
        .CRC_WIDTH   (CRC_WIDTH),
        .DIRECTION   (1'b1),
        .N1          (SCRAMBLER_N1),
        .N2          (SCRAMBLER_N2)
    ) u_rifl_scramble_cntrl(
        .clk      (rx_gt_clk),
        .sof      (sof_aligner),
        .data_in  (gt_rx_data_aligned),
        .sof_out  (sof_descrambler),
        .data_out (descrambled_data)
    );

    rx_controller u_rx_controller(
        .clk         (rx_gt_clk),
        .rst         (rx_gt_rst),
        .sof         (sof_descrambler),
        .rx_aligned  (rx_aligned_rx),
        .code        (descrambled_data[GT_WIDTH-1-:18]),
        .pause_req   (pause_req_rx),
        .retrans_req (retrans_req_rx)
    );

//ppm-crossing elastic buffer.  Protected by the far end's FIXED-RATE idle insertion
//(one idle per 1024 frames, ~10x any real refclk mismatch), active from its first
//transmitted frame -- so this buffer never accumulates a backlog, bring-up included.
    rifl_axis_async_fifo #(
        .DWIDTH (GT_WIDTH+2),
        .DEPTH  (32)
    ) u_rifl_axis_async_fifo(
        //Resets (2026-09-30): the write side takes the receive frame reset re-synchronized on rx_gt_clk
        //itself (rx_gt_rst), which is what the XPM macro requires (a reset synchronous to its write
        //clock) and which keeps the 2026-08 property that the reset stays asserted until the recovered
        //clock domain is alive: raw rst deasserts long before the recovered rx clock exists at CDR lock,
        //and that used to leave one lane's FIFO reset-wedged (rd_rst_busy stuck -> lane dead -> merge
        //blocked -> local_fc PAUSE -> peer TX frozen) in ~61% of resets.  The read-domain copy (only the
        //underflow sticky clear) takes the transmit transceiver-clock reset, so no reset crosses from the
        //recovered clock into the transmit clock.
        .rst           (rx_gt_rst),
        .rd_rst        (tx_gt_rst),
        .s_axis_aclk   (rx_gt_clk),
        .m_axis_aclk   (tx_gt_clk),
        .s_axis_tdata  ({crc_good,sof_descrambler,descrambled_data}),
        .s_axis_tvalid (isdata),
        .s_axis_tready (afifo_tready),
        .m_axis_tdata  (dwidth_conv_in),
        .m_axis_tvalid (dwidth_conv_in_vld),
        .m_axis_tready (1'b1),
        .ptr_err       (afifo_ptr_err)
    );

//word accounting: count the frames the frame checker accepted whose marker says they carry a
//word.  Same stream and same rule as rx_dwidth_conv applies downstream of the crossing buffer:
//the word position restarts at each start-of-frame word, the marker comes from the start-of-
//frame word (bits 61:60 after descrambling), and the acceptance flag rides on the fourth word.
    logic [1:0] acc_pos = 2'd0;
    logic [1:0] acc_meta = 2'b00;
    always_ff @(posedge rx_gt_clk) begin
        if (isdata) begin
            if (sof_descrambler) begin
                acc_pos  <= 2'd1;
                acc_meta <= descrambled_data[GT_WIDTH-3-:2];
            end
            else
                acc_pos <= acc_pos + 1'b1;
        end
    end
    always_ff @(posedge rx_gt_clk) begin
        if (rx_gt_rst | word_cnt_clr_rx)
            word_acc_cnt <= '0;
        else if (isdata && acc_pos == 2'd3 && crc_good && (|acc_meta))
            word_acc_cnt <= word_acc_cnt + 1'b1;
    end

//write-side drop monitor: the frame parser pushes unconditionally, so a beat
//presented while the buffer can't accept is lost silently (post-CRC).  Detect in
//the write domain, stretch so the level survives the domain hop, sync like every
//other rx-side event flag.  Episode counting happens in the harness capture.
    logic [31:0] drop_stretch = '0;
    always_ff @(posedge rx_gt_clk) begin
        if (rx_gt_rst)
            drop_stretch <= '0;
        else
            drop_stretch <= {drop_stretch[30:0], isdata & ~afifo_tready};
    end
    sync_signle_bit sync_fifo_drop(
        .clk_in  (rx_gt_clk),
        .clk_out (tx_frame_clk),
        .rst     (rst),
        .din     (|drop_stretch),
        .dout    (fifo_drop_dbg)
    );

    // Sticky async-FIFO overflow.  This FIFO has NO write-side flow control
    // (s_axis_tready was left open), so a write while full drops a beat.  With
    // fixed-rate comp insertion this should never fire; it remains the software
    // acceptance indicator.  Cleared on rx link reset.
    always_ff @(posedge rx_gt_clk) begin
        if (rx_gt_rst)
            afifo_overflow <= 1'b0;
        else if (isdata & ~afifo_tready)
            afifo_overflow <= 1'b1;
    end
    // pointer-excursion: sync the fifo's sticky flag into rx_gt_clk and edge-detect so
    // a recovered excursion (bounded word loss inside the fifo, downstream of the frame
    // checker) rides the SAME bad-frame escalation as an overflow drop.
    always_ff @(posedge rx_gt_clk) begin
        afifo_ptr_err_meta   <= afifo_ptr_err;
        afifo_ptr_err_sync   <= afifo_ptr_err_meta;
        afifo_ptr_err_sync_d <= afifo_ptr_err_sync;
    end
    // sticky CSR view: overflow OR pointer excursion (both observe-only levels)
    assign rx_async_fifo_overflow = afifo_overflow | afifo_ptr_err_sync;

    // Escalate a drop into the receive-error path.  rx_error crosses to the tx
    // domain through a plain level synchronizer, so hold the event for 64 rx_gt_clk
    // (~164ns, ~16 tx_frame_clk edges) to guarantee capture; the far end then
    // replays, and the checker's own frame-id rollback/resync takes over (replayed
    // frames mismatch the expected id exactly as after a CRC-bad frame).
    always_ff @(posedge rx_gt_clk) begin
        if (rx_gt_rst)
            ovf_err_hold <= '0;
        else if ((isdata & ~afifo_tready) | (afifo_ptr_err_sync & ~afifo_ptr_err_sync_d))
            ovf_err_hold <= '1;
        else if (|ovf_err_hold)
            ovf_err_hold <= ovf_err_hold - 1'b1;
    end
    always_ff @(posedge rx_gt_clk) begin
        if (rx_gt_rst)
            rx_error_rx <= 1'b0;
        else
            rx_error_rx <= rx_error_vcode | (|ovf_err_hold);
    end

    remote_fc_detector #(
        .DWIDTH      (GT_WIDTH),
        .FRAME_WIDTH (FRAME_WIDTH),
        .CRC_WIDTH   (CRC_WIDTH)
    ) u_remote_fc_detector(
    	.tx_gt_clk    (tx_gt_clk),
        .tx_frame_clk (tx_frame_clk),
        .rst          (tx_gt_rst),
        .din          (dwidth_conv_in[GT_WIDTH-1:0]),
        .data_sof     (dwidth_conv_in[GT_WIDTH]),
        .crc_good     (dwidth_conv_in[GT_WIDTH+1]),
        .din_valid    (dwidth_conv_in_vld),
        .remote_fc    (remote_fc)
    );

    rx_dwidth_conv #(
        .DWIDTH (GT_WIDTH),
        .FRAME_WIDTH (FRAME_WIDTH),
        .PAYLOAD_WIDTH (PAYLOAD_WIDTH),
        .CNT_WIDTH(CNT_WIDTH)
    ) u_rx_dwidth_conv(
        .*,
        .clk      (tx_gt_clk),
        .rst      (tx_gt_rst),
        .din      (dwidth_conv_in[GT_WIDTH-1:0]),
        .data_sof (dwidth_conv_in[GT_WIDTH]),
        .crc_good (dwidth_conv_in[GT_WIDTH+1]),
        .din_valid(dwidth_conv_in_vld)
    );

    //T2 tap REMOVED (2026-08): the temporal split decimates each lane's stream
    //(every 4th user beat), so a PRBS recurrence check saturates immediately and
    //carries no information.  Port retained for interface stability; reads zero.
    assign tap2_dbg = 17'b0;

    //sync-FIFO invariants: the producer (gearbox) never looks at s_ready, so an
    //offer-while-full is a silent corruption; count offers and track the high water.
    always_ff @(posedge tx_frame_clk) begin
        if (tx_frame_rst) begin
            sf_ovf_dbg <= 1'b0;
            sf_hwm_dbg <= 8'd0;
        end
        else begin
            sf_ovf_dbg <= dwidth_conv_out_tvalid & ~s_ready;
            if (8'(rxbuffer_cnt) > sf_hwm_dbg)
                sf_hwm_dbg <= 8'(rxbuffer_cnt);
        end
    end

    //gearbox lockstep shadow: second copy in the t-1 world, outputs must match
    logic gb_mm_pulse;
    rifl_gearbox_shadow #(
        .DWIDTH (GT_WIDTH),
        .FRAME_WIDTH (FRAME_WIDTH),
        .PAYLOAD_WIDTH (PAYLOAD_WIDTH),
        .CNT_WIDTH (CNT_WIDTH)
    ) u_gb_shadow (
        .clk        (tx_gt_clk),
        .rst        (tx_gt_rst),
        .clk_cnt    (clk_cnt),
        .din        (dwidth_conv_in[GT_WIDTH-1:0]),
        .data_sof   (dwidth_conv_in[GT_WIDTH]),
        .crc_good   (dwidth_conv_in[GT_WIDTH+1]),
        .din_valid  (dwidth_conv_in_vld),
        .prim_tdata (dwidth_conv_out_tdata),
        .prim_tkeep (dwidth_conv_out_tkeep),
        .prim_tlast (dwidth_conv_out_tlast),
        .prim_tvalid(dwidth_conv_out_tvalid),
        .mismatch_o (gb_mm_pulse)
    );
    //stretch so the level survives the hop to the capture domain, sync like siblings
    logic [7:0] gb_mm_stretch = '0;
    always_ff @(posedge tx_gt_clk) begin
        if (tx_gt_rst)
            gb_mm_stretch <= '0;
        else
            gb_mm_stretch <= {gb_mm_stretch[6:0], gb_mm_pulse};
    end
    sync_signle_bit sync_gb_mm(
        .clk_in  (tx_gt_clk),
        .clk_out (tx_frame_clk),
        .rst     (rst),
        .din     (|gb_mm_stretch),
        .dout    (gb_mm_dbg)
    );

    rifl_axis_sync_fifo #(
        .DWIDTH (PAYLOAD_WIDTH),
        .DEPTH  (BUFFER_DEPTH),
        .OUTPUT_REG (RX_BUFFER_REG)
    ) u_rifl_axis_sync_fifo(
    	.rst           (tx_frame_rst),
        .clk           (tx_frame_clk),
        .s_axis_tdata  (dwidth_conv_out_tdata),
        .s_axis_tkeep  (dwidth_conv_out_tkeep),
        .s_axis_tlast  (dwidth_conv_out_tlast),
        .s_axis_tvalid (dwidth_conv_out_tvalid),
        .s_axis_tready (s_ready),
        .m_axis_tdata  (rx_lane_tdata),
        .m_axis_tkeep  (rx_lane_tkeep),
        .m_axis_tlast  (rx_lane_tlast),
        .m_axis_tvalid (rx_lane_tvalid),
        .m_axis_tready (rx_lane_tready),
        .fifo_cnt      (rxbuffer_cnt)
    );
    
    rx_cdc u_rx_cdc(.*);

    always_ff @(posedge tx_frame_clk) begin
        if (tx_frame_rst)
            local_fc <= 1'b0;
        else if (rxbuffer_cnt > PAUSE_ON_VAL)
            local_fc <= 1'b1;
        else if (rxbuffer_cnt < PAUSE_OFF_VAL)
            local_fc <= 1'b0;
    end

    assign rx_up = rx_up_tx;
    assign rx_error = rx_error_tx;
    assign pause_req = pause_req_tx;
    assign retrans_req = retrans_req_tx;

endmodule