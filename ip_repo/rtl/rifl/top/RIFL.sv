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
module RIFL #
(
//gt
    parameter int N_CHANNEL = 1,
    parameter int GT_WIDTH = 64,
    parameter int GT_INT_WIDTH = 64,
    parameter real LANE_LINE_RATE = 28,
//rifl
    //error injection
    parameter bit ERROR_INJ = 1'b0,
    parameter bit [63:0] ERROR_SEED = 64'b0,
    parameter int CABLE_LENGTH = 10,
    parameter int USER_WIDTH = 256,
    parameter int FRAME_WIDTH = 256
)
(
//clk and rst
    input logic gt_ref_clk_p,
    input logic gt_ref_clk_n,
    input logic init_clk,
    input logic rst,
    input logic gt_rst,
//clk out
    output logic usr_clk,
//gt
    input logic [3*N_CHANNEL-1:0] gt_loopback_in,
    input logic [N_CHANNEL-1:0] gt_rxp_in,
    input logic [N_CHANNEL-1:0] gt_rxn_in,
    output logic [N_CHANNEL-1:0] gt_txp_out,
    output logic [N_CHANNEL-1:0] gt_txn_out,
//user AXI4_Stream interface
    input logic [USER_WIDTH-1:0] s_axis_tdata,
    input logic [USER_WIDTH/8-1:0] s_axis_tkeep,
    input logic s_axis_tlast,
    input logic s_axis_tvalid,
    output logic s_axis_tready,
    output logic [USER_WIDTH-1:0] m_axis_tdata,
    output logic [USER_WIDTH/8-1:0] m_axis_tkeep,
    output logic m_axis_tlast,
    output logic m_axis_tvalid,
    input logic m_axis_tready,
//error injection
    input logic [63:0] ber_code,
//stats
    //tx
    output logic [N_CHANNEL-1:0] tx_state_init,
    output logic [N_CHANNEL-1:0] tx_state_send_pause,
    output logic [N_CHANNEL-1:0] tx_state_pause,
    output logic [N_CHANNEL-1:0] tx_state_send_retrans,
    output logic [N_CHANNEL-1:0] tx_state_retrans,
    output logic [N_CHANNEL-1:0] tx_state_normal,
    //rx
    output logic [N_CHANNEL-1:0] rx_up,
    output logic [N_CHANNEL-1:0] rx_aligned,
    output logic [N_CHANNEL-1:0] rx_error,
    output logic [N_CHANNEL-1:0] rx_pause_request,
    output logic [N_CHANNEL-1:0] rx_retrans_request,
    //flow control
    output logic [N_CHANNEL-1:0] local_fc,
    output logic [N_CHANNEL-1:0] remote_fc,
    output logic compensate,
//status: comp lock + 2-bit sign (single per link, from clock_compensate via .*) and
//rx async-FIFO overflow (sticky, per channel, from rifl_core/rifl_rx)
    output logic comp_locked,
    output logic [1:0] comp_type,
    output logic [N_CHANNEL-1:0] rx_fifo_overflow,
//C3 bisection taps (PRBS-31 integrity at interior datapath stages; quasi-static debug)
    output logic [31:0] tap_t1t3_dbg,   // {t3_pos, t3_err, t1_pos, t1_err}
    output logic [31:0] tap_t2e_dbg,    // per-bonding-group T2 err counts {g3,g2,g1,g0}
    output logic [31:0] tap_t2p_dbg,    // per-bonding-group T2 first positions
    output logic [31:0] tap_misc_dbg,   // {26'b0, t3_miss, t1_miss, t2_miss[3:0]}
//post-CRC window instruments (2026-08): lane-FIFO write drops + merge cadence slips
    output logic [N_CHANNEL-1:0] fifo_drop_dbg,
    output logic [FRAME_WIDTH*N_CHANNEL/USER_WIDTH-1:0] merge_slip_dbg, //one per bonding group
//post-CRC residual-window instruments (coreRev 20)
    output logic [N_CHANNEL-1:0] sf_ovf_dbg,
    output logic [N_CHANNEL-1:0] gb_mm_dbg,
    output logic [31:0] sf_hwm_dbg,    //4 lanes x 8-bit sync-FIFO high watermark
//GT buffer-bypass calibration observability (coreRev 22): raw levels
    output logic [4:0] gt_cal_dbg,     // {cdr_stable, btx_err, btx_done, brx_err, brx_done}
//guaranteed-second-calibration enable (coreRev 23 cure; 0 = legacy behavior)
    input logic gt_cal_retrig_en,
//bring-up v2 (coreRev 28): enable + per-link controller status
    input logic gt_bringup_v2_en,
    output logic [31:0] gt_bringup_status,
//bring-up v3 (coreRev 30): intermittent-loss trigger enable + second status word
    input logic gt_bringup_flap_en,
    output logic [31:0] gt_bringup_status2,
//realignment after every reset (coreRev 40, 2026-10-22), init_clk (rifl_bringup_ctrl.sv rule 8):
//  gt_bringup_realign_en : level.  1 = the bring-up controller requests one receive alignment run (the run
//                          gt_realign_req starts; nothing is reset) after each of its own bring-ups and after
//                          each partner reset it sees in GOOD (a fall of the master lane's up flag while no
//                          run is in progress), and returns to GOOD only after the run and a second check,
//                          so the receive check holds user data meanwhile.  0 = the coreRev 39 behaviour.
//  gt_bringup_status3    : {enable, run in progress, run time-outs[1:0], requests that started no run[3:0],
//                          master falls ignored during a run[7:0], realignments after a partner reset[7:0],
//                          realignments after a bring-up[7:0]}; counters saturate, cleared by the link reset.
    input logic gt_bringup_realign_en,
    output logic [31:0] gt_bringup_status3,
//transmitters silent while the link is held in reset (coreRev 41, 2026-10-22), init_clk level:
//  gt_hold_txidle_en : 1 = while this link's reset (gt_rst) is held, every lane's transmitter is in electrical
//                      idle, so the partner's receiver sees no signal for the whole hold, as with a partner that
//                      is reset, unconfigured or powered down; 0 = the coreRev 40 behaviour, where the
//                      transmitters keep sending the core's pause frames until the transceiver's own reset
//                      after the release.
    input logic gt_hold_txidle_en,
//receive realignment from software and per-lane CDR lock (coreRev 38, 2026-10-19)
//  gt_realign_req : init_clk level; each rising edge starts one receive alignment run on this
//                   link's four lanes through the transceiver wizard's alignment start input.
//                   Nothing is reset.  Not gated by gt_cal_retrig_en or gt_bringup_v2_en.
//  gt_cdrlock_dbg : each lane's RXCDRLOCK, raw and asynchronous; observe-only.
//  gt_phaligndone_dbg : each lane's RXPHALIGNDONE, raw and asynchronous; observe-only.
//  gt_rxreset_req : init_clk level; each rising edge resets the receive side of this link's four
//                   lanes through the wizard's receive datapath reset, then reruns the alignment
//                   after a 2.62 ms hold, the bring-up controller's sequence.  The PLL, the
//                   transmitters and RIFL's own logic are not reset.  Not gated by either enable.
    input logic gt_realign_req,
    input logic gt_rxreset_req,
    output logic [N_CHANNEL-1:0] gt_cdrlock_dbg,
    output logic [N_CHANNEL-1:0] gt_phaligndone_dbg,
//word accounting (coreRev 36, 2026-10-14): four word counters per lane, usr_clk domain, wrapping
//at 2^32, held at zero while word_cnt_clr (a usr_clk-domain level) is high.  Lane L, point k at
//[(L*4+k)*32 +: 32]:
//  k=0 words the distributor handed to the lane's transmit buffer
//  k=1 words the lane transmitter sent for the first time (resends not counted)
//  k=2 frames the lane's frame checker accepted that carry a word
//  k=3 words the merge took from the lane
//Up to four lanes; unused lanes read zero.
    input logic word_cnt_clr,
    output logic [511:0] lane_word_cnt_dbg,
//receive check before user traffic (coreRev 39, 2026-10-20), all on init_clk (rifl_rx_qualify.sv):
//  rx_qual_en       : level.  1 = after every reset, and again whenever a lane's up flag has dropped,
//                     each lane's transmitter keeps telling the far end that this receiver is not
//                     ready (pause frames), so neither end sends user data, until a window with no
//                     bad received frame has passed; a bad frame in the window requests one receive
//                     realignment (the same run gt_realign_req starts) and the check starts again.
//                     0 = no gating and no requests (the coreRev 38 behaviour).
//  rx_qual_win_log2 : level.  The window is 2^rx_qual_win_log2 management clocks; values below 12 read
//                     as 12.
//  rx_qual_status   : {gate open, state[2:0], lanes with bad frames in the last failed window[3:0],
//                      realignments[7:0], restarts[7:0], gate openings[7:0]}; counters saturate and are
//                     cleared by the core reset.  State 0 waiting for every lane up, the alignment done
//                     and the bring-up controller (when enabled) in its GOOD state, 1 settling,
//                     2 watching, 3 realigning, 4 open, 7 off.
    input logic rx_qual_en,
    input logic [4:0] rx_qual_win_log2,
    output logic [31:0] rx_qual_status
);
    localparam int CRC_WIDTH = 12;
    localparam int CRC_POLY = 12'h02f;
    localparam int SCRAMBLER_N1 = 13;
    localparam int SCRAMBLER_N2 = 33;

    localparam int N_BOUNDING_GRP = FRAME_WIDTH*N_CHANNEL/USER_WIDTH;
    localparam int PAYLOAD_WIDTH = FRAME_WIDTH-4-CRC_WIDTH;
    localparam int CHANNEL_PER_GRP = N_CHANNEL/N_BOUNDING_GRP;
    localparam int SPATIAL_CB_WIDTH = PAYLOAD_WIDTH*CHANNEL_PER_GRP;

    localparam int GT_RATIO = GT_WIDTH/GT_INT_WIDTH;
    localparam int FRAME_RATIO = FRAME_WIDTH/GT_INT_WIDTH;
    localparam int FRAME_CNT_WIDTH = FRAME_WIDTH == GT_WIDTH ? 1 : $clog2(FRAME_WIDTH/GT_WIDTH);
    localparam int USER2FRAME_RATIO = N_BOUNDING_GRP;
    localparam int USER_CNT_WIDTH = USER2FRAME_RATIO == 1 ? 1 : $clog2(USER2FRAME_RATIO);
    localparam int GT2USER_RATIO = USER_WIDTH/N_CHANNEL/GT_INT_WIDTH;
    localparam bit [2:0] GT2USER_DIV_CODE = GT2USER_RATIO-1;
//calculate cable length related parameters
    localparam int FRAME_FREQ = int'(LANE_LINE_RATE*10**3/FRAME_WIDTH);
    //set GT latency to 80 ns (normally lower than this)
    localparam real GT_LATENCY = 80.0;
    //time for electrons to travel through the cable
    localparam real CABLE_LATENCY = real'(CABLE_LENGTH)*3.34;
    localparam real RTT = 2*(GT_LATENCY+CABLE_LATENCY);
    //it takes up to 8*2 frame cycles for RX to confirm a retransmission request (when both sides have errors)
    localparam int RX_DELAY = 16;
    //the retrans buffer need to preserve all frames started from N-16 instead of N
    localparam int ROLLBACK_DELAY = 16;
    localparam int FRAME_ID_WIDTH = $clog2(RX_DELAY+ROLLBACK_DELAY+int'(RTT*LANE_LINE_RATE/real'(FRAME_WIDTH)));

//clks
    logic tx_frame_clk;
    logic rx_frame_clk;
    logic tx_gt_clk;
    logic rx_gt_clk;
//resets
    logic tx_frame_rst;
    logic rx_frame_rst;
    logic gt_init_rst;
    logic init_rst;      //raw core reset synchronized on the management clock (rifl_rst_gen)

//gt
    logic tx_gt_src_clk;
    logic rx_gt_src_clk;
    logic txusrclk;
    logic rxusrclk;
    logic tx_usr_clk_active, rx_usr_clk_active;
    logic tx_gt_clk_rst, rx_gt_clk_rst;
    logic [GT_WIDTH-1:0] gt_tx_data[N_CHANNEL-1:0];
    logic [GT_WIDTH-1:0] gt_rx_data[N_CHANNEL-1:0];

//rifl
    //error injection
    logic [63:0] ber_code_reg;
    logic [GT_WIDTH*N_CHANNEL-1:0] gt_bit_error;
    //tx
    //rst
    logic tx_poweron_rst = 1'b1;
    //Per-clock-domain synchronized resets (2026-09-30).  The frame-clock-synchronized resets used to be
    //consumed directly, as synchronous resets, by modules running on the divide-by-one clocks (usr_clk,
    //tx_gt_clk, rx_gt_clk) under a false path, which left the release untimed across related clocks
    //(up to 8.8 ns of routed spread across 64568 endpoints on the rev33 image).  Each divide-by-one
    //domain now has its own synchronizer: asserted asynchronously together with the frame-domain reset,
    //released synchronously on its own clock, so every register of a domain leaves reset on one edge and
    //the paths from the synchronizer output to the registers it resets are ordinary timed single-cycle
    //paths.  The XPM macro carries its own constraint for the asynchronous assert path.
    //Each macro output (*_sync) feeds one fanout register with an asynchronous preset from that output
    //and a synchronous release, marked for replication: the macro's own last stage must not drive the
    //thousands of reset loads at the divide-by-one period.  Assert stays asynchronous end to end; the
    //release is one further cycle later.  The distributed reset (*_rst) is the fanout register's output.
    logic tx_usr_rst_sync;
    logic tx_gt_rst_sync;
    logic rx_gt_rst_sync;
    logic tx_usr_rst;
    logic tx_gt_rst;
    logic rx_gt_rst;
    (* MAX_FANOUT = 128 *) logic tx_gt_rst_r = 1'b1;
    (* MAX_FANOUT = 128 *) logic rx_gt_rst_r = 1'b1;
    always_ff @(posedge tx_gt_clk, posedge tx_gt_rst_sync) begin
        if (tx_gt_rst_sync) tx_gt_rst_r <= 1'b1;
        else                tx_gt_rst_r <= 1'b0;
    end
    always_ff @(posedge rx_gt_clk, posedge rx_gt_rst_sync) begin
        if (rx_gt_rst_sync) rx_gt_rst_r <= 1'b1;
        else                rx_gt_rst_r <= 1'b0;
    end
    assign tx_gt_rst = tx_gt_rst_r;
    assign rx_gt_rst = rx_gt_rst_r;
    //status
    logic [2:0] tx_state[N_CHANNEL-1:0];
    logic [2:0] tx_state_core[N_BOUNDING_GRP-1:0][CHANNEL_PER_GRP-1:0];
    //clock counters
    logic [FRAME_CNT_WIDTH-1:0] frame_clk_cnt;
    logic [USER_CNT_WIDTH-1:0] usr_clk_cnt;
    //gt
    logic [GT_WIDTH-1:0] gt_tx_data_core[N_BOUNDING_GRP-1:0][CHANNEL_PER_GRP-1:0];
    //tx narrow axis
    logic [SPATIAL_CB_WIDTH-1:0] tx_narrow_tdata;
    logic [SPATIAL_CB_WIDTH/8-1:0] tx_narrow_tkeep;
    logic tx_narrow_tlast;
    logic tx_narrow_tvalid;
    logic tx_narrow_tready;
    //tx core axis
    logic [SPATIAL_CB_WIDTH-1:0] rifl_core_tx_tdata[N_BOUNDING_GRP-1:0];
    logic [SPATIAL_CB_WIDTH/8-1:0] rifl_core_tx_tkeep[N_BOUNDING_GRP-1:0];
    logic rifl_core_tx_tlast[N_BOUNDING_GRP-1:0];
    logic rifl_core_tx_tvalid[N_BOUNDING_GRP-1:0];
    logic rifl_core_tx_tready[N_BOUNDING_GRP-1:0];
    //rx
    //status
    logic [N_CHANNEL-1:0] rx_aligned_tx;
    logic [N_CHANNEL-1:0] rx_aligned_rx;
    logic [CHANNEL_PER_GRP-1:0] rx_aligned_tx_core[N_BOUNDING_GRP-1:0];
    logic [CHANNEL_PER_GRP-1:0] rx_aligned_rx_core[N_BOUNDING_GRP-1:0];
    logic [CHANNEL_PER_GRP-1:0] rx_up_core[N_BOUNDING_GRP-1:0];
    logic [CHANNEL_PER_GRP-1:0] rx_aligned_core[N_BOUNDING_GRP-1:0];
    logic [CHANNEL_PER_GRP-1:0] rx_error_core[N_BOUNDING_GRP-1:0];
    logic [CHANNEL_PER_GRP-1:0] rx_fifo_overflow_core[N_BOUNDING_GRP-1:0];
    logic [CHANNEL_PER_GRP-1:0] fifo_drop_core[N_BOUNDING_GRP-1:0];
    logic [CHANNEL_PER_GRP-1:0] sf_ovf_core[N_BOUNDING_GRP-1:0];
    logic [7:0] sf_hwm_core[N_BOUNDING_GRP-1:0][CHANNEL_PER_GRP-1:0];
    //word accounting (see the block at the end of this module)
    logic [31:0] word_sent_core[N_BOUNDING_GRP-1:0][CHANNEL_PER_GRP-1:0];  //tx_frame_clk
    logic [31:0] word_acc_core [N_BOUNDING_GRP-1:0][CHANNEL_PER_GRP-1:0];  //rx_gt_clk
    logic [N_BOUNDING_GRP-1:0] tx_lane_take, rx_lane_take;                  //usr_clk
    logic word_clr_usr, word_clr_frame, word_clr_rx;
    logic [CHANNEL_PER_GRP-1:0] gb_mm_core[N_BOUNDING_GRP-1:0];
    logic [CHANNEL_PER_GRP-1:0] rx_pause_request_core[N_BOUNDING_GRP-1:0];
    logic [CHANNEL_PER_GRP-1:0] rx_retrans_request_core[N_BOUNDING_GRP-1:0];
    logic [CHANNEL_PER_GRP-1:0] local_fc_core[N_BOUNDING_GRP-1:0];
    logic [CHANNEL_PER_GRP-1:0] remote_fc_core[N_BOUNDING_GRP-1:0];    
    //gt
    logic [GT_WIDTH-1:0] gt_rx_data_core[N_BOUNDING_GRP-1:0][CHANNEL_PER_GRP-1:0];
    //rx narrow axis
    logic [SPATIAL_CB_WIDTH-1:0] rx_narrow_tdata;
    logic [SPATIAL_CB_WIDTH/8-1:0] rx_narrow_tkeep;
    logic rx_narrow_tlast;
    logic rx_narrow_tvalid;
    logic rx_narrow_tready;
    //rx core axis
    logic [SPATIAL_CB_WIDTH-1:0] rifl_core_rx_tdata[N_BOUNDING_GRP-1:0];
    logic [SPATIAL_CB_WIDTH/8-1:0] rifl_core_rx_tkeep[N_BOUNDING_GRP-1:0];
    logic rifl_core_rx_tlast[N_BOUNDING_GRP-1:0];
    logic rifl_core_rx_tvalid[N_BOUNDING_GRP-1:0];
    logic rifl_core_rx_tready[N_BOUNDING_GRP-1:0];

//receive check before user traffic (coreRev 39)
    logic [CHANNEL_PER_GRP-1:0] qual_bad_core[N_BOUNDING_GRP-1:0];
    logic [N_CHANNEL-1:0] qual_bad;          //per-lane bad-frame levels, rx_gt_clk
    logic [N_CHANNEL-1:0] qual_bad_init;     //the same on init_clk
    logic [N_CHANNEL-1:0] qual_up_init;      //per-lane up flags on init_clk
    logic qual_cal_init;                     //alignment helper done on init_clk
    logic qual_ctl_busy;                     //bring-up controller enabled and not yet done (init_clk)
    logic qual_realign_req;                  //the check's realignment request (init_clk)
    logic qual_gate_open;                    //1 = user data may flow (init_clk)
    logic qual_aligning;                     //1 from a request until its hold-off has expired (init_clk)
    logic qual_gate_tx;                      //qual_gate_open on tx_frame_clk
    logic gt_realign_req_any;                //software request OR the check's request
    //the check's timers; SIM_SPEED_UP, the IP's own simulation switch (see rx_up_detector), shortens
    //them for the two-core bench
`ifdef SIM_SPEED_UP
    localparam int QUAL_SETTLE_LOG2  = 8;
    localparam int QUAL_HOLDOFF_LOG2 = 11;
    localparam int QUAL_MIN_WIN_LOG2 = 8;
`else
    localparam int QUAL_SETTLE_LOG2  = 14;
    localparam int QUAL_HOLDOFF_LOG2 = 20;
    localparam int QUAL_MIN_WIN_LOG2 = 12;
`endif

//compensate
    logic clock_active;
    logic far_end_up;              // far-end link-up (= &rx_up); telemetry re-arm source, binds via .*
    assign far_end_up = &rx_up;

    genvar i,j;
    rifl_rst_gen u_rifl_rst_gen(.*);
    xpm_cdc_async_rst #(
        .DEST_SYNC_FF    (4),
        .INIT_SYNC_FF    (0),
        .RST_ACTIVE_HIGH (1)
    ) u_sync_tx_gt_rst (
        .src_arst  (tx_frame_rst|tx_poweron_rst),
        .dest_clk  (tx_gt_clk),
        .dest_arst (tx_gt_rst_sync)
    );
    xpm_cdc_async_rst #(
        .DEST_SYNC_FF    (4),
        .INIT_SYNC_FF    (0),
        .RST_ACTIVE_HIGH (1)
    ) u_sync_rx_gt_rst (
        .src_arst  (rx_frame_rst),
        .dest_clk  (rx_gt_clk),
        .dest_arst (rx_gt_rst_sync)
    );
    clock_compensate u_clock_compensate(.*);

//external clock buffer
    IBUFDS_GTE4 #(
        .REFCLK_EN_TX_PATH  (1'b0),
        .REFCLK_HROW_CK_SEL (2'b00),
        .REFCLK_ICNTL_RX    (2'b00)
    ) gt_ref_inst(
        .I (gt_ref_clk_p),
        .IB (gt_ref_clk_n),
        .CEB (1'b0),
        .O (gt_ref_clk),
        .ODIV2 ()
    );

//error injection
    if (ERROR_INJ) begin
        always_ff @(posedge usr_clk) begin
            ber_code_reg <= ber_code;
        end
        rifl_err_inj #(
            .DWIDTH (GT_WIDTH*N_CHANNEL),
            .SEED (ERROR_SEED)
        ) u_rifl_err_inj(
            .clk       (tx_gt_clk),
            .threshold (ber_code_reg),
            .err_vec   (gt_bit_error)
        );
    end
    else begin
            assign gt_bit_error = {GT_WIDTH*N_CHANNEL{1'b0}};
    end

//gt
    rifl_gt_wrapper #(
        .N_CHANNEL   (N_CHANNEL),
        .FRAME_WIDTH (FRAME_WIDTH),
        .GT_WIDTH    (GT_WIDTH)
    ) u_rifl_gt_wrapper(
        .gt_ref_clk        (gt_ref_clk),
        .init_clk          (init_clk),
        .rst               (rst),
        .gt_init_rst       (gt_init_rst),
        .rx_aligned        (&rx_aligned_rx),
        .gt_rxp_in         (gt_rxp_in),
        .gt_rxn_in         (gt_rxn_in),
        .gt_loopback_in    (gt_loopback_in),
        .gt_tx_data        (gt_tx_data),
        .gt_rx_data        (gt_rx_data),
        .gt_txp_out        (gt_txp_out),
        .gt_txn_out        (gt_txn_out),
        .tx_gt_src_clk     (tx_gt_src_clk),
        .rx_gt_src_clk     (rx_gt_src_clk),
        .txusrclk          (txusrclk),
        .rxusrclk          (rxusrclk),
        .txusrclk2         (tx_gt_clk),
        .rxusrclk2         (rx_gt_clk),
        .tx_usr_clk_active (tx_usr_clk_active),
        .rx_usr_clk_active (rx_usr_clk_active),
        .tx_gt_clk_rst     (tx_gt_clk_rst),
        .rx_gt_clk_rst     (rx_gt_clk_rst),
        .cal_dbg           (gt_cal_dbg[3:0]),
        .cdr_stable_dbg    (gt_cal_dbg[4]),
        .cdr_lock_lanes    (gt_cdrlock_dbg),
        .phaligndone_lanes (gt_phaligndone_dbg),
        .cal_retrig_en     (gt_cal_retrig_en),
        .realign_req       (gt_realign_req_any),
        .rx_reset_req      (gt_rxreset_req),
        .rx_up_lanes       (rx_up),
        .bringup_v2_en     (gt_bringup_v2_en),
        //the bring-up controller's intermittent-loss trigger is disarmed while the receive check's own
        //realignment and its hold-off are in progress, so the check's realignments never count as
        //losses; disarming clears the controller's count, so it re-arms clean.  Losses at any other
        //time still reach it.
        .bringup_flap_en   (gt_bringup_flap_en & ~qual_aligning),
        .bringup_status    (gt_bringup_status),
        .bringup_status2   (gt_bringup_status2),
        .bringup_realign_en(gt_bringup_realign_en),
        .bringup_status3   (gt_bringup_status3),
        .hold_txidle_en    (gt_hold_txidle_en)
    );

//receive check before user traffic (coreRev 39, rifl_rx_qualify.sv).  Its inputs are brought onto
//init_clk with the house synchronizer, whose first stage the IP's blanket false path already covers:
//the per-lane up flags (tx_frame_clk), the per-lane bad-frame levels (rx_gt_clk) and the alignment
//helper's done (gt_cal_dbg[0], receive user clock).
    sync_signle_bit #(.SIZE(N_CHANNEL)) sync_qual_up (
        .clk_in  (1'b0),
        .clk_out (init_clk),
        .rst     (init_rst),
        .din     (rx_up),
        .dout    (qual_up_init)
    );
    sync_signle_bit #(.SIZE(N_CHANNEL)) sync_qual_bad (
        .clk_in  (1'b0),
        .clk_out (init_clk),
        .rst     (init_rst),
        .din     (qual_bad),
        .dout    (qual_bad_init)
    );
    sync_signle_bit sync_qual_cal (
        .clk_in  (1'b0),
        .clk_out (init_clk),
        .rst     (init_rst),
        .din     (gt_cal_dbg[0]),
        .dout    (qual_cal_init)
    );
    rifl_rx_qualify #(
        .N_LANE       (N_CHANNEL),
        .SETTLE_LOG2  (QUAL_SETTLE_LOG2),
        .HOLDOFF_LOG2 (QUAL_HOLDOFF_LOG2),
        .MIN_WIN_LOG2 (QUAL_MIN_WIN_LOG2)
    ) u_rx_qualify (
        .clk         (init_clk),
        .rst         (init_rst),
        .en          (rx_qual_en),
        .win_log2    (rx_qual_win_log2),
        .up_i        (qual_up_init),
        .cal_done_i  (qual_cal_init),
        .hold_i      (qual_ctl_busy),
        .bad_i       (qual_bad_init),
        .realign_o   (qual_realign_req),
        .gate_open_o (qual_gate_open),
        .aligning_o  (qual_aligning),
        .status_o    (rx_qual_status)
    );
    //one request line into the wrapper, which acts on each rising edge
    assign gt_realign_req_any = gt_realign_req | qual_realign_req;
    //the check waits while the bring-up controller is enabled (status bit 23) and not in its GOOD
    //state (status [3:0] = 8): the controller's own check needs every lane up continuously, and a
    //realignment inside it could make it reset the receive side.  Both on init_clk, no crossing.
    //coreRev 40: the controller's realignment after a reset (states 10-12) is not GOOD either, so
    //user data stays held until it is over.
    assign qual_ctl_busy = gt_bringup_status[23] & (gt_bringup_status[3:0] != 4'd8);
    //the gate into the transmit frame domain.  Cleared by the core reset, so every transmitter starts
    //gated; with the check disabled it opens two frame clocks after the reset, while the lanes are
    //still down anyway.
    sync_signle_bit sync_qual_gate (
        .clk_in  (1'b0),
        .clk_out (tx_frame_clk),
        .rst     (rst),
        .din     (qual_gate_open),
        .dout    (qual_gate_tx)
    );

    logic tx_clr_sync;
    logic tx_ce_sync;
    clock_buffer #(
        .GT_RATIO      (GT_RATIO),
        .FRAME_RATIO   (FRAME_RATIO)
    ) u_tx_clock_buffer(
        .src_clk       (tx_gt_src_clk),
        .rst           (tx_gt_clk_rst),
        .usrclk        (txusrclk),
        .usrclk2       (tx_gt_clk),
        .usrclk3       (tx_frame_clk),
        .usrclk_active (tx_usr_clk_active),
        .clr_sync_o    (tx_clr_sync),
        .ce_sync_o     (tx_ce_sync)
    );
    clock_buffer #(
        .GT_RATIO      (GT_RATIO),
        .FRAME_RATIO   (FRAME_RATIO)
    ) u_rx_clock_buffer(
        .src_clk       (rx_gt_src_clk),
        .rst           (rx_gt_clk_rst),
        .usrclk        (rxusrclk),
        .usrclk2       (rx_gt_clk),
        .usrclk3       (rx_frame_clk),
        .usrclk_active (rx_usr_clk_active),
        .clr_sync_o    (),
        .ce_sync_o     ()
    );

    if (N_BOUNDING_GRP != 1) begin
        //usr_clk joins the TX clock_buffer's BUFG_GT_SYNC group (shares its synchronized CE/CLR)
        //so its /GT2USER buffer releases with -- and stays phase-aligned to -- tx_frame_clk (the
        ///FRAME_RATIO divider inside u_tx_clock_buffer).
        BUFG_GT usr_clk_bufg (
            .CE(tx_ce_sync),
            .CEMASK(1'b0),
            .CLR(tx_clr_sync),
            .CLRMASK(1'b0),
            .DIV(GT2USER_DIV_CODE),
            .I(tx_gt_src_clk),
            .O(usr_clk)
        );
        clock_counter #(
            .RATIO (USER2FRAME_RATIO)
        ) usr_clock_counter(
            .clk_slow (tx_frame_clk),
            .clk_fast (usr_clk),
            .cnt      (usr_clk_cnt)
        );
        xpm_cdc_async_rst #(
            .DEST_SYNC_FF    (4),
            .INIT_SYNC_FF    (0),
            .RST_ACTIVE_HIGH (1)
        ) u_sync_tx_usr_rst (
            .src_arst  (tx_frame_rst|tx_poweron_rst),
            .dest_clk  (usr_clk),
            .dest_arst (tx_usr_rst_sync)
        );
        (* MAX_FANOUT = 128 *) logic tx_usr_rst_r = 1'b1;
        always_ff @(posedge usr_clk, posedge tx_usr_rst_sync) begin
            if (tx_usr_rst_sync) tx_usr_rst_r <= 1'b1;
            else                 tx_usr_rst_r <= 1'b0;
        end
        assign tx_usr_rst = tx_usr_rst_r;
    end
    else begin
        assign usr_clk = tx_frame_clk;
        assign usr_clk_cnt = 1'b0;
        //usr_clk IS the frame clock here, so the frame-domain reset is already synchronous to it
        assign tx_usr_rst = tx_frame_rst|tx_poweron_rst;
    end

    if (FRAME_RATIO != 1) begin
        clock_counter #(
            .RATIO (FRAME_WIDTH/GT_WIDTH)
        ) frame_clock_counter(
            .clk_slow (tx_frame_clk),
            .clk_fast (tx_gt_clk),
            .cnt      (frame_clk_cnt)
        );
    end
    else begin
        assign frame_clk_cnt = 1'b0;
    end

    tx_axis_conv #(
        .DWIDTH_IN   (USER_WIDTH),
        .DWIDTH_OUT  (SPATIAL_CB_WIDTH)
    ) u_tx_axis_conv(
        .clk           (usr_clk),
        .rst           (tx_usr_rst),
        .s_axis_tdata  (s_axis_tdata),
        .s_axis_tkeep  (s_axis_tkeep),
        .s_axis_tlast  (s_axis_tlast),
        .s_axis_tvalid (s_axis_tvalid),
        .s_axis_tready (s_axis_tready),
        .m_axis_tdata  (tx_narrow_tdata),
        .m_axis_tkeep  (tx_narrow_tkeep),
        .m_axis_tlast  (tx_narrow_tlast),
        .m_axis_tvalid (tx_narrow_tvalid),
        .m_axis_tready (tx_narrow_tready)
    );

    if (N_BOUNDING_GRP != 1) begin
        tx_temporal_cb #(
            .DWIDTH (SPATIAL_CB_WIDTH),
            .RATIO  (N_BOUNDING_GRP)
        ) u_tx_temporal_cb(
            .clk           (usr_clk),
            .rst           (tx_usr_rst),
            .clk_cnt       (usr_clk_cnt),
            .s_axis_tdata  (tx_narrow_tdata),
            .s_axis_tkeep  (tx_narrow_tkeep),
            .s_axis_tlast  (tx_narrow_tlast),
            .s_axis_tvalid (tx_narrow_tvalid),
            .s_axis_tready (tx_narrow_tready),
            .m_axis_tdata  (rifl_core_tx_tdata),
            .m_axis_tkeep  (rifl_core_tx_tkeep),
            .m_axis_tlast  (rifl_core_tx_tlast),
            .m_axis_tvalid (rifl_core_tx_tvalid),
            .m_axis_tready (rifl_core_tx_tready),
            .lane_take     (tx_lane_take)
        );
    end
    else begin
        assign tx_lane_take[0] = tx_narrow_tvalid & tx_narrow_tready;
        assign rifl_core_tx_tdata[0] = tx_narrow_tdata;
        assign rifl_core_tx_tkeep[0] = tx_narrow_tkeep;
        assign rifl_core_tx_tlast[0] = tx_narrow_tlast;
        assign rifl_core_tx_tvalid[0] = tx_narrow_tvalid;
        assign tx_narrow_tready = rifl_core_tx_tready[0];
    end
    
    //C3 bisection taps ------------------------------------------------------------------
    //T1: TX-side lane stream right after tx_axis_conv (corruption here = TX half).
    //T3: RX-side lane stream right after the temporal merge (pre rx_axis_conv).
    //T2 (inside each rifl_rx): per-lane post-rx_dwidth_conv (see rifl_rx.sv).
    logic [16:0] tap2_core [N_BOUNDING_GRP-1:0][CHANNEL_PER_GRP-1:0];
    logic [16:0] tap2_sync [N_BOUNDING_GRP-1:0];
    logic [7:0] tap1_err, tap1_pos, tap3_err, tap3_pos;
    logic tap1_miss, tap3_miss;

    rifl_prbs_tap u_tap1 (
        .clk        (usr_clk),
        .rst        (tx_usr_rst),
        .tdata_i    (tx_narrow_tdata),
        .tkeep_i    (tx_narrow_tkeep),
        .tlast_i    (tx_narrow_tlast),
        .tvalid_i   (tx_narrow_tvalid & tx_narrow_tready),
        .err_cnt_o  (tap1_err),
        .first_pos_o(tap1_pos),
        .miss_o     (tap1_miss)
    );
    //T4: the IP's user output itself (post rx_axis_conv, native 256b BIST convention).
    //Splits the remaining window: T4 dirty => rx_axis_conv; T4 clean + endpoint dirty
    //=> outside the IP (subsystem wiring / checker input capture).
    logic [7:0] tap4_err, tap4_pos;
    logic tap4_miss;
    rifl_prbs_tap #(
        .LANE_W  (USER_WIDTH),
        .USER_W  (USER_WIDTH),
        .REGROUP (1'b0)
    ) u_tap4 (
        .clk        (usr_clk),
        .rst        (tx_usr_rst),
        .tdata_i    (m_axis_tdata),
        .tkeep_i    (m_axis_tkeep),
        .tlast_i    (m_axis_tlast),
        .tvalid_i   (m_axis_tvalid & m_axis_tready),
        .err_cnt_o  (tap4_err),
        .first_pos_o(tap4_pos),
        .miss_o     (tap4_miss)
    );

    rifl_prbs_tap u_tap3 (
        .clk        (usr_clk),
        .rst        (tx_usr_rst),
        .tdata_i    (rx_narrow_tdata),
        .tkeep_i    (rx_narrow_tkeep),
        .tlast_i    (rx_narrow_tlast),
        .tvalid_i   (rx_narrow_tvalid & rx_narrow_tready),
        .err_cnt_o  (tap3_err),
        .first_pos_o(tap3_pos),
        .miss_o     (tap3_miss)
    );

    //T2 values are quasi-static (saturating count + latched position): plain
    //multi-bit sync from tx_gt_clk into usr_clk is adequate for a debug readout.
    for (i = 0; i < N_BOUNDING_GRP; i++) begin: g_tap2_sync
        sync_signle_bit #(
            .SIZE      (17),
            .N_STAGE   (2),
            .INPUT_REG (0)
        ) u_tap2_sync (
            .clk_in  (tx_gt_clk),
            .clk_out (usr_clk),
            .rst     (1'b0),
            .din     (tap2_core[i][0]),
            .dout    (tap2_sync[i])
        );
    end

    always_comb begin
        tap_t1t3_dbg = {tap3_pos, tap3_err, tap1_pos, tap1_err};
        tap_t2e_dbg  = '0;
        tap_t2p_dbg  = '0;
        tap_misc_dbg = '0;
        for (int g = 0; g < N_BOUNDING_GRP && g < 4; g++) begin
            tap_t2e_dbg[g*8 +: 8] = tap2_sync[g][15:8];
            tap_t2p_dbg[g*8 +: 8] = tap2_sync[g][7:0];
            tap_misc_dbg[g]       = tap2_sync[g][16];
        end
        tap_misc_dbg[4] = tap1_miss;
        tap_misc_dbg[5] = tap3_miss;
        tap_misc_dbg[13:6]  = tap4_err;
        tap_misc_dbg[21:14] = tap4_pos;
        tap_misc_dbg[22]    = tap4_miss;
    end


    for (i = 0; i < N_BOUNDING_GRP; i++) begin
        rifl_core #(
            .N_CHANNEL      (CHANNEL_PER_GRP),
            .GT_WIDTH       (GT_WIDTH       ),
            .FRAME_WIDTH    (FRAME_WIDTH    ),
            .PAYLOAD_WIDTH  (PAYLOAD_WIDTH  ),
            .CRC_WIDTH      (CRC_WIDTH      ),
            .CRC_POLY       (CRC_POLY       ),
            .FRAME_ID_WIDTH (FRAME_ID_WIDTH ),
            .SCRAMBLER_N1   (SCRAMBLER_N1   ),
            .SCRAMBLER_N2   (SCRAMBLER_N2   ),
            .CNT_WIDTH      (FRAME_CNT_WIDTH),
            .FRAME_FREQ     (FRAME_FREQ)
        ) u_rifl_core(
            .tx_frame_clk          (tx_frame_clk          ),
            .rst                   (rst                   ),
            .tx_frame_rst          (tx_frame_rst|tx_poweron_rst),
            .tx_gt_rst             (tx_gt_rst             ),
            .rx_gt_rst             (rx_gt_rst             ),
            .rifl_core_tx_tdata    (rifl_core_tx_tdata[i] ),
            .rifl_core_tx_tkeep    (rifl_core_tx_tkeep[i] ),
            .rifl_core_tx_tlast    (rifl_core_tx_tlast[i] ),
            .rifl_core_tx_tvalid   (rifl_core_tx_tvalid[i]),
            .rifl_core_tx_tready   (rifl_core_tx_tready[i]),
            .rifl_core_rx_tdata    (rifl_core_rx_tdata[i] ),
            .rifl_core_rx_tkeep    (rifl_core_rx_tkeep[i] ),
            .rifl_core_rx_tlast    (rifl_core_rx_tlast[i] ),
            .rifl_core_rx_tvalid   (rifl_core_rx_tvalid[i]),
            .rifl_core_rx_tready   (rifl_core_rx_tready[i]),
            .tx_gt_clk             (tx_gt_clk             ),
            .rx_gt_clk             (rx_gt_clk             ),
            .gt_rx_data            (gt_rx_data_core[i]    ),
            .gt_tx_data            (gt_tx_data_core[i]    ),
            .clk_cnt               (frame_clk_cnt         ),
            .compensate            (compensate            ),
            .tx_state              (tx_state_core[i]      ),
            .rx_up                 (rx_up_core[i]         ),
            .rx_aligned_tx         (rx_aligned_tx_core[i] ),
            .rx_aligned_rx         (rx_aligned_rx_core[i] ),
            .rx_error              (rx_error_core[i]      ),
            .rx_pause_request      (rx_pause_request_core[i]),
            .rx_retrans_request    (rx_retrans_request_core[i]),
            .local_fc              (local_fc_core[i]),
            .remote_fc             (remote_fc_core[i]),
            .rx_fifo_overflow      (rx_fifo_overflow_core[i]),
            .fifo_drop_dbg         (fifo_drop_core[i]),
            .sf_ovf_dbg            (sf_ovf_core[i]),
            .sf_hwm_dbg            (sf_hwm_core[i]),
            .gb_mm_dbg             (gb_mm_core[i]),
            .tap2_dbg              (tap2_core[i]),
            .word_cnt_clr_frame    (word_clr_frame),
            .word_cnt_clr_rx       (word_clr_rx),
            .word_sent_cnt         (word_sent_core[i]),
            .word_acc_cnt          (word_acc_core[i]),
            .tx_gate_open          (qual_gate_tx),
            .qual_bad              (qual_bad_core[i])
        );
    end

    if (N_BOUNDING_GRP != 1) begin
        //The merge-input cadence monitors (rifl_slip_mon, one per bonding group) were removed
        //2026-09-28: they sampled the frame-clock receive FIFO's output into usr_clk registers
        //on every user cycle at default single-cycle timing (2.56 ns), on the same pointer->
        //multiplexer paths that the merge now captures three periods after the frame edge;
        //with the merge phase fixed by construction (clock_counter.sv PHASE) the instrument has
        //no remaining purpose and its samplers were the worst-slack endpoints of the rev31
        //build.  The status port stays, tied low, so the register map is unchanged.
        assign merge_slip_dbg = '0;
        rx_temporal_cb #(
            .DWIDTH (SPATIAL_CB_WIDTH),
            .RATIO  (N_BOUNDING_GRP)
        ) u_rx_temporal_cb(
            .clk           (usr_clk),
            .rst           (tx_usr_rst),
            .clk_cnt       (usr_clk_cnt),
            .s_axis_tdata  (rifl_core_rx_tdata),
            .s_axis_tkeep  (rifl_core_rx_tkeep),
            .s_axis_tlast  (rifl_core_rx_tlast),
            .s_axis_tvalid (rifl_core_rx_tvalid),
            .s_axis_tready (rifl_core_rx_tready),
            .m_axis_tdata  (rx_narrow_tdata),
            .m_axis_tkeep  (rx_narrow_tkeep),
            .m_axis_tlast  (rx_narrow_tlast),
            .m_axis_tvalid (rx_narrow_tvalid),
            .m_axis_tready (rx_narrow_tready),
            .lane_take     (rx_lane_take)
        );
    end
    else begin
        assign rx_lane_take[0] = rx_narrow_tvalid & rx_narrow_tready;
        assign merge_slip_dbg = '0;
        assign rx_narrow_tdata = rifl_core_rx_tdata[0];
        assign rx_narrow_tkeep = rifl_core_rx_tkeep[0];
        assign rx_narrow_tlast = rifl_core_rx_tlast[0];
        assign rx_narrow_tvalid = rifl_core_rx_tvalid[0];
        assign rifl_core_rx_tready[0] = rx_narrow_tready;
    end

    rx_axis_conv #(
        .DWIDTH_IN   (SPATIAL_CB_WIDTH),
        .DWIDTH_OUT  (USER_WIDTH)
    ) u_rx_axis_conv(
        .clk           (usr_clk),
        .rst           (tx_usr_rst),
        .s_axis_tdata  (rx_narrow_tdata),
        .s_axis_tkeep  (rx_narrow_tkeep),
        .s_axis_tlast  (rx_narrow_tlast),
        .s_axis_tvalid (rx_narrow_tvalid),
        .s_axis_tready (rx_narrow_tready),
        .m_axis_tdata  (m_axis_tdata),
        .m_axis_tkeep  (m_axis_tkeep),
        .m_axis_tlast  (m_axis_tlast),
        .m_axis_tvalid (m_axis_tvalid),
        .m_axis_tready (m_axis_tready)
    );

    always_ff @(posedge tx_frame_clk) begin
        if (&rx_aligned_tx)
            tx_poweron_rst <= 1'b0;
    end

    assign clock_active = tx_usr_clk_active & rx_usr_clk_active;

//gt
    for (i = 0; i < N_BOUNDING_GRP; i++) begin
        for (j = 0; j < CHANNEL_PER_GRP; j++) begin
            assign gt_tx_data[i*CHANNEL_PER_GRP+j] = gt_tx_data_core[i][j] ^ gt_bit_error[(i*CHANNEL_PER_GRP+j+1)*GT_WIDTH-1-:GT_WIDTH];
            assign gt_rx_data_core[i][j] = gt_rx_data[i*CHANNEL_PER_GRP+j];
        end
    end


//stats
    for (i = 0; i < N_BOUNDING_GRP; i++) begin
        for (j = 0; j < CHANNEL_PER_GRP; j++) begin
            assign tx_state[i*CHANNEL_PER_GRP+j] = tx_state_core[i][j];
            assign rx_aligned_tx[i*CHANNEL_PER_GRP+j] = rx_aligned_tx_core[i][j];
            assign rx_aligned_rx[i*CHANNEL_PER_GRP+j] = rx_aligned_rx_core[i][j];
            assign rx_up[i*CHANNEL_PER_GRP+j] = rx_up_core[i][j];
            assign rx_error[i*CHANNEL_PER_GRP+j] = rx_error_core[i][j];
            assign rx_fifo_overflow[i*CHANNEL_PER_GRP+j] = rx_fifo_overflow_core[i][j];
            assign fifo_drop_dbg[i*CHANNEL_PER_GRP+j] = fifo_drop_core[i][j];
            assign sf_ovf_dbg[i*CHANNEL_PER_GRP+j] = sf_ovf_core[i][j];
            assign gb_mm_dbg[i*CHANNEL_PER_GRP+j] = gb_mm_core[i][j];
            assign sf_hwm_dbg[(i*CHANNEL_PER_GRP+j)*8 +: 8] = sf_hwm_core[i][j];
            assign rx_pause_request[i*CHANNEL_PER_GRP+j] = rx_pause_request_core[i][j];
            assign rx_retrans_request[i*CHANNEL_PER_GRP+j] = rx_retrans_request_core[i][j];
            assign local_fc[i*CHANNEL_PER_GRP+j] = local_fc_core[i][j];
            assign remote_fc[i*CHANNEL_PER_GRP+j] = remote_fc_core[i][j];
            assign qual_bad[i*CHANNEL_PER_GRP+j] = qual_bad_core[i][j];
        end
    end

    assign rx_aligned = rx_aligned_tx;
    for (i = 0; i < N_CHANNEL; i++) begin
        assign tx_state_init[i] = tx_state[i] == 3'd0;
        assign tx_state_send_pause[i] = tx_state[i] == 3'd1;
        assign tx_state_pause[i] = tx_state[i] == 3'd2;
        assign tx_state_retrans[i] = tx_state[i] == 3'd3;
        assign tx_state_send_retrans[i] = tx_state[i] == 3'd4;
        assign tx_state_normal[i] = tx_state[i] == 3'd5;
    end
//word accounting (coreRev 36, 2026-10-14).  Four points per lane, so a lost word can be placed:
//distributor hand-off, first send, acceptance at the far frame checker, merge take.  Points 0 and
//3 count in usr_clk; point 1 counts in tx_frame_clk and point 2 in rx_gt_clk (inside rifl_core),
//and both cross into usr_clk as gray code.  Every counter steps by at most one per clock of its
//own domain, which is what the gray crossing needs; the chained values are exact once traffic
//has stopped.  Kept after every other generate construct of this module so the automatic names
//of the existing unnamed generate blocks do not change.
    always_ff @(posedge usr_clk) word_clr_usr <= word_cnt_clr;
    xpm_cdc_single #(.DEST_SYNC_FF(4), .INIT_SYNC_FF(0), .SIM_ASSERT_CHK(0), .SRC_INPUT_REG(0))
        u_word_clr_frame (.src_clk(1'b0), .src_in(word_cnt_clr), .dest_clk(tx_frame_clk), .dest_out(word_clr_frame));
    xpm_cdc_single #(.DEST_SYNC_FF(4), .INIT_SYNC_FF(0), .SIM_ASSERT_CHK(0), .SRC_INPUT_REG(0))
        u_word_clr_rx (.src_clk(1'b0), .src_in(word_cnt_clr), .dest_clk(rx_gt_clk), .dest_out(word_clr_rx));
    logic [31:0] word_hand_cnt [N_BOUNDING_GRP-1:0];
    logic [31:0] word_take_cnt [N_BOUNDING_GRP-1:0];
    always_ff @(posedge usr_clk) begin
        for (int g = 0; g < N_BOUNDING_GRP; g++) begin
            if (tx_usr_rst | word_clr_usr) begin
                word_hand_cnt[g] <= '0;
                word_take_cnt[g] <= '0;
            end
            else begin
                if (tx_lane_take[g]) word_hand_cnt[g] <= word_hand_cnt[g] + 1'b1;
                if (rx_lane_take[g]) word_take_cnt[g] <= word_take_cnt[g] + 1'b1;
            end
        end
    end
    logic [31:0] word_sent_usr [N_BOUNDING_GRP-1:0][CHANNEL_PER_GRP-1:0];
    logic [31:0] word_acc_usr  [N_BOUNDING_GRP-1:0][CHANNEL_PER_GRP-1:0];
    for (i = 0; i < N_BOUNDING_GRP; i++) begin: g_word_cdc
        for (j = 0; j < CHANNEL_PER_GRP; j++) begin: g_ch
            xpm_cdc_gray #(.DEST_SYNC_FF(4), .INIT_SYNC_FF(0), .REG_OUTPUT(1), .SIM_ASSERT_CHK(0),
                           .SIM_LOSSLESS_GRAY_CHK(0), .WIDTH(32))
                u_sent_cdc (.src_clk(tx_frame_clk), .src_in_bin(word_sent_core[i][j]),
                            .dest_clk(usr_clk), .dest_out_bin(word_sent_usr[i][j]));
            xpm_cdc_gray #(.DEST_SYNC_FF(4), .INIT_SYNC_FF(0), .REG_OUTPUT(1), .SIM_ASSERT_CHK(0),
                           .SIM_LOSSLESS_GRAY_CHK(0), .WIDTH(32))
                u_acc_cdc  (.src_clk(rx_gt_clk), .src_in_bin(word_acc_core[i][j]),
                            .dest_clk(usr_clk), .dest_out_bin(word_acc_usr[i][j]));
        end
    end
    //points 0 and 3 are per bonding group; with one lane per group (this project) that is per lane
    for (i = 0; i < 4; i++) begin: g_word_out
        if (i < N_CHANNEL) begin: g_on
            assign lane_word_cnt_dbg[(i*4+0)*32 +: 32] = word_hand_cnt[i/CHANNEL_PER_GRP];
            assign lane_word_cnt_dbg[(i*4+1)*32 +: 32] = word_sent_usr[i/CHANNEL_PER_GRP][i%CHANNEL_PER_GRP];
            assign lane_word_cnt_dbg[(i*4+2)*32 +: 32] = word_acc_usr [i/CHANNEL_PER_GRP][i%CHANNEL_PER_GRP];
            assign lane_word_cnt_dbg[(i*4+3)*32 +: 32] = word_take_cnt[i/CHANNEL_PER_GRP];
        end
        else begin: g_off
            assign lane_word_cnt_dbg[i*128 +: 128] = '0;
        end
    end
endmodule
