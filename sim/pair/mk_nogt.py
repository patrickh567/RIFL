#!/usr/bin/env python3
"""Generate rifl_nogt.sv, the core without its transceivers, from ip_repo/rtl/rifl/top/RIFL.sv.

    mk_nogt.py <output file>

sim/run.sh runs this before every compile of the two-core bench, so the bench always tests the
current RIFL.sv.  Each change below asserts the text it replaces, so a change to RIFL.sv that this
script does not know about stops the run instead of producing a different core.

Only the transceiver boundary changes:
  1. the module name RIFL becomes rifl_nogt;
  2. the serial and reference-clock ports are replaced by the two transceiver source clocks, the two
     clock-buffer resets and a flat 64-bit word in and out per lane;
  3. the reference-clock input buffer and the transceiver wrapper instance are deleted and replaced by
     direct assignments.  The wrapper's status outputs read 0, its lock and phase-alignment outputs
     read 1, and the alignment helper's done comes from the bench, which also receives the core's
     realignment request;
  4. a bench-only term is ORed into the transmit-side user-domain reset, so the bench can pulse it.

Everything else is the core's own RTL, unchanged: the clock buffers and their dividers, the clock
counters, the reset generator, the clock-compensation block, the bonding-group cores, the temporal
split and merge, the 256-to-240-bit converters, the receive check before user traffic and the debug
taps.  The bring-up controller lives inside the transceiver wrapper, so this bench does not include
it; unit/tb_bringup_ctrl.sv tests it.
"""
import pathlib
import re
import sys

if len(sys.argv) != 2:
    sys.exit("usage: mk_nogt.py <output file>")
SRC = pathlib.Path(__file__).resolve().parents[2] / "ip_repo" / "rtl" / "rifl" / "top" / "RIFL.sv"
DST = pathlib.Path(sys.argv[1])

t = SRC.read_text()

assert "module RIFL #" in t
t = t.replace("module RIFL #", "module rifl_nogt #", 1)

old_ports = """    input logic gt_ref_clk_p,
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
"""
new_ports = """//transceiver boundary (bench): source clocks + clock-buffer resets in place of the
//serial pins and the reference-clock pins.  tx_gt_src_clk_i is this core's own
//transmit transceiver source clock; rx_gt_src_clk_i is the clock recovered from the
//far end's transmitted bit stream (in the bench, the far end's transmit source clock).
    input logic tx_gt_src_clk_i,
    input logic rx_gt_src_clk_i,
    input logic tx_gt_clk_rst_i,
    input logic rx_gt_clk_rst_i,
//bench only: an extra term ORed into the DISTRIBUTED transmit-side user-domain
//reset, so the bench can pulse that reset for a chosen number of user clocks
//while traffic flows.  Nothing else in the core is changed by it.
    input logic dbg_usr_rst_i,
//bench only: the alignment helper's done, which the bench models, and the realignment
//request line that would go into the transceiver wrapper
    input logic cal_done_i,
    output logic realign_req_o,
    input logic init_clk,
    input logic rst,
    input logic gt_rst,
//clk out
    output logic usr_clk,
    output logic tx_frame_clk_o,
    output logic rx_frame_clk_o,
    output logic tx_gt_clk_o,
    output logic rx_gt_clk_o,
//transceiver word interface, one 64-bit word per lane, flattened
    output logic [GT_WIDTH*N_CHANNEL-1:0] gt_tx_word_o,
    input  logic [GT_WIDTH*N_CHANNEL-1:0] gt_rx_word_i,
"""
assert old_ports in t, "RIFL.sv port list changed: update old_ports"
t = t.replace(old_ports, new_ports, 1)

# drop the reference clock input buffer
ibuf = re.search(r"//external clock buffer\n    IBUFDS_GTE4 #\(.*?\n    \);\n", t, re.S)
assert ibuf, "RIFL.sv reference clock buffer changed"
t = t[:ibuf.start()] + t[ibuf.end():]

# drop the transceiver wrapper, substitute the bench boundary.  Every output of the wrapper
# (ttcl/gt_core.ttcl) is driven here: source clocks, clock-buffer resets, receive words,
# calibration and lock flags, and the three bring-up status words.
gtw = re.search(r"//gt\n    rifl_gt_wrapper #\(.*?\n    \);\n", t, re.S)
assert gtw, "RIFL.sv transceiver wrapper instance changed"
assert ".bringup_status3   (gt_bringup_status3)" in gtw.group(0), "transceiver wrapper outputs changed"
repl = """//transceiver boundary (bench substitution for rifl_gt_wrapper)
    assign tx_gt_src_clk    = tx_gt_src_clk_i;
    assign rx_gt_src_clk    = rx_gt_src_clk_i;
    assign tx_gt_clk_rst    = tx_gt_clk_rst_i;
    assign rx_gt_clk_rst    = rx_gt_clk_rst_i;
    assign gt_cal_dbg        = {4'b0, cal_done_i};
    assign gt_cdrlock_dbg     = '1;
    assign gt_phaligndone_dbg = '1;
    assign realign_req_o      = gt_realign_req_any;
    assign gt_bringup_status  = 32'b0;
    assign gt_bringup_status2 = 32'b0;
    assign gt_bringup_status3 = 32'b0;
    assign tx_frame_clk_o = tx_frame_clk;
    assign rx_frame_clk_o = rx_frame_clk;
    assign tx_gt_clk_o    = tx_gt_clk;
    assign rx_gt_clk_o    = rx_gt_clk;
    for (genvar gi = 0; gi < N_CHANNEL; gi++) begin: g_gt_word
        assign gt_tx_word_o[gi*GT_WIDTH +: GT_WIDTH] = gt_tx_data[gi];
        assign gt_rx_data[gi] = gt_rx_word_i[gi*GT_WIDTH +: GT_WIDTH];
    end
"""
t = t[:gtw.start()] + repl + t[gtw.end():]

# bench-only pulse term on the distributed transmit-side user-domain reset
a = "        assign tx_usr_rst = tx_usr_rst_r;"
assert a in t, "RIFL.sv transmit user reset changed"
t = t.replace(a, "        assign tx_usr_rst = tx_usr_rst_r | dbg_usr_rst_i;", 1)
b = "        assign tx_usr_rst = tx_frame_rst|tx_poweron_rst;"
assert b in t, "RIFL.sv transmit user reset changed"
t = t.replace(b, "        assign tx_usr_rst = tx_frame_rst|tx_poweron_rst|dbg_usr_rst_i;", 1)

DST.write_text(t)
print("mk_nogt.py: wrote", DST, len(t), "bytes from", SRC.name)
