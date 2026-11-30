# Simulation

Self-checking benches for the core, run with the Vivado simulator. They need Vivado, tested with 2019.1
update 3, and Python 3 for the two-core bench.

```sh
source <Vivado install>/settings64.sh
sim/run.sh                          # every bench
sim/run.sh pair_traffic axis_conv   # only the named benches
sim/run.sh -l                       # list the benches
sim/run.sh axis_conv +SEED=7        # arguments that start with + go to the benches as plusargs
```

`run.sh` prints one line per bench: its name, PASS or FAIL, and the wall-clock seconds. A bench passes
when its log has all of its own verdict lines and no line containing FAIL, Fatal, ERROR or Error. Each
bench's log is `sim/work/<bench>.log`. The exit status is the number of benches that failed.

With Vivado 2019.1 update 3, all 12 benches passed in one run of 449 s: `axis_conv` took 147 s, the four
two-core benches 41 to 69 s each, the first of them including their shared compile, and the rest 11 to
20 s each.

## Single-module benches

These are in `unit/`.

| Bench | What it checks |
| --- | --- |
| `axis_conv` | The two width converters between the 256-bit user words and the 240-bit frame payload, each alone and back to back. Every byte is compared with a reference model. The packets are structured packets of 1 to 18 beats, a single set bit walked across every bit and every partial last beat, the same with gaps and backpressure, random packets under three gap and backpressure settings, and recovery after abandoned packets and resets. Plusargs: `+MAXL`, `+NRAND`, `+SEED`, `+QUICK=1`. |
| `async_fifo` | The per-lane receive buffer that moves received words from the receive transceiver clock onto the core's own transmit transceiver clock, used as the core uses it: 66-bit words, 32 deep, both clocks at the same frequency with a fixed phase, and a writer with no flow control. Over 200,000 words, no word is duplicated, reordered or skipped, and the overflow flag stays clear. |
| `async_fifo_reset` | The same, with a reset in the middle of the run: no duplicated or reordered words, and the overflow flag is clear after the reset. |
| `async_fifo_stall` | The same, with the reader stopped for 200 clocks, so the buffer overflows. Words are dropped only forward, none is duplicated or reordered, and the overflow flag sets and stays set. |
| `bringup_ctrl` | The bring-up controller against a model of the transceiver wizard and four lanes, with its timers shortened and their order kept. 32 scenarios: the first bring-up, a partner that is dark or comes and goes, short drops, lanes that flap and the move to the slow retry rate, a calibration that never finishes, the enable switch, and the realignment after every reset. |
| `cal_retrig` | The calibration retrigger: no pulse when disabled, exactly one pulse on a healthy link, retries up to its limit on a link that never comes up, and a pulse from the arm timeout when calibration never finishes. |
| `gearbox_shadow` | The receive gearbox and its shadow copy in lockstep: 100,000 frames with no mismatch, a forced corruption of the shadow detected, and the two copies agreeing again afterwards. |
| `prbs_tap` | The debug pattern checker, in both of its modes: on the 240-bit stream after the transmit width converter, regrouped into user words, and directly on 256-bit user words. No errors over 100,000 beats in either mode, and one injected bit flip detected in each, at its exact bit position in the direct mode. |

## Two-core bench

`pair/tb_rifl_pair.sv` joins two complete cores, A and B, four lanes each, lane for lane at the 64-bit
transceiver word. Each core's transmit word becomes the other core's receive word. The transceivers are
left out: `pair/mk_nogt.py` writes a copy of `ip_repo/rtl/rifl/top/RIFL.sv` without them before every
compile, so the bench always tests the current core. The script stops if `RIFL.sv` changes where it
edits. The two transmit clocks have periods of 2.5600 and 2.5602 ns, 78 ppm apart, so the clock-compensation idle frames are exercised.
Pattern generators and checkers run on both user ports. `SIM_SPEED_UP` shortens the core's long
counters, so the lanes are up after about 16 µs of simulated time.

The bench does not include the transceivers or the bring-up controller, which sits inside the
transceiver wrapper. `bringup_ctrl` tests the controller. The example design's simulation, in the main
README, runs the core with transceiver models.

| Bench | Scenario |
| --- | --- |
| `pair_traffic` | Nothing injected. Traffic is clean in both directions, and the receive check opens with no realignment. |
| `pair_check_off` | The receive check is off. Its status reads off with its gate open, no realignment is requested, and traffic is clean. |
| `pair_bad_lane` | On lane 2 from A to B, one bit is flipped every 64 words until B's second realignment request. B makes exactly two requests, at least the check's hold-off apart, and A makes none. B records lane 2, and traffic afterwards is clean both ways. |
| `pair_end_reset` | Core A alone is reset for 5 µs while B receives nothing. B's check closes and opens again without a realignment, A's check passes after its reset without one, and traffic flows again both ways. |

With the check on, no lane of either core may send a user word before both receive checks have passed
once; the bench checks this every management clock. The verdict line is `RXQUAL PASS`. The bench has more scenarios, selected by plusargs and
described in its header: one bit flipped every N words, word-counter checks and traffic that starts at the
core reset.
