# RIFL

RIFL is a low-latency, lossless link layer for Xilinx UltraScale+ GTH and GTY transceivers, packaged as a
Vivado IP. It bonds up to four transceiver lanes into one link, carries user data as AXI4-Stream, checks every
frame and resends any frame that arrives damaged.

This repository continues [swift-link/RIFL](https://github.com/swift-link/RIFL) by Qianfeng (Clark) Shen. It
adds a bring-up that recovers on its own after a reset of either end, fixes for data corruption found on
hardware, and packaging that works in any design: its own timing constraints, a post-route check, safe
defaults and optional debug ports.

## Tested configuration

| Setting | Tested value |
| --- | --- |
| Transceiver type | GTY |
| Lanes per link | 4 |
| Line rate per lane | 25 Gb/s |
| Reference clock | 156.25 MHz |
| Management clock, `init_clk` | 100 MHz |
| Frame width and user width | 256 bits each |
| Transceiver width | 64 bits |
| Maximum cable length setting | 20 m |
| Device | Virtex UltraScale+ VU47P, `xcvu47p-fsvh2892-3-e` |
| Vivado | 2019.1, update 3 |

The test board carries four cores, linked in pairs by optical fiber between transceiver quads. The quads of
one of the two pairs run from separate reference oscillators. Other configurations have not been tested with
these changes.

Measured on that board:

- One reset, then 60 minutes of traffic: every minute was clean on all four links, and every word sent was
  received. Each direction carried 92.65 to 92.68 Gb/s of user data. For 64-beat packets that is the
  ceiling of a 4 x 25 Gb/s link, 92.66 Gb/s: 240 of every 256 bits carry data, one frame in 1,024 is an idle
  frame, and the last word of each packet is partly empty.
- 256 resets in the reset order that used to fail, each followed by 10 s of traffic: all clean, on
  coreRevision 41 and again on coreRevision 42.
- 1,000 resets, each followed by 10 s of traffic: no frame-check failure, no wrong word, every word
  accounted for.

The 60-minute run is from coreRevision 41 and the 1,000 resets from coreRevision 40, before the silent
transmitters were added. coreRevision 42 changes the packaging and where the constraints live, not what the
core does, and coreRevision 43 changes only comments.

## Quick start

1. Add `ip_repo` to the IP catalog: **Settings > IP > Repository**, or

   ```tcl
   set_property ip_repo_paths <this repository>/ip_repo [current_project]
   update_ip_catalog
   ```

2. Create the core, **RIFL** in the catalog, and set the transceiver type and the number of lanes first. The
   list of transceiver locations depends on them. Then set the locations, the line rate, the reference and
   management clock frequencies, the frame and user widths, and the maximum cable length in meters.

   The core keeps upstream's identity, `clarkshen.com:user:RIFL:1.0`, at a higher core revision, so Vivado
   shows it as a newer revision of upstream's core.

3. Connect it:

   | Port | What to connect |
   | --- | --- |
   | `gt_ref` | the transceiver reference clock, differential, at the configured frequency |
   | `init_clk` | a free-running management clock at the configured frequency; it must run before and during reset |
   | `rst` | active high; resets the RIFL logic |
   | `gt_rst` | active high; resets the transceivers and the bring-up controller. Assert both for a full reset |
   | `rifl_gt` | the serial pins |
   | `gt_loopback_in` | three bits per lane, the transceivers' loopback mode: 0 for normal operation |
   | `usr_clk` | output: the clock of the user interface, 390.625 MHz in the tested configuration |
   | `s_axis`, `m_axis` | AXI4-Stream transmit and receive on `usr_clk`, with `tkeep` and `tlast` |
   | `rifl_stat` | per-lane status: up, aligned, error, transmitter state, flow control and resend requests. Optional to connect |

4. Constrain the two clock inputs in your design's constraints. The core's own clock definitions apply only
   to its out-of-context synthesis. Place the reference clock on the reference clock pins of a quad that
   serves your transceiver locations, and create its clock at the reference frequency. Create a clock on the
   management clock's input as well, unless it comes from an MMCM or PLL in your design:

   ```tcl
   set_property PACKAGE_PIN <P pin> [get_ports <reference clock P port>]
   set_property PACKAGE_PIN <N pin> [get_ports <reference clock N port>]
   create_clock -period <reference clock period, ns> [get_ports <reference clock P port>]
   create_clock -period <management clock period, ns> [get_ports <management clock port>]
   ```

   The example design's `example.xdc` does both, and works out the reference clock pins from the configured
   transceiver locations.

5. Add the post-route check to every implementation run that contains the core:

   ```tcl
   set_property STEPS.ROUTE_DESIGN.TCL.POST [file normalize <this repository>/scripts/post_route_counter_guard.tcl] [get_runs impl_1]
   ```

   The core brings its own timing constraints. Several of them are right only while the transfer into the
   counter that tells the fast-clock logic where each frame starts keeps its default timing. The check stops
   the run if anything in your design changes that: a false path, a datapath-only maximum delay, or an asynchronous clock group that
   separates the core's own clocks. It also confirms that the core's constraints took effect. It reads timing
   only and changes nothing.

6. Nothing else to set: the package declares the XPM libraries the core uses.

The core's user-clock logic runs at 390.625 MHz. On the tested device each core, with everything attached to
it, was kept in its own placement region next to its transceiver quad.

## Optional ports

The interface above is always present. Two settings in the core's **Optional Ports** group add more; both are
off by default.

| Setting | Adds |
| --- | --- |
| Show Status Ports, `STATUS_PORTS` | 7 outputs: the bring-up controller's three status words, the receive check's status word, two clock-compensation telemetry outputs, and the per-lane receive-buffer overflow flags |
| Show Debug and Control Ports, `DEBUG_PORTS` | 13 debug outputs: datapath taps, per-lane word counters, transceiver lock, alignment and calibration flags, buffer probes. 10 control inputs: the five bring-up switches, the receive check's window, the software realignment and receive-reset requests, the word-counter clear and the calibration retrigger |

While the debug and control ports are hidden, the inputs are tied inside the generated wrapper to the tested
settings: all five bring-up switches on, a receive check window of 2^24 management clocks, no software
requests, and the word-counter clear and the calibration retrigger off. None of these inputs needs
connecting in a default instance, in a block design or in RTL. With Show Debug and
Control Ports on, drive all ten inputs yourself.

The bit fields of the status words are given in the port comments of `rtl/rifl/top/RIFL.sv` and in
`rtl/utils/rifl_bringup_ctrl.sv`.

## How the link comes up

- After a reset, the bring-up controller waits until the far end is transmitting. It then resets the
  receive side, runs the transceivers' lane alignment and requires all lanes to stay up for 10.5 ms,
  retrying until they do. If the link later drops four times within about 2.7 s, it runs the bring-up
  again.
- After its own bring-up, and whenever it sees the far end reset, the controller runs one more receive
  alignment.
- The receive check holds user data back until 2^24 management clocks, 168 ms at 100 MHz, pass with no bad
  frame received. A bad frame starts one receive alignment and the check begins again. So user data starts
  at least 168 ms after the lanes come up.
- While `gt_rst` is held, the core's transmitters are electrically idle, so the far end sees the outage.
- Each link inserts one idle frame every 1,024 frames, about ten times the largest expected difference
  between two reference clocks, so the receive buffer that crosses into the local clock does not fill. An
  overflow, if one happened, would make the far end resend.

## Example design

In Vivado, right-click the core and choose **Open IP Example Design**.

- **Hardware.** One core in the transceivers' near-end loopback, with a traffic generator and checker,
  virtual I/O for control and an integrated logic analyzer. The reference clock pins are derived from the
  configured transceiver locations. Set the management clock pins and their I/O standard in `example.xdc`
  for your board.
- **Simulation.** The testbench loops the serial pins back. It runs a correctness test, a bandwidth and
  latency test for ten packet sizes, and a reliability test with injected bit errors. It runs the original
  bring-up, with the bring-up controller off: the controller's timers are 2.6 ms to tens of milliseconds,
  too long to simulate with transceiver models. The receive check stays on with a 2^8-clock window.
- With Vivado 2019.1 and the tested configuration, the example project opens and both block designs validate
  and generate. The hardware example was built for the test board and run there. On that board the
  management clock comes from a 200 MHz oscillator, so the build replaced the example's management-clock
  input buffer with a clocking wizard that divides it to 100 MHz. Routing missed timing by 28 ps; one post-route
  pass of `phys_opt_design -directive AggressiveExplore` met it.
- On the board, the link was up at the first status read after programming, and every traffic run passed:
  no mismatch, and every packet sent was received. Random sizes of 1 to 2,048 bytes ran three ways, 200,000
  packets each: with no backpressure, at 92.35 Gb/s; with 30 percent backpressure; and with 60 percent idle
  cycles and 30 percent backpressure. The ten fixed sizes of 30 to 300 bytes, 1,000,000 packets each, all ran
  at 93.66 Gb/s, with 102.4 ns of latency at 30 bytes and 105.0 ns from 60 bytes up. After a full reset
  through the example's reset controls, the link came back up and a random-size run passed.
- In simulation, all lanes were up and ready for traffic after 42 µs of simulated time. The correctness test
  and all ten bandwidth and latency tests passed. The testbench reported 93.5 to 93.8 Gb/s and 102 to 105 ns
  of latency from the transmit user port to the receive user port, with no fiber or cable in the loop. All
  three bit-error tests passed. The 10^-5 test was run on its own: at that rate each lane saw 200 to 216
  frame-check failures, every one resent, and the test takes about 1.1 ms of simulated time. The whole
  testbench needs about 1.7 ms of simulated time; at about 3.5 s of wall time per simulated microsecond,
  that is about 100 minutes.

## Simulation

`sim/` holds self-checking benches for the Vivado simulator. Six test parts of the core on their own: the
width converters, the per-lane receive buffer, the bring-up controller, the calibration retrigger, the
receive gearbox shadow and the debug pattern checker. A seventh joins two complete cores, with the
transceivers left out, and runs traffic both ways in four scenarios: no fault, the receive check off, a
damaged lane, and one end reset. With Vivado's settings sourced, `sim/run.sh` makes 12 runs, the receive
buffer in three modes and the two-core bench in its four scenarios, and prints PASS or FAIL for each.
With Vivado 2019.1 all 12 passed, in 449 s. `sim/README.md` describes each bench.

## Known limits

- Tested on one board, where each link joins two transceiver quads of the same FPGA over fiber. Not tested
  between two boards, or in any configuration other than the one above, and only with Vivado 2019.1.
- Latency was measured on hardware only in the example's near-end loopback, from the transmit user port to
  the receive user port: 102.4 to 105.0 ns.
- The transmit path is 5.12 ns longer than it needs to be: the transmit width converter takes its word two
  user clock periods later than necessary. A fix, which moves the load timing of both width converters, is
  designed but not applied.
- After the far end returns from a reset, the bring-up controller can skip its own receive alignment when
  the receive check already ran one during the far end's restart. In 256 resets of the reset order that
  showed this, it did not occur on coreRevision 41 or 42.
- The resend window is sized from the maximum cable length setting, assuming 80 ns of transceiver latency
  each way and 3.34 ns per meter, the speed of light in a vacuum. Signals in fiber or copper travel about a
  third slower, so set it above the real length. Only a 20 m setting was tested.

## Changes

[CHANGELOG.md](CHANGELOG.md) lists the changes from upstream by core revision.

## License

MIT; see [LICENSE.md](LICENSE.md). Original work copyright 2021 swift-link, author Qianfeng (Clark) Shen.
Changes copyright 2026 Patrick.
