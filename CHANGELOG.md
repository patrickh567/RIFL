# Changes

Changes to the core from upstream [swift-link/RIFL](https://github.com/swift-link/RIFL), by core revision,
newest first. Upstream ends at revision 2. Where one entry spans several revisions, the ones in between
were intermediate steps. The measured results are in the README.

## 43

- Comments only: the constraint template and the debug pattern checker name files of this repository.
- The unused merge slip monitor source leaves the package. The packaged core is unchanged.

## 42: packaging

- With the bring-up inputs left unconnected, the core runs the bring-up it was tested with: the bring-up
  controller with its loss trigger and its realignment after every reset, the receive check with a window
  of 2^24 management clocks, and silent transmitters while the transceiver reset is held.
- The status ports and the debug and control ports are optional and hidden by default. Hidden inputs are
  tied to the settings above inside the generated wrapper.
- The package declares the XPM libraries the core uses.
- Two constraints the core needs moved from the test design into the core's own template: the transmit
  split buffer's write side timed at the full frame period, and the reset nets kept off global clock
  buffers. The post-route check works in any design that contains the core.
- The example design's simulation sets the bring-up it can simulate. The repository gains a README, the
  license, and self-checking benches in `sim/`.

## 41

- While the transceiver reset is held, every lane's transmitter is electrically idle, so the far end loses
  signal as it would from a partner that is reset, unconfigured or powered down. Before, the transmitters
  kept sending until the reset was released.

## 40

- The bring-up controller runs one more receive alignment after its own bring-up and whenever it sees the
  far end reset. It gains a third status word.

## 39

- Receive check before user traffic: after every reset, and whenever a lane's up flag drops, user data is
  held until a window passes with no bad frame received. A bad frame starts one receive alignment, and the
  check begins again. The check also waits for the bring-up controller to finish.

## 38

- The content of 37 under a new number, so that builds refresh the core.

## 37

- Each lane's clock recovery lock and phase alignment done are brought out, observe only.
- Software can request one receive alignment, or a reset of the receive side alone.

## 36

- Four word counters per lane, for locating a lost word: words handed to the lane, words sent for the first
  time, frames accepted by the frame checker, and words the merge took.

## 35

- The clock compensation block's registers take synchronized resets instead of the raw core reset.

## 34

- Each clock domain gets its own reset synchronizer, released on that domain's clock, with replicated
  fan-out registers. The receive buffer's read side takes the transmit clock's reset.
- The constraint exceptions were audited, and several multicycles and cuts that did not match the logic
  were removed.

## 31 to 33

- The multicycle constraints between the frame clock and the user clock are derived from the phase of the
  counter that marks each frame edge, and that counter's zero moved to the middle of the frame. A post-route
  check confirms the timing these constraints depend on.
- The merge slip monitor is no longer instantiated.

## 23 to 30

- Bring-up controller: it waits for proof that the far end is transmitting, resets the receive side, runs
  the lane alignment and requires all lanes up for 10.5 ms, retrying up to a limit and then at a slow rate.
  If the link drops four times within about 2.7 s, it runs the bring-up again.
- Calibration retrigger, which guarantees a second alignment calibration; the controller supersedes it.

## 22

- The transceivers' alignment calibration done and error flags, and clock recovery stability, are brought
  out.

## 20 to 21

- The blanket multicycle constraints between clock domains are replaced by six constraints scoped to the
  registers that need them, and the transfers into the frame-edge counters keep default timing.
- Gearbox shadow: a second receive gearbox runs in lockstep with the first and flags any difference.

## 13 to 19

- Observe-only instruments: pattern checker taps, a receive buffer drop probe and the merge slip monitor.
- Fixes found on the way: a dead branch in the receive gearbox and a truncated constant in the transmit
  controller.

## 11 to 12

- The receive buffer that moves received words onto the local clock is rebuilt on `xpm_fifo_async`. An
  overflow or underflow sets a sticky flag and makes the far end resend.
- The merge gate added in 10 is removed again.

## 6 to 10

- The clock dividers of each core are phase-aligned with `BUFG_GT_SYNC`, so the divided clocks start in the
  same relation after every reset.
- A gate on the receive merge, removed again in 12.

## 3 to 5

- Fixed-rate clock compensation: every link inserts one idle frame every 1,024 frames. The measured clock
  drift is kept as telemetry only.
- An overflow of the receive buffer makes the far end resend.

## 2

- Upstream's last revision, with one fix: a loop around a constant assignment in `RIFL.sv` drove the
  transceiver bit-error signal from several places.
