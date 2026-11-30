#MIT License
#
#Copyright (c) 2026 Patrick
#
#Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions:
#
#The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.
#
#THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
#
# post_route_counter_guard.tcl -- post-route check for any design that uses the RIFL core.
#
# HOW TO USE.  Make it the post-route hook of every implementation run that contains RIFL cores:
#
#   set_property STEPS.ROUTE_DESIGN.TCL.POST [file normalize <RIFL>/scripts/post_route_counter_guard.tcl] [get_runs impl_1]
#
# It can also be sourced in a Vivado session with a routed design or checkpoint open.  It finds every
# RIFL core by its module name (REF_NAME or ORIG_REF_NAME RIFL; an out-of-context IP build renames
# the module to <ip>_RIFL and keeps RIFL as ORIG_REF_NAME), checks each one, prints one
# COUNTER_HOP_GUARD line per check and stops the run with an error if any check fails.  It reads
# timing and netlist properties only; it changes nothing.  Verified on Vivado 2019.1.3.
#
# WHY.  The core's multicycle exceptions (ip_repo/ttcl/impl_xdc.ttcl, RIFL_XDC-1..6 and the transmit
# split buffers' write side, RIFL_XDC-11) are derived from where the counter that tells the fast-clock
# logic where each frame starts puts its zero (rtl/utils/clock_counter.sv, PHASE).  That position is
# fixed only because the transfer of the frame-clock flag into each counter, slow_flag -> fast_flag[0],
# keeps default single-cycle timing: setup to the next fast edge, hold at the lined-up edge.  A
# design-level false path, a -datapath_only max delay or an asynchronous clock group that reaches that
# transfer removes its check, and nothing else in the flow would notice.  The core's constraint
# templates cannot stop a build when a pattern matches nothing, so this script also confirms, after
# routing, that every exception and property the templates set took effect.
#
# CHECKS, per core.
#  1. Counter transfers: every one carries no exception, has a setup requirement of exactly one fast
#     period, and meets setup and hold.  At least as many transfers as counter instances.
#  2. Derived multicycle groups RIFL_XDC-1..6 and RIFL_XDC-11: sampled setup paths carry a multicycle
#     exception with the requirement the template intends, N fast periods, with N computed from the
#     ratio of the frame period to the fast period by the template's own formula.  The user-clock
#     groups (3..6, 11) exist only when the core has a user-clock counter.
#  3. Single-bit synchronizer first stages are false-pathed, except the two whose clocks are related
#     (u_tap2_sync, sync_gb_mm), which must stay timed.
#  4. RIFL_XDC-7: the transmit frame-domain reset release is timed into its consumers, and its net
#     touches no clock buffer.
#  5. RIFL_XDC-10: the per-domain reset synchronizers exist (transceiver transmit and receive clocks,
#     and the user clock where the core has a user-clock counter), and their output nets and the
#     fan-out register nets touch no clock buffer and have timed fan-out.  The management-clock reset
#     synchronizer exists.
#
# HISTORY.  2026-09-28 audit rewrite (period from ENDPOINT_CLOCK, because get_clocks of a D pin returns
# nothing in 2019.1; EXCEPTION, not an empty path list, detects a false-pathed transfer, and empty
# REQUIREMENT or SLACK must not be used as numbers; compare the transfer count with the number of
# counter instances).  2026-11-29: moved from the bring-up repo's script/ into the RIFL tree and made
# design-independent: cores found by module name, every query scoped to one core with current_instance
# as Vivado scopes the core's own XDC, the whole-design multicycle statement count replaced by
# per-group requirement checks, user-clock items required only where the core has a user-clock
# counter, and a clock-buffer check added for the frame-domain reset.
# 2026-11-29 negative test on the rev41 routed checkpoint: a false path on one counter transfer made
# get_timing_paths return one transfer fewer, not the transfer with a False Path annotation, so it was
# the instance-count comparison that caught it.  Keep both the count and the exception checks.

# Evaluate a query with one core as the current instance, then return to the top in every case.
proc rifl_guard_in {core script} {
  # An instance name is read relative to the current instance, so go to the top first.
  current_instance -quiet
  current_instance -quiet $core
  set rc [catch {uplevel 1 $script} res opts]
  current_instance -quiet
  return -options $opts $res
}
# Number of the given nets' leaf pins that sit on a clock buffer (driver or load).
proc rifl_guard_nbuf {nets} {
  if {![llength $nets]} { return 0 }
  return [llength [get_cells -quiet -of_objects [get_pins -quiet -leaf -of_objects $nets] -filter {PRIMITIVE_TYPE =~ CLOCK.BUFFER.*}]]
}
# Timed (no exception, numeric slack) and cut setup paths among a sample leaving the given pins.
proc rifl_guard_timed {pins nmax} {
  set timed 0; set cut 0
  foreach p [get_timing_paths -quiet -setup -from $pins -max_paths $nmax -nworst 1 -unique_pins] {
    if {[get_property EXCEPTION $p] eq "" && [string is double -strict [get_property SLACK $p]]} { incr timed } else { incr cut }
  }
  return [list $timed $cut]
}

# The checks run inside a procedure so that none of their variables lands in the caller's scope.
proc rifl_guard_run {} {
  # Search the whole design whatever the caller's current instance is.
  current_instance -quiet
  set rifl_guard_cores [lsort [get_cells -quiet -hier -filter {ORIG_REF_NAME == RIFL || REF_NAME == RIFL}]]
  if {[llength $rifl_guard_cores] == 0} {
    error "COUNTER_HOP_GUARD: no RIFL core found (no cell has REF_NAME or ORIG_REF_NAME RIFL)"
  }
  puts "COUNTER_HOP_GUARD: [llength $rifl_guard_cores] RIFL cores: [join $rifl_guard_cores {, }]"

  set rifl_guard_bad 0
  set rifl_guard_bad7 0
  set rifl_guard_bad10 0
  set rifl_guard_bad11 0
  set rifl_guard_hops 0
  set rifl_guard_n7 0
  set rifl_guard_n10 0
  set rifl_guard_n11 0
  set rifl_guard_usr_cores 0

  foreach core $rifl_guard_cores {
    # ---- 1. counter transfers
    set ccs [rifl_guard_in $core {get_cells -quiet -hier -filter {NAME =~ *clock_counter}}]
    set sf  [rifl_guard_in $core {get_pins -quiet -hier -filter {NAME =~ *clock_counter/slow_flag_reg*/C}}]
    set ff  [rifl_guard_in $core {get_pins -quiet -hier -filter {NAME =~ *clock_counter/fast_flag*/D}}]
    if {![llength $ccs] || ![llength $sf] || ![llength $ff]} {
      puts "COUNTER_HOP_GUARD: $core: counter cells [llength $ccs], flag pins [llength $sf] / [llength $ff] -- not found, instance naming changed?"
      incr rifl_guard_bad
      continue
    }
    set paths  [get_timing_paths -setup -from $sf -to $ff -max_paths 64 -nworst 1 -unique_pins]
    set hpaths [get_timing_paths -hold  -from $sf -to $ff -max_paths 64 -nworst 1 -unique_pins]
    # >= not == : register replication can add endpoints, but a transfer that has gone missing must never read as OK
    if {[llength $paths] < [llength $ccs] || [llength $hpaths] < [llength $ccs]} {
      puts "COUNTER_HOP_GUARD: $core: [llength $ccs] counter instances but [llength $paths] setup / [llength $hpaths] hold transfers analysed"
      incr rifl_guard_bad
    }
    foreach p [concat $paths $hpaths] {
      set sp  [get_property STARTPOINT_PIN $p]
      set ep  [get_property ENDPOINT_PIN $p]
      set exc [get_property EXCEPTION $p]
      if {$exc ne ""} { puts "COUNTER_HOP_GUARD: exception on counter transfer $sp -> $ep: $exc"; incr rifl_guard_bad }
      set slk [get_property SLACK $p]
      if {![string is double -strict $slk]} {
        puts "COUNTER_HOP_GUARD: counter transfer $sp -> $ep carries no slack ([get_property DELAY_TYPE $p]) -- its check has been removed by an exception"
        incr rifl_guard_bad
      } elseif {$slk < 0} {
        puts "COUNTER_HOP_GUARD: counter transfer violates timing: $sp -> $ep [get_property DELAY_TYPE $p] slack $slk"
        incr rifl_guard_bad
      }
    }
    foreach p $paths {
      set ep  [get_property ENDPOINT_PIN $p]
      set req [get_property REQUIREMENT $p]
      set epclk [get_property ENDPOINT_CLOCK $p]
      if {![string is double -strict $req] || $epclk eq ""} {
        puts "COUNTER_HOP_GUARD: counter transfer into $ep has no setup requirement or capture clock -- it is not checked against a clock edge"
        incr rifl_guard_bad
        continue
      }
      set per [get_property PERIOD $epclk]
      if {abs($req - $per) > 0.001} { puts "COUNTER_HOP_GUARD: counter transfer into $ep: setup requirement $req, fast period $per ($epclk)"; incr rifl_guard_bad }
    }
    incr rifl_guard_hops [llength $paths]
    puts "COUNTER_HOP_GUARD: $core: [llength $paths] counter transfers for [llength $ccs] counters checked"

    # ---- 2. derived multicycle groups
    set fclk  [rifl_guard_in $core {get_clocks -quiet -of_objects [get_pins -quiet -hier -filter {NAME =~ */u_tx_clock_buffer/bufg_inst3/O}]}]
    set gtclk [rifl_guard_in $core {get_clocks -quiet -of_objects [get_pins -quiet -hier -filter {NAME =~ */u_tx_clock_buffer/bufg_inst2/O}]}]
    set ucc   [rifl_guard_in $core {get_cells -quiet -hier -filter {NAME =~ *usr_clock_counter}}]
    set uclk  [rifl_guard_in $core {get_clocks -quiet -of_objects [get_pins -quiet -hier -filter {NAME =~ *usr_clk_bufg/O}]}]
    if {[llength $fclk] != 1 || [llength $gtclk] != 1} {
      puts "COUNTER_HOP_GUARD: $core: frame clock [llength $fclk], transceiver transmit clock [llength $gtclk] found (want 1 each) -- cannot check the derived multicycles"
      incr rifl_guard_bad
      set groups {}
    } else {
      set fper [get_property PERIOD $fclk]
      set R [expr {round($fper / [get_property PERIOD $gtclk])}]
      set groups [list \
        RIFL_XDC-1 start {NAME =~ *u_rx_dwidth_conv/dwidth_conv_out_*_reg*/C} [expr {$R >= 4 ? $R/2 : $R}] \
        RIFL_XDC-2 end   {NAME =~ *u_tx_dwidth_conv/*_reg*/D} [expr {$R >= 4 ? $R/2+1 : $R}]]
      if {[llength $ucc]} {
        incr rifl_guard_usr_cores
        if {[llength $uclk] != 1} {
          puts "COUNTER_HOP_GUARD: $core: has a user-clock counter but [llength $uclk] user clocks found (want 1)"
          incr rifl_guard_bad
        } else {
          set U [expr {round($fper / [get_property PERIOD $uclk])}]
          lappend groups \
            RIFL_XDC-3 start {NAME =~ *u_fast2slow_buffer/m_axis*_reg*/C} $U \
            RIFL_XDC-4 start {NAME =~ *u_slow2fast_buffer/s_axis_tready_reg/C} [expr {$U >= 4 ? $U/2 : $U}] \
            RIFL_XDC-5 end   {NAME =~ *u_slow2fast_buffer/int_t*_reg*/D || NAME =~ *u_slow2fast_buffer/int_t*_reg*/CE || NAME =~ *u_slow2fast_buffer/m_axis*_reg*/D || NAME =~ *u_slow2fast_buffer/m_axis*_reg*/CE || NAME =~ *u_slow2fast_buffer/wr_flag_reg/D || NAME =~ *u_slow2fast_buffer/wr_flag_reg/CE} [expr {$U >= 4 ? $U/2+1 : $U}] \
            RIFL_XDC-6 end   {NAME =~ *u_fast2slow_buffer/m_axis*_reg*/D || NAME =~ *u_fast2slow_buffer/m_axis*_reg*/CE} $U \
            RIFL_XDC-11 end  {NAME =~ *u_tx_temporal_cb/*u_fast2slow_buffer/int_t*_reg*/D || NAME =~ *u_tx_temporal_cb/*u_fast2slow_buffer/int_t*_reg*/CE || NAME =~ *u_tx_temporal_cb/*u_fast2slow_buffer/wr_flag_reg*/D || NAME =~ *u_tx_temporal_cb/*u_fast2slow_buffer/wr_flag_reg*/CE} $U
        }
      }
    }
    foreach {gtag kind pat n} $groups {
      set pins [rifl_guard_in $core [list get_pins -quiet -hier -filter $pat]]
      if {![llength $pins]} {
        puts "COUNTER_HOP_GUARD: $gtag $core: pin set matched nothing -- the multicycle applies to nothing"
        incr rifl_guard_bad; if {$gtag eq "RIFL_XDC-11"} { incr rifl_guard_bad11 }
        continue
      }
      if {$kind eq "start"} {
        set gp [get_timing_paths -quiet -setup -from $pins -to $fclk -max_paths 64 -nworst 1 -unique_pins]
      } else {
        set gp [get_timing_paths -quiet -setup -from $fclk -to $pins -max_paths 64 -nworst 1 -unique_pins]
      }
      set ok 0; set wrong 0; set want ""
      foreach p $gp {
        set ex [get_property EXCEPTION $p]
        set rq [get_property REQUIREMENT $p]
        set fastclk [expr {$kind eq "start" ? [get_property STARTPOINT_CLOCK $p] : [get_property ENDPOINT_CLOCK $p]}]
        if {$fastclk ne ""} { set want [expr {$n * [get_property PERIOD $fastclk]}] }
        if {[string match -nocase {*multicycle*} $ex] && [string is double -strict $rq] && $want ne "" && abs($rq - $want) < 0.001} {
          incr ok
        } else {
          incr wrong
          if {$wrong <= 2} { puts "COUNTER_HOP_GUARD: $gtag $core: path to [get_property ENDPOINT_PIN $p] has exception {$ex} requirement {$rq}, want a multicycle of $n fast periods" }
        }
      }
      if {$ok == 0 || $wrong > 0} {
        puts "COUNTER_HOP_GUARD: $gtag $core: $ok sampled paths as intended, $wrong not -- the derived multicycle is not in force"
        incr rifl_guard_bad; if {$gtag eq "RIFL_XDC-11"} { incr rifl_guard_bad11 }
      } else {
        puts "COUNTER_HOP_GUARD: $gtag $core: multicycle of $n fast periods ([format %.3f $want] ns) in force, [llength $pins] pins, $ok paths sampled"
        if {$gtag eq "RIFL_XDC-11"} { incr rifl_guard_n11 }
      }
    }

    # ---- 3. synchronizer first stages
    set exc_cells [rifl_guard_in $core {get_cells -quiet -hier -filter {NAME =~ *u_tap2_sync || NAME =~ *sync_gb_mm}}]
    set excl [rifl_guard_in $core {get_pins -quiet -hier -filter {NAME =~ *u_tap2_sync/d_meta_reg[0][*]/D || NAME =~ *sync_gb_mm/d_meta_reg[0][*]/D}}]
    set rest [rifl_guard_in $core {get_pins -quiet -hier -filter {NAME =~ *d_meta_reg[0][*]/D && NAME !~ *u_tap2_sync* && NAME !~ *sync_gb_mm*}}]
    if {[llength $exc_cells] && ![llength $excl]} { puts "COUNTER_HOP_GUARD: $core: [llength $exc_cells] related-clock synchronizers but no first-stage pins found"; incr rifl_guard_bad }
    if {[llength $excl]} {
      foreach p [get_timing_paths -quiet -setup -to $excl -max_paths [expr {[llength $excl] + 8}] -nworst 1 -unique_pins] {
        if {[get_property EXCEPTION $p] ne ""} { puts "COUNTER_HOP_GUARD: $core: related-clock synchronizer stage carries an exception: [get_property ENDPOINT_PIN $p] {[get_property EXCEPTION $p]}"; incr rifl_guard_bad; break }
      }
    }
    if {![llength $rest]} {
      puts "COUNTER_HOP_GUARD: $core: the synchronizer first-stage set is EMPTY"; incr rifl_guard_bad
    } else {
      set covered 0; set uncovered 0
      foreach p [get_timing_paths -quiet -setup -to $rest -max_paths [expr {[llength $rest] + 8}] -nworst 1 -unique_pins] {
        if {[string match {*False Path*} [get_property EXCEPTION $p]]} { incr covered } else { incr uncovered }
      }
      if {$uncovered > 0} { puts "COUNTER_HOP_GUARD: $core: $uncovered synchronizer first-stage pins are NOT false-pathed"; incr rifl_guard_bad } else { puts "COUNTER_HOP_GUARD: $core: synchronizer first-stage cut in force ($covered sampled), [llength $excl] related-clock stages timed" }
    }

    # ---- 4. RIFL_XDC-7: transmit frame-domain reset
    set frq [rifl_guard_in $core {get_pins -quiet -hier -filter {NAME =~ *u_rifl_rst_gen/u_sync_tx_frame/rst_meta_reg[3]*/Q}}]
    set frc [rifl_guard_in $core {get_pins -quiet -hier -filter {NAME =~ *u_sync_tx_frame/rst_meta_reg[3]/C}}]
    if {![llength $frq] || ![llength $frc]} {
      puts "COUNTER_HOP_GUARD: RIFL_XDC-7 $core: frame-domain reset synchronizer last stage not found"; incr rifl_guard_bad; incr rifl_guard_bad7
    } else {
      set frn [get_nets -quiet -of_objects $frq]
      set nb [rifl_guard_nbuf $frn]
      lassign [rifl_guard_timed $frc 32] timed cut
      if {$nb} { puts "COUNTER_HOP_GUARD: RIFL_XDC-7 $core: frame-domain reset net touches $nb clock buffer cells"; incr rifl_guard_bad; incr rifl_guard_bad7 }
      if {$timed == 0} { puts "COUNTER_HOP_GUARD: RIFL_XDC-7 $core: no timed path leaves the frame-domain reset synchronizer (the release is false-pathed)"; incr rifl_guard_bad; incr rifl_guard_bad7 }
      incr rifl_guard_n7 [llength $frn]
    }

    # ---- 5. RIFL_XDC-10: per-domain reset synchronizers and nets
    set tags {tx_gt_rst rx_gt_rst}
    if {[llength $ucc]} { lappend tags tx_usr_rst }
    foreach t $tags {
      set sc [rifl_guard_in $core [list get_cells -quiet -hier -filter "NAME =~ *u_sync_$t"]]
      set dq [rifl_guard_in $core [list get_pins -quiet -hier -filter "NAME =~ *u_sync_$t/arststages_ff_reg\[3\]*/Q || NAME =~ *${t}_r_reg*/Q"]]
      if {![llength $sc] || ![llength $dq]} {
        puts "COUNTER_HOP_GUARD: RIFL_XDC-10 $core: $t synchronizer [llength $sc], driver pins [llength $dq] -- not found"; incr rifl_guard_bad; incr rifl_guard_bad10
        continue
      }
      set nets [get_nets -quiet -of_objects $dq]
      set nb [rifl_guard_nbuf $nets]
      lassign [rifl_guard_timed $dq 64] timed cut
      if {$nb} { puts "COUNTER_HOP_GUARD: RIFL_XDC-10 $core: $t nets touch $nb clock buffer cells"; incr rifl_guard_bad; incr rifl_guard_bad10 }
      if {$timed == 0} { puts "COUNTER_HOP_GUARD: RIFL_XDC-10 $core: no timed fan-out path from the $t nets"; incr rifl_guard_bad; incr rifl_guard_bad10 }
      incr rifl_guard_n10 [llength $nets]
    }
    set ninit [rifl_guard_in $core {get_cells -quiet -hier -filter {NAME =~ *u_rifl_rst_gen/u_sync_init/rst_meta_reg[3]*}}]
    if {![llength $ninit]} { puts "COUNTER_HOP_GUARD: $core: management-clock reset synchronizer not found"; incr rifl_guard_bad }
  }

  set rifl_guard_ncores [llength $rifl_guard_cores]
  if {!$rifl_guard_bad7} { puts "COUNTER_HOP_GUARD: RIFL_XDC-7 frame-domain reset on fabric and timed in all $rifl_guard_ncores cores ($rifl_guard_n7 nets)" }
  if {!$rifl_guard_bad10} { puts "COUNTER_HOP_GUARD: RIFL_XDC-10 per-domain reset nets on fabric with timed fan-out in all $rifl_guard_ncores cores ($rifl_guard_n10 nets)" }
  if {!$rifl_guard_bad11 && $rifl_guard_n11 == $rifl_guard_usr_cores} { puts "COUNTER_HOP_GUARD: RIFL_XDC-11 transmit split buffer write side at the full frame period in all $rifl_guard_n11 cores with a user clock" }
  if {$rifl_guard_bad} {
    error "COUNTER_HOP_GUARD: FAILED ($rifl_guard_bad problems) -- the derived RIFL multicycles are not supported by the counter transfer timing, or a template constraint did not take effect"
  }
  puts "COUNTER_HOP_GUARD: OK -- $rifl_guard_hops counter transfers in $rifl_guard_ncores cores default-timed at the fast period, setup and hold met, no exceptions; derived multicycles and reset placement in force"
}
rifl_guard_run
