#!/usr/bin/env bash
# run.sh -- compile and run the RIFL simulation benches with the Vivado simulator, xsim.
#
#   source <Vivado install>/settings64.sh
#   sim/run.sh                          run every bench
#   sim/run.sh pair_traffic axis_conv   run only the named benches
#   sim/run.sh -l                       list the benches
#   sim/run.sh axis_conv +SEED=7        arguments that start with + go to every bench run as plusargs
#
# Prints one line per bench: its name, PASS or FAIL, and the wall-clock seconds it took.  A bench passes
# when its log has every one of its own verdict lines and no line containing FAIL, Fatal, ERROR or Error.
# Each bench's full log is sim/work/<bench>.log; compile and elaboration logs are in sim/work/<bench>/,
# and for the two-core benches in sim/work/pair/.  The exit status is the number of benches that failed.
# See sim/README.md for what each bench checks.

set -uo pipefail
SIM=$(cd "$(dirname "$0")" && pwd)
RTL=$SIM/../ip_repo/rtl
WORK=$SIM/work

# name | kind | top module | sources under ip_repo/rtl | bench plusargs | verdict lines, separated by ;
BENCHES=(
  "axis_conv|unit|tb_axis_conv|utils/tx_axis_conv.sv utils/rx_axis_conv.sv||RESULT: PASS"
  "async_fifo|unit|tb_async_fifo|easy_fifo/top/rifl_axis_async_fifo.sv||CHK: PASS - no duplicates/reordering;CHK: PASS - stream contiguous;CHK: PASS - ptr_err clean"
  "async_fifo_reset|unit|tb_async_fifo|easy_fifo/top/rifl_axis_async_fifo.sv|+RST_MID=1|CHK: PASS - no duplicates/reordering;CHK: PASS - clean recovery from mid-run reset"
  "async_fifo_stall|unit|tb_async_fifo|easy_fifo/top/rifl_axis_async_fifo.sv|+STALL_RD=200|CHK: PASS - no duplicates/reordering;CHK: PASS - ptr_err sticky set by overflow;bounded forward drops during stall"
  "bringup_ctrl|unit|tb_bringup_ctrl|utils/rifl_bringup_ctrl.sv||=== DONE: ALL PASS"
  "cal_retrig|unit|tb_cal_retrig|utils/rifl_cal_retrig.sv||=== DONE: ALL PASS"
  "gearbox_shadow|unit|tb_gearbox_shadow|utils/rifl_gearbox_shadow.sv rifl/rx/rx_dwidth_conv.sv||=== DONE: ALL PASS"
  "prbs_tap|unit|tb_prbs_tap|utils/rifl_prbs_tap.sv utils/tx_axis_conv.sv utils/rx_axis_conv.sv||PICK: BOTH TAP MODES VALID;INJECT-RG: DETECTED correctly;INJECT-NAT: DETECTED at exact position 203"
  "pair_traffic|pair|tb_rifl_pair||+qtest=0|RXQUAL PASS"
  "pair_check_off|pair|tb_rifl_pair||+qtest=0 +qual_en=0|RXQUAL PASS"
  "pair_bad_lane|pair|tb_rifl_pair||+qtest=1|RXQUAL PASS"
  "pair_end_reset|pair|tb_rifl_pair||+qtest=2|RXQUAL PASS"
)

names=(); extra=()
for a in "$@"; do
  case "$a" in
    -l) for b in "${BENCHES[@]}"; do echo "${b%%|*}"; done; exit 0 ;;
    +*) extra+=("$a") ;;
    *)  names+=("$a") ;;
  esac
done

if ! command -v xvlog >/dev/null 2>&1 || [ -z "${XILINX_VIVADO:-}" ]; then
  echo "run.sh: the Vivado simulator is not on the path; source <Vivado install>/settings64.sh first" >&2
  exit 2
fi

selected=()
for b in "${BENCHES[@]}"; do
  n=${b%%|*}
  if [ ${#names[@]} -eq 0 ]; then selected+=("$b"); continue; fi
  for want in "${names[@]}"; do [ "$want" = "$n" ] && selected+=("$b"); done
done
for want in "${names[@]+"${names[@]}"}"; do
  found=0; for b in "${BENCHES[@]}"; do [ "${b%%|*}" = "$want" ] && found=1; done
  if [ $found -eq 0 ]; then echo "run.sh: no bench named '$want'; sim/run.sh -l lists them" >&2; exit 2; fi
done

mkdir -p "$WORK"
plus() { for p in "$@"; do printf -- '--testplusarg\n%s\n' "${p#+}"; done; }

# the verdict: every verdict line present, no failure line
verdict() {
  local log=$1 lines=$2 line
  grep -qE 'FAIL|Fatal|ERROR|Error' "$log" && return 1
  IFS=';' read -ra req <<< "$lines"
  for line in "${req[@]}"; do grep -qF -- "$line" "$log" || return 1; done
  return 0
}

# the two-core benches share one compile, made the first time one of them runs
pair_built=0
build_pair() {
  local d=$WORK/pair
  rm -rf "$d"; mkdir -p "$d"; cd "$d" || return 1
  python3 "$SIM/pair/mk_nogt.py" "$d/rifl_nogt.sv" > mk_nogt.log 2>&1 || return 1
  xvlog -sv "$XILINX_VIVADO/data/ip/xpm/xpm_cdc/hdl/xpm_cdc.sv" \
            "$XILINX_VIVADO/data/ip/xpm/xpm_memory/hdl/xpm_memory.sv" \
            "$XILINX_VIVADO/data/ip/xpm/xpm_fifo/hdl/xpm_fifo.sv" > xvlog_xpm.log 2>&1 || return 1
  # SIM_SPEED_UP is the core's own simulation switch: it shortens the lane-up dwell and the receive
  # check's settle, hold-off and window so a bring-up takes tens of microseconds
  xvlog -sv -d SIM_SPEED_UP \
    "$RTL"/cdc/*.sv \
    "$RTL"/easy_fifo/async_fifo/*.sv "$RTL"/easy_fifo/sync_fifo/*.sv "$RTL"/easy_fifo/top/*.sv \
    "$RTL"/utils/*.sv \
    "$RTL"/rifl/common/*.sv "$RTL"/rifl/error_injection/*.sv "$RTL"/rifl/gt_wrapper/*.sv \
    "$RTL"/rifl/tx/*.sv "$RTL"/rifl/rx/*.sv \
    "$RTL"/rifl/channel_bounding/spatial/*.sv "$RTL"/rifl/channel_bounding/temporal/*.sv \
    "$RTL"/rifl/top/rifl_core.sv "$RTL"/rifl/top/rifl_rst_gen.sv "$RTL"/rifl/top/compensate_cntrl.sv \
    "$d/rifl_nogt.sv" "$SIM/pair/prbs_pkg.sv" "$SIM/pair/tb_rifl_pair.sv" \
    "$XILINX_VIVADO/data/verilog/src/glbl.v" > xvlog.log 2>&1 || return 1
  xelab -L xpm -L unisims_ver -L unimacro_ver -L secureip --snapshot pair --debug off --O2 \
        -timescale 1ps/1fs tb_rifl_pair glbl > xelab.log 2>&1 || return 1
  return 0
}

nfail=0
for b in "${selected[@]}"; do
  IFS='|' read -r name kind top srcs bplus lines <<< "$b"
  log=$WORK/$name.log
  t0=$(date +%s)
  ok=1
  read -ra bp <<< "$bplus"
  mapfile -t pa < <(plus ${bp[@]+"${bp[@]}"} ${extra[@]+"${extra[@]}"})
  if [ "$kind" = unit ]; then
    d=$WORK/$name
    rm -rf "$d"; mkdir -p "$d"; cd "$d" || exit 2
    files=(); for s in $srcs; do files+=("$RTL/$s"); done
    if ! xvlog -sv "${files[@]}" "$SIM/unit/$top.sv" > xvlog.log 2>&1 ||
       ! xvlog "$XILINX_VIVADO/data/verilog/src/glbl.v" >> xvlog.log 2>&1; then
      cp xvlog.log "$log"; ok=0
    # one of the converters carries no timescale of its own, so the elaborator is given a default
    elif ! xelab --timescale 1ns/1ps -L xpm -L unisims_ver "$top" glbl -s snap > xelab.log 2>&1; then
      cp xelab.log "$log"; ok=0
    else
      xsim snap -runall ${pa[@]+"${pa[@]}"} > "$log" 2>&1 || ok=0
    fi
  else
    if [ $pair_built -eq 0 ]; then
      if build_pair; then pair_built=1; else pair_built=2; fi
    fi
    if [ $pair_built -ne 1 ]; then
      cat "$WORK"/pair/*.log > "$log" 2>/dev/null; ok=0
    else
      cd "$WORK/pair" || exit 2
      xsim pair --runall ${pa[@]+"${pa[@]}"} > "$log" 2>&1 || ok=0
    fi
  fi
  [ $ok -eq 1 ] && ! verdict "$log" "$lines" && ok=0
  secs=$(( $(date +%s) - t0 ))
  if [ $ok -eq 1 ]; then
    printf '%-18s PASS  %4d s\n' "$name" "$secs"
  else
    printf '%-18s FAIL  %4d s   log: %s\n' "$name" "$secs" "$log"
    nfail=$((nfail + 1))
  fi
done
exit $nfail
