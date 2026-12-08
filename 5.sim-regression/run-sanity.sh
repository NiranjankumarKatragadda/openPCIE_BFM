#!/bin/bash
# SPDX-FileCopyrightText: 2026 Chili.CHIPS
#
# SPDX-License-Identifier: BSD-3-Clause
#
# Sanity, after every change (README.md, Self-test): seven runs, about 3
# minutes. Each must end RC MODEL RESULT: PASS, and the JanusHDL run (with
# --race-detect) must find no races. Prints one line per run, logs
# in work/logs/sanity/; exits 1 if any run fails.
#
# Usage: bash run-sanity.sh [make variables, e.g. SEED=2]

set -u
cd "$(dirname "$0")"
LOG=work/logs/sanity
mkdir -p $LOG
fails=0

run() {  # name, make variables
    local n=$1 t0=$SECONDS r
    shift
    make run "$@" > $LOG/$n.log 2>&1
    r=$(grep -a -m1 'RC MODEL RESULT\|time limit' $LOG/$n.log)
    case "$r" in *"RESULT: PASS"*) ;; *) fails=$((fails + 1));; esac
    printf '%-16s %4d s  %-36s %s\n' "$n" $((SECONDS - t0)) "$*" "${r:-no result, see $LOG/$n.log}"
}

run verilator      SIM=verilator "$@"
run verilator-x4   SIM=verilator LANES=4 "$@"
run verilator-phy  SIM=verilator PHY=core "$@"
run verilator-a7rc SIM=verilator A7RC=1 "$@"
run icarus-x1      SIM=icarus WRAP=x1 "$@"
run xsim           SIM=xsim "$@"
run janushdl       SIM=janushdl JHDL="jhdl --race-detect" "$@"

# JanusHDL's race detection: two processes whose order decides a value in one
# delta cycle (a warning per pair of places)
r=$(grep -a -m1 '^race detection:' $LOG/janushdl.log)
case "$r" in *"no races found"*) ;; *) fails=$((fails + 1));; esac
printf '%-16s %4d s  %-36s %s\n' race-detect 0 "janushdl --race-detect" "${r:-no race report, see $LOG/janushdl.log}"


# Cocotb + cocotbext-pcie (skipped if cocotb-config or OC_RTL is missing)
OC_RTL="${OC_RTL:-$HOME/openCologne-PCIE}"
if command -v cocotb-config >/dev/null 2>&1 && [ -d "$OC_RTL" ]; then
    t0=$SECONDS
    make --no-print-directory cocotb OC_RTL="$OC_RTL" > $LOG/cocotb.log 2>&1 && ok=1 || ok=0
    if [ $ok -eq 0 ]; then
        fails=$((fails + 1))
    fi
    r=$(grep -aoE 'TESTS=[0-9]+ PASS=[0-9]+ FAIL=[0-9]+ SKIP=[0-9]+' $LOG/cocotb.log | paste -sd ';' - | sed 's/;/; /g')
    printf '%-16s %4d s  %-36s %s\n' cocotb $((SECONDS - t0)) "cocotb (OC_RTL)" "${r:-no TESTS= line, see $LOG/cocotb.log}"
else
    echo "cocotb: skipped (no cocotb-config, or no $OC_RTL)"
fi

echo "sanity: $fails failed"
[ $fails = 0 ]
