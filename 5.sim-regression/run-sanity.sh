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
# A relative DUT_FILELIST or DUT_WRAPPER is taken from the caller's folder
for v in DUT_FILELIST DUT_WRAPPER; do
    p=${!v:-}
    [ -n "$p" ] && [ "${p#/}" = "$p" ] && export "$v=$PWD/$p"
done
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


# Cocotb + cocotbext-pcie on openCologne-PCIE's RTL: OC_RTL, else the checkout
# this BFM is a submodule of (5.sim/vip/openPCIE_BFM), else ~/openCologne-PCIE.
# Skipped without cocotb-config or any of them; an OC_RTL given but missing fails
if [ -n "${DUT_FILELIST:-}" ]; then
    if command -v cocotb-config >/dev/null 2>&1; then
        t0=$SECONDS
        make --no-print-directory cocotb DUT_FILELIST="$DUT_FILELIST" ${DUT_WRAPPER+DUT_WRAPPER="$DUT_WRAPPER"} ${TOPLEVEL+TOPLEVEL="$TOPLEVEL"} > $LOG/cocotb.log 2>&1 && ok=1 || ok=0
        if [ $ok -eq 0 ]; then
            fails=$((fails + 1))
        fi
        r=$(grep -aoE 'TESTS=[0-9]+ PASS=[0-9]+ FAIL=[0-9]+ SKIP=[0-9]+' $LOG/cocotb.log | paste -sd ';' - | sed 's/;/; /g')
        printf '%-16s %4d s  %-36s %s\n' cocotb $((SECONDS - t0)) "cocotb (DUT_FILELIST)" "${r:-no TESTS= line, see $LOG/cocotb.log}"
    else
        fails=$((fails + 1))
        printf '%-16s %4d s  %-36s %s\n' cocotb 0 "cocotb (DUT_FILELIST)" "FAIL: no cocotb-config"
    fi
else
    oc_given=${OC_RTL:+1}
    OC_RTL=${OC_RTL:-$(cd ../../../.. && pwd)}
    [ -n "$oc_given" ] || [ -f "$OC_RTL/2.rtl/pcie_top.filelist" ] || OC_RTL=$HOME/openCologne-PCIE
    if [ -n "$oc_given" ] && [ ! -d "$OC_RTL" ]; then
        fails=$((fails + 1))
        printf '%-16s %4d s  %-36s %s\n' cocotb 0 "cocotb (OC_RTL)" "FAIL: no $OC_RTL"
    elif command -v cocotb-config >/dev/null 2>&1 && [ -d "$OC_RTL" ]; then
        t0=$SECONDS
        make --no-print-directory cocotb OC_RTL="$OC_RTL" > $LOG/cocotb.log 2>&1 && ok=1 || ok=0
        if [ $ok -eq 0 ]; then
            fails=$((fails + 1))
        fi
        r=$(grep -aoE 'TESTS=[0-9]+ PASS=[0-9]+ FAIL=[0-9]+ SKIP=[0-9]+' $LOG/cocotb.log | paste -sd ';' - | sed 's/;/; /g')
        printf '%-16s %4d s  %-36s %s\n' cocotb $((SECONDS - t0)) "cocotb (OC_RTL)" "${r:-no TESTS= line, see $LOG/cocotb.log}"
    elif [ "${COCOTB:-0}" = "1" ]; then
        fails=$((fails + 1))
        printf '%-16s %4d s  %-36s %s\n' cocotb 0 "cocotb (COCOTB=1)" "FAIL: no cocotb-config or openCologne-PCIE (set OC_RTL)"
    else
        echo "cocotb: SKIPPED (no cocotb-config, or no openCologne-PCIE: set OC_RTL)"
    fi
fi

echo "sanity: $fails failed"
[ $fails = 0 ]
