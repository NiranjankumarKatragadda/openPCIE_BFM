#!/bin/bash
# SPDX-FileCopyrightText: 2026 Chili.CHIPS
#
# SPDX-License-Identifier: BSD-3-Clause
#
# Regression, before a push (README.md, Self-test): every simulator in every
# configuration (SIMS x CONFIGS), then 10 seeds on Verilator. Each run must end
# RC MODEL RESULT: PASS, and at WRAP=x1 every simulator must print the same
# ===> lines. A run in KNOWN fails on an open simulator issue: it fails as
# known (its log shows the signature) without failing the list; a PASS is fine
# too ("known ... not hit"). Prints one line per run, logs in
# work/logs/regression/; exits 1 if a run fails otherwise.
# To add a simulator: SIM=<name> in the Makefile, the name in SIMS.
#
# Usage: bash run-regression.sh [make variables, e.g. SEED=2]

set -u
# A relative DUT_FILELIST or DUT_WRAPPER is taken from the caller's folder
for v in DUT_FILELIST DUT_WRAPPER; do
    p=${!v:-}
    [ -n "$p" ] && [ "${p#/}" = "$p" ] && export "$v=$PWD/$p"
done
cd "$(dirname "$0")"
LOG=work/logs/regression
mkdir -p $LOG
fails=0

SIMS=${SIMS:-"verilator icarus xsim"}   # JanusHDL on request (SIMS="... janushdl"): too slow for every regression
declare -A CONFIGS=(          # name: make variables
    [default]=""
    [x1]="WRAP=x1"
    [x1-a7rc]="WRAP=x1 A7RC=1"
    [x4]="LANES=4"
    [phy]="PHY=core"
    [x4-phy]="LANES=4 PHY=core"
    [a7rc]="A7RC=1"
    [gen1]="GEN=1"
)
ORDER="default x1 x1-a7rc x4 phy x4-phy a7rc gen1"

# sim:config: "issue|signature in the log (grep -E)": the message, not its
# line number, which moves with any edit of the file
SIG_X4="pcieVHostPipexN.sv:[0-9]+: error: A reference to a net or variable \(.l.\) is not allowed in a constant expression"
ICARUS_X4="iverilog#521, loop index on the outer dimension of a packed array|$SIG_X4"
# PHY=core runs on Icarus: pipe_mac_adapter.sv's rules as immediate assertions
# there (`ifndef __ICARUS__), as Icarus has no concurrent ones (iverilog#120)
declare -A KNOWN=(
    [icarus:x4]=$ICARUS_X4
    [icarus:x4-phy]=$ICARUS_X4
)

report() {  # name, seconds, pass (0/1), what, result, [known: "issue|signature"]
    local k=${6:-} st
    if [ $3 = 1 ]; then st=PASS; [ -z "$k" ] || st="PASS (known ${k%%|*} not hit)"
    elif [ -n "$k" ] && grep -a -q -E "${k#*|}" $LOG/$1.log; then st="known: ${k%%|*}"
    else st=FAIL; fails=$((fails + 1)); fi
    printf '%-20s %4d s  %-38s %s  (%s)\n' "$1" "$2" "$4" "$st" "$5"
}

run() {  # sim, config
    local n=$1-$2 t0=$SECONDS r ok=0
    make --no-print-directory run SIM=$1 ${CONFIGS[$2]} "${EXTRA[@]}" > $LOG/$n.log 2>&1
    r=$(grep -a -m1 'RC MODEL RESULT\|time limit' $LOG/$n.log)
    case "$r" in *"RESULT: PASS"*) ok=1;; esac
    report $n $((SECONDS - t0)) $ok "SIM=$1 ${CONFIGS[$2]}" "${r:-no result}" "${KNOWN[$1:$2]:-}"
}

EXTRA=("$@")
for s in $SIMS; do for c in $ORDER; do run $s $c; done; done

# WRAP=x1 runs on every simulator: the same ===> lines (faults, rule counts,
# result). JanusHDL's end line may land inside a ===> line: taken out
marks() { sed -z 's/simulation of tb ended at [^\n]*\n//' $1 | grep -a '===>'; }
d=""
for s in $SIMS; do
    diff -q <(marks $LOG/verilator-x1.log) <(marks $LOG/$s-x1.log) > /dev/null || d="$d $s"
done
if [ -z "$d" ]; then report sim-match 0 1 "WRAP=x1, every simulator" "the same ===> lines"
else report sim-match 0 0 "WRAP=x1, every simulator" "differ from Verilator:$d"; fi

t0=$SECONDS
make --no-print-directory regress SIM=verilator SEEDS=10 REGRESS_JOBS=4 "$@" > $LOG/regress.log 2>&1
r=$(grep -a 'seeds failed$' $LOG/regress.log)
case "$r" in "0 of "*) ok=1;; *) ok=0;; esac
report regress $((SECONDS - t0)) $ok "regress SIM=verilator SEEDS=10" "$r; $(grep -a 'checked in no seed' $LOG/regress.log)"

# Sustained load (make MIX=N, BURST=N): 1000 mix requests and 2400 posted writes on the serial line at +300 ppm
t0=$SECONDS
make --no-print-directory run SIM=verilator IFACE=serial PPM=300 MIX=1000 BURST=2400 "$@" > $LOG/load.log 2>&1
r=$(grep -a -m1 'RC MODEL RESULT\|time limit' $LOG/load.log)
case "$r" in *"RESULT: PASS"*) ok=1;; *) ok=0;; esac
report load $((SECONDS - t0)) $ok "IFACE=serial PPM=300 MIX=1000 BURST=2400" "${r:-no result}"

# Read soak (make SOAK=N): 2000 reads with Recoveries; seed 1 caught issue 85 (an Ack lost past sequence 2047)
t0=$SECONDS
make --no-print-directory run SIM=verilator "$@" SOAK=2000 SEED=1 > $LOG/soak.log 2>&1
r=$(grep -a -m1 'RC MODEL RESULT\|time limit' $LOG/soak.log)
case "$r" in *"RESULT: PASS"*) ok=1;; *) ok=0;; esac
report soak $((SECONDS - t0)) $ok "SOAK=2000 SEED=1" "${r:-no result}"

# Recovery.Idle without Idle data (make IDLE_TO=1): the endpoint times out to Recovery.RcvrLock (PL.IDLE-TO)
t0=$SECONDS
make --no-print-directory run SIM=verilator "$@" IDLE_TO=1 > $LOG/idle-to.log 2>&1
r=$(grep -a -m1 'RC MODEL RESULT\|time limit' $LOG/idle-to.log)
case "$r" in *"RESULT: PASS"*) ok=1;; *) ok=0;; esac
report idle-to $((SECONDS - t0)) $ok "IDLE_TO=1" "${r:-no result}"

# A disturbed link (make LOCK_TO=1 GEN=1): the endpoint's Recovery.RcvrLock times out to Configuration, LinkUp held
t0=$SECONDS
make --no-print-directory run SIM=verilator GEN=1 "$@" LOCK_TO=1 > $LOG/lock-to.log 2>&1
r=$(grep -a -m1 'RC MODEL RESULT\|time limit' $LOG/lock-to.log)
case "$r" in *"RESULT: PASS"*) ok=1;; *) ok=0;; esac
report lock-to $((SECONDS - t0)) $ok "GEN=1 LOCK_TO=1" "${r:-no result}"

# The lite profile (make PROFILE=lite): only what a Linux host uses judged; the rest of the runs are full
t0=$SECONDS
make --no-print-directory run SIM=verilator "$@" PROFILE=lite > $LOG/lite.log 2>&1
r=$(grep -a -m1 'RC MODEL RESULT\|time limit' $LOG/lite.log)
case "$r" in *"RESULT: PASS"*) grep -a -q 'Checker: profile lite:' $LOG/lite.log && ok=1 || ok=0;; *) ok=0;; esac
report lite $((SECONDS - t0)) $ok "PROFILE=lite" "${r:-no result}"

# The testcases (make CASE=..., 3.sw/a7rc/README.md, Testcases), one run of these stages only: the
# rules each needs checked at least once, none violated
t0=$SECONDS
make --no-print-directory run SIM=verilator "$@" CASE=ur,msi-be,msi-off,cpl-unexp,dllp-rsvd,mps-over,malformed,credits > $LOG/cases.log 2>&1
r=$(grep -a -m1 'RC MODEL RESULT\|time limit' $LOG/cases.log)
ok=0
case "$r" in *"RESULT: PASS"*) ok=1
    for k in CFG.UR-DETECTED DL.RSVD-RX TL.MPS-SUPPORTED TL.MALFORMED TL.MSI; do
        grep -a -q -E "${k//./\\.} +[0-9.]+ +[1-9][0-9]* +0 " $LOG/cases.log || ok=0
    done;;
esac
report cases $((SECONDS - t0)) $ok "CASE=ur,msi-be,...,credits" "${r:-no result}"

# Line noise (make NOISE=20): random symbols towards the endpoint, then the RC,
# reads outstanding; the endpoint recovers through Recovery, LinkUp held
# (PL.NOISE). At the PIPE, then on the serial line (any 10-bit code: symbol lock lost)
for c in "noise:" "noise-serial:IFACE=serial"; do
    n=${c%%:*}; v=${c#*:}
    t0=$SECONDS
    make --no-print-directory run SIM=verilator $v "$@" NOISE=20 > $LOG/$n.log 2>&1
    r=$(grep -a -m1 'RC MODEL RESULT\|time limit' $LOG/$n.log)
    case "$r" in *"RESULT: PASS"*) grep -a -q -E 'PL\.NOISE +[0-9.]+ +[1-9][0-9]* +0 ' $LOG/$n.log && ok=1 || ok=0;; *) ok=0;; esac
    report $n $((SECONDS - t0)) $ok "$v NOISE=20" "${r:-no result}"
done

# The checker against broken endpoints (../4.build/mutants.py)
t0=$SECONDS
make --no-print-directory mutants SIM=verilator MUTANT_JOBS=6 > $LOG/mutants.log 2>&1 && ok=1 || ok=0
report mutants $((SECONDS - t0)) $ok "mutants" "$(grep -a 'mutants missed' $LOG/mutants.log)"


# Cocotb + cocotbext-pcie on openCologne-PCIE's RTL: OC_RTL, else the checkout
# this BFM is a submodule of (5.sim/vip/openPCIE_BFM), else ~/openCologne-PCIE.
# Skipped without cocotb-config or any of them; an OC_RTL given but missing fails
if [ -n "${DUT_FILELIST:-}" ]; then
    if command -v cocotb-config >/dev/null 2>&1; then
        t0=$SECONDS
        make --no-print-directory cocotb DUT_FILELIST="$DUT_FILELIST" ${DUT_WRAPPER+DUT_WRAPPER="$DUT_WRAPPER"} ${TOPLEVEL+TOPLEVEL="$TOPLEVEL"} > $LOG/cocotb.log 2>&1 && ok=1 || ok=0
        r=$(grep -aoE 'TESTS=[0-9]+ PASS=[0-9]+ FAIL=[0-9]+ SKIP=[0-9]+' $LOG/cocotb.log | paste -sd ';' - | sed 's/;/; /g')
        report cocotb $((SECONDS - t0)) $ok "cocotb (DUT_FILELIST)" "${r:-no TESTS= line, see cocotb.log}"
    else
        : > $LOG/cocotb.log
        report cocotb 0 0 "cocotb (DUT_FILELIST)" "no cocotb-config"
    fi
else
    oc_given=${OC_RTL:+1}
    OC_RTL=${OC_RTL:-$(cd ../../../.. && pwd)}
    [ -n "$oc_given" ] || [ -f "$OC_RTL/2.rtl/pcie_top.filelist" ] || OC_RTL=$HOME/openCologne-PCIE
    if [ -n "$oc_given" ] && [ ! -d "$OC_RTL" ]; then
        : > $LOG/cocotb.log
        report cocotb 0 0 "cocotb (OC_RTL)" "no $OC_RTL"
    elif command -v cocotb-config >/dev/null 2>&1 && [ -d "$OC_RTL" ]; then
        t0=$SECONDS
        make --no-print-directory cocotb OC_RTL="$OC_RTL" > $LOG/cocotb.log 2>&1 && ok=1 || ok=0
        r=$(grep -aoE 'TESTS=[0-9]+ PASS=[0-9]+ FAIL=[0-9]+ SKIP=[0-9]+' $LOG/cocotb.log | paste -sd ';' - | sed 's/;/; /g')
        report cocotb $((SECONDS - t0)) $ok "cocotb (OC_RTL)" "${r:-no TESTS= line, see cocotb.log}"
    elif [ "${COCOTB:-0}" = "1" ]; then
        : > $LOG/cocotb.log
        report cocotb 0 0 "cocotb (COCOTB=1)" "no cocotb-config or openCologne-PCIE (set OC_RTL)"
    else
        echo "cocotb: SKIPPED (no cocotb-config, or no openCologne-PCIE: set OC_RTL)"
    fi
fi

echo "regression: $fails failed"
[ $fails = 0 ]
