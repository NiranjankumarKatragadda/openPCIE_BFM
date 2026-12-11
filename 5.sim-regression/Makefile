# SPDX-FileCopyrightText: 2026 Chili.CHIPS
#
# SPDX-License-Identifier: BSD-3-Clause

# =============================================================================
# openPCIE_BFM self-test: the Artix-7 RC model (node 2) against the endpoint model
# (node 1), two pcieVHost nodes back to back on a PIPE link (tb.sv).
#
# Run FROM THIS FOLDER, on Linux or WSL:
#   make [SIM=...] run     build and run; exit 0 on RC MODEL RESULT: PASS
#   make all-sims          run on every simulator, one line each
#   make regress           the tester over seeds 1 to SEEDS
#   make mutants           the checker against broken endpoints: each must fail
#                          its rule (../4.build/mutants.py, MUTANT_JOBS at a time)
#   make sanity            the sanity list (run-sanity.sh), a few minutes
#   make regression        the regression list (run-regression.sh)
#   make lint              Verible on our SystemVerilog (../4.build/lint.verible)
#   make clean             removes work/
#
# Everything a build or run makes goes to work/: work/<SIM>/<config>/ (the
# build, run.log), work/regress/<config>/<seed>/, work/logs/.
#
# SIM    verilator (default), icarus, xsim (Vivado), janushdl (jhdl)
# LANES  1 (default) or 4
# GEN    the fastest rate both sides advertise: 1 or 2 (default 2 at x1, 1 at x4)
# PHY    none (default): the models meet at the PIPE; core: the RC model is
#        the MAC (2.rtl/pipe_mac_adapter.sv) of a PIPE PHY (2.rtl/pipe_phy_core.sv)
# A7RC   0 (default): the RC model is a tester; 1: literal, only what the lab
#        RC sends
# WRAP   n (default): both nodes in PIPExN__pcieVHost; x1: RCPIPEx1__pcieVHost
#        and PIPEx1__pcieVHost (x1, Gen1 only)
# SEED   the tester's random stimulus (default 1), read at run time
# INIT_SEED  Verilator: the registers start at random values, so a missing
#        reset shows; the seed is printed (default: a random one). INIT_SEED=<n>
#        repeats a run, INIT_SEED=off starts them at 0
# MIX    the tester's random mix: N writes and reads (default 64), read at
#        run time; sustained load, as on hardware. About 0.4 us a request:
#        MIX=1000 ends at 890 us; above MIX=3000 raise RUN_US
# SOAK   the tester's read soak: N 1-DW reads at the highest rate, all 32
#        tags busy (default 0, off), read at run time; raise RUN_US to fit
# IDLE_TO 1: a Recovery whose Recovery.Idle has no Idle data from the RC: the
#        endpoint must time out to Recovery.RcvrLock (PL.IDLE-TO); 2-4 ms more,
#        RUN_US 6000 (default 0, off), read at run time
# LOCK_TO 1: a disturbed link: a Recovery in which the RC never sends 8 good TS1
#        in a row; after 24 ms the endpoint must go from Recovery.RcvrLock to
#        Configuration, LinkUp held; RUN_US 30000 (default 0, off), read at run time
# NO_SKP 1: the RC sends no SKP Ordered Set in L0; after 128 us the endpoint
#        must go to Recovery by itself. Optional in the spec, and the endpoint
#        here does not, so it fails (default 0, off), read at run time
# BURST  the tester's posted burst: N 1-DW writes back to back (default 64;
#        0 skips it), read at run time
# BURST_ROUNDS  R rounds of the burst, each read back (default 1)
# ACK    the RC's Ack delay, symbol times (default: the profile's, 92 at x1)
# HOT_RESET 0: the tester's Hot Reset left out (default 1: 2 ms of link time)
# LOOPBACK 0: the tester's Loopback left out (default 1: 2 ms of link time)
# COMPLIANCE 1: Hot Reset, then the RC electrically idle 60 ms: the endpoint's
#        Polling.Compliance (PL.COMPLIANCE; default 0, off), read at run time
# PERST  0: the tester's second Fundamental Reset (PERST#, PL.PERST) left out
#        (default 1: 100 us of PERST#, then training), read at run time
# NOISE  US: line noise for US microseconds, towards the endpoint, then the RC,
#        reads outstanding (PL.NOISE; default 0, off; 20 is past four replay
#        timers at Gen1), read at run time
# PROFILE lite or full (default): lite judges only what a Linux host uses
# CASE   one testcase: after the firmware and the configuration sweep, only
#        that stage of the tester (3.sw/a7rc/README.md, Testcases), e.g.
#        CASE=ur; read at run time (A7RC_CASE; default: every stage)
# RUN_US time limit in us (default 8000; 12000 with IDLE_TO=1 or IFACE=serial, 35000 with
#        LOCK_TO=1, 70000 with COMPLIANCE=1)
# SEEDS  make regress: seeds 1 to SEEDS (default 10), REGRESS_JOBS at a time
#        (default 4), by ../4.build/regress.sh; Verilator or Icarus
# WAVES  1: make run also writes the waveform, work/waves/<SIM>.<config>.fst,
#        and a WaveCrux session for it, work/waves/<SIM>.<config>.wavecrux
#        (../4.build/wavecrux-session.py; default 0)
#
# The VIP (VProc, pcieVHost, mem_model) is built once per version by
# ../4.build/build-vip.sh into ~/.cache/openPCIE_BFM/vip.d/<stamp>, with
# 1.upstream/patches/pcievhost-speed.patch and
# 1.upstream/patches/vproc-coroutine.patch.
# =============================================================================

COCOTB ?= 0
export COCOTB

SIM    ?= verilator
WRAP   ?= n
LANES  ?= 1
GEN    ?= $(if $(or $(filter 4,$(LANES)),$(filter x1,$(WRAP))),1,2)
PHY    ?= none
A7RC   ?= 0
SEED   ?= 1
ifndef INIT_SEED
  INIT_SEED := $(shell bash -c 'echo $$((RANDOM + 1))')
endif
export INIT_SEED
INIT_ARGS = $(if $(filter off,$(INIT_SEED)),,+verilator+rand+reset+2 +verilator+seed+$(INIT_SEED))
MIX    ?= 64
SOAK   ?= 0
IDLE_TO ?= 0
LOCK_TO ?= 0
export A7RC_LOCK_TO = $(LOCK_TO)
NO_SKP ?= 0
export A7RC_NO_SKP = $(NO_SKP)
BURST  ?= 64
export A7RC_BURST = $(BURST)
BURST_ROUNDS ?= 1
export A7RC_BURST_ROUNDS = $(BURST_ROUNDS)
CASE   ?=
export A7RC_CASE = $(CASE)
ACK    ?=
START_US ?=
export A7RC_START_US = $(START_US)
export A7RC_ACK_TICKS = $(ACK)

# MPS: Max_Payload_Size the RC sets, 128 or 256 bytes, at most what the endpoint
# supports (default: 256 for odd seeds, 128 for even ones)
MPS ?=
export A7RC_MPS = $(MPS)

# INITFC: the RC's InitFC credits, 0 the lab RC's, 1 infinite Posted and
# Non-Posted, 2 the least a Root Port may give (default: by seed, SEED % 4: 2
# for 2, 1 for 3, else 0)
INITFC ?=
export A7RC_INITFC = $(INITFC)

# STREAM: the tester's long transfers, us of link time each way and BAR (default
# 60; 0: none)
STREAM ?=
export A7RC_STREAM = $(STREAM)

# RC_HOST: the host behind the RC, a profile for the tester's CPU lines
# (3.sw/a7rc/README.md, Host profiles): none (default, an ideal host) or
# rpi_cm5; read at run time. Not HOST: tcsh exports that as the machine's name
RC_HOST ?=
export A7RC_HOST = $(RC_HOST)

# HOT_RESET, LOOPBACK: 0 leaves the tester's Hot Reset, Loopback out (2 ms of
# link time each; off unless set, so off in another project's runs);
# COMPLIANCE: 1 adds Polling.Compliance (60 ms); read at run time
HOT_RESET ?= 1
export A7RC_HOT_RESET = $(HOT_RESET)
LOOPBACK ?= 1
export A7RC_LOOPBACK = $(LOOPBACK)
COMPLIANCE ?= 0
export A7RC_COMPLIANCE = $(COMPLIANCE)

# PERST: 0 leaves the tester's PERST# out (on unless set to 0 here; off unless
# set in another project's runs); NOISE: line noise, us each way (default 0,
# off); read at run time
PERST ?= 1
export A7RC_PERST = $(PERST)
NOISE ?= 0
export A7RC_NOISE = $(NOISE)

# PROFILE: lite, what a Linux host uses with an endpoint driver: the full-only
# rules not judged, the full-only stimulus left out; full, everything (default
# here; another project's run is full unless it sets A7RC_PROFILE). Read at run
# time (3.sw/a7rc/README.md, Profiles: lite and full)
PROFILE ?= full
export A7RC_PROFILE = $(PROFILE)
RUN_US ?= $(if $(filter 1,$(COMPLIANCE)),70000,$(if $(filter 1,$(LOCK_TO)),35000,$(if $(filter 1,$(IDLE_TO))$(filter serial,$(IFACE)),12000,8000)))
WAVES  ?= 0
IFACE  ?= pipe
PPM    ?= 0
RETIME ?= 1

ifeq ($(filter n x1,$(WRAP)),)
  $(error WRAP must be n or x1 (got "$(WRAP)"))
endif
ifeq ($(WRAP),x1)
  ifneq ($(LANES)$(GEN),11)
    $(error WRAP=x1 is x1 Gen1: LANES=1 GEN=1)
  endif
endif

ifeq ($(filter verilator icarus xsim janushdl,$(SIM)),)
  $(error SIM must be verilator, icarus, xsim or janushdl (got "$(SIM)"))
endif
ifeq ($(filter 1 4,$(LANES)),)
  $(error LANES must be 1 or 4 (got "$(LANES)"))
endif
ifeq ($(filter 1 2,$(GEN)),)
  $(error GEN must be 1 or 2 (got "$(GEN)"))
endif
ifeq ($(filter none core,$(PHY)),)
  $(error PHY must be none or core (got "$(PHY)"))
endif
ifeq ($(filter 0 1,$(A7RC)),)
  $(error A7RC must be 0 or 1 (got "$(A7RC)"))
endif
ifeq ($(filter 0 1,$(WAVES)),)
  $(error WAVES must be 0 or 1 (got "$(WAVES)"))
endif

SEEDS         ?= 10
REGRESS_JOBS  ?= 4
REGRESS_S     ?= 300
REGRESS_TRIES ?= 2
REGRESS_QUIET ?= 1

BFM        := $(abspath $(CURDIR)/..)
WORK       := $(CURDIR)/work
CFG         = $(if $(filter serial,$(IFACE)),serial.x$(LANES)g$(GEN).ppm$(PPM).rt$(RETIME),$(WRAP).x$(LANES)g$(GEN).$(PHY))$(if $(filter 1,$(A7RC)),.a7rc)
OBJDIR      = $(WORK)/$(SIM)/$(CFG)$(if $(filter 1,$(WAVES)),.waves)
WAVES_OUT   = $(WORK)/waves/$(SIM).$(CFG)

# ---- tools --------------------------------------------------------------------
HOST_CC    ?= gcc
HOST_CXX   ?= g++
HOST_AR    ?= ar
VERILATOR  ?= verilator
IVERILOG   ?= iverilog
VVP        ?= vvp
JHDL       ?= jhdl
XILINX_VIVADO ?= $(HOME)/Xilinx/2026.2/Vivado
XVLOG      ?= $(XILINX_VIVADO)/bin/xvlog
XELAB      ?= $(XILINX_VIVADO)/bin/xelab
XSIM       ?= $(XILINX_VIVADO)/bin/xsim

# ---- the VIP ------------------------------------------------------------------
VIP_ENV     = VIP_PATCH=$(BFM)/1.upstream/patches/pcievhost-speed.patch \
              VPROC_PATCH=$(BFM)/1.upstream/patches/vproc-coroutine.patch
ifndef VIP_DIR
VIP_DIR    := $(shell $(VIP_ENV) bash $(BFM)/4.build/build-vip.sh)
$(if $(VIP_DIR),,$(error building the VIP failed: $(VIP_ENV) bash $(BFM)/4.build/build-vip.sh))
endif
export VIP_DIR

# ---- C/C++: the two programs, the checker, the LTSSM helper -------------------
#   usercode/VUserMain1.cpp  the endpoint (node 1)
#   3.sw/a7rc/VUserMain2.cpp      the Artix-7 RC model (node 2), 3.sw/a7rc/a7rc_check.cpp
#   3.sw/ltssm/ltssm.c            link training, for both
OPTFLAG    ?= -O2 -g
CPPSTD      = -std=c++20
INCLPATHS   = -I$(CURDIR)/usercode -I$(BFM)/3.sw/a7rc -I$(VIP_DIR)/include
DEFS        = -DVPROC -DEXCLUDE_LTSSM -DEP_GEN=$(GEN) -DRC_GEN=$(GEN) -DA7RC_LITERAL=$(A7RC) \
              -DLANE_REV_EP=1 -DLANE_REV_RC=0 $(if $(filter serial,$(IFACE)),-DSIM_SERIAL)
ifeq ($(SIM),icarus)
  ICA_INC   = $(dir $(shell command -v $(IVERILOG)))../include/iverilog
  ICA_LIB   = $(dir $(shell command -v $(IVERILOG)))../lib
  DEFS     += -DICARUS -I$(ICA_INC)
else
  DEFS     += -DVPROC_SV
endif
USER_SRC    = $(CURDIR)/usercode/VUserMain1.cpp $(BFM)/3.sw/a7rc/VUserMain2.cpp $(BFM)/3.sw/a7rc/a7rc_check.cpp \
              $(BFM)/3.sw/ltssm/ltssm.c
VOBJS       = $(addprefix $(OBJDIR)/,$(patsubst %.cpp,%.o,$(patsubst %.c,%.o,$(notdir $(USER_SRC)))))
USERLIB     = $(OBJDIR)/libuser.a
# the VIP's libraries (build-vip.sh): a patch changes them, and the models
# must be linked again then too
VIP_LIBS    = $(wildcard $(VIP_DIR)/lib/*.a)

# ---- HDL ----------------------------------------------------------------------
# The sources, rendered by ../4.build/filelist.sh (absolute paths, in order):
# ../2.rtl/bfm.filelist (the models, openPCIE_BFM_pkg first), the VIP's
# $(VIP_DIR)/vip.filelist (build-vip.sh), then the bench, tb.filelist or
# tb_serial.filelist (IFACE=serial). No include files, no include path.
# Every simulator gets them in $(OBJDIR)/hdl.f (XSIM: hdl.prj), written when
# the set changes. Verilator, XSIM and JanusHDL read them all, so the
# self-test also compiles what it does not run. Icarus 14 leaves out what
# this run does not use: it parses neither pipe_mac_adapter.sv's assertions
# nor PIPExN__pcieVHost.sv (an automatic variable in an always block,
# iverilog#1789, fixed after our build)
FILELIST    = bash $(BFM)/4.build/filelist.sh
BENCH_LIST  = $(CURDIR)/$(if $(filter serial,$(IFACE)),tb_serial,tb).filelist
HDL_LIST   := $(shell $(FILELIST) $(BFM)/2.rtl/bfm.filelist $(VIP_DIR)/vip.filelist $(BENCH_LIST))
$(if $(filter 0,$(.SHELLSTATUS)),,$(error filelist.sh failed: $(FILELIST) $(BFM)/2.rtl/bfm.filelist $(VIP_DIR)/vip.filelist $(BENCH_LIST)))
USE_PIPE    = $(filter pipe,$(IFACE))
ICA_SKIP    = $(if $(and $(USE_PIPE),$(filter n,$(WRAP))),,%/pcieVHostPipexN.sv %/PIPExN__pcieVHost.sv) \
              $(if $(and $(USE_PIPE),$(filter x1,$(WRAP))),,%/PIPEx1__pcieVHost.sv %/RCPIPEx1__pcieVHost.sv) \
              $(if $(filter core,$(PHY)),,%/pipe_phy_core.sv %/pipe_mac_adapter.sv) \
              $(if $(WAVES_X4),,%/pipe_x4_view.sv)
HDL_SRC     = $(if $(filter icarus,$(SIM)),$(filter-out $(ICA_SKIP),$(HDL_LIST)),$(HDL_LIST))
# No `timescale in the HDL: each simulator gets 1ns/10ps on its command line
# (Verilator --timescale, Icarus +timescale+ in a command file, xelab
# --timescale, JanusHDL --timescale). The models' delays carry units.
TIMESCALE   = 1ns/10ps
# The bench's parameters, name=value, each simulator's way (no macros): only
# those the bench has, tb.sv (PIPE) or tb_serial.sv (IFACE=serial)
TB_PARAMS   = LANES=$(LANES) RUN_US=$(RUN_US) $(WAVES_PARAMS) \
              $(if $(filter serial,$(IFACE)),PPM=$(PPM) RX_RETIME=$(RETIME), \
                PHY=$(if $(filter core,$(PHY)),1,0) X1=$(if $(filter x1,$(WRAP)),1,0))

# make WAVES=1: the dump in tb.sv; Verilator and Icarus write FST, XSIM and
# JanusHDL VCD (converted by vcd2fst)
WAVES_ON    = $(filter 1,$(WAVES))
WAVES_X4    = $(and $(WAVES_ON),$(filter 4,$(LANES)))
WAVES_VCD   = $(and $(WAVES_ON),$(filter xsim janushdl,$(SIM)))
WAVES_PARAMS = $(if $(WAVES_ON),WAVES=1 $(if $(WAVES_VCD),WAVES_VCD=1) \
               $(if $(and $(WAVES_X4),$(filter-out serial,$(IFACE))),WAVES_X4=1))
VCD2FST    ?= vcd2fst
PYTHON     ?= python3

# =============================================================================
.PHONY: all run all-sims regress mutants lint sanity regression clean help FORCE
.DEFAULT_GOAL := all

$(OBJDIR):
	@mkdir -p $@/hex

# the sources of this build (HDL_SRC), rewritten only when they change
$(OBJDIR)/hdl.f: FORCE | $(OBJDIR)
	@printf '%s\n' $(HDL_SRC) > $@.new; cmp -s $@.new $@ && rm -f $@.new || mv -f $@.new $@

$(OBJDIR)/%.o: $(CURDIR)/usercode/%.cpp | $(OBJDIR)
	@$(HOST_CXX) -c -fPIC -MMD -MP $(OPTFLAG) $(CPPSTD) -Wno-write-strings $(DEFS) $(INCLPATHS) $< -o $@

$(OBJDIR)/%.o: $(BFM)/3.sw/a7rc/%.cpp | $(OBJDIR)
	@$(HOST_CXX) -c -fPIC -MMD -MP $(OPTFLAG) $(CPPSTD) -Wno-write-strings $(DEFS) $(INCLPATHS) $< -o $@

$(OBJDIR)/%.o: $(BFM)/3.sw/ltssm/%.c | $(OBJDIR)
	@$(HOST_CC) -c -fPIC -MMD -MP $(OPTFLAG) $(DEFS) $(INCLPATHS) $< -o $@

$(USERLIB): $(VOBJS)
	@rm -f $@
	@$(HOST_AR) cr $@ $(VOBJS)

# the VIP the objects were compiled against: another VIP_DIR (VIP version)
# recompiles them with its headers, and so relinks
$(OBJDIR)/vip.ref: FORCE | $(OBJDIR)
	@[ "$$(cat $@ 2>/dev/null)" = "$(VIP_DIR)" ] || echo "$(VIP_DIR)" > $@
$(VOBJS): $(OBJDIR)/vip.ref

# ---- Verilator: one native executable, the models linked in (DPI-C) ----------
# CFG_LDFLAGS_VERILATED cleared: a Verilator built with mold links through it,
# and mold fails on network shares
ifeq ($(SIM),verilator)
SIMEXE      = $(OBJDIR)/Vtb
$(SIMEXE): $(USERLIB) $(VIP_LIBS) $(OBJDIR)/hdl.f FORCE
	@for f in $(USERLIB) $(VIP_LIBS); do [ $$f -nt $@ ] && rm -f $@; done; true
	@$(VERILATOR) --binary -sv --timing --timescale $(TIMESCALE) --top-module tb -Mdir $(OBJDIR) $(if $(WAVES_ON),--trace-fst) \
	    -Wno-fatal -Wno-WIDTH -Wno-lint -Wno-style \
	    $(addprefix -G,$(TB_PARAMS)) -f $(OBJDIR)/hdl.f \
	    -MAKEFLAGS "--quiet CFG_LDFLAGS_VERILATED=" -CFLAGS "$(CPPSTD) -Wno-attributes" \
	    -LDFLAGS "-Wl,-whole-archive $(USERLIB) -Wl,-no-whole-archive -L$(VIP_DIR)/lib -lcosimlnx -lpcielnx -lpthread -lrt -ldl -rdynamic"
SIM_CMD     = $(SIMEXE) $(INIT_ARGS)
endif

# ---- Icarus: the models over VPI ---------------------------------------------
ifeq ($(SIM),icarus)
SIMEXE      = $(OBJDIR)/sim
$(OBJDIR)/VProc.vpi: $(USERLIB) $(VIP_LIBS)
	@$(HOST_CXX) -shared -fPIC -pthread -rdynamic -o $@ \
	    -Wl,-whole-archive $(USERLIB) -Wl,-no-whole-archive \
	    -Wl,-whole-archive -L$(VIP_DIR)/lib -lpcieica -lcosimica -Wl,-no-whole-archive \
	    -L$(ICA_LIB) -lvpi -lrt -ldl
$(SIMEXE): $(OBJDIR)/VProc.vpi $(OBJDIR)/hdl.f FORCE
	@echo '+timescale+$(TIMESCALE)' > $(OBJDIR)/timescale.f
	@$(IVERILOG) -g2012 -c $(OBJDIR)/timescale.f -o $@ -s tb $(addprefix -Ptb.,$(TB_PARAMS)) -c $(OBJDIR)/hdl.f
SIM_CMD     = $(VVP) -n -M $(OBJDIR) -m VProc $(SIMEXE) $(if $(WAVES_ON),-fst)
endif

# ---- XSIM and JanusHDL: the models as a DPI-C library, VProc.so ---------------
# xsim loads Vivado's own, older libstdc++ first: ours is linked in statically
ifneq ($(filter xsim janushdl,$(SIM)),)
$(OBJDIR)/VProc.so: $(USERLIB) $(VIP_LIBS)
	@$(HOST_CXX) -shared -fPIC -rdynamic -static-libstdc++ -static-libgcc -o $@ \
	    -Wl,-whole-archive $(USERLIB) -Wl,-no-whole-archive \
	    -L$(VIP_DIR)/lib -lcosimlnx -lpcielnx -lpthread -lrt
endif

ifeq ($(SIM),xsim)
SIMEXE      = $(OBJDIR)/xsim.dir/tb/xsimk
$(SIMEXE): $(OBJDIR)/VProc.so $(OBJDIR)/hdl.f FORCE
	@cd $(OBJDIR) && sed 's/^/sv work /' hdl.f > hdl.prj && $(XVLOG) --nolog -prj hdl.prj > xvlog.out || { cat xvlog.out; exit 1; }
	@cd $(OBJDIR) && $(XELAB) --nolog -sv_root $(OBJDIR) -sv_lib VProc --timescale $(TIMESCALE) $(if $(WAVES_ON),--debug typical) $(foreach p,$(TB_PARAMS),-generic_top $(p)) \
	    --snapshot tb work.tb > xelab.out || { cat xelab.out; exit 1; }
SIM_CMD     = $(XSIM) --nolog -R tb
endif

# JanusHDL compiles the sources at each run
# --xprop merge: an if or a case on X runs every branch and merges the
# results, and the run lists where that happened. --strict: code IEEE 1800
# forbids is an error, also where its meaning is clear (without it: a
# warning, simulated as written; jhdl 0.31 or later)
ifeq ($(SIM),janushdl)
SIMEXE      = $(OBJDIR)/VProc.so
SIM_CMD     = $(JHDL) --top tb --timescale $(TIMESCALE) --xprop merge --strict $(addprefix -g,$(TB_PARAMS)) -f $(OBJDIR)/hdl.f \
              --sv-lib $(OBJDIR)/VProc.so
endif

FORCE:

all: $(SIMEXE) $(OBJDIR)/hdl.f

# Runs in $(OBJDIR), with hex/ContDisps.hex (the model's packet display). The
# exit code is 0 only on RC MODEL RESULT: PASS (xsim exits 0 after $fatal)
run: all
	@cp -f $(CURDIR)/hex/ContDisps.hex $(OBJDIR)/hex/
	@$(if $(filter verilator,$(SIM)),echo "INIT_SEED=$(INIT_SEED)")
	@cd $(OBJDIR) && rm -f tb.fst tb.vcd && A7RC_SEED=$(SEED) A7RC_MIX=$(MIX) A7RC_SOAK=$(SOAK) A7RC_IDLE_TO=$(IDLE_TO) $(SIM_CMD) 2>&1 | tee run.log; \
	r=0; grep -a -q 'RC MODEL RESULT: PASS' run.log || r=1; \
	if [ -n "$(WAVES_ON)" ]; then \
	  mkdir -p $(WORK)/waves; \
	  if [ -n "$(WAVES_VCD)" ]; then timeout 600 $(VCD2FST) tb.vcd $(WAVES_OUT).fst > /dev/null && rm -f tb.vcd; \
	  else mv -f tb.fst $(WAVES_OUT).fst; fi; \
	  $(if $(filter serial,$(IFACE)),: no session: PcieVhostSerial has no taps;) \
	  $(if $(filter serial,$(IFACE)),,$(PYTHON) $(BFM)/4.build/wavecrux-session.py x$(LANES) $(WAVES_OUT).fst $(WAVES_OUT).wavecrux || r=1;) \
	fi; exit $$r

# Every simulator in turn, one line each: result and wall time
all-sims:
	@mkdir -p $(WORK)/logs; for s in verilator icarus xsim janushdl; do \
	    t0=$$(date +%s); \
	    if $(MAKE) --no-print-directory SIM=$$s run > $(WORK)/logs/$$s.make.log 2>&1; then r=PASS; else r=FAIL; fi; \
	    echo "$$s: $$r, $$(( $$(date +%s) - t0 )) s (work/logs/$$s.make.log)"; \
	done

# The tester over seeds 1 to SEEDS, each in work/regress/<config>/<seed>/
regress: all
	@[ -n "$(filter verilator icarus,$(SIM))" ] || { echo "make regress: SIM=verilator or icarus"; exit 1; }
	@$(if $(filter verilator,$(SIM)),echo "INIT_SEED=$(INIT_SEED)")
	@A7RC_MIX=$(MIX) bash $(BFM)/4.build/regress.sh $(SEEDS) $(REGRESS_JOBS) $(REGRESS_S) $(REGRESS_TRIES) $(REGRESS_QUIET) \
	    $(WORK)/regress/$(SIM).$(CFG) "" -- $(SIM_CMD)

# Verible on our SystemVerilog: 2.rtl/bfm.filelist but the GPL files from
# upstream (pcieVHostPipexN.sv, openPCIE_BFM_pkg.sv), and the test benches
VERIBLE_LINT ?= verible-verilog-lint
LINT_SRC      = $(filter-out %/pcieVHostPipexN.sv %/openPCIE_BFM_pkg.sv, \
                  $(shell $(FILELIST) $(BFM)/2.rtl/bfm.filelist $(CURDIR)/tb.filelist $(CURDIR)/tb_serial.filelist))

lint:
	@$(VERIBLE_LINT) --rules_config=$(BFM)/4.build/lint.verible $(LINT_SRC) && echo "lint: Verible, $(words $(LINT_SRC)) files, clean"

# The checker against broken endpoints, each in work/mutants/<name>/: each
# must fail the rule it breaks. x1, at the PIPE, without a PHY
MUTANT_JOBS ?= 3
mutants:
	@$(PYTHON) $(BFM)/4.build/mutants.py --jobs $(MUTANT_JOBS) --out work/mutants --need gen2= --need idle-to=IDLE_TO=1 --need idle-count= --need hot-reset= --need loopback= --need compliance="COMPLIANCE=1 RUN_US=70000" --need noise="NOISE=20 GEN=1" --need perst= -- run SIM=$(SIM) RUN_US=30000

# A relative DUT_FILELIST or DUT_WRAPPER is taken from the caller's folder
caller_path = $(abspath $(if $(filter /%,$(1)),,$(PWD)/)$(1))
DUT_PATHS = $(foreach v,DUT_FILELIST DUT_WRAPPER,$(if $(strip $($(v))),$(v)="$(call caller_path,$(strip $($(v))))"))

sanity:
	@$(DUT_PATHS) bash run-sanity.sh

regression:
	@$(DUT_PATHS) bash run-regression.sh

help:
	@sed -n '/^# openPCIE_BFM/,/^# ====/p' Makefile

.PHONY: cocotb
cocotb:
	@$(MAKE) -C cocotb sim-all

clean:
	@rm -rf $(WORK) cocotb/results.xml

# -----------------------------------------------------------------------------
# Project:     openPCIE_BFM
# Description: PCIE simulation model, built on pcieVHost
# Version:     1.0
# Date:        Nov 14, 2026
# -----------------------------------------------------------------------------

# Header dependencies of the user objects (-MMD -MP)
-include $(wildcard $(OBJDIR)/*.d)
