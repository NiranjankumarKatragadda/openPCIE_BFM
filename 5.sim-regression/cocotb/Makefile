# SPDX-FileCopyrightText: 2026 NK Verif Labs
# SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
#
# SPDX-License-Identifier: BSD-3-Clause

SIM ?= verilator
TOPLEVEL_LANG = verilog
OC_RTL ?= $(HOME)/openCologne-PCIE

# The EP RTL, without the PHY and the bench models: openCologne-PCIE's
# 2.rtl/pcie_top.filelist and trn_compat.filelist, rendered by its
# 4.build/hw_build/filelist.sh, as its 5.sim does (f5931b2 or newer)
OC_LISTS = $(OC_RTL)/2.rtl/pcie_top.filelist $(OC_RTL)/2.rtl/5.tlp/trn_compat.filelist
OC_RENDER = $(OC_RTL)/4.build/hw_build/filelist.sh
OC_MISSING := $(strip $(foreach f,$(OC_LISTS) $(OC_RENDER),$(if $(wildcard $(f)),,$(f))))
ifneq ($(OC_MISSING),)
  $(error OC_RTL=$(OC_RTL) lacks $(OC_MISSING): pass OC_RTL=/path/to/openCologne-PCIE (f5931b2 or newer))
endif
OC_SRCS := $(shell bash $(OC_RENDER) $(OC_LISTS) || echo OC_RENDER_FAILED)
ifneq ($(filter OC_RENDER_FAILED,$(OC_SRCS)),)
  $(error $(OC_RENDER) failed on $(OC_LISTS))
endif

WRAPPER ?= cocotb_tl_trn_wrap
VERILOG_SOURCES = $(OC_SRCS) ./$(WRAPPER).sv
SIM_BUILD ?= ../work/cocotb
TOPLEVEL ?= $(WRAPPER)
COCOTB_TEST_MODULES ?= test_trn_rc
COCOTB_RESULTS_FILE ?= $(SIM_BUILD)/results.xml
export COCOTB_RESULTS_FILE
EXTRA_ARGS += --timing --timescale 1ns/10ps ./cocotb_waivers.vlt
include $(shell cocotb-config --makefiles)/Makefile.sim

.PHONY: sim-all
sim-all:
	@status=0; \
	$(MAKE) sim || status=1; \
	$(MAKE) sim WRAPPER=cocotb_dll_tl_trn_wrap COCOTB_TEST_MODULES=test_dll_rc SIM_BUILD=../work/cocotb_dll COCOTB_RESULTS_FILE=../work/cocotb_dll/results.xml || status=1; \
	exit $$status
