.DEFAULT_GOAL := sim

SIM ?= verilator
TOPLEVEL_LANG ?= verilog

VERILOG_SOURCES += $(CURDIR)/../../rtl//i2s_pkg.sv
VERILOG_SOURCES += $(CURDIR)/../../rtl//i2s_tx.sv

COCOTB_TOPLEVEL = i2s_tx
COCOTB_TEST_MODULES = test_i2s_tx

EXTRA_ARGS += --trace --trace-structs

export WAVES=1

include $(shell cocotb-config --makefiles)/Makefile.sim
