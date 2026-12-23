.DEFAULT_GOAL := sim

SIM ?= verilator
TOPLEVEL_LANG ?= verilog

VERILOG_SOURCES += $(CURDIR)/../../rtl/uart_pkg.sv
VERILOG_SOURCES += $(CURDIR)/../../rtl/uart_tx.sv


COCOTB_TOPLEVEL = uart_tx
COCOTB_TEST_MODULES = test_uart_tx

EXTRA_ARGS += --trace --trace-structs

export WAVES=1

include $(shell cocotb-config --makefiles)/Makefile.sim
