.DEFAULT_GOAL := sim

SIM ?= verilator
TOPLEVEL_LANG ?= verilog

VERILOG_SOURCES += $(CURDIR)/../../rtl/fifo.sv
VERILOG_SOURCES += $(CURDIR)/../../rtl/uart_pkg.sv
VERILOG_SOURCES += $(CURDIR)/../../rtl/uart_clkgen.sv
VERILOG_SOURCES += $(CURDIR)/../../rtl/uart_tx.sv
VERILOG_SOURCES += $(CURDIR)/../../rtl/uart_rx.sv
VERILOG_SOURCES += $(CURDIR)/../../rtl/uart_top.sv



COCOTB_TOPLEVEL = uart_top
COCOTB_TEST_MODULES = test_uart_top

EXTRA_ARGS += --trace --trace-structs

export WAVES=1

include $(shell cocotb-config --makefiles)/Makefile.sim
