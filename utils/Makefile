dir_i2s  := $(CURDIR)/../IP/I2S
dir_uart := $(CURDIR)/../IP/UART
dir_fifo := $(CURDIR)/../IP/FIFO

# make <action> <ip> [component]
ip   := $(word 2,$(MAKECMDGOALS))
part := $(word 3,$(MAKECMDGOALS))
base := $(dir_$(ip))
rtl  := $(base)/rtl

.PHONY: help lint test
help:
	@echo "make {lint,test} {i2s,uart,fifo} [component]"

.PHONY: $(ip) $(part)
$(sort $(ip) $(part)):
	@:

# rtl files
files := $(sort $(wildcard $(rtl)/*.sv $(rtl)/*.v))
names := $(basename $(notdir $(files)))
tops  := $(ip)_top $(ip) $(if $(filter fifo,$(ip)),async_fifo)
TOP   ?= $(firstword $(part) $(foreach t,$(tops),$(filter $(t),$(names))))

pkgs := $(filter %_pkg.sv,$(files))
mods := $(filter-out $(pkgs),$(files))

ifneq ($(part),)
mods := $(filter $(rtl)/$(part).sv $(rtl)/$(part).v,$(mods))
endif

# Lint
VERILATOR   ?= verilator
RTL_SOURCES ?= $(pkgs) $(mods)

lint:
	$(VERILATOR) --lint-only -Wall --top-module $(TOP) -I$(rtl) -y $(rtl) $(RTL_SOURCES)

# Test
ifneq ($(part),)
suites := $(wildcard $(base)/test/$(part)/Makefile)
else
suites := $(wildcard $(base)/test/*/Makefile)
endif

test_dirs := $(dir $(suites))

.PHONY: $(test_dirs)
test: $(test_dirs)
	$(if $(test_dirs),,$(error No test found))

$(test_dirs):
	+$(MAKE) -C "$@"
