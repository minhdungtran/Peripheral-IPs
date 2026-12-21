export DESIGN_NAME = i2s_top
export PLATFORM    = nangate45

export VERILOG_FILES = \
    /work/rtl/i2s_pkg.sv \
    /work/rtl/i2s_rx.sv \
    /work/rtl/i2s_tx.sv \
    /work/rtl/i2s_clkgen.sv \
    /work/rtl/fifo.sv \
    /work/rtl/i2s_top.sv

export SYNTH_HDL_FRONTEND = slang

export SDC_FILE      = /work/synthesis/constraint.sdc

export ABC_AREA      = 1
export SYNTH_REPEATABLE_BUILD ?= 1

# Floorplanning
export CORE_UTILIZATION = 55
export CORE_ASPECT_RATIO = 1.0

# Placement
export PLACE_DENSITY_LB_ADDON = 0.20
