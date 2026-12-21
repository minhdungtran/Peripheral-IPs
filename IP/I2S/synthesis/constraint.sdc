create_clock -name sys_clk -period 10.0 [get_ports clk_i]

# System-side inputs
set sys_inputs [get_ports {
    clk_div_i*
    clk_en_i
    data_width_i*
    slot_width_i*
    rst_ni
    rx_en_i
    rx_fifo_flush_i
    rx_ready_i
    tx_en_i
    tx_fifo_flush_i
    tx_valid_i
    tx_data_i*
}]

# System-side outputs
set sys_outputs [get_ports {
    rx_data_o*
    rx_fifo_empty_o
    rx_fifo_full_o
    rx_level_o*
    rx_overflow_o
    rx_sync_o
    rx_valid_o
    tx_fifo_empty_o
    tx_fifo_full_o
    tx_level_o*
    tx_ready_o
    tx_sync_o
    tx_underflow_o
}]

# Preliminary I/O timing budgets (ns)
set_input_delay  -clock sys_clk -max 2.0 $sys_inputs
set_input_delay  -clock sys_clk -min 0.1 $sys_inputs

set_output_delay -clock sys_clk -max  2.0 $sys_outputs
set_output_delay -clock sys_clk -min -0.1 $sys_outputs