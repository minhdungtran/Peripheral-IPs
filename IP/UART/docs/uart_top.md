# UART TOP MODULE


## Interface
```systemverilog
module uart_top #(
    parameter WIDTH = 8
) (
    input logic clk_i,
    input logic rst_i,

    input logic rx_bit_i,
    output logic tx_bit_o,

    input logic tx_en,
    input logic rx_en,
    
    // FIFO TX
    input  logic [WIDTH-1:0] f2tx_data_i,
    input  logic             f2tx_valid_i,
    output logic             tx2f_ready_o,

    // FIFO RX
    input  logic             rx2f_valid_o,
    input  logic             f2rx_ready_i,
    output logic [WIDTH-1:0] rx2f_data_o,
    
    // Clock configuration
    input logic [15:0] divisor_i,
    input logic os_sl_i,
    
    // Parity configuration
    input logic parity_en_i,
    input logic parity_odd_i,

    // Handshake
    input  logic cfg_valid_i,
    output logic cfg_ready_o,
);
```
## Requirements
- Instantiate one RX, one TX, one baud generator. The top module will be expoesed to two external FIFOs. 
- Both TX and RX shares the baud generator, which create `bclk_tick_o`. Configuration update are fed from the top module to RX and TX.
- Update configuration only when TX and RX are not busy and `cfg_valid_i && cfg_ready_o`. When this logic happens, baud generator loads new configuration and restart the division.
- At reset, all active configuration will be LOW.
- The UART supports independent TX and RX enable control through `tx_en`, `rx_en`.
- Active configuration remains stable when TX and RX are processing.

## Done when
- [ ] lint produces no error
- [ ] UVM environment test 