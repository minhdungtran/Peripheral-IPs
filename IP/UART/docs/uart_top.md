# UART TOP MODULE

- Reference: [PULP OBI UART](https://github.com/pulp-platform/obi_peripherals/tree/main/obi_uart)

## Interface
```systemverilog
module uart_top 
    import uart_pkg::*;
#(
    parameter uart_config_t CFG = UART_CONFIG_DEFAULT,
    localparam int unsigned FIFO_LEVEL_W = $clog2(CFG.FIFO_DEPTH + 1)
)
(
    input logic clk_i,
    input logic rst_ni,

    // External UART interface
    input  logic rx_bit_i,
    output logic tx_bit_o,

    // FIFO interface
    input  logic tx_valid_i,
    output logic tx_ready_o,

    output logic rx_valid_o,
    input  logic rx_ready_i,

    // CTRL
    input logic tx_en_i,
    input logic rx_en_i,

    // CFG
    input logic parity_en_i,
    input logic parity_odd_i,

    // BAUD
    input logic [CFG.DIVISOR_WIDTH-1:0] divisor_i,
    input os_t  os_i,

    // STATUS
    output logic rx_empty_o,
    output logic rx_full_o,
    output logic tx_empty_o,
    output logic tx_full_o,
    output logic rx_overrun_o,
    
    // DATA
    output rx_fifo_data_t             rx_data_o,
    input  logic [CFG.DATA_WIDTH-1:0] tx_data_i,


    // LEVEL
    output logic [FIFO_LEVEL_W-1:0] rx_level_o,
    output logic [FIFO_LEVEL_W-1:0] tx_level_o,

    // FIFO CTRL
    input logic rx_flush_i,
    input logic tx_flush_i
);
```

## Architecture
<p align="center">
  <img src="uart_fifo_architecture.png" alt="I²S controller architecture showing the transmit and receive paths, FIFOs and clock generator" width="700">
</p>

## Operations

Integrates the TX FIFO, RX FIFO, transmitter, receiver and clock generator. Individual module 
behavior is defined in their respective specifications.
  
Clock generation

- TX and RX share the same baud rate configuration and support simultaneous full-duplex communication.
  
- TX consumes baud ticks, while RX consumes oversampling ticks and independently aligns its sampling 
  phase with the detected START bit.

- divisor_i = 0 disables clock generation.

FIFO

- One fifo entry in TX presents `CFG.DATA_WIDTH` uart data.
  One fifo entry in RX presents `CFG.DATA_WIDTH` with parity and framing error bits follow.

- The fifo handshake is handled already by fifo modules.
  
- When the RX FIFO cannot accept a completed frame, the incoming frame is discarded and 
  rx_overrun_o pulses HIGH for one system clock cycle.

Enable and disable
  
- Disabling TX immediately aborts the ongoing transmission
  and returns the TX line HIGH.

- Disabling RX immediately discards the ongoing reception.
  
- FIFO accesses remain available while TX or RX is disabled.

- Flushing a FIFO discards queued entries without interrupting ongoing transmission or reception.

- Discarding an incoming frame due to FIFO flush shall not generate an overrun event.

Configuration

- Configuration management and validation are handled by software and the register interface. To safely 
  update the configuration, the modified and related models should be disabled first.

- Baud rate, oversampling and parity configurations shall remain stable while clock generation is enabled.

