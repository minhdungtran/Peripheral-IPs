# I2S IP

The I²S IP is a standalone, bus-independent peripheral designed for SoC integration. It supports full-duplex stereo audio communication, configurable sample and slot widths, programmable clock generation, and independent TX and RX FIFOs.

Reference: 
- [NXP UM11732 — I2S Bus Specification, Rev. 3.0](https://www.nxp.com/docs/en/user-manual/UM11732.pdf)
- [PULP Platform — UDMA_I2S](https://github.com/pulp-platform/udma_i2s/tree/master)

## Interface

```systemverilog
module i2s_top
    import i2s_pkg::*;
#(
    parameter i2s_config_t CFG = I2S_CONFIG_DEFAULT,
    localparam int unsigned FIFO_LEVEL_W = $clog2(CFG.FIFO_DEPTH + 1),
    localparam int unsigned FRAME_WIDTH  = 2 * CFG.MAX_DATA_WIDTH
) (
    // System
    input  logic clk_i,
    input  logic rst_ni,

    // External I2S
    input  logic sd_i,
    output logic sd_o,
    output logic ws_o,
    output logic bclk_o,

    // TX FIFO
    input  logic [FRAME_WIDTH-1:0] tx_data_i,
    input  logic                   tx_valid_i,
    output logic                   tx_ready_o,

    // RX FIFO
    output logic [FRAME_WIDTH-1:0] rx_data_o,
    output logic                   rx_valid_o,
    input  logic                   rx_ready_i,

    // Status
    output logic tx_underflow_o,
    output logic rx_overflow_o,
    output logic tx_fifo_full_o,
    output logic tx_fifo_empty_o,
    output logic rx_fifo_full_o,
    output logic rx_fifo_empty_o,
    output logic tx_sync_o,
    output logic rx_sync_o,

    // FIFO flush and occupancy
    input  logic                    tx_fifo_flush_i,
    input  logic                    rx_fifo_flush_i,
    output logic [FIFO_LEVEL_W-1:0] rx_level_o,
    output logic [FIFO_LEVEL_W-1:0] tx_level_o,

    // Control
    input  logic clk_en_i,
    input  logic rx_en_i,
    input  logic tx_en_i,

    // Configuration
    input  i2s_width_t                  data_width_i,
    input  i2s_width_t                  slot_width_i,
    input  logic [CFG.CLK_DIV_WIDTH-1:0] clk_div_i
);
```
## Architecture

<p align="center">
  <img src="i2s_architecture.png"
       alt="I²S controller architecture showing the transmit and receive paths, FIFOs and clock generator"
       width="700">
</p>

## Operations
Integrates the TX FIFO, RX FIFO, transmitter, receiver and clock generator. Individual module 
behavior is defined in their respective specifications.

- TX and RX support independent and simultanous operation.

- The WS and BCLK clock is shared between TX and RX.

- Currently, RX operates on posedge bclk, while TX on nedegde.

- Each FIFO entry represents one complete stereo frame.

- The FIFO handshake is handled already by fifo modules.

- Samples are right-aligned.

Configuration

- Supported sample and slot widths are 16, 24 and 32 bits. The 
  sample width must not exceed the slot width.

- `divisor_i` must be larger than 0.

- Configuration inputs must remain stable while clock generation 
  is enabled. Configuration management and validation are handled 
  by software and the register interface.





