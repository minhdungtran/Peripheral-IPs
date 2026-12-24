# UART Transmitter

## Transmitter 
- UART's TX with support for parity and oversampling mode.
- Reference: [PULP OBI UART](https://github.com/pulp-platform/obi_peripherals/tree/main/obi_uart)


### Interface

```systemverilog
module uart_tx 
    import uart_pkg::*;
#(
    parameter uart_config_t CFG = UART_CONFIG_DEFAULT
)(
    input logic clk_i,
    input logic rst_ni,

    input  logic [CFG.DATA_WIDTH-1:0] data_i,
    input  logic                      valid_i,
    output logic                      tx_ready_o,
    output logic                      tx_bit_o,

 
    // Clock generator
    input logic bclk_tick_i,

    // Configuration
    input  logic        tx_en,
    input  logic        parity_en_i,
    input  logic        parity_odd_i
);
```

### Operation
Transmission
- TX can accept new data when it is IDLE or at the final baud boundary of 
  the STOP state.
  
- Each frame consists of one start bit (0), CFG.DATA_WIDTH
  data bits, one optional parity bit and one stop bit (1).

- When idle, `tx_bit_o` is high. When transmission begin `tx_bit_o` 
  goes low for one full bit period. 
  
- Data is transmitted LSB first.
  
- The TX will be inactive when `tx_en` is LOW.
  
- Back-to-back transmission is supported without additional
  idle cycles between consecutive frames.

- `tx_bit_o` is registered with a one-system-clock-cycle
  delay relative to the corresponding baud tick.
  
- If TX is disabled mid-stream, TX finishes current data and reject the subsequent.
  
- If reset mid-stream, TX will discard the current data and back to IDLE state.

Handshake
- Can only load new data when `bclk_tick_i` is HIGH.
  
- A transaction occurs at `tx_ready_o && valid_i`.

- The source must maintain `valid_i` and `data_i` until
  the transaction completes.

- Changes to `data_i` after acceptance shall not affect
  the ongoing transmission.


Parity
- If `parity_en_i = 1`, the transmitter generates one parity bit based 
  on the accepted data and `parity_odd_i`.
  
- `parity_odd_i` HIGH ensures the total number of 1s is odd.
  
- The parity bit is transmitted through `tx_bit_o` immediately after the 
  final data bit and before the stop bit. The receiver independently checks the 
  parity of the received frame.

Configuration:
- `parity_en_i` and `parity_odd_i` shall remain stable
  throughout a transmission.

- `tx_en` may change during transmission.
  
- Deasserting `tx_en` shall prevent new transactions
  without interrupting the current frame.
  
- Baud ticks shall continue until the current frame completes.
