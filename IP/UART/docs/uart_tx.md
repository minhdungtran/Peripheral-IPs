# UART Transmitter

reference: 
## Transmitter 
UART's TX with support for parity and oversampling mode.

### Interface

```systemverilog
module uart_tx #(
    parameter WIDTH = 8
)(
    input logic clk_i,
    input logic rst_i,

    // FIFO interface
    input  logic [WIDTH-1:0] f2tx_data_i,
    input  logic             f2tx_valid_i,
    output logic             tx_busy_o,
 
    // Baud generator
    input logic bclk_tick_i,
    
    // UART interface
    output logic tx_bit_o,

    // Configuration
    input  logic        os_sl_i,
    input  logic        parity_en_i,
    input  logic        parity_odd_i
);
```

### Requirement
Transmission
- Based on `parity_en_i`, in a transmission the data can have maximum of n+3 bits: start bit (0) -> data bits (n) -> (parity bit) ->  stop bit (1)
- When idle, `tx_bit_o` is high. When transmission begin `tx_bit_o` goes low for one full bit period. 
- LSB first

Clock
- `clk` is the system clock. Bclk is obtained through the divisor_i with. Baud rate is obtained through `os_sl_i`, with `os_sl_i = 0` <=> a divisor of 16 and `os_sl_i = 1` <=> a divisor of 13. One baud clock cycle is one new tx bit. This is mainly used to help the receiver aligning bits better.

Parity
- If `parity_en_i = 1`, the transmitter generates one parity bit based on the accepted data and `parity_odd_i`. The parity bit is transmitted through `tx_bit_o` immediately after the final data bit and before the stop bit. The receiver independently checks the parity of the received frame.

### Done when
- [ ] lint produces no error
- [ ] UVM testing for tx, covering tests for parity, oversampling, normal functionality and edge cases.

