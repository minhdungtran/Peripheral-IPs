# UART Receiver

## Receiver 
The UART receiver supports configurable parity and oversampling modes. It receives serial data, reconstructs parallel data, validates the received frame, and transfers valid data to the RX FIFO.
### Interface

```systemverilog
module uart_rx #(
    parameter WIDTH = 8
)(
    input logic clk_i,
    input logic rst_i,

    // FIFO interface
    input  logic             f2rx_ready_i,
    output logic             rx2f_valid_o,
    output logic [WIDTH-1:0] rx2f_data_o,

    // Baud generator
    input logic bclk_tick_i,

    // UART interface
    input logic rx_bit_i,

    // Configuration
    input  logic        rx_en,
    input  logic        os_sl_i,
    input  logic        parity_en_i,
    input  logic        parity_odd_i,

    // Status flag
    output logic overrun_o,
    output logic rx_busy_o,
    output logic parity_error_o,
    output logic framing_error_o
);
```
### Requirement
Reception
- RX receive `WIDTH` data bits, LSB first.
- Two-FF synchronizer for `rx_bit_i` to account for asynchronous timing in RX and other device TX's clock. As a TX's data sent near RX clock can cause metastability.
- Recognize a transmission based on a synchronized RX input transition from HIGH to LOW.
- Validate the START bit by checking that the RX input remains LOW at the START-bit midpoint. Discard false START conditions.
- Sample in the middle of the bit cycle.
- `os_sl_i = 0`: 16x oversampling. `os_sl_i = 1`: 13x oversampling.
- The oversampling counter advances only when `bclk_tick_i` is HIGH.
- Finnish the transmission by recognizing the STOP bit. Afterward, the data is transferred to FIFO.
- Support back-to-back frames without additional idle bits.
- Ignore incoming frames when `rx_en` is LOW.
- Configuration signals shall remain stable during reception.

Error checking
- If `parity_en_i`, compare the parity bit with the data received. Rise `parity_error` if the comparison is incorrect.
- `framing_error` is high when the STOP bit returns LOW.
- Both flags are one cycle pulse.
- If `parity_error || framing_error` occur, the data is dropped.
- When overrun occurs, discard the newly received frame and preserve the previous pending data.

