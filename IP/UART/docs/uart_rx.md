# UART Receiver

## Receiver 
- The UART receiver supports configurable parity and oversampling modes. It receives serial data, reconstructs parallel data, validates the received frame, and transfers valid data to the RX FIFO.
- Reference: [PULP OBI UART](https://github.com/pulp-platform/obi_peripherals/tree/main/obi_uart)
### Interface

```systemverilog
module uart_rx 
    import uart_pkg::*;
#(
    parameter uart_config_t CFG = UART_CONFIG_DEFAULT
)(
    input logic clk_i,
    input logic rst_ni,

    input  logic rx_bit_i,

    output logic                      valid_o,
    output logic [CFG.DATA_WIDTH-1:0] rx_data_o,
    output logic                      parity_error_o,
    output logic                      framing_error_o,

    // Clock generator
    input logic  os_tick_i,

    // Configuration
    input  logic rx_en,
    input  os_t  os_i,
    input  logic parity_en_i,
    input  logic parity_odd_i
);
```
### Requirement
Reception
- RX receive `WIDTH` data bits, LSB first.
  
- Two-FF synchronizer for `rx_bit_i` to account for asynchronous 
  timing in RX and other device TX's clock. As a TX's data sent 
  near RX clock can cause metastability.
  
- Recognize a transmission based on a synchronized RX input transition 
  from HIGH to LOW.
  
- Validate the START bit by checking that the RX input remains LOW at 
  the START-bit midpoint. Discard false START conditions.

- Sample in the middle of the bit cycle.
  
- Finnish the reception by recognizing the STOP midpoint.

- When finished the entire frame, including the errors, `valid_o` is pulse 
  HIGH for one system clock cycle following immediately the STOP midpoint sampling.
  The data will also be available during this period only.
  
- Support back-to-back frames without additional idle bits.

Configuration
  
- Ignore incoming frames when `rx_en` is LOW. The data is unused and will be
  overwritten when next data comes.
  
- Disable parity means skipping it. The `parrity_error_o` will be deasserted.

  
- The oversampling counter advances only when `os_tick_i` is HIGH.

- `os_i = 0` selects 16x oversampling. `os_i = 1` selects 13x oversampling.

- Configuration signals shall remain stable during reception.

Error checking
- If `parity_en_i`, compare the parity bit with the 
  data received. Assert `parity_error` if the comparison 
  is incorrect.

- Parity and framing errors may occur simultaneously.
  
- `framing_error` is high when the STOP bit returns LOW.
    
- All the errors are registered at the according stage. When `valid_o` is HIGH,
  all the errors shall correspond to the current data.

- Upon having a framing error, RX wait until observing bit 1 to get back to IDLE.

Reset 
- `rst_ni` is LOW reset and will reset everything to 0 when enabled.

- When `rx_en` is LOW, the receiver is inactive, any ongoing
  reception is discarded and all outputs are cleared.

- Following reset or re-enabling, the receiver shall observe
  a HIGH input before recognizing a HIGH-to-LOW transition
  as a new START condition.


