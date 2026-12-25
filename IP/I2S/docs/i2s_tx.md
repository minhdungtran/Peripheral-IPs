# I2S Transmitter
 
## Transmitter

Reference:
- [NXP UM11732 — I2S Bus Specification, Rev. 3.0](https://www.nxp.com/docs/en/user-manual/UM11732.pdf)
- [PULP Platform — UDMA_I2S](https://github.com/pulp-platform/udma_i2s/tree/master)

### Interface

```systemverilog
module i2s_tx
  import i2s_pkg::*;
#(
  parameter i2s_config_t CFG = I2S_CONFIG_DEFAULT,
  localparam int unsigned DATA_WIDTH_W = $clog2(CFG.MAX_DATA_WIDTH +1)
)
(
    input logic rst_ni,
    input logic clk_i,
    input logic bclk_fall_en_i,  
    input logic bclk_rise_en_i,    
    input logic ws_i,

    input logic       tx_en_i,
    input i2s_width_t data_width_i,

    input logic valid_i,
    input logic signed [CFG.MAX_DATA_WIDTH-1:0] ld_i,  
    input logic signed [CFG.MAX_DATA_WIDTH-1:0] rd_i,    

    output logic sync_o,
    output logic ready_o,
    output logic sd_o
);


```
 
### Operation

Transmission

- TX operates in the `clk_i` clock domain. Rising and falling
  BCLK events occur on rising edges of `clk_i` when
  `bclk_rise_en_i` and `bclk_fall_en_i` are asserted,
  respectively.

- `sd_o` is sampled during falling edge of BCLK.

- The MSB is transmitted first.

- Input samples are right-aligned. Only the lower configured
  number of data bits are transmitted. Upper bits are ignored.

- WS changes one BCLK period before the MSB of the next channel.

- When `valid_i && ready_o`, the input data is latched.
  
- `ready_o` is asserted when the transmitter can accept a new stereo frame, 
  independently of valid_i. Or, ready_o is asserted right at a falling ws 
  transition and is HIGH for one system clock cycle.

- The transmitter supports continuous stereo transmission
  without idle BCLK cycles between consecutive frames.

- When the slot width exceeds the data width, the remaining
  bits are padded with zeros.
  
- Sync signal is asserted immediately when a falling ws transition is detected. 
  It remains asserted until reset or transmitter disable. Before sync, `sd_o` 
  remains LOW.

- When underflow occurs, 0s data is sent as this is continuous stream.

Reset and enable

- The transmitter only works when `tx_en_i` is asserted. This signal is 
  handles by the top module. When `tx_en_i` is deasserted, the transmitter 
  discards any incompleted frame.

- `rst_ni` is low reset and will clear everything when enabled.

Configuration

- The configuration is assumed to remain stable until deassertion. 
  Configuration logic is handled by top module.

- Data width shall be less than or equal to slot width. Configuration 
  validation is handled by software. 

