# I2S Receiver
 
## Receiver

The receiver supports configurable 16-, 24-, and 32-bit sample
widths, continuous stereo reception, and sign extension.

Reference:
- [NXP UM11732 — I2S Bus Specification, Rev. 3.0](https://www.nxp.com/docs/en/user-manual/UM11732.pdf)
- [PULP Platform — UDMA_I2S](https://github.com/pulp-platform/udma_i2s/tree/master)
### Interface

```systemverilog
module i2s_rx
  import i2s_pkg::*;
#(
  parameter i2s_config_t CFG = I2S_CONFIG_DEFAULT,
  localparam int unsigned DATA_WIDTH_W = $clog2(CFG.MAX_DATA_WIDTH +1)
)
(
  input logic rst_ni,     
  input logic clk_i,
  input logic bclk_rise_en_i,      
  input logic ws_i,        
  input logic sd_i,  

  input logic       rx_en_i,
  input i2s_width_t data_width_i,

  output logic                                 synced,
  output logic                                 valid_o,
  output logic signed [CFG.MAX_DATA_WIDTH-1:0] ld_o,
  output logic signed [CFG.MAX_DATA_WIDTH-1:0] rd_o
);

```
 
### Operation

Reception

- The receiver operates in the `clk_i` clock domain.
  A sampling event occurs on the rising edge of `clk_i`
  when `bclk_rise_en_i` is asserted.

- Serial data is sampled on the rising edge of BCLK.

- The MSB is transmitted first.

- WS changes one BCLK period before the MSB of the next channel.

- Data is right-aligned and sign-extended. 

- When the slot width exceeds the data width, the receiver captures
  only the configured number of data bits and ignores the remaining
  padding bits.

- `valid_o` is asserted on the first rising edge of `clk_i`
  following reception of the right-channel LSB and remains
  asserted for exactly one system clock cycle.

- The RX FIFO shall capture both channel samples on the rising
  edge of `clk_i` when `valid_o` is high and the FIFO is ready.

- Both `ld_o` and `rd_o` shall contain the complete received
  stereo frame while `valid_o` is asserted.

- The receiver supports continuous stereo reception without idle BCLK
  cycles between consecutive frames.

- Sync signal is asserted when detecting first falling ws and will
  only be cleared when disable or reset . Equivalently, the first 
  left-channel MSB is captured on the rising BCLK edge following 
  synchronization. Frames before that are discarded.

- The receiver only works when `rx_en_i` is asserted. This signal is 
  handles by the top module. When rx_en_i is deasserted, the receiver 
  discards any incompleted frame.

- `rst_ni` is low reset and will clear everything when enabled.

- Does not support back-pressure.


Configuration

- The configuration is assumed to remain stable until deassertion. 
  Configuration logic is handled by top module.

- Data width shall be less than or equal to slot width. Configuration 
  validation is handled by software. 


