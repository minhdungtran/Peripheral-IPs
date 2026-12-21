# I2S Receiver
 
## Receiver

The receiver supports configurable 16-, 24-, and 32-bit sample
widths, continuous stereo reception, and sign extension.

Reference:
- [NXP UM11732 — I2S Bus Specification, Rev. 3.0](https://www.nxp.com/docs/en/user-manual/UM11732.pdf)
- [PULP Platform — I2S Receiver RTL](https://github.com/pulp-platform/udma_i2s/blob/master/rtl/i2s_rx_channel.sv)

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

- RX operates using system clock, and bclk_rise_en_i is treated as rising edge of BCLK.

- Serial data is sampled on the rising edge of BCLK.

- The MSB is transmitted first.

- WS changes one BCLK period before the MSB of the next channel.

- Valid signal is asserted for one cycle after the cycle when both channels are ready.

- Sync signal is asserted at the first falling ws edge. Equivalently, the first left-channel MSB is captured on the rising BCLK edge following synchronization. Frames before that are discarded.

- The receiver only works when `rx_en_i` is asserted. This signal is handles by the top module. When rx_en_i is deasserted, the receiver discards any incompleted frame.

- The configuration is assumed to remain stable until deassertion. Configuration logic is handled by top module.

