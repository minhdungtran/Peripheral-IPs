# I2S Transmitter
 
## Transmitter

Reference:
- [NXP UM11732 — I2S Bus Specification, Rev. 3.0](https://www.nxp.com/docs/en/user-manual/UM11732.pdf)
- [PULP Platform — I2S Receiver RTL](https://github.com/pulp-platform/udma_i2s/blob/master/rtl/i2s_rx_channel.sv)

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

    input logic       rx_en_i,
    input i2s_width_t data_width_i,

    input logic valid_i,
    input logic signed [CFG.MAX_DATA_WIDTH-1:0] ld_i,  
    input logic signed [CFG>MAX_DATA_WIDTH-1:0] rd_i,    

    output logic sync_o,
    output logic ready_o,
    output logic sd_o
);


```
 
### Operation

- Serial data is updated on the falling edge of BCLK.

- The MSB is transmitted first.

- Input samples are right-aligned. Only the lower DATA_WIDTH bits are transmitted.

- WS changes one BCLK period before the MSB of the next channel.

- When valid signal is HIGH, the channels'data will be processed, and the ready_o value will be deasserted.
  
- ready_o is asserted when the transmitter can accept a new stereo frame, independently of valid_i. Or, ready_o is asserted right at a falling ws transition.
  
- Sync signal is asserted at the first rising bclk edge at which a falling ws transition is detected. It remains asserted until reset or transmitter disable.

- The transmitter only works when `tx_en_i` is asserted. This signal is handles by the top module. When tx_en_i is deasserted, the receiver discards any incompleted frame.

- The configuration is assumed to remain stable until deassertion. Configuration logic is handled by top module.
channel.


