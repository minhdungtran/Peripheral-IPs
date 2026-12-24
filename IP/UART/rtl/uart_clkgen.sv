// Baud clock generator for UART
// 
// Support oversampling mode: 13x and 16x
// 
// The baud rate = f_system_clk / (divisor * oversampling)
//    - 1 os_tick / `divisor` system clock cycles
//    - 1 bclk_tick / `os_rate` cycles
//
// `divisor_i = 0` is considered clock disabled 
// 
// TX uses bclk_tick_o, while RX os_tick. 
//    - TX does not need oversampling
//    - RX realigns its local oversampling counter, while os_tick_o remains free-running.
//    - UART supports simultaneous full-duplex communication, including with different 
//      external devices, provided they use compatible baud rates. Their system clock frequencies 
//      can differ.
//
// Assumption for current implementation
//   - divisor_i = 0 disables clock generation and initializes both counters.
//   - Both tick outputs remain LOW during reset and while clock generation is 
//     disabled.
//   - Configuration changes are managed by firmware.
//   - TX and RX must be idle before clock reconfiguration.
//   - The divisor and oversampling mode must remain stable
//     while clock generation is enabled.
//   - The first oversampling tick occurs immediately upon
//     enabling clock generation.


module uart_clkgen 
    import uart_pkg::*;
#(
    parameter uart_config_t CFG = UART_CONFIG_DEFAULT
)
(
    input logic clk_i,
    input logic rst_ni,

    input os_t  os_i,
    input logic [CFG.DIVISOR_WIDTH-1:0] divisor_i,

    output logic bclk_tick_o,
    output logic os_tick_o
);

logic clk_disabled;
logic [CFG.DIVISOR_WIDTH-1:0] divisor_cnt;
assign os_tick_o = rst_ni && !clk_disabled && (divisor_cnt == 1);
assign clk_disabled = (divisor_i == '0);


always_ff @(posedge clk_i) begin
    if (!rst_ni || clk_disabled) begin
        divisor_cnt <= CFG.DIVISOR_WIDTH'(1);
    end else begin
        divisor_cnt <= (divisor_cnt == CFG.DIVISOR_WIDTH'(1)) ? divisor_i : divisor_cnt - 1'b1;
    end
end 

// Oversampling count
logic [4:0] os_rate;
logic [4:0] os_cnt;
assign os_rate     = os_decode(os_i);
assign bclk_tick_o = os_tick_o && (os_cnt == 1);

always_ff @(posedge clk_i) begin
    if (!rst_ni || clk_disabled) begin
        os_cnt <= os_rate;
    end else begin
        if (os_tick_o) begin
            os_cnt <= (os_cnt == 5'b1) ? os_rate : os_cnt - 1'b1;
        end
    end
end 
endmodule


