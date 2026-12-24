// Baud clock generator for UART
// 
// Support oversampling mode: 13x and 16x
// 
// The baud rate = f_system_clk / (divisor * oversampling)
//    - 1 os_tick / `divisor` system clock cycles
//    - 1 bclk_tick / `os_rate` cycles
// 
// TX uses bclk_tick_o, while RX os_tick. 
//    - TX does not need oversampling
//    - RX realigns its local oversampling counter, while os_tick_o remains free-running.
//    - UART supports simultaneous full-duplex communication, including with different 
//      external devices, provided they use compatible baud rates. Their system clock frequencies 
//      can differ.
//
// Assumption for current implementation
//    - The oversampling and divisor are stable during transmission and reception
//    - Update can be make on rising edge of config_update, and will reset the two 
//      counter to new values
//    - Configuration update will assert both clock. One should only update when RX/TX 
//      IDLE


module uart_clkgen 
    import uart_pkg::*;
#(
    parameter uart_config_t CFG = UART_CONFIG_DEFAULT
)
(
    input logic clk_i,
    input logic rst_ni,

    input os_t  os_i,
    input logic config_update_i,
    input logic [CFG.DIVISOR_WIDTH-1:0] divisor_i,

    output logic bclk_tick_o,
    output logic os_tick_o
);

// Divisor count
logic [CFG.DIVISOR_WIDTH-1:0] divisor_cnt;
assign os_tick_o = (divisor_cnt == 1);

always_ff @(posedge clk_i) begin
    if (!rst_ni) begin
        divisor_cnt <= CFG.DIVISOR_WIDTH'(1);
    end else if (config_update_i) begin
        divisor_cnt <= divisor_i;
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
    if (!rst_ni) begin
        os_cnt <= os_rate;
    end else if (config_update_i) begin
        os_cnt <= os_rate;
    end else begin
        if (os_tick_o) begin
            os_cnt <= (os_cnt == 5'b1) ? os_rate : os_cnt - 1'b1;
        end
    end
end 
endmodule


