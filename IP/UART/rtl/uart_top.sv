module uart_top #(
    parameter WIDTH = 8
) (
    input logic clk_i,
    input logic rst_i,

    input  logic rx_bit_i,
    output logic tx_bit_o,

    input logic tx_en,
    input logic rx_en,
    
    // FIFO TX
    input  logic [WIDTH-1:0] f2tx_data_i,
    input  logic             f2tx_valid_i,
    output logic             tx2f_ready_o,

    // FIFO RX
    input  logic             f2rx_ready_i,
    output logic             rx2f_valid_o,
    output logic [WIDTH-1:0] rx2f_data_o,
    
    // Clock configuration
    input logic [15:0] divisor_i,
    input logic os_sl_i,
    
    // Parity configuration
    input logic parity_en_i,
    input logic parity_odd_i,

    // Handshake
    input  logic cfg_valid_i,
    output logic cfg_ready_o,

    // Status
    output logic rx_overrun_o,
    output logic rx_parity_error_o,
    output logic rx_framing_error_o
);

logic bclk_tick;

// Configuration
logic parity_en_r, parity_odd_r;
logic os_sl_r;
logic baud_en_r;

// Busy flag for tx and rx
logic rx_busy_o, tx_busy_o;

logic cfg_fire;
assign cfg_fire = cfg_valid_i && cfg_ready_o;
assign cfg_ready_o = (!rst_i && !rx_busy_o && ! tx_busy_o);

assign tx2f_ready_o = !cfg_fire && !rst_i && !tx_busy_o && tx_en && baud_en_r;

always_ff @(posedge clk_i) begin
    if (rst_i) begin
        parity_en_r <= 0;
        parity_odd_r <= 0;
        os_sl_r <= 0;
        baud_en_r <= 0;
    end 

    else if (cfg_fire) begin
        parity_en_r <= parity_en_i;
        parity_odd_r <= parity_odd_i;
        os_sl_r <= os_sl_i;
        baud_en_r <= (divisor_i != 0);
    end 
end

baud_gen baud_gen_u (
    .clk_i(clk_i), 
    .rst_i(rst_i),
    .cfg_change(cfg_valid_i && cfg_ready_o),
    .divisor_i(divisor_i),
    .bclk_tick_o(bclk_tick)
);

uart_rx #(
    .WIDTH(WIDTH)
) rx_u (
    .clk_i(clk_i),
    .rst_i(rst_i),
    .rx_en(rx_en && !cfg_fire && baud_en_r),
    .f2rx_ready_i(f2rx_ready_i),
    .rx2f_valid_o(rx2f_valid_o),
    .rx2f_data_o(rx2f_data_o),
    .bclk_tick_i(bclk_tick),
    .rx_bit_i(rx_bit_i),
    .os_sl_i(os_sl_r),
    .parity_en_i(parity_en_r),
    .parity_odd_i(parity_odd_r),
    .overrun_o(rx_overrun_o),
    .rx_busy_o(rx_busy_o),
    .parity_error_o(rx_parity_error_o),
    .framing_error_o(rx_framing_error_o)
);

uart_tx #(
    .WIDTH(WIDTH)
) tx_u (
    .clk_i(clk_i),
    .rst_i(rst_i),
    .tx_en(tx_en),
    .f2tx_data_i(f2tx_data_i),
    .f2tx_valid_i(f2tx_valid_i && tx2f_ready_o),
    .tx_busy_o(tx_busy_o),
    .bclk_tick_i(bclk_tick),
    .tx_bit_o(tx_bit_o),
    .os_sl_i(os_sl_r),
    .parity_en_i(parity_en_r),
    .parity_odd_i(parity_odd_r)
);

endmodule
