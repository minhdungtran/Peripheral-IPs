module uart_top 
    import uart_pkg::*;
#(
    parameter uart_config_t CFG = UART_CONFIG_DEFAULT,
    localparam int unsigned FIFO_LEVEL_W = $clog2(CFG.FIFO_DEPTH + 1)
)
(
    input logic clk_i,
    input logic rst_ni,

    // External UART interface
    input  logic rx_bit_i,
    output logic tx_bit_o,

    // FIFO interface
    input  logic tx_valid_i,
    output logic tx_ready_o,

    output logic rx_valid_o,
    input  logic rx_ready_i,

    // CTRL
    input logic tx_en_i,
    input logic rx_en_i,

    // CFG
    input logic parity_en_i,
    input logic parity_odd_i,

    // BAUD
    input logic [CFG.DIVISOR_WIDTH-1:0] divisor_i,
    input os_t  os_i,

    // STATUS
    output logic rx_empty_o,
    output logic rx_full_o,
    output logic tx_empty_o,
    output logic tx_full_o,
    output logic rx_overrun_o,
    
    // DATA
    output rx_fifo_data_t             rx_data_o,
    input  logic [CFG.DATA_WIDTH-1:0] tx_data_i,


    // LEVEL
    output logic [FIFO_LEVEL_W-1:0] rx_level_o,
    output logic [FIFO_LEVEL_W-1:0] tx_level_o,

    // FIFO CTRL
    input logic rx_flush_i,
    input logic tx_flush_i
);

//-------------------------------------------
// Clock generator
//-------------------------------------------
logic bclk_tick_d;
logic os_tick_d;
uart_clkgen #(
    .CFG (CFG)
) i_uart_clkgen (
    .clk_i       (clk_i),
    .rst_ni      (rst_ni),

    .os_i        (os_i),
    .divisor_i   (divisor_i),

    .bclk_tick_o (bclk_tick_d),
    .os_tick_o   (os_tick_d)
);

//-------------------------------------------
// TX FIFO integration
//-------------------------------------------

logic                      f2tx_valid;
logic [CFG.DATA_WIDTH-1:0] f2tx_data;
logic                      tx2f_ready;
fifo #(
    .WIDTH (CFG.DATA_WIDTH),
    .DEPTH (CFG.FIFO_DEPTH)
) i_tx_fifo (
    .clk_i   (clk_i),
    .rst_ni  (rst_ni),
    .flush_i (tx_flush_i),

    .data_i  (tx_data_i),
    .valid_i (tx_valid_i),
    .ready_o (tx_ready_o),

    .data_o  (f2tx_data),
    .valid_o (f2tx_valid),
    .ready_i (tx2f_ready),

    .empty_o (tx_empty_o),
    .full_o  (tx_full_o),
    .level_o (tx_level_o)
);

uart_tx #(
    .CFG (CFG)
) i_uart_tx (
    .clk_i        (clk_i),
    .rst_ni       (rst_ni),

    .data_i       (f2tx_data),
    .valid_i      (f2tx_valid),
    .tx_ready_o   (tx2f_ready),
    .tx_bit_o     (tx_bit_o),

    .bclk_tick_i  (bclk_tick_d),

    .tx_en        (tx_en_i),
    .parity_en_i  (parity_en_i),
    .parity_odd_i (parity_odd_i)
);


//------------------------------------------------------------------------------
// RX FIFO integration
//------------------------------------------------------------------------------
logic parity_error_d;
logic framing_error_d;
logic rx2f_valid;
logic f2rx_ready;
logic [CFG.DATA_WIDTH-1:0] rx2f_data;
rx_fifo_data_t rx_fifo_data;
assign rx_fifo_data = {rx2f_data, parity_error_d, framing_error_d};
assign rx_overrun_o = rx2f_valid && !rx_flush_i && !f2rx_ready;

fifo #(
    .WIDTH (CFG.DATA_WIDTH+2),
    .DEPTH (CFG.FIFO_DEPTH)
) i_rx_fifo (
    .clk_i   (clk_i),
    .rst_ni  (rst_ni),
    .flush_i (rx_flush_i),

    .data_i  (rx_fifo_data),
    .valid_i (rx2f_valid),
    .ready_o (f2rx_ready),

    .data_o  (rx_data_o),
    .valid_o (rx_valid_o),
    .ready_i (rx_ready_i),

    .empty_o (rx_empty_o),
    .full_o  (rx_full_o),
    .level_o (rx_level_o)
);

uart_rx #(
    .CFG (CFG)
) i_uart_rx (
    .clk_i           (clk_i),
    .rst_ni          (rst_ni),

    .rx_bit_i        (rx_bit_i),

    .valid_o         (rx2f_valid),
    .rx_data_o       (rx2f_data),
    .parity_error_o  (parity_error_d),
    .framing_error_o (framing_error_d),

    .os_tick_i       (os_tick_d),

    .rx_en           (rx_en_i),
    .os_i            (os_i),
    .parity_en_i     (parity_en_i),
    .parity_odd_i    (parity_odd_i)
);

endmodule


