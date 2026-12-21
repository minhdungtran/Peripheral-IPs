module i2s_top
    import i2s_pkg::*;
#(
    parameter i2s_config_t CFG = I2S_CONFIG_DEFAULT,
    localparam int unsigned FIFO_LEVEL_W = $clog2(CFG.FIFO_DEPTH + 1),
    localparam int unsigned FRAME_WIDTH  = 2 * CFG.MAX_DATA_WIDTH
) (
    // System
    input  logic clk_i,
    input  logic rst_ni,

    // External I2S
    input  logic sd_i,
    output logic sd_o,
    output logic ws_o,
    output logic bclk_o,

    // TX FIFO
    input  logic [FRAME_WIDTH-1:0] tx_data_i,
    input  logic                   tx_valid_i,
    output logic                   tx_ready_o,

    // RX FIFO
    output logic [FRAME_WIDTH-1:0] rx_data_o,
    output logic                   rx_valid_o,
    input  logic                   rx_ready_i,

    // Status
    output logic tx_underflow_o,
    output logic rx_overflow_o,
    output logic tx_fifo_full_o,
    output logic tx_fifo_empty_o,
    output logic rx_fifo_full_o,
    output logic rx_fifo_empty_o,
    output logic tx_sync_o,
    output logic rx_sync_o,

    // FIFO flush and occupancy
    input  logic                    tx_fifo_flush_i,
    input  logic                    rx_fifo_flush_i,
    output logic [FIFO_LEVEL_W-1:0] rx_level_o,
    output logic [FIFO_LEVEL_W-1:0] tx_level_o,

    // Control
    input  logic clk_en_i,
    input  logic rx_en_i,
    input  logic tx_en_i,

    // Configuration
    input  i2s_width_t                  data_width_i,
    input  i2s_width_t                  slot_width_i,
    input  logic [CFG.CLK_DIV_WIDTH-1:0] clk_div_i
);

// Clock generator
logic ws_int;
logic bclk_int;
assign ws_o = ws_int;
assign bclk_o = bclk_int;

logic bclk_rise_en_int;
logic bclk_fall_en_int;

// FIFO -> Transmitter
logic [FRAME_WIDTH-1:0] f2tx_data;
logic [CFG.MAX_DATA_WIDTH-1:0] tx_fifo_ld, tx_fifo_rd;
assign tx_fifo_ld = f2tx_data[CFG.MAX_DATA_WIDTH-1:0];
assign tx_fifo_rd = f2tx_data[FRAME_WIDTH-1:CFG.MAX_DATA_WIDTH];

logic tx2f_ready;
logic f2tx_valid;

// RX -> FIFO
logic [FRAME_WIDTH-1:0] rx2f_data;
logic [CFG.MAX_DATA_WIDTH-1:0] rx_fifo_ld, rx_fifo_rd;
assign rx2f_data = {rx_fifo_rd, rx_fifo_ld};

logic rx2fifo_valid;
logic f2rx_ready;

// Error handling
logic tx_underflow;
logic rx_overflow;
assign tx_underflow = (tx2f_ready && !f2tx_valid && !tx_fifo_flush_i);
assign rx_overflow = (!f2rx_ready && rx2fifo_valid && !rx_fifo_flush_i);
assign tx_underflow_o = tx_underflow;
assign rx_overflow_o = rx_overflow;

    i2s_clkgen #(
        .CFG (CFG)
    ) u_clkgen (
        .clk_i          (clk_i),
        .bclk_rise_en_o (bclk_rise_en_int),
        .bclk_fall_en_o (bclk_fall_en_int),
        .rst_ni         (rst_ni),
        .clk_en_i       (clk_en_i),
        .clk_div_i      (clk_div_i),
        .slot_width_i   (slot_width_i),
        .ws_o           (ws_int),
        .bclk_o         (bclk_int)
    );

    fifo #(
        .WIDTH (FRAME_WIDTH),
        .DEPTH (CFG.FIFO_DEPTH)
    ) u_tx_fifo (
        .clk_i   (clk_i),
        .rst_ni  (rst_ni),
        .flush_i (tx_fifo_flush_i),
        .data_i  (tx_data_i),
        .valid_i (tx_valid_i),
        .ready_o (tx_ready_o),
        .data_o  (f2tx_data),
        .valid_o (f2tx_valid),
        .ready_i (tx2f_ready),
        .empty_o (tx_fifo_empty_o),
        .full_o  (tx_fifo_full_o),
        .level_o (tx_level_o)
    );

    i2s_tx #(
        .CFG (CFG)
    ) u_tx (
        .rst_ni         (rst_ni),
        .clk_i          (clk_i),
        .bclk_rise_en_i (bclk_rise_en_int),
        .bclk_fall_en_i (bclk_fall_en_int),
        .ws_i           (ws_int),
        .tx_en_i        (tx_en_i),
        .data_width_i   (data_width_i),
        .valid_i        (f2tx_valid),
        .ld_i           (tx_fifo_ld),
        .rd_i           (tx_fifo_rd),
        .sync_o         (tx_sync_o),
        .ready_o        (tx2f_ready),
        .sd_o           (sd_o)
    );

    i2s_rx #(
        .CFG (CFG)
    ) u_rx (
        .rst_ni         (rst_ni),
        .clk_i          (clk_i),
        .bclk_rise_en_i (bclk_rise_en_int),
        .ws_i           (ws_int),
        .sd_i           (sd_i),
        .rx_en_i        (rx_en_i),
        .data_width_i   (data_width_i),
        .sync_o         (rx_sync_o),
        .valid_o        (rx2fifo_valid),
        .ld_o           (rx_fifo_ld),
        .rd_o           (rx_fifo_rd)
    );

    fifo #(
        .WIDTH (FRAME_WIDTH),
        .DEPTH (CFG.FIFO_DEPTH)
    ) u_rx_fifo (
        .clk_i   (clk_i),
        .rst_ni  (rst_ni),
        .flush_i (rx_fifo_flush_i),
        .data_i  (rx2f_data),
        .valid_i (rx2fifo_valid),
        .ready_o (f2rx_ready),
        .data_o  (rx_data_o),
        .valid_o (rx_valid_o),
        .ready_i (rx_ready_i),
        .empty_o (rx_fifo_empty_o),
        .full_o  (rx_fifo_full_o),
        .level_o (rx_level_o)
    );

endmodule
