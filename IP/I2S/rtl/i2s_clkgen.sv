module i2s_clkgen
    import i2s_pkg::*;
#(
  parameter i2s_config_t CFG = I2S_CONFIG_DEFAULT
)
(
    input logic clk_i,
    input logic rst_ni,

    input logic                         clk_en_i,
    input logic [CFG.CLK_DIV_WIDTH-1:0] clk_div_i,
    input i2s_width_t                   slot_width_i,

    output logic bclk_rise_en_o,
    output logic bclk_fall_en_o,

    output logic ws_o,
    output logic bclk_o
);

localparam int unsigned SLOT_CNT_W =
    $clog2(CFG.MAX_DATA_WIDTH);

logic [SLOT_CNT_W-1:0] ws_cnt;
logic [SLOT_CNT_W-1:0] slot_width;
assign slot_width = SLOT_CNT_W'(width_decode(slot_width_i)-1);

logic [CFG.CLK_DIV_WIDTH-1:0] bclk_cnt;

logic bclk_clk_tick;
logic bclk_fall_en;
logic bclk_rise_en;

assign bclk_clk_tick = (bclk_cnt == clk_div_i);
assign bclk_fall_en = bclk_clk_tick && bclk_o;
assign bclk_rise_en = bclk_clk_tick && !bclk_o;
assign bclk_fall_en_o = bclk_fall_en;
assign bclk_rise_en_o = bclk_rise_en;

always_ff @(posedge clk_i) begin: bclk_gen
    if (!rst_ni || !clk_en_i) begin
        ws_cnt   <=   '0;
        ws_o     <= 1'b0;
        bclk_cnt <=   '0;
        bclk_o   <= 1'b0;
    end else begin

        if (bclk_clk_tick) begin
            bclk_o   <= ~bclk_o;
            bclk_cnt <=      '0;
        end else begin
            bclk_cnt <= bclk_cnt + 1'b1;
        end

        if (bclk_fall_en) begin 
            if (ws_cnt == slot_width) begin
                ws_o   <= ~ws_o;
                ws_cnt <=    '0;
            end else begin
                ws_cnt <= ws_cnt + 1'b1;
            end
        end
    end
end
endmodule








