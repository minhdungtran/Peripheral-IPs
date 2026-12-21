module baud_gen 
(
    input logic clk_i,
    input logic rst_i,
    input logic cfg_change,

    input logic [15:0] divisor_i,

    output logic bclk_tick_o
);

logic [15:0] divisor_cnt_r;
logic [15:0] division_active;

always_ff @(posedge clk_i) begin
    if (rst_i) begin
        divisor_cnt_r <= 0;
        division_active <= 0;
        bclk_tick_o <= 0;
    end 
    else begin
        bclk_tick_o <= 0;

        if (cfg_change) begin
            division_active <= divisor_i;
            divisor_cnt_r <= (divisor_i == 0) ? 16'd0 : divisor_i - 16'd1;
        end

        else if (division_active == 0 ) begin
            divisor_cnt_r <= 0;
        end
        
        else if (divisor_cnt_r > 0) begin
            divisor_cnt_r <= divisor_cnt_r - 1;
        end
        else begin
            bclk_tick_o <= 1;
            divisor_cnt_r <= division_active - 1;
        end
    end
end 
endmodule


