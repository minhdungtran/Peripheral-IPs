module uart_tx 
    import uart_pkg::*;
#(
    parameter uart_config_t CFG = UART_CONFIG_DEFAULT
)(
    input logic clk_i,
    input logic rst_ni,

    input  logic [CFG.DATA_WIDTH-1:0] data_i,
    input  logic                      valid_i,
    output logic                      tx_ready_o,
    output logic                      tx_bit_o,

 
    // clk generator
    input logic bclk_tick_i,

    // Configuration
    input  logic        tx_en,
    input  logic        parity_en_i,
    input  logic        parity_odd_i
);

tx_state_t tx_state;

//----------------------------------------------
// Hanshake logic
//----------------------------------------------
logic data_accepted;
logic can_load;
logic [CFG.DATA_WIDTH-1:0] tx_data_r;
assign can_load = ((tx_state == TX_IDLE ) || tx_state == TX_STOP);
assign data_accepted = tx_ready_o && valid_i;
assign tx_ready_o = can_load &&  bclk_tick_i & tx_en;

always_ff @(posedge clk_i) begin
    if (!rst_ni || !tx_en) begin
        tx_data_r   <= '0;
    end else begin
        if (data_accepted) begin
            tx_data_r  <= data_i;
        end
    end
end


//----------------------------------------------
// Output bit logic
//----------------------------------------------
logic parity_bit;
assign parity_bit = ^(tx_data_r) ^ parity_odd_i;
logic tx_bit_d;

always_comb begin
    case (tx_state)
        TX_IDLE   : tx_bit_d = 1'b1;
        TX_START  : tx_bit_d = 1'b0;
        TX_DATA   : tx_bit_d = tx_data_r[FINAL_IDX - bit_cnt];
        TX_PARITY : tx_bit_d = parity_bit;
        TX_STOP   : tx_bit_d = 1'b1;
        default: tx_bit_d = 1'b1;
    endcase
end

localparam DATA_BIT_W = $clog2(CFG.DATA_WIDTH);
localparam logic [DATA_BIT_W-1:0] FINAL_IDX = DATA_BIT_W'(CFG.DATA_WIDTH - 1);
logic [DATA_BIT_W-1:0] bit_cnt;

always_ff @(posedge clk_i) begin
    if (!rst_ni || !tx_en) begin
        tx_bit_o <= 1'b1;
        bit_cnt  <= FINAL_IDX;
    end 

    else begin 
        tx_bit_o <= tx_bit_d;

        if ((tx_state == TX_DATA) && bclk_tick_i)  begin
            bit_cnt <= (bit_cnt > '0) ? bit_cnt - 1'b1 : FINAL_IDX;
        end
    end
end
                
//----------------------------------------------
// FSM logic
//----------------------------------------------

always_ff @(posedge clk_i) begin
    if (!rst_ni || !tx_en) begin
        tx_state <= TX_IDLE;
    end

    else if (bclk_tick_i) begin
        case(tx_state) 
            TX_IDLE, TX_STOP: begin
                if (data_accepted) begin
                    tx_state <= TX_START;
                end else begin
                    tx_state <= TX_IDLE;
                end
            end

            TX_START: begin
                tx_state <= TX_DATA;
            end

            TX_DATA: begin
                if (bit_cnt == '0) begin
                    if (parity_en_i) begin 
                        tx_state <= TX_PARITY;
                    end else begin
                        tx_state <= TX_STOP;
                    end
                end
            end

            TX_PARITY: begin
                tx_state <= TX_STOP;
            end

            default: begin
                tx_state <= TX_IDLE;
            end
        endcase
    end
end
endmodule
