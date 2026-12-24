module uart_rx 
    import uart_pkg::*;
#(
    parameter uart_config_t CFG = UART_CONFIG_DEFAULT
)(
    input logic clk_i,
    input logic rst_ni,

    input  logic rx_bit_i,

    output logic                      valid_o,
    output logic [CFG.DATA_WIDTH-1:0] rx_data_o,
    output logic                      parity_error_o,
    output logic                      framing_error_o,

    // Clock generator
    input logic  os_tick_i,

    // Configuration
    input  logic rx_en,
    input  os_t  os_i,
    input  logic parity_en_i,
    input  logic parity_odd_i
);

rx_state_t rx_state;

//-----------------------------------
// Synchronization logic
//-----------------------------------
logic ff1_rx_bit_q;
logic ff2_rx_bit_q;
logic sync_rx_bit;
assign sync_rx_bit = ff2_rx_bit_q;

always_ff @(posedge clk_i) begin
    if (!rst_ni || !rx_en) begin
        ff1_rx_bit_q <= 1'b0;
        ff2_rx_bit_q <= 1'b0;
    end else if (rx_en) begin
        ff1_rx_bit_q <= rx_bit_i;
        ff2_rx_bit_q <= ff1_rx_bit_q;
    end
end

//-----------------------------------
// Local oversampling
//-----------------------------------
logic sync_rx_bit_r;
logic [4:0] os_cnt;
logic [4:0] os_rate;
logic sampling_tick;
logic start_detected;
assign os_rate = os_decode(os_i);
assign sampling_tick = (os_cnt == os_rate >> 1) && os_tick_i;
assign start_detected = (sync_rx_bit_r && !sync_rx_bit) && (rx_state == RX_IDLE) && rx_en;

always_ff @(posedge clk_i) begin
    if (!rst_ni || !rx_en) begin
        sync_rx_bit_r <= 1'b0;
        os_cnt        <= os_rate - 1'b1;
    end else if (rx_en) begin
        sync_rx_bit_r <= sync_rx_bit;
        if (start_detected) begin
            os_cnt <=  os_rate - 1'b1;
        end else begin
            if (os_tick_i) begin
                os_cnt <= (os_cnt == '0) ? os_rate - 1'b1 : os_cnt - 1'b1;
            end
        end
    end
end

//-----------------------------------
// Error checking
//-----------------------------------
logic false_start_cond;
logic expected_parity;
logic parity_error_cond;
logic framing_error_cond;

assign expected_parity = (^shift_data_r) ^ parity_odd_i;
assign parity_error_cond  = (rx_state == RX_PARITY) && (sync_rx_bit != expected_parity);
assign false_start_cond   = (rx_state == RX_START)  && (sync_rx_bit);
assign framing_error_cond = (rx_state == RX_STOP)   &&  (!sync_rx_bit);

always_ff @(posedge clk_i) begin
    if (!rst_ni || !rx_en) begin
        framing_error_o <= 1'b0;
        parity_error_o <=  1'b0;
    end else begin
        if (rx_state == RX_STOP) begin
            if (sampling_tick) begin
                framing_error_o <= framing_error_cond;
            end
        end

        if (!parity_en_i || !rx_en) begin
            parity_error_o <= 1'b0;
        end else if (rx_state == RX_PARITY) begin
            parity_error_o <= parity_error_cond;
        end
    end
end
    
//-----------------------------------
// FSM and transmission
//-----------------------------------
localparam DATA_BIT_W = $clog2(CFG.DATA_WIDTH);
localparam logic [DATA_BIT_W-1:0] FINAL_IDX = DATA_BIT_W'(CFG.DATA_WIDTH - 1);
logic [CFG.DATA_WIDTH-1:0] shift_data_r;
logic [DATA_BIT_W-1:0] bit_cnt;
logic valid_d;
assign valid_d = (rx_state == RX_STOP) && sampling_tick;
assign rx_data_o = valid_o ? shift_data_r : '0;

always_ff @(posedge clk_i) begin
    if (!rst_ni || !rx_en) begin
        shift_data_r    <=   '0;
        valid_o         <= 1'b0;
        rx_state <= RX_IDLE;
    end

    else if (rx_en) begin
        valid_o <= valid_d;

        case (rx_state) 
            RX_IDLE: begin
                if (start_detected) begin
                    rx_state <= RX_START;
                end
            end

            RX_START: begin
                if (sampling_tick) begin
                    if (!false_start_cond) begin
                        bit_cnt      <= '0;
                        rx_state     <= RX_DATA;
                    end else begin
                        rx_state <= RX_IDLE;
                    end
                end
            end

            RX_DATA: begin
                if (sampling_tick) begin
                    shift_data_r[bit_cnt] <= sync_rx_bit;
                    bit_cnt               <= bit_cnt + 1'b1;

                    if (bit_cnt == FINAL_IDX) begin
                        bit_cnt <= '0;
                        if (parity_en_i) begin
                            rx_state <= RX_PARITY;
                        end
                        else begin
                            rx_state <= RX_STOP;
                        end
                    end
                 end
            end

            RX_PARITY: begin
                if (sampling_tick) begin
                    rx_state <= RX_STOP;
                end
            end

            RX_STOP: begin
                if (sampling_tick) begin                    
                    if (framing_error_cond) begin
                        rx_state <= RX_RESYNC;
                    end else begin
                        rx_state <= RX_IDLE;
                    end
                end
            end

            RX_RESYNC: begin
                if (sync_rx_bit) begin
                    rx_state <= RX_IDLE;
                end
            end
                                               
            default: begin
                rx_state <= RX_IDLE;
            end
        endcase
    end
end
endmodule

