module uart_tx #(
    parameter WIDTH = 8
)(
    input logic clk_i,
    input logic rst_i,

    // FIFO interface
    input  logic [WIDTH-1:0] f2tx_data_i,
    input  logic             f2tx_valid_i,
    output logic             tx_busy_o,
 
    // Baud generator
    input logic bclk_tick_i,

    // UART interface
    output logic tx_bit_o,

    // Configuration
    input  logic        tx_en,
    input  logic        os_sl_i,
    input  logic        parity_en_i,
    input  logic        parity_odd_i
);

localparam  BIT_IDX_D = (WIDTH) > 1 ? $clog2(WIDTH) : 1 ;
typedef enum logic [2:0] {
    IDLE, WAIT_START, SHIFT, PARITY, STOP
} state_t;

state_t state;

// Baud divisor logic 
logic[4:0] baud_divisor;
assign baud_divisor = os_sl_i ? 13 : 16;

logic [4:0] baud_cnt_r;

logic baud_division;
assign baud_division = bclk_tick_i && ((state == SHIFT) || (state == PARITY) || (state == STOP));

logic bit_end;
assign bit_end = baud_division && (baud_cnt_r == 0);

// Transmission 
logic [WIDTH-1:0] tx_data_r;
logic [$clog2(WIDTH+1)-1:0] bit_cnt;

logic tx_bit_r;
assign tx_bit_o = tx_bit_r;

logic tx_busy_r;
assign tx_busy_o = tx_busy_r;

// Parity
logic parity_bit;
assign parity_bit = ^(tx_data_r) ^ parity_odd_i;

always_ff @(posedge clk_i ) begin
    if (rst_i) begin
        tx_data_r <= 0;
        tx_bit_r <= 1;
        baud_cnt_r <= baud_divisor - 1;
        bit_cnt <= 0;
        tx_busy_r <= 0;
        state <= IDLE;
    end
    else begin

        if (baud_division) begin
            if (baud_cnt_r > 0) begin
                baud_cnt_r <= baud_cnt_r -1;
            end
            else begin
                baud_cnt_r <= baud_divisor - 1;

            end
        end

        case(state) 
            IDLE: begin
                tx_bit_r <= 1;
                if (f2tx_valid_i && !tx_busy_o && tx_en) begin
                    tx_data_r <= f2tx_data_i;
                    tx_busy_r <= 1;
                    state <= WAIT_START;
                end 
            end

            WAIT_START: begin
                if (bclk_tick_i) begin
                    baud_cnt_r <= baud_divisor - 1;
                    tx_bit_r <= 0;
                    bit_cnt <= 0;
                    state <= SHIFT;
                end
            end

            SHIFT: begin
            // divisor logic 
                if (bit_end) begin
                    // Shifting logic
                    if (bit_cnt < WIDTH) begin
                        tx_bit_r <= tx_data_r[bit_cnt[BIT_IDX_D-1:0]];
                        bit_cnt <= bit_cnt + 1;
                    end
                    else begin
                        if (parity_en_i) begin 
                            tx_bit_r <= parity_bit;
                            state <= PARITY;
                        end 
                        else begin
                            tx_bit_r <= 1;
                            state <= STOP;
                        end
                    end
                end
            end

            PARITY: begin
                if (bit_end) begin
                    tx_bit_r <= 1;
                    state <= STOP;
                end
            end

            STOP: begin
                if (bit_end) begin
                    tx_busy_r <= 0;
                    state <= IDLE;
                end
            end

            default: begin
                state <= IDLE;
            end
        endcase
    end
end
endmodule

