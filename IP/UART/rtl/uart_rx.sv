module uart_rx #(
    parameter WIDTH = 8
)(
    input logic clk_i,
    input logic rst_i,

    // FIFO interface
    input  logic             f2rx_ready_i,
    output logic             rx2f_valid_o,
    output logic [WIDTH-1:0] rx2f_data_o,

    // Baud generator
    input logic bclk_tick_i,

    // UART interface
    input logic rx_bit_i,

    // Configuration
    input  logic        rx_en,
    input  logic        os_sl_i,
    input  logic        parity_en_i,
    input  logic        parity_odd_i,

    // Status flag
    output logic overrun_o,
    output logic rx_busy_o,
    output logic parity_error_o,
    output logic framing_error_o
);
localparam  BIT_IDX_D = (WIDTH) > 1 ? $clog2(WIDTH) : 1 ;

typedef enum logic [2:0] {
    IDLE, WAIT_START, SHIFT, PARITY, STOP
} state_t;

state_t state;
// Synchronizer for rx_bit_i
logic ff_rx_bit_r;
logic sync_rx_bit_r;

// Start detection
logic prev_rx_bit_r;

// Baud divisor logic
logic[4:0] baud_divisor;
assign baud_divisor = os_sl_i ? 13 : 16;

logic [4:0] baud_cnt_r;

logic baud_division;
assign baud_division = bclk_tick_i && ((state == WAIT_START) || (state == SHIFT) || (state == PARITY)|| (state == STOP)) ;

logic bit_mid;
assign bit_mid = baud_division && (baud_cnt_r == (baud_divisor >> 1));

// Transmission
logic [WIDTH-1:0] shift_data_r;
logic [$clog2(WIDTH+1)-1:0] bit_cnt;

// Parity check
logic expected_parity;
logic parity_error_r;
assign expected_parity = (^shift_data_r) ^ parity_odd_i;

always_ff @(posedge clk_i) begin
    if (rst_i) begin
        state <= IDLE;

        ff_rx_bit_r <= 1;
        sync_rx_bit_r <= 1;
        prev_rx_bit_r <= 1;

        baud_cnt_r <= baud_divisor -1;
        bit_cnt <= 0;
        shift_data_r <= 0;
        parity_error_r <= 0;

        rx2f_valid_o <= 0;
        rx2f_data_o <= 0;

        rx_busy_o <= 0;
        overrun_o <= 0;
        framing_error_o <= 0;
        parity_error_o <= 0;
    end

    else begin
        overrun_o <= 0;
        framing_error_o <= 0;
        parity_error_o <= 0;

        ff_rx_bit_r <= rx_bit_i;
        sync_rx_bit_r <= ff_rx_bit_r;
        prev_rx_bit_r <= sync_rx_bit_r;

        if (baud_division) begin
            if (baud_cnt_r > 0) begin
                baud_cnt_r <= baud_cnt_r -1;
            end
            else begin
                baud_cnt_r <= baud_divisor - 1;
            end
        end  

        if (rx2f_valid_o && f2rx_ready_i) begin
            rx2f_valid_o <= 0;
        end

        case (state) 
            IDLE: begin
                if (!sync_rx_bit_r && prev_rx_bit_r && rx_en) begin
                    rx_busy_o <= 1;
                    parity_error_r <= 0;
                    baud_cnt_r <= baud_divisor -1;
                    state <= WAIT_START;
                end
            end

            WAIT_START: begin
                if (bit_mid) begin
                    if (sync_rx_bit_r == 0) begin
                        shift_data_r <= 0;
                        bit_cnt <= 0;
                        state <= SHIFT;
                    end
                    else begin
                        rx_busy_o <= 0;
                        state <= IDLE;
                    end
                end
            end

            SHIFT: begin
                if (bit_mid) begin
                    shift_data_r[bit_cnt[BIT_IDX_D-1:0]] <= sync_rx_bit_r;
                    bit_cnt <= bit_cnt + 1;
                    if (bit_cnt == WIDTH-1) begin
                        if (parity_en_i) begin
                            state <= PARITY;
                        end
                        else begin
                            state <= STOP;
                        end
                    end
                 end
            end

            PARITY: begin
                if (bit_mid) begin
                    if (sync_rx_bit_r != expected_parity) begin
                        parity_error_o <= 1;
                        parity_error_r <= 1;
                    end

                    state <= STOP;
                end
            end

            STOP: begin
                if (bit_mid) begin
                    rx_busy_o <= 0;
                    state <= IDLE;

                    if (sync_rx_bit_r != 1) begin
                        framing_error_o <= 1;
                    end

                    if (sync_rx_bit_r && !parity_error_r) begin
                        if (!rx2f_valid_o || f2rx_ready_i) begin
                            rx2f_valid_o <= 1;
                            rx2f_data_o <= shift_data_r;
                        end
                        else begin
                             overrun_o <= 1;
                        end
                    end
                end
            end
                
            default: begin
                state <= IDLE;
            end
        endcase
    end
end
endmodule

