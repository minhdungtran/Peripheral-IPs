package uart_pkg;

    typedef struct packed  {
        int unsigned DATA_WIDTH;
        int unsigned FIFO_DEPTH;
        int unsigned DIVISOR_WIDTH;
    } uart_config_t;

    localparam uart_config_t UART_CONFIG_DEFAULT = '{
        DATA_WIDTH    : 8,
        FIFO_DEPTH    : 8,
        DIVISOR_WIDTH : 16
    };

    typedef enum logic {
        OS_13 = 1'b0,
        OS_16 = 1'b1
    } os_t;

    function automatic logic[4:0] os_decode(
        input os_t os_i
    );
        case(os_i)
            OS_13:  return 13;
            OS_16:  return 16;
            default return 16;
        endcase
    endfunction

    typedef enum logic [2:0] {
        TX_IDLE   = 3'b000, 
        TX_START  = 3'b001, 
        TX_DATA   = 3'b010, 
        TX_PARITY = 3'b011, 
        TX_STOP   = 3'b100
    } tx_state_t;

    typedef enum logic [2:0] {
        RX_IDLE   = 3'b000, 
        RX_START  = 3'b001, 
        RX_DATA   = 3'b010, 
        RX_PARITY = 3'b011, 
        RX_STOP   = 3'b100,
        RX_RESYNC = 3'b101
    } rx_state_t;

    typedef struct packed {
        logic [UART_CONFIG_DEFAULT.DATA_WIDTH-1:0] data;
        logic                      parity_error;
        logic                      framing_error;
    } rx_fifo_data_t;
endpackage
