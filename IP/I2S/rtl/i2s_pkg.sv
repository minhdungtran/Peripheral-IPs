package i2s_pkg;

    typedef struct packed {
        int unsigned MAX_DATA_WIDTH;
        int unsigned FIFO_DEPTH;
        int unsigned CLK_DIV_WIDTH;
    }  i2s_config_t;

    localparam i2s_config_t I2S_CONFIG_DEFAULT = '{
        MAX_DATA_WIDTH : 32,
        FIFO_DEPTH     : 16,
        CLK_DIV_WIDTH  : 16
    };

    typedef enum logic [1:0] {
        I2S_WIDTH_16 = 2'b00,
        I2S_WIDTH_24 = 2'b01,
        I2S_WIDTH_32 = 2'b10
    } i2s_width_t;

    function automatic int unsigned width_decode(
        input i2s_width_t width_i
    );
        case (width_i)
            I2S_WIDTH_16: return 16;
            I2S_WIDTH_24: return 24;
            I2S_WIDTH_32: return 32;
            default:      return 16;
        endcase
    endfunction
endpackage

