package i2s_pkg;

   //------------------------------------------------------
   // I2S data length and FIFO configuration
   //------------------------------------------------------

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

   //------------------------------------------------------
   // Helper function for RX and TX
   //------------------------------------------------------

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


    localparam int unsigned SAMPLE_WIDTH =
    I2S_CONFIG_DEFAULT.MAX_DATA_WIDTH;

    function automatic logic signed [SAMPLE_WIDTH-1:0] sign_extend(
        input logic [SAMPLE_WIDTH-1:0] data,
        input i2s_width_t width
    );
        case (width)
            I2S_WIDTH_16: return SAMPLE_WIDTH'($signed(data[15:0]));
            I2S_WIDTH_24: return SAMPLE_WIDTH'($signed(data[23:0]));
            I2S_WIDTH_32: return SAMPLE_WIDTH'($signed(data[31:0]));
            default:      return '0;
        endcase
    endfunction


    function automatic logic [SAMPLE_WIDTH-1:0] align_sample(
        input logic [SAMPLE_WIDTH-1:0] data,
        input i2s_width_t width
    );
        case (width)
            I2S_WIDTH_16:
                return data << (SAMPLE_WIDTH - 16);

            I2S_WIDTH_24:
                return data << (SAMPLE_WIDTH - 24);

            I2S_WIDTH_32:
                return data << (SAMPLE_WIDTH- 32);

            default:
                return '0;
        endcase
    endfunction


endpackage

