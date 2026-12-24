module i2s_rx
  import i2s_pkg::*;
#(
  parameter i2s_config_t CFG = I2S_CONFIG_DEFAULT,
  localparam int unsigned DATA_BIT_W = $clog2(CFG.MAX_DATA_WIDTH+1) 
)
(
  input logic rst_ni, 
  input logic clk_i,
  input logic bclk_rise_en_i,      
  input logic ws_i,        
  input logic sd_i,  

  input logic       rx_en_i,
  input i2s_width_t data_width_i,

  output logic                                 sync_o,
  output logic                                 valid_o,
  output logic signed [CFG.MAX_DATA_WIDTH-1:0] ld_o,
  output logic signed [CFG.MAX_DATA_WIDTH-1:0] rd_o
);
//-------------------------------
// Synchronisation handling
//-------------------------------
logic frame_sync_r;
logic frame_sync_d;
assign frame_sync_d = ws_r & !ws_i;
assign sync_o = rx_en_i && (frame_sync_d || frame_sync_r);

always_ff @(posedge clk_i) begin
  if (!rst_ni || !rx_en_i) begin
    frame_sync_r <= 1'b0;
  end else if (bclk_rise_en_i) begin
    if (ws_r & !ws_i) begin
      frame_sync_r <= 1'b1;
    end
  end
end

//-------------------------------
// Counting logic
//-------------------------------
function automatic logic signed [CFG.MAX_DATA_WIDTH-1:0]
sign_extend(
    input logic [CFG.MAX_DATA_WIDTH-1:0] data,
    input i2s_width_t width
);
    case (width)
        I2S_WIDTH_16:
            return CFG.MAX_DATA_WIDTH'($signed(data[15:0]));

        I2S_WIDTH_24:
            return CFG.MAX_DATA_WIDTH'($signed(data[23:0]));

        I2S_WIDTH_32:
            return CFG.MAX_DATA_WIDTH'($signed(data[31:0]));

        default:
            return '0;
    endcase
endfunction

logic ws_r;      
logic [DATA_BIT_W-1:0] data_width;
logic [DATA_BIT_W-2:0] bit_cnt;  
assign data_width = (DATA_BIT_W)'(width_decode(data_width_i));

logic shift_en; 
logic final_bit;
logic valid_ws_edge_cond;
logic right_done;
assign final_bit = (DATA_BIT_W)'(bit_cnt) == data_width - 1'b1;
assign valid_ws_edge_cond = (ws_r != ws_i) & sync_o;
assign valid_o = sync_o && right_done;

always_ff @(posedge clk_i) begin
  if (!rst_ni || !rx_en_i) begin
    shift_en <= 1'b0;
    bit_cnt  <=   '0;
    ws_r     <= 1'b0;
  end
  else if (rx_en_i) begin
    right_done <= 1'b0;
    if (bclk_rise_en_i) begin
      ws_r <= ws_i;

      if (shift_en && sync_o) begin
        if (final_bit) begin
          shift_en <= 1'b0;
          if (ws_r) begin
            right_done <= 1'b1;
          end
        end else begin
          bit_cnt <= bit_cnt + 1'b1;
        end
      end

      // edge detect has higher priority
      if (valid_ws_edge_cond) begin
        shift_en <= 1'b1;
        bit_cnt  <=   '0;
      end
    end
  end
end

//-------------------------------
// Data shifting
//-------------------------------

logic [CFG.MAX_DATA_WIDTH-1:0] ld_r;
logic [CFG.MAX_DATA_WIDTH-1:0] rd_r;
assign ld_o = sign_extend(ld_r, data_width_i);
assign rd_o = sign_extend(rd_r, data_width_i);

always_ff @(posedge clk_i) begin
  if (!rst_ni || !rx_en_i) begin   
    ld_r       <=   '0;
    rd_r       <=   '0;
  end else if (rx_en_i) begin

    if (bclk_rise_en_i) begin
      if (shift_en) begin 
        if (!ws_r) begin
              ld_r <=  {ld_r[CFG.MAX_DATA_WIDTH-2:0], sd_i};  
          end else begin
              rd_r <=  {rd_r[CFG.MAX_DATA_WIDTH-2:0], sd_i};  
          end  
        end
      end
    end
end

endmodule
