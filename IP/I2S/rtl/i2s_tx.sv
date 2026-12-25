module i2s_tx
  import i2s_pkg::*;
#(
  parameter i2s_config_t CFG = I2S_CONFIG_DEFAULT
)
(
    input logic rst_ni,
    input logic clk_i,
    input logic bclk_fall_en_i,  
    input logic bclk_rise_en_i,
    input logic ws_i,

    input logic       tx_en_i,
    input i2s_width_t data_width_i,

    input logic valid_i,
    input logic signed [CFG.MAX_DATA_WIDTH-1:0] ld_i,  
    input logic signed [CFG.MAX_DATA_WIDTH-1:0] rd_i,    

    output logic sync_o,
    output logic ready_o,
    output logic sd_o
);

//--------------------------------------
// Data handling
//--------------------------------------
function automatic logic [CFG.MAX_DATA_WIDTH-1:0]
align_sample(
    input logic [CFG.MAX_DATA_WIDTH-1:0] data,
    input i2s_width_t width
);
    case (width)
        I2S_WIDTH_16:
            return data << (CFG.MAX_DATA_WIDTH - 16);

        I2S_WIDTH_24:
            return data << (CFG.MAX_DATA_WIDTH - 24);

        I2S_WIDTH_32:
            return data << (CFG.MAX_DATA_WIDTH - 32);

        default:
            return '0;
    endcase
endfunction

logic [CFG.MAX_DATA_WIDTH-1:0] ld_r;
logic [CFG.MAX_DATA_WIDTH-1:0] rd_r;

logic ws_r;
logic slot_start_r;
logic frame_start;
assign frame_start = !ws_i & ws_r;
assign ready_o = tx_en_i && rst_ni && frame_start && bclk_rise_en_i;

always_ff @(posedge clk_i) begin
  if (!rst_ni || !tx_en_i) begin
    slot_start_r <= 1'b0;
    ld_r         <=   '0;
    rd_r         <=   '0;
    ws_r         <= 1'b0;
  end else if (bclk_rise_en_i) begin
      
      slot_start_r <= (ws_i != ws_r);
      ws_r <= ws_i;

      if (frame_start) begin
        if (valid_i) begin
          ld_r <= align_sample(ld_i, data_width_i);
          rd_r <= align_sample(rd_i, data_width_i);
        end else begin
          ld_r <= '0;
          rd_r <= '0;
        end
      end
    end
end

//--------------------------------------
// Sync
//--------------------------------------
logic frame_sync_r;
assign sync_o = tx_en_i && (frame_start || frame_sync_r);

always_ff @(posedge clk_i) begin
  if (!rst_ni || !tx_en_i) begin
    frame_sync_r <= 1'b0;
  end else if (bclk_rise_en_i) begin
    if (ws_r & !ws_i) begin
      frame_sync_r <= 1'b1;
    end
  end
end


//--------------------------------------
// Shifting
//--------------------------------------
logic [CFG.MAX_DATA_WIDTH-1:0] shift_r;
assign sd_o = shift_r[CFG.MAX_DATA_WIDTH-1];

always_ff @(posedge clk_i) begin
  if (!rst_ni || ! tx_en_i) begin  
    shift_r <= '0; 
  end
  
  else if (bclk_fall_en_i) begin
    if (slot_start_r) begin
      if (!ws_r) begin
        shift_r <= ld_r;
      end else begin
        shift_r <= rd_r;
      end
    end else begin
      shift_r <= {shift_r[CFG.MAX_DATA_WIDTH-2:0], 1'b0};
    end
  end
end
endmodule
