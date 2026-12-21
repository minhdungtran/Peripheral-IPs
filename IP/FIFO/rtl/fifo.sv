module fifo #(
    parameter int unsigned WIDTH = 64,
    parameter int unsigned DEPTH = 16,

    localparam int unsigned PTR_W =
        (DEPTH > 1) ? $clog2(DEPTH) : 1,

    localparam int unsigned LEVEL_W =
        $clog2(DEPTH + 1)
)(
    input logic clk_i,
    input logic rst_ni,
    input logic flush_i,

    // Write interface
    input  logic [WIDTH-1:0] data_i,
    input  logic             valid_i,
    output logic             ready_o,

    // Read interface
    output logic [WIDTH-1:0] data_o,
    output logic             valid_o,
    input  logic             ready_i,

    // Status
    output logic               empty_o,
    output logic               full_o,
    output logic [LEVEL_W-1:0] level_o
);

    logic [WIDTH-1:0] mem [0:DEPTH-1];

    logic [PTR_W-1:0] wr_ptr_q;
    logic [PTR_W-1:0] rd_ptr_q;

    logic push;
    logic pop;

    // Circular pointer increment
    function automatic logic [PTR_W-1:0] advance(
        input logic [PTR_W-1:0] ptr
    );
        return (ptr == PTR_W'(DEPTH - 1))
               ? '0 : ptr + 1'b1;
    endfunction

    // FIFO status
    assign empty_o = (level_o == '0);
    assign full_o  = (level_o == LEVEL_W'(DEPTH));

    // Read handshake
    assign data_o  = mem[rd_ptr_q];
    assign valid_o = rst_ni && !flush_i && !empty_o;
    assign pop     = valid_o && ready_i;

    // Write handshake
    assign ready_o = rst_ni && !flush_i &&
                     (!full_o || pop);

    assign push = valid_i && ready_o;

    // Memory write
    always_ff @(posedge clk_i) begin
        if (push)
            mem[wr_ptr_q] <= data_i;
    end

    // Pointer and occupancy management
    always_ff @(posedge clk_i) begin

        if (!rst_ni) begin
            wr_ptr_q <= '0;
            rd_ptr_q <= '0;
            level_o  <= '0;

        end else if (flush_i) begin
            wr_ptr_q <= '0;
            rd_ptr_q <= '0;
            level_o  <= '0;

        end else begin

            if (push)
                wr_ptr_q <= advance(wr_ptr_q);

            if (pop)
                rd_ptr_q <= advance(rd_ptr_q);

            case ({push, pop})
                2'b10: level_o <= level_o + 1'b1;
                2'b01: level_o <= level_o - 1'b1;
                default: level_o <= level_o;
            endcase

        end
    end

endmodule
