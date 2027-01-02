//====================================================
// Project     : RV32IM 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v1.0
// First Updated: 09-07-2026
//
//
// Changes:
// - Only the valid bits are reset, so the array can be a RAM  -  23-12-2026
//====================================================

// 32 entries and 8 word per block
// 1KB Cache Memory
module dcache_mem(input clk, reset, we, input [4:0] rd_index, wr_index, input [260:0] wr_data,
output [260:0] rd_data);

localparam LINE_WIDTH = 261; 
localparam ENTRIES = 32;

// The Cache memory, only the valid bits are reset
reg [LINE_WIDTH-2:0] cache [0:ENTRIES-1]; //1KB Cache
reg [ENTRIES-1:0] valid;
reg [LINE_WIDTH-2:0] rd_line;
reg rd_valid;
assign rd_data = {rd_valid, rd_line};

always @(posedge clk) begin
    if(we)
        cache[wr_index] <= wr_data[LINE_WIDTH-2:0];

    // Synchronous read with write first bypass    
    rd_line <= (we && (wr_index == rd_index)) ? wr_data[LINE_WIDTH-2:0] : cache[rd_index];
end

always @(posedge clk or posedge reset) begin
    if(reset) begin
        valid <= {ENTRIES{1'b0}};
        rd_valid <= 1'b0;
    end
    else begin
        if(we)
            valid[wr_index] <= wr_data[LINE_WIDTH-1];
        rd_valid <= (we && (wr_index == rd_index)) ? wr_data[LINE_WIDTH-1] : valid[rd_index];
    end
end

endmodule
