//====================================================
// Project     : RV32IM 5 Stage Pipelined Processor
// Author      : Agnibha Sarkar
//
// Revision    : v1.0
// First Updated: 07-07-2026
//====================================================

// 32 entries and 8 word per block
// 1KB Cache Memory
module icache_mem(input clk, reset, we, input [4:0] rd_index, wr_index, input [259:0] wr_data,
output reg [259:0] rd_data);

localparam LINE_WIDTH = 260; 
localparam ENTRIES = 32;

endmodule