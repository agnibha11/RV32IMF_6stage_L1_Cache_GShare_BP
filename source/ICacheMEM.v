//====================================================
// Project     : RV32IM 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v1.0
// First Updated: 08-07-2026
//
// Changes: 
// - Added support for stall under Load Hazard  -  09-08-2026
// - Added support to flush instruction in the event of GShare Predict Taken  -  12-07-2026
// - Only the valid bits are reset, so the array can be a RAM. A refill is also written
//   when its instruction is predicted taken  -  23-12-2026
//====================================================

// 32 entries and 8 word per block
// 1KB Cache Memory
module icache_mem(input clk, reset, we, bubble, predict_taken, input [4:0] rd_index, wr_index, input [259:0] wr_data,
output [259:0] rd_data);

localparam LINE_WIDTH = 260; 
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
    if(!bubble)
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

        if(predict_taken)
            rd_valid <= 1'b0; //NOP
        else if(!bubble)
            rd_valid <= (we && (wr_index == rd_index)) ? wr_data[LINE_WIDTH-1] : valid[rd_index];
    end
end

endmodule
