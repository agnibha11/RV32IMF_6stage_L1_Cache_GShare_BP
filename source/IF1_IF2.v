//====================================================
// Project     : RV32IM 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v1.0
// First Updated: 07-07-2026
//
// Changes:
// - Added stall support for Instruction Cache Miss  -  08-07-2026
// - Added bubble support for LW Hazard stall  -  09-07-2026
// - GSHARE: added predict_squash. When IF2 predicts a branch taken,
//   the instruction sequentially fetched behind it (currently in IF1)
//   is wrong-path and must be squashed -> flush THIS register only
//   (1-cycle bubble). `flush` here carries the MEM misprediction flush.
// - Added valid bit, a squashed slot was fetched again as address 0  -  20-12-2026
// - PC+4 removed, only the valid bit is reset and flushed  -  23-12-2026
//====================================================

module if1_if2(input clk, reset, stall, flush, bubble, predict_squash, input [31:0] pc_in,
output reg [31:0] pc_out, output reg valid_out);

always @(posedge clk) begin
    if(!stall && !bubble) pc_out <= pc_in;
end

always @(posedge clk or posedge reset) begin
    if(reset) valid_out <= 1'b0; //empty slot, pc is not used
    else if(flush || predict_squash) valid_out <= 1'b0;
    else if(!stall && !bubble) valid_out <= 1'b1;
end

endmodule
