//====================================================
// Project     : RV32IM 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v1.0
// First Updated: 30-06-2026
//
// Changes:
// 1. Added halt input signal  -  30/06/2026
// 2. Added stall for cache miss from Memory  -  09-07-2026
// 3. GSHARE: thread next_pc[31:0] and pht_index[9:0] to MEM  - 12-07-2026
// 4. Added pre-decoded register IDs and unit for the Hazard Unit, pht_index
//    carries the PHT counter too: {counter, index}  -  21-12-2026
// - PC+4 removed, prediction is a taken bit and the target, only the instruction
//   is reset and flushed  -  23-12-2026
//====================================================

module if_id(
    input clk, reset, flush, halt, bubble, stall,
    input [31:0] Instr_in, pc_in,
    input pred_taken_in,
    input [31:0] pred_target_in,
    input [11:0] pht_index_in,
    input [26:0] predecode_in,
    output reg [31:0] Instr_out, pc_out,
    output reg pred_taken_out,
    output reg [31:0] pred_target_out,
    output reg [11:0] pht_index_out,
    output reg [26:0] predecode_out
);

wire load;
assign load = !halt && !bubble && !stall;

//An empty slot is a NOP, what it holds besides the instruction does not matter
always @(posedge clk or posedge reset) begin
    if(reset) begin
        Instr_out <= 32'd0;
        predecode_out <= 27'b0;
        pred_taken_out <= 1'b0;
    end
    else if(flush) begin
        Instr_out <= 32'd0;
        predecode_out <= 27'b0;
        pred_taken_out <= 1'b0;
    end
    else if(load) begin
        Instr_out <= Instr_in;
        predecode_out <= predecode_in;
        pred_taken_out <= pred_taken_in;
    end
end

always @(posedge clk) begin
    if(load) begin
        pc_out <= pc_in;
        pred_target_out <= pred_target_in;
        pht_index_out <= pht_index_in;
    end
end

endmodule
