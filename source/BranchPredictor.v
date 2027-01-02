//====================================================
// Project     : RV32IM 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v1.0
// First Updated: 12-07-2026
//
// Changes:
// - pht_index is {counter, index}: the counter read at prediction travels
//   with the branch, so the update needs no PHT read  -  21-12-2026
// - is_jump and is_branch from IF2 instead of a bit in the BTB  -  23-12-2026
//====================================================

module branch_predictor(input clk, reset, enable_bp, is_jump, is_branch, update_en, update_is_cond, update_taken, update_btb, input [11:0] update_pht_index, input [31:0] pc, update_pc, update_target,
output taken, output [31:0] target_out, output [11:0] pht_index); //{counter, index}

wire btb_hit, pht_taken;

//Gshare and PHT updates only when update is enabled and it is conditional branch
gshare GSHARE(
    .clk(clk),
    .reset(reset),
    .update_en(update_en && update_is_cond),
    .update_taken(update_taken),
    .pc(pc),
    .update_index(update_pht_index),
    .pht_index(pht_index),
    .taken(pht_taken)
);

//Branch Target Buffer is updted for unconditional branches too
btb BTB(
    .clk(clk),
    .reset(reset),
    .update_en(update_btb),
    .pc(pc),
    .update_pc(update_pc),
    .target_in(update_target),
    .hit(btb_hit),
    .target_out(target_out)
);

//The branch prediction, the kind of instruction comes from the instruction itself (IF2)
assign taken = enable_bp && btb_hit && (is_jump || (is_branch && pht_taken));

endmodule
