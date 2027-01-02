//====================================================
// Project     : RV32IM 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v1.0
// First Updated: 27-06-2026
//
// Changes:
// 1. Added output for PC+4 to be used in WB Stage  -  27-06-2026
// 2. Added output for ImmData to be used in WB Stage
// 3. Added MUX for Hazard Control and forwarding  -  29-06-2026
// 4. Removed - (Passed rs2 to next stage stage)  -  30-06-2026
// 5. Shifted Branch resolution from EX to MEM  -  29-06-2026
// 6. Added output for wr_data from MEM stage  -  30/06/2026
// 7. Added Data Cache Memory and Data Cache Controller  -  09-07-2026
// 8. GSHARE: branch resolution now produces MISPREDICT + correct
//    redirect PC, and drives the predictor update.     -  12-07-2026
// 9. Added late_SEL for MUL and the FP conversions, which finish in MEM. The
//    D-cache index comes from its own adder in EX  -  21-12-2026
// 10. update_pht_index carries the PHT counter read at prediction  -  21-12-2026
// - One result for WB, selected here. The predicted target is compared in EX, so only
//   one bit is left to check. FPU moved here from EX, store data is no longer forwarded here  -  23-12-2026
//====================================================

module mem_stage(input clk, reset, dmemWE_in, dmemRE_in, input [2:0] dmemMode_in, input [4:0] dcache_index, input [2:0] exUnit, input [4:0] fpOp, input [2:0] rm, input [31:0] mul_result, data, ALUResult_in,
input [1:0] pcSEL_in, input pred_taken, target_ok, input [31:0] target, pc, input [11:0] pht_index_in,
output [31:0] wr_data, output [4:0] fpu_flags, output cache_miss,
output mispredict, update_en, update_is_cond, update_taken, update_btb, output [11:0] update_pht_index, output [31:0] redirect_pc, update_target, update_pc);

//Units, must match ControlUnit.v
localparam U_MUL = 3'd1, U_FPU = 3'd2;

//FP operations other than the arithmetic ones, the operands come through the ALU and the store data
wire [31:0] fpu_result;
wire [4:0] flags;
FPU FPU_UNIT(
    .fpOp(fpOp),
    .rm(rm),
    .A(ALUResult_in),
    .B(data),
    .Result(fpu_result),
    .Flags(flags)
);
assign fpu_flags = (exUnit == U_FPU) ? flags : 5'b0;

//The value written in WB
wire [31:0] memData;
assign wr_data = dmemRE_in ? memData :
                 (exUnit == U_MUL) ? mul_result :
                 (exUnit == U_FPU) ? fpu_result : ALUResult_in;

//GShare Branch Resolution
wire is_ctrl; //check if the instruction or Branch JAL or JALR
wire branch_taken; // Will the branch be actually taken?
assign is_ctrl = pcSEL_in != 2'b00;
assign branch_taken = (pcSEL_in == 2'b11) ? ALUResult_in[0] : is_ctrl;

//check is mispredicted, only a branch or a jump can be predicted taken
assign mispredict = pred_taken ? !(branch_taken && target_ok) : branch_taken;
assign redirect_pc = branch_taken ? target : pc + 32'd4;

assign update_en = is_ctrl;
assign update_is_cond = pcSEL_in == 2'b11;
assign update_taken = branch_taken;
assign update_pht_index = pht_index_in;
assign update_pc = pc;
assign update_target = target;
assign update_btb = branch_taken;

//L1 Data Cache
wire [260:0] cache_data, cache_refill;
wire [255:0] block_dmem, dmem_wr_data;
wire [31:0] dmem_addr;
wire [4:0] cache_wr_index;
wire dmemRE, dmemWE, cacheWE;

//Cache SRAM
dcache_mem DCACHE(
    .clk(clk),
    .reset(reset),
    .we(cacheWE),
    .rd_index(dcache_index),
    .wr_index(cache_wr_index),
    .wr_data(cache_refill),
    .rd_data(cache_data)
);

//Cache Controller
dcache_ctrl DCACHECTRL(
    .clk(clk),
    .reset(reset),
    .dmemRE_in(dmemRE_in),
    .dmemWE_in(dmemWE_in),
    .dmemMode(dmemMode_in),
    .addr(ALUResult_in),
    .st_fwrd_data(data),
    .cache_data(cache_data),
    .block_dmem(block_dmem),
    .data(memData),
    .dmem_addr(dmem_addr),
    .cache_miss(cache_miss),
    .dmemRE_out(dmemRE),
    .dmemWE_out(dmemWE),
    .cacheWE(cacheWE),
    .dmem_wr_data(dmem_wr_data),
    .cache_wr_index(cache_wr_index),
    .cache_refill(cache_refill)
);

//Data Memory DRAM
dmem DMEMORY(
    .clk(clk),
    .reset(reset),
    .w_en(dmemWE),
    .rd_en(dmemRE),
    .addr(dmem_addr),
    .w_data(dmem_wr_data),
    .rd_data(block_dmem)
);

endmodule