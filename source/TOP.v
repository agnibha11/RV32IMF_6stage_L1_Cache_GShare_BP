//====================================================
// Project     : RV32IM 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v1.0
// First Updated: 30-06-2026
//
// Changes:
// - Added new IF1 and IF2 Stages for Cache  -  07-07-2026
// - Implemented full Instruction Cache control  -  08-07-2026
// - Added GShare+BTB Dynamic Branch Predictor  -  12-07-2026
// - F extension: FPU in EX, FP register file in ID, 6-bit register IDs,
//   fpOp/rm threaded through ID/EX  -  21-11-2026
// - Added CSR file in EX and csrEN, MEM/WB now stalls on a D-cache
//   miss, valid bit added to IF1/IF2  -  20-12-2026
// - Added rs3 for fused multiply-add  -  20-12-2026
// - muladd and divsqrt write back through free MEM/WB slots, EX operand
//   selects decided while the instruction is in ID, Hazard Unit inputs
//   pre-decoded in IF2  -  21-12-2026
// - One result per instruction after EX, WB stage has no logic of its own. PC+4 is no
//   longer staged, prediction is a taken bit and the target  -  23-12-2026
//====================================================

module top(input clk, input reset);

//Wires between ID and IF1 Stage and IF2 Stage (unstaged)
wire halt_ID;

//Wires between Hazard Unit and IF1 stage (unstaged)
wire bubble_HU;


//Wires between IF1 Stage and IF1/IF2 Reg
wire [31:0] pc_IF1;

//Wires between IF1 Stage and IF2 Stage
wire [259:0] cache_data_IF1, cache_update_IF2;
wire cache_miss_IF2, cacheWE_IF2;
wire [4:0] cache_wr_index_IF2;

//Wires between IF1/IF2 Reg and IF2 Stage
wire [31:0] pc_IF1IF2;
wire valid_IF1IF2;

//Wires between IF2 and IF/ID Reg
wire [31:0] Instr_IF2, pc_IF2;
wire is_jump_IF2, is_branch_IF2;

//Wires between MEM Stage and IF1/IF2, IF/ID, ID/EX, EX/MEM Reg
wire flush_MEM;

//Gshare Resolution Wires
wire        mispredict_MEM;
wire [31:0] redirect_pc_MEM;
wire        update_en_MEM, update_is_cond_MEM, update_taken_MEM, update_btb_MEM;
wire [11:0] update_pht_index_MEM;
wire [31:0] update_pc_MEM, update_target_MEM;

// Branch Predictor Wires
wire        predict_taken_BP;
wire [31:0] predict_target_BP;
wire [11:0] pht_index_predict_BP;


//Wires between IF/ID reg and ID Stage
wire [31:0] Instr_IFID, pc_IFID;
wire [26:0] predecode_IF2, predecode_IFID; //{rd, rs1, rs2, rs3, exUnit} for the Hazard Unit
wire pred_taken_IFID;
wire [31:0] pred_target_IFID;
wire [11:0] pht_index_IFID;


//Wires between MEM/WB Reg and ID Stage/EX Stage (WB, unstaged)
wire reg_WE_WB;
wire [5:0] rd_reg_WB;
wire [31:0] wr_data_WB;

//Wires between Forwarding Unit and ID Stage (unstaged)
wire rs1_fwrd_FU, rs2_fwrd_FU, rs3_fwrd_FU;

//Wires between ID Stage and ID/EX Reg
wire dmemWE_ID, dmemRE_ID, regWE_ID, rs1SEL_ID, rs2SEL_ID;
wire [4:0] ALUControl_ID;
wire [5:0] rd_reg_ID, rs1_out_ID, rs2_out_ID, rs3_out_ID;
wire [4:0] fpOp_ID;
wire [2:0] rm_ID;
wire csrEN_ID;
wire [2:0] exUnit_ID;
wire [2:0] dmemMode_ID;
wire [1:0] regSEL_ID, pcSEL_ID;
wire [31:0] rd_out1_ID, rd_out2_ID, rd_out3_ID, ImmData_ID, pc_out_ID;


//Wires from ID/EX Reg to EX Stage
wire dmemWE_IDEX, dmemRE_IDEX, regWE_IDEX, csrEN_IDEX, pred_taken_IDEX, link_IDEX;
wire [3:0] aSEL_IDEX, bSEL_IDEX;
wire [2:0] f1SEL_IDEX, f2SEL_IDEX, f3SEL_IDEX;
wire [4:0] ALUControl_IDEX, fpOp_IDEX;
wire [5:0] rd_reg_IDEX, rs1_IDEX;
wire [2:0] rm_IDEX, exUnit_IDEX, dmemMode_IDEX;
wire [1:0] pcSEL_IDEX;
wire [31:0] rd_out1_IDEX, rd_out2_IDEX, rd_out3_IDEX, ImmData_IDEX, pc_IDEX, pred_target_IDEX;
wire [11:0] pht_index_IDEX;

//Wires between Forwarding Unit and ID/EX Reg: operand selects for EX, decided one cycle early
wire [3:0] aSEL_FU, bSEL_FU;
wire [2:0] f1SEL_FU, f2SEL_FU, f3SEL_FU;
wire [5:0] next_wb_rd;
wire next_wb_regWE;

//Wires from mem stage
wire cache_miss_MEM;

//Wires from EX Stage to EX/MEM Reg
wire [31:0] ALUResult_EX, target_EX, rd_out2_EX;
wire target_ok_EX, regWE_EX;
wire [2:0] rm_EX;
wire [4:0] dcache_index_EX;

//Wires for the multi-cycle units (they start in EX and run beside MEM and WB)
wire [2:0] ma_valid;
wire [5:0] ma_rd2, ma_rd3, ma_rd4, div_rd;
wire div_busy, div_done, div_FP;
wire [4:0] fpu_flags;
wire [31:0] mul_result, long_result;
wire ma_leaves, div_leaves, ma_grant, div_grant;

//Wires between EX/MEM Reg and MEM Stage
wire [31:0] ALUResult_EXMEM, target_EXMEM, rd_out2_EXMEM, pc_EXMEM;
wire dmemWE_EXMEM, dmemRE_EXMEM, regWE_EXMEM, pred_taken_EXMEM, target_ok_EXMEM;
wire [5:0] rd_reg_EXMEM;
wire [4:0] fpOp_EXMEM;
wire [2:0] exUnit_EXMEM, rm_EXMEM, dmemMode_EXMEM;
wire [1:0] pcSEL_EXMEM;
wire [11:0] pht_index_EXMEM;

//Wires between MEM Stage and MEM/WB Reg
wire [31:0] wr_data_MEM;

// global wires
wire cache_miss;
assign cache_miss = cache_miss_IF2 || cache_miss_MEM;

if1_stage IF1(
    .clk(clk),
    .reset(reset),
    .en_low(halt_ID),
    .bubble(bubble_HU),
    .cache_miss(cache_miss),
    .cache_we(cacheWE_IF2),
    .cache_wr_index(cache_wr_index_IF2),
    .cache_update(cache_update_IF2),
    .mispredict(mispredict_MEM),
    .predict_taken(predict_taken_BP),
    .pc_MEM(redirect_pc_MEM),
    .pc_BP(predict_target_BP),
    .cache_data(cache_data_IF1),
    .pc(pc_IF1)
);

if1_if2 IF1_IF2(
    .clk(clk),
    .reset(reset),
    .stall(cache_miss),
    .bubble(bubble_HU),
    .flush(flush_MEM),
    .predict_squash(predict_taken_BP),
    .pc_in(pc_IF1),
    .pc_out(pc_IF1IF2),
    .valid_out(valid_IF1IF2)
);

if2_stage IF2(
    .clk(clk),
    .reset(reset),
    .valid(valid_IF1IF2),
    .halt(halt_ID),
    .flush(flush_MEM),
    .pc_in(pc_IF1IF2),
    .cache_data(cache_data_IF1),
    .cache_miss(cache_miss_IF2),
    .cacheWE(cacheWE_IF2),
    .cache_update(cache_update_IF2),
    .cache_wr_index(cache_wr_index_IF2),
    .predecode(predecode_IF2),
    .pc_out(pc_IF2),
    .is_jump(is_jump_IF2),
    .is_branch(is_branch_IF2),
    .Instr(Instr_IF2)
);

branch_predictor PREDICTOR(
    .clk(clk),
    .reset(reset),
    .enable_bp(!cache_miss && !bubble_HU && valid_IF1IF2),
    .is_jump(is_jump_IF2),
    .is_branch(is_branch_IF2),
    .update_en(update_en_MEM),
    .update_is_cond(update_is_cond_MEM),
    .update_taken(update_taken_MEM),
    .update_btb(update_btb_MEM),
    .update_pht_index(update_pht_index_MEM),
    .pc(pc_IF1IF2),
    .update_pc(update_pc_MEM),
    .update_target(update_target_MEM),
    .taken(predict_taken_BP),
    .target_out(predict_target_BP),
    .pht_index(pht_index_predict_BP)
);

if_id IF_ID(
    .clk(clk),
    .reset(reset),
    .flush(flush_MEM),
    .stall(cache_miss_MEM),
    .halt(halt_ID),
    .bubble(bubble_HU),
    .Instr_in(Instr_IF2),
    .pc_in(pc_IF2),
    .pred_taken_in(predict_taken_BP),
    .pred_target_in(predict_target_BP),
    .pht_index_in(pht_index_predict_BP),
    .predecode_in(predecode_IF2),
    .Instr_out(Instr_IFID),
    .pc_out(pc_IFID),
    .pred_taken_out(pred_taken_IFID),
    .pred_target_out(pred_target_IFID),
    .pht_index_out(pht_index_IFID),
    .predecode_out(predecode_IFID)
);

id_stage ID(
    .clk(clk),
    .reset(reset),
    .reg_WE_WB(reg_WE_WB),
    .rs1_fwrd(rs1_fwrd_FU),
    .rs2_fwrd(rs2_fwrd_FU),
    .rs3_fwrd(rs3_fwrd_FU),
    .bubble(bubble_HU),
    .rd_reg_WB(rd_reg_WB),
    .Instr(Instr_IFID),
    .pc(pc_IFID),
    .wr_data_WB(wr_data_WB),
    .dmemWE(dmemWE_ID),
    .dmemRE(dmemRE_ID),
    .regWE(regWE_ID),
    .rs1SEL(rs1SEL_ID),
    .rs2SEL(rs2SEL_ID),
    .halt(halt_ID),
    .ALUControl(ALUControl_ID),
    .rd_reg(rd_reg_ID),
    .rs1_out(rs1_out_ID),
    .rs2_out(rs2_out_ID),
    .rs3_out(rs3_out_ID),
    .dmemMode(dmemMode_ID),
    .regSEL(regSEL_ID),
    .pcSEL(pcSEL_ID),
    .rd_out1(rd_out1_ID),
    .rd_out2(rd_out2_ID),
    .rd_out3(rd_out3_ID),
    .ImmData(ImmData_ID),
    .pc_out(pc_out_ID),
    .fpOp(fpOp_ID),
    .rm(rm_ID),
    .csrEN(csrEN_ID),
    .exUnit(exUnit_ID)
);

hazardunit HAZARD(
    .if_id_rs1(predecode_IFID[20:15]),
    .if_id_rs2(predecode_IFID[14:9]),
    .if_id_rs3(predecode_IFID[8:3]),
    .if_id_rd(predecode_IFID[26:21]),
    .if_id_unit(predecode_IFID[2:0]),
    .id_ex_memRE(dmemRE_IDEX),
    .id_ex_unit(exUnit_IDEX),
    .id_ex_rd(rd_reg_IDEX),
    .ma_valid(ma_valid),
    .ma_rd2(ma_rd2),
    .ma_rd3(ma_rd3),
    .ma_rd4(ma_rd4),
    .ma_leaves(ma_leaves),
    .div_busy(div_busy),
    .div_FP(div_FP),
    .div_rd(div_rd),
    .div_leaves(div_leaves),
    .bubble(bubble_HU)
);

id_ex ID_EX(
    .clk(clk),
    .reset(reset),
    .flush(flush_MEM),
    .stall(cache_miss_MEM),
    .dmemWE_in(dmemWE_ID),
    .dmemRE_in(dmemRE_ID),
    .regWE_in(regWE_ID && rd_reg_ID != 6'd0), //a write to x0 leaves its MEM/WB slot free
    .csrEN_in(csrEN_ID),
    .exUnit_in(bubble_HU ? 3'b0 : exUnit_ID),
    .pcSEL_in(pcSEL_ID),
    .pred_taken_in(pred_taken_IFID && !bubble_HU),
    .aSEL_in(aSEL_FU),
    .bSEL_in(bSEL_FU),
    .f1SEL_in(f1SEL_FU),
    .f2SEL_in(f2SEL_FU),
    .f3SEL_in(f3SEL_FU),
    .link_in(regSEL_ID == 2'b11),
    .ALUControl_in(ALUControl_ID),
    .fpOp_in(fpOp_ID),
    .rm_in(rm_ID),
    .dmemMode_in(dmemMode_ID),
    .rd_reg_in(rd_reg_ID),
    .rs1_in(rs1_out_ID),
    .rd_out1_in(rd_out1_ID),
    .rd_out2_in(rd_out2_ID),
    .rd_out3_in(rd_out3_ID),
    .ImmData_in(ImmData_ID),
    .pc_in(pc_out_ID),
    .pred_target_in(pred_target_IFID),
    .pht_index_in(pht_index_IFID),
    .dmemWE_out(dmemWE_IDEX),
    .dmemRE_out(dmemRE_IDEX),
    .regWE_out(regWE_IDEX),
    .csrEN_out(csrEN_IDEX),
    .exUnit_out(exUnit_IDEX),
    .pcSEL_out(pcSEL_IDEX),
    .pred_taken_out(pred_taken_IDEX),
    .aSEL_out(aSEL_IDEX),
    .bSEL_out(bSEL_IDEX),
    .f1SEL_out(f1SEL_IDEX),
    .f2SEL_out(f2SEL_IDEX),
    .f3SEL_out(f3SEL_IDEX),
    .link_out(link_IDEX),
    .ALUControl_out(ALUControl_IDEX),
    .fpOp_out(fpOp_IDEX),
    .rm_out(rm_IDEX),
    .dmemMode_out(dmemMode_IDEX),
    .rd_reg_out(rd_reg_IDEX),
    .rs1_out(rs1_IDEX),
    .rd_out1_out(rd_out1_IDEX),
    .rd_out2_out(rd_out2_IDEX),
    .rd_out3_out(rd_out3_IDEX),
    .ImmData_out(ImmData_IDEX),
    .pc_out(pc_IDEX),
    .pred_target_out(pred_target_IDEX),
    .pht_index_out(pht_index_IDEX)
);

ex_stage EX(
    .clk(clk),
    .reset(reset),
    .commit(!flush_MEM && !cache_miss_MEM),
    .csrEN(csrEN_IDEX),
    .regWE_in(regWE_IDEX),
    .link(link_IDEX),
    .aSEL(aSEL_IDEX),
    .bSEL(bSEL_IDEX),
    .f1SEL(f1SEL_IDEX),
    .f2SEL(f2SEL_IDEX),
    .f3SEL(f3SEL_IDEX),
    .ALUControl(ALUControl_IDEX),
    .rd_reg_in(rd_reg_IDEX),
    .rs1_in(rs1_IDEX),
    .fpOp(fpOp_IDEX),
    .rm(rm_IDEX),
    .pcSEL(pcSEL_IDEX),
    .rd_out1(rd_out1_IDEX),
    .rd_out2(rd_out2_IDEX),
    .rd_out3(rd_out3_IDEX),
    .ImmData(ImmData_IDEX),
    .pc(pc_IDEX),
    .pred_target(pred_target_IDEX),
    .wr_data_WB(wr_data_WB),
    .wr_data_MEM(ALUResult_EXMEM),
    .exUnit(exUnit_IDEX),
    .ma_grant(ma_grant),
    .div_grant(div_grant),
    .fpu_flags(fpu_flags),
    .ALUResult(ALUResult_EX),
    .target(target_EX),
    .target_ok(target_ok_EX),
    .rd_out2_out(rd_out2_EX),
    .regWE_out(regWE_EX),
    .rm_out(rm_EX),
    .dcache_index(dcache_index_EX),
    .mul_result(mul_result),
    .long_result(long_result),
    .ma_valid(ma_valid),
    .ma_rd2(ma_rd2),
    .ma_rd3(ma_rd3),
    .ma_rd4(ma_rd4),
    .div_rd(div_rd),
    .div_busy(div_busy),
    .div_done(div_done),
    .div_FP(div_FP)
);

//Long results use a free slot in MEM/WB, when the instruction in MEM writes no register.
//"leaves" ignores a D-cache miss, which freezes the instruction in ID anyway. FP results of divsqrt go to muladd
assign ma_leaves = ma_valid[2] && !regWE_EXMEM;
assign div_leaves = div_done && !div_FP && !regWE_EXMEM && !ma_valid[2];
assign ma_grant = ma_leaves && !cache_miss_MEM;
assign div_grant = div_leaves && !cache_miss_MEM;

ex_mem EX_MEM(
    .clk(clk),
    .reset(reset),
    .flush(flush_MEM),
    .stall(cache_miss_MEM),
    .dmemWE_in(dmemWE_IDEX),
    .dmemRE_in(dmemRE_IDEX),
    .regWE_in(regWE_EX),
    .exUnit_in(exUnit_IDEX),
    .pcSEL_in(pcSEL_IDEX),
    .pred_taken_in(pred_taken_IDEX),
    .ALUResult_in(ALUResult_EX),
    .target_in(target_EX),
    .target_ok_in(target_ok_EX),
    .rd_out2_in(rd_out2_EX),
    .pc_in(pc_IDEX),
    .fpOp_in(fpOp_IDEX),
    .rm_in(rm_EX),
    .dmemMode_in(dmemMode_IDEX),
    .rd_reg_in(rd_reg_IDEX),
    .pht_index_in(pht_index_IDEX),
    .dmemWE_out(dmemWE_EXMEM),
    .dmemRE_out(dmemRE_EXMEM),
    .regWE_out(regWE_EXMEM),
    .exUnit_out(exUnit_EXMEM),
    .pcSEL_out(pcSEL_EXMEM),
    .pred_taken_out(pred_taken_EXMEM),
    .ALUResult_out(ALUResult_EXMEM),
    .target_out(target_EXMEM),
    .target_ok_out(target_ok_EXMEM),
    .rd_out2_out(rd_out2_EXMEM),
    .pc_out(pc_EXMEM),
    .fpOp_out(fpOp_EXMEM),
    .rm_out(rm_EXMEM),
    .dmemMode_out(dmemMode_EXMEM),
    .rd_reg_out(rd_reg_EXMEM),
    .pht_index_out(pht_index_EXMEM)
);

mem_stage MEM(
    .clk(clk),
    .reset(reset),
    .dmemWE_in(dmemWE_EXMEM),
    .dmemRE_in(dmemRE_EXMEM),
    .dmemMode_in(dmemMode_EXMEM),
    .dcache_index(dcache_index_EX),
    .exUnit(exUnit_EXMEM),
    .fpOp(fpOp_EXMEM),
    .rm(rm_EXMEM),
    .mul_result(mul_result),
    .data(rd_out2_EXMEM),
    .ALUResult_in(ALUResult_EXMEM),
    .pcSEL_in(pcSEL_EXMEM),
    .pred_taken(pred_taken_EXMEM),
    .target_ok(target_ok_EXMEM),
    .target(target_EXMEM),
    .pc(pc_EXMEM),
    .pht_index_in(pht_index_EXMEM),
    .wr_data(wr_data_MEM),
    .fpu_flags(fpu_flags),
    .cache_miss(cache_miss_MEM),
    .mispredict(mispredict_MEM),
    .update_en(update_en_MEM),
    .update_taken(update_taken_MEM),
    .update_btb(update_btb_MEM),
    .update_is_cond(update_is_cond_MEM),
    .update_pht_index(update_pht_index_MEM),
    .redirect_pc(redirect_pc_MEM),
    .update_target(update_target_MEM),
    .update_pc(update_pc_MEM)
);

assign flush_MEM = mispredict_MEM;

//What MEM/WB holds in the next cycle: the instruction in MEM, or a long result in its free slot.
//"leaves" is used instead of "grant": on a D-cache miss ID/EX does not load anyway
assign next_wb_regWE = regWE_EXMEM || ma_leaves || div_leaves;
assign next_wb_rd = regWE_EXMEM ? rd_reg_EXMEM : ma_leaves ? ma_rd4 : div_rd;

forwardunit FORWARD(
    .if_id_rs1(rs1_out_ID),
    .if_id_rs2(rs2_out_ID),
    .if_id_rs3(rs3_out_ID),
    .if_id_rs1SEL(rs1SEL_ID),
    .if_id_rs2SEL(rs2SEL_ID),
    .if_id_LUI(regSEL_ID == 2'b10),
    .if_id_rs2ZERO(regSEL_ID == 2'b11 || exUnit_ID == 3'd2), //the FPU gets rs1 as rs1 + 0
    .id_ex_rd(rd_reg_IDEX),
    .id_ex_regWE(regWE_EX),
    .next_wb_rd(next_wb_rd),
    .next_wb_regWE(next_wb_regWE),
    .mem_wb_rd(rd_reg_WB),
    .mem_wb_regWE(reg_WE_WB),
    .aSEL(aSEL_FU),
    .bSEL(bSEL_FU),
    .f1SEL(f1SEL_FU),
    .f2SEL(f2SEL_FU),
    .f3SEL(f3SEL_FU),
    .id_rs1_fwrd(rs1_fwrd_FU),
    .id_rs2_fwrd(rs2_fwrd_FU),
    .id_rs3_fwrd(rs3_fwrd_FU)
);

mem_wb MEM_WB(
    .clk(clk),
    .reset(reset),
    .stall(cache_miss_MEM),
    .regWE_in(regWE_EXMEM),
    .rd_reg_in(rd_reg_EXMEM),
    .wr_data_in(wr_data_MEM),
    .long_en(ma_grant || div_grant),
    .long_rd(ma_valid[2] ? ma_rd4 : div_rd),
    .long_result(long_result),
    .regWE_out(reg_WE_WB),
    .rd_reg_out(rd_reg_WB),
    .wr_data_out(wr_data_WB)
);

endmodule
