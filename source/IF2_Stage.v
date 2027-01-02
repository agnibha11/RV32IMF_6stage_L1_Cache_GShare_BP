//====================================================
// Project     : RV32IM 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v1.0
// First Updated: 07-07-2026
//
// Changes:
// - Added Instruction Cache Controller  -  08-07-2026
// - Added support for flush when branch taken  -  08-07-2026
// - Added valid input for squashed slots  -  20-12-2026
// - Pre-decode of the register IDs and unit for the Hazard Unit, so that the
//   bubble in ID comes from registers  -  21-12-2026
// - PC+4 removed, is_jump and is_branch for the branch predictor  -  23-12-2026
//====================================================

module if2_stage(input clk, reset, halt, flush, valid, input [31:0] pc_in, input [259:0] cache_data, 
output cache_miss, cacheWE, output [31:0] Instr, pc_out, output[259:0] cache_update, output [4:0] cache_wr_index,
output is_jump, is_branch,
output [26:0] predecode); //{rd, rs1, rs2, rs3, exUnit}, IDs of unused fields are 0

// Pass the PC(s)
assign pc_out = pc_in;

//Wires between Instruction Memory and Cache Controller
wire [255:0] imem_data;
wire imemRE;
wire [31:0] imem_addr;

//Instruction memory
instrmem imem(
    .clk(clk),
    .reset(reset),
    .re(imemRE),
    .Addr(imem_addr),
    .rd_instr(imem_data)
);

// Cache Controller
icache_ctrl ICACHE_CTRL(
    .clk(clk),
    .reset(reset),
    .halt(halt),
    .pc(pc_in),
    .flush(flush),
    .valid(valid),
    .cache_data(cache_data),
    .imem_data(imem_data),
    .Instr(Instr),
    .cache_miss(cache_miss),
    .imemRE(imemRE),
    .imem_addr(imem_addr),
    .cacheWE(cacheWE),
    .cache_wr_index(cache_wr_index),
    .cache_refill(cache_update)
);

//For the branch predictor: only a jump or a branch can be predicted taken
assign is_branch = Instr[6:0] == 7'b1100011;
assign is_jump = Instr[6:0] == 7'b1101111 || Instr[6:0] == 7'b1100111;

//Pre-decode: only the outputs that do not depend on bubble are used
wire rdFP, rs1FP, rs2FP, rs3FP, rdUSE, rs1USE, rs2USE;
wire [2:0] exUnit;

controlunit PREDECODE(
    .Instr(Instr),
    .bubble(1'b0),
    .ALUControl(),
    .dmemMode(),
    .regSEL(),
    .pcSEL(),
    .dmemWE(),
    .dmemRE(),
    .regWE(),
    .rs1SEL(),
    .rs2SEL(),
    .halt(),
    .fpOp(),
    .rdFP(rdFP),
    .rs1FP(rs1FP),
    .rs2FP(rs2FP),
    .rs3FP(rs3FP),
    .csrEN(),
    .exUnit(exUnit),
    .rs1USE(rs1USE),
    .rs2USE(rs2USE),
    .rdUSE(rdUSE)
);

assign predecode = {rdUSE ? {rdFP, Instr[11:7]} : 6'b0,
                    rs1USE ? {rs1FP, Instr[19:15]} : 6'b0,
                    rs2USE ? {rs2FP, Instr[24:20]} : 6'b0,
                    rs3FP ? {1'b1, Instr[31:27]} : 6'b0,
                    exUnit};

endmodule