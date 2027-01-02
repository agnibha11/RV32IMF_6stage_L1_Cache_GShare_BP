//====================================================
// Project     : RV32IM 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v1.0
// First Updated: 27-06-2026
//
// Changes: 
// 1. Added rd field forwarding to WB stage  -  27/06/26
// 2. Added output for PC+4 to be used in WB Stage  - 27-06-2026
// 3. Added WB-ID Bypass for WB-ID RAW Hazard  -  27-06-2026
// 4. Shifted WB-ID Hazard Detection logic to Forwarding Unit  - 29-06-2026
// 5. Passed rs1, rs2 to next stage  - 29-06-2026
// 6. Added bubble input from Hazard Unit  -  30-06-2026
// 7. F extension: FP register file, register IDs widened to 6 bits
//    {isFP, index} for rd/rs1/rs2, fpOp and rm outputs  -  21-11-2026
// 8. Added csrEN output for Zicsr  -  20-12-2026
// 9. Added rs3 (FP only) for fused multiply-add  -  20-12-2026
// 10. Added exUnit  -  21-12-2026 (the register IDs for the Hazard Unit are
//     pre-decoded in IF2)
// - PC+4 removed, the ALU calculates the link address  -  23-12-2026
//====================================================

module id_stage(input clk, reset, reg_WE_WB, rs1_fwrd, rs2_fwrd, rs3_fwrd, bubble, input [5:0] rd_reg_WB, input [31:0] Instr, pc, wr_data_WB,
output  dmemWE, dmemRE, regWE, rs1SEL, rs2SEL, halt, output [4:0] ALUControl, output [5:0] rd_reg, rs1_out, rs2_out, rs3_out, output [2:0] dmemMode, output [1:0] regSEL, pcSEL, output [31:0] rd_out1, rd_out2, rd_out3, ImmData, pc_out,
output [4:0] fpOp, output [2:0] rm, output csrEN, output [2:0] exUnit);

//ALUControl, rs1SEL, rs2SEL, ImmData, PC, pcSEL, rd_out1, rd_out2 to EX Stage
//dmemWE, dmemRE, dmemMode to MEM Stage
//regWE, rd_reg to WB Stage, regSEL to the Forwarding Unit
//halt to IF stage (directly)

wire [31:0] rd_out1_interim, rd_out2_interim;
wire [31:0] int_data_1, int_data_2, fp_data_1, fp_data_2, fp_data_3;
wire rdFP, rs1FP, rs2FP, rs3FP;

//Register IDs are 6 bits: {1 = FP register file / 0 = integer register file, index}
//rounding mode field for the FPU, funct3 for the CSR file
assign rm = Instr[14:12];

//Pass the Program Counter
assign pc_out = pc;

//pass the rd field to WB stage
assign rd_reg = {rdFP, Instr[11:7]};

//WB-ID RAW Hazard Handling
assign rd_out1 = (rs1_fwrd) ? wr_data_WB : rd_out1_interim;
assign rd_out2 = (rs2_fwrd) ? wr_data_WB : rd_out2_interim;
assign rd_out3 = (rs3_fwrd) ? wr_data_WB : fp_data_3; //rs3 is always an FP register

//Pass the rs1 and rs2 to next stage
assign rs1_out = {rs1FP, Instr[19:15]};
assign rs2_out = {rs2FP, Instr[24:20]};
assign rs3_out = rs3FP ? {1'b1, Instr[31:27]} : 6'b0; //0 = not used, never matches in the Hazard and Forwarding units

//Select the register file each operand is read from
assign rd_out1_interim = rs1FP ? fp_data_1 : int_data_1;
assign rd_out2_interim = rs2FP ? fp_data_2 : int_data_2;

//Register File
regfile REGFILE(
    .clk(clk),
    .reset(reset),
    .rs1(Instr[19:15]),
    .rs2(Instr[24:20]),
    .rd(rd_reg_WB[4:0]),
    .w_data(wr_data_WB),
    .w_en(reg_WE_WB && !rd_reg_WB[5]),
    .data_1(int_data_1),
    .data_2(int_data_2)
);

//Floating Point Register File (F extension)
fregfile FREGFILE(
    .clk(clk),
    .reset(reset),
    .rs1(Instr[19:15]),
    .rs2(Instr[24:20]),
    .rs3(Instr[31:27]),
    .rd(rd_reg_WB[4:0]),
    .w_data(wr_data_WB),
    .w_en(reg_WE_WB && rd_reg_WB[5]),
    .data_1(fp_data_1),
    .data_2(fp_data_2),
    .data_3(fp_data_3)
);

//Immediate Data Generation
immgen IMMGEN(
    .Instr(Instr),
    .Imm(ImmData)
);

//Control Unit
controlunit CTRLUNIT(
    .Instr(Instr),
    .bubble(bubble),
    .ALUControl(ALUControl),
    .dmemMode(dmemMode),
    .regSEL(regSEL),
    .pcSEL(pcSEL),
    .dmemWE(dmemWE),
    .dmemRE(dmemRE),
    .regWE(regWE),
    .rs1SEL(rs1SEL),
    .rs2SEL(rs2SEL),
    .halt(halt),
    .fpOp(fpOp),
    .rdFP(rdFP),
    .rs1FP(rs1FP),
    .rs2FP(rs2FP),
    .rs3FP(rs3FP),
    .csrEN(csrEN),
    .exUnit(exUnit),
    .rs1USE(),
    .rs2USE(),
    .rdUSE()
);

endmodule