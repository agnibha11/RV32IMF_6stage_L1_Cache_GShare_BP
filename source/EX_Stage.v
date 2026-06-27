//====================================================
// Project     : RV32IM 5 Stage Pipelined Processor
// Author      : Agnibha Sarkar
//
// Revision    : v1.0
// Last Updated: 27-06-2026
//
// Changes:
// 1. Added output for PC+4 to be used in WB Stage  -  27-06-2026
// 2. Added output for ImmData to be used in WB Stage
//====================================================

module ex_stage(input dmemWE_in, dmemRE_in, regWE_in, rs1SEL, rs2SEL, input [4:0] ALUControl, rd_reg_in, input [2:0] dmemMode_in, input [1:0] regSEL_in, pcSEL_in, input [31:0] rd_out1, rd_out2, ImmData_in, pc, PC_4_in, output [31:0] ALUResult, pc_imm, rd_out2_out, PC_4_out, ImmData_out, output dmemWE_out, dmemRE_out, regWE_out, output [4:0] rd_reg_out, output [2:0] dmemMode_out, output [1:0] regSEL_out, pcSEL_out);

wire [31:0] mux_rs1, mux_rs2;

//Forward the signals from previous stage
//To MEM Stage
assign dmemWE_out = dmemWE_in;
assign dmemRE_out = dmemRE_in;
assign dmemMode_out = dmemMode_in;
assign rd_out2_out = rd_out2;

//TO WB Stage
assign regWE_out = regWE_in;
assign regSEL_out = regSEL_in;
assign rd_reg_out = rd_reg_in;
assign PC_4_out = PC_4_in;
assign ImmData_out = ImmData_in;

//To IF Stage (not staged)
assign pcSEL_out = pcSEL_in;

// MUX for RS1/PC for ALU A input
mux2 MUX_A(
    .B(pc),
    .A(rd_out1),
    .sel(rs1SEL),
    .out(mux_rs1)
);

// MUX for RS2/ImmData for ALU B input
mux2 MUX_B(
    .B(ImmData_in),
    .A(rd_out2),
    .sel(rs2SEL),
    .out(mux_rs2)
);

//ALU
alu ALU(
    .A(mux_rs1),
    .B(mux_rs2),
    .ALUControl(ALUControl),
    .Result(ALUResult)
);

//PC + ImmData adder
adder PCIMM(
    .a(pc),
    .b(ImmData_in),
    .result(pc_imm)
);

/* Branch resolution is performed in EX stage itself, so 
PC+ImmData, ALUResult[0], and pcSEL is passed immediately to IF Stage
*/
endmodule