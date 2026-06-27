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

module mem_stage(input clk, reset, dmemWE, dmemRE, input [2:0] dmemMode, input [31:0] data, ALUResult_in, PC_4_in, ImmData_in, input regWE_in, input [1:0] regSEL_in, input [4:0] rd_reg_in, output [31:0] ALUResult_out, memData, PC_4_out, ImmData_out, output regWE_out, output [1:0] regSEL_out, output [4:0] rd_reg_out);
//Forward signals from previous stage

//To WB Stage
assign regWE_out = regWE_in;
assign regSEL_out = regSEL_in;
assign rd_reg_out = rd_reg_in;
assign ALUResult_out = ALUResult_in;
assign PC_4_out = PC_4_in;
assign ImmData_out = ImmData_in;

//Data Memory
dmem DMEMORY(
    .clk(clk),
    .reset(reset),
    .w_en(dmemWE),
    .rd_en(dmemRE),
    .mode(dmemMode),
    .addr(ALUResult_in),
    .w_data(data),
    .rd_data(memData)
);

endmodule