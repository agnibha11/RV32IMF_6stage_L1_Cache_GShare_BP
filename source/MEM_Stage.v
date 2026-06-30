//====================================================
// Project     : RV32IM 5 Stage Pipelined Processor
// Author      : Agnibha Sarkar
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
//====================================================

module mem_stage(input clk, reset, dmemWE, dmemRE, mem_rs2_fwrd, input [2:0] dmemMode, input [31:0] data, ALUResult_in, PC_4_in, PC_Imm_in, ImmData_in, wr_data_WB, input regWE_in, input [1:0] regSEL_in, pcSEL_in, input [4:0] rd_reg_in, 
output [31:0] ALUResult_out, PC_Imm_out, memData, PC_4_out, ImmData_out, wr_data , output regWE_out, output [1:0] regSEL_out, pcSEL_out, output [4:0] rd_reg_out);
//Forward signals from previous stage

//To WB Stage
assign regWE_out = regWE_in;
assign regSEL_out = regSEL_in;
assign rd_reg_out = rd_reg_in;
assign ALUResult_out = ALUResult_in;
assign PC_4_out = PC_4_in;
assign ImmData_out = ImmData_in;
//assign rs2_out = rs2_in;

//TO EX Stage for Forwarding
assign wr_data = (regSEL_in == 2'b01) ? ALUResult_in :
                 (regSEL_in == 2'b10) ? ImmData_in :
                 (regSEL_in == 2'b11) ? PC_4_in :
                 32'hXXXXXXXX;


/* Branch resolution is performed in MEM stage itself, so 
PC+ImmData, ALUResult[0], and pcSEL is passed immediately to IF Stage
*/

//To IF Stage (not staged)
assign pcSEL_out = pcSEL_in;
assign PC_Imm_out = PC_Imm_in;

wire [31:0] fwrd_data;

// Hazard Forwarding
assign fwrd_data = mem_rs2_fwrd ? wr_data_WB : data;

//Data Memory
dmem DMEMORY(
    .clk(clk),
    .reset(reset),
    .w_en(dmemWE),
    .rd_en(dmemRE),
    .mode(dmemMode),
    .addr(ALUResult_in),
    .w_data(fwrd_data),
    .rd_data(memData)
);


endmodule