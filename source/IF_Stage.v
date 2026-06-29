//====================================================
// Project     : RV32IM 5 Stage Pipelined Processor
// Author      : Agnibha Sarkar
//
// Revision    : v1.0
// Last Updated: 27-06-2026
//
// Changes:
// 1. Added output for PC+4 to be used in WB Stage - 27-06-2026
// 2. Added OR gate for Bubble and Halt instruction - 29-06-2026
//====================================================

module if_stage(input clk, reset, en_low, bubble, input [1:0] pcSEL, input [31:0] PCImm, ALUResult, output [31:0] Instr, pc, PC_4);

//pcSEL and ALUResult arrives from EXE stage, not MEM

wire [31:0] pc_next, pc_current, pc_4, mux_branch;

//Instruction Memory
instrmem imem(
    .Addr(pc_current),
    .rd_instr(Instr)
);

wire halt_pc;
assign halt_pc = en_low || bubble;

//Program Counter
ff PC(
    .clk(clk),
    .reset(reset),
    .d(pc_next),
    .q(pc_current),
    .en_low(halt_pc)
);

//PC select MUX
mux4 MUX_PC(
    .A(pc_4),
    .B(ALUResult),
    .C(PCImm),
    .D(mux_branch),
    .sel(pcSEL),
    .out(pc_next)
);

//Branch taken or not MUX
mux2 MUX_BR(
    .A(pc_4),
    .B(PCImm),
    .sel(ALUResult[0]),
    .out(mux_branch)
);

//PC + 4 adder
adder PC4(
    .a(pc_current),
    .b(4),
    .result(pc_4)
);

assign pc = pc_current;
assign PC_4 = pc_4; 

endmodule
