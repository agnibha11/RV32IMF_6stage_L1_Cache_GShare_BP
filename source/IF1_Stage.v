//====================================================
// Project     : RV32IM 5 Stage Pipelined Processor
// Author      : Agnibha Sarkar
//
// Revision    : v1.0
// First Updated: 07-07-2026
//====================================================

module if1_stage(input clk, reset, en_low, bubble, cache_miss, input [1:0] pcSEL, input [31:0] PCImm, ALUResult, input [259:0] cache_update, output [31:0] pc, PC_4, output [259:0] cache_data);

//pcSEL and ALUResult arrives from MEM Stage

wire [31:0] pc_next, pc_current, pc_4, mux_branch;

wire halt_pc;
assign halt_pc = en_low || bubble || cache_miss;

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

//Cache Memory (SRAM)

endmodule