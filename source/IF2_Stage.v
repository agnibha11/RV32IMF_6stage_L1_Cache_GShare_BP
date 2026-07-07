//====================================================
// Project     : RV32IM 5 Stage Pipelined Processor
// Author      : Agnibha Sarkar
//
// Revision    : v1.0
// First Updated: 07-07-2026
//====================================================

module if2_stage(input clk, reset, input [31:0] pc_in, PC_4_in, input [259:0] cache_data, output cache_miss, output [31:0] Instr, pc_out, PC_4_out, output[259:0] cache_update);

// Pass the PC(s)
assign pc_out = pc_in;
assign PC_4_out = PC_4_in;

//Instruction memory
instrmem imem(
    .Addr(pc_in),
    .rd_instr(Instr)
);

// Cache logic goes here

endmodule