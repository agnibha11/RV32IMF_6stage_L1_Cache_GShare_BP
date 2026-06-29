//====================================================
// Project     : RV32IM 5 Stage Pipelined Processor
// Author      : Agnibha Sarkar
//
// Revision    : v1.0
// First Updated: 20-06-2026
//
// Changes:
// Instruction Memory size updated   20-06-2026
//====================================================


module instrmem(input [31:0] Addr, output [31:0] rd_instr);
	parameter INSTR_COUNT = 28;
	
	reg [31:0] mem [0:127]; //it can thus store max 127 instructions

	parameter INITIAL_DATA_PATH = "../programs/instructions.dat";
	
	initial
		$readmemh(INITIAL_DATA_PATH, mem);
	
	
	assign rd_instr = mem[Addr[31:2]]; //Because every instruction is 4 bytes in size, so PC increasing by 4 means increase of 1 in memory

endmodule