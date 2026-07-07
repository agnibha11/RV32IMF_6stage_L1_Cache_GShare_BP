//====================================================
// Project     : RV32IM 5 Stage Pipelined Processor
// Author      : Agnibha Sarkar
//
// Revision    : v1.0
// First Updated: 20-06-2026
//
// Changes:
// Instruction Memory size updated   20-06-2026
// Changed to Byte stoarge Little Endian Memory  -  07-07-2026
// Increased memory size to 8KB  -  07-07-2026
//====================================================


module instrmem(input clk, input reset, input [31:0] Addr, output reg [255:0] rd_instr);
	parameter INSTR_COUNT = 28;
	
	reg [7:0] mem [0:8191]; // 8KB Instruction Memory

	parameter INITIAL_DATA_PATH = "../programs/split_instructions.dat";
	
	initial
		$readmemh(INITIAL_DATA_PATH, mem);
	
	
	//Little Endian Memory loading
	always @(posedge clk or posedge reset) begin
		if(reset)
			rd_instr <= 0;
		else begin
			rd_instr = {mem[Addr+3],mem[Addr+2],mem[Addr+1],mem[Addr]};
		end
	end
	//assign rd_instr = mem[Addr[31:2]]; //Because every instruction is 4 bytes in size, so PC increasing by 4 means increase of 1 in memory

endmodule