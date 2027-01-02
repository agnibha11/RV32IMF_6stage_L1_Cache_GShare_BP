//====================================================
// Project     : RV32IMF 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v1.0
// First Updated: 21-11-2026
//
// Description
// - 32 x 32-bit floating point register file (f0-f31) for the F extension.
// - Same structure as regfile, except f0 is a normal register
//   (it is NOT hardwired to zero).
// - Third read port for rs3 of the fused multiply-add instructions
//   -  20-12-2026
//====================================================

module fregfile(input [4:0] rs1, rs2, rs3, rd, input [31:0] w_data, input w_en, clk, reset, output [31:0] data_1, data_2, data_3);
reg [31:0] REGS [31:0]; //32 32-bit FP Registers

//Read is Asynchronous
assign data_1 = REGS[rs1];
assign data_2 = REGS[rs2];
assign data_3 = REGS[rs3];

//Write is synchronous
integer i;
always @(posedge clk or posedge reset) begin
    if(reset) begin
        for(i = 0; i < 32; i = i + 1) begin
            REGS[i] <= 0;
        end
    end
    else if(w_en) begin
        REGS[rd] <= w_data;
    end
end

endmodule
