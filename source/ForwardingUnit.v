//====================================================
// Project     : RV32IM 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v1.0
// First Updated: 29-06-2026
//
// Changes:
// - F extension: register IDs are 6 bits {isFP, index}. The "!= 0" checks
//   now exclude only integer x0, so FP f0 is forwarded normally  -  21-11-2026
// - Added rs3 for fused multiply-add  -  20-12-2026
// - EX forwarding decided one cycle early, while the instruction is in ID, and
//   registered in ID/EX as one-hot selects, so EX only has an AND-OR mux.
//   The PC and immediate inputs of the ALU are in the same mux  -  21-12-2026
// - ALU operands can be 0, for LUI, the link address and the FPU operand  -  23-12-2026
// - Removed forwarding from WB to the store data in MEM: a store right after a load waits
//   in ID, so its data is already forwarded in EX  -  23-12-2026
//====================================================

module forwardunit(
    input [5:0] if_id_rs1, if_id_rs2, if_id_rs3,  //instruction in ID
    input if_id_rs1SEL, if_id_rs2SEL,             //ALU A is the PC, ALU B is the immediate
    input if_id_LUI, if_id_rs2ZERO,               //ALU A is 0, ALU B is 0 (link address, FPU)
    input [5:0] id_ex_rd, input id_ex_regWE,      //goes to EX/MEM next
    input [5:0] next_wb_rd, input next_wb_regWE,  //goes to MEM/WB next: instruction in MEM or a long result
    input [5:0] mem_wb_rd, input mem_wb_regWE,
    output [3:0] aSEL, bSEL,                      //{PC/immediate, EX/MEM, MEM/WB, register}, 0000 selects 0
    output [2:0] f1SEL, f2SEL, f3SEL,             //{EX/MEM, MEM/WB, register}
    output id_rs1_fwrd, id_rs2_fwrd, id_rs3_fwrd);
/*List of Hazards and forwards:
1. EX/MEM.RegisterRd == ID/EX.RegisterRs1/2/3, seen one cycle earlier: ID/EX.RegisterRd == IF/ID.RegisterRs
2. MEM/WB.RegisterRd == ID/EX.RegisterRs1/2/3, seen one cycle earlier: the next MEM/WB.RegisterRd == IF/ID.RegisterRs
3. MEM/WB.RegisterRd == IF/ID.RegisterRs1/2/3
A stall freezes ID/EX, EX/MEM and MEM/WB together, so the registered selects stay valid.
*/

//one-hot {EX/MEM, MEM/WB, register}, the youngest result wins
function [2:0] sel(input [5:0] rs, ex_rd, input ex_we, input [5:0] wb_rd, input wb_we);
    reg m, w;
    begin
        m = ex_we && (ex_rd != 0) && (ex_rd == rs);
        w = wb_we && (wb_rd != 0) && (wb_rd == rs);
        sel = {m, !m && w, !m && !w};
    end
endfunction

//Hazards 1 and 2
assign f1SEL = sel(if_id_rs1, id_ex_rd, id_ex_regWE, next_wb_rd, next_wb_regWE);
assign f2SEL = sel(if_id_rs2, id_ex_rd, id_ex_regWE, next_wb_rd, next_wb_regWE);
assign f3SEL = sel(if_id_rs3, id_ex_rd, id_ex_regWE, next_wb_rd, next_wb_regWE);
assign aSEL = if_id_LUI ? 4'b0000 : if_id_rs1SEL ? 4'b1000 : {1'b0, f1SEL};
assign bSEL = if_id_rs2ZERO ? 4'b0000 : if_id_rs2SEL ? 4'b1000 : {1'b0, f2SEL};

//Hazard 3a (rs1)
assign id_rs1_fwrd = (mem_wb_regWE && (mem_wb_rd != 0) && (mem_wb_rd == if_id_rs1)) ? 1'b1 : 1'b0;

//Hazard 3b (rs2)
assign id_rs2_fwrd = (mem_wb_regWE && (mem_wb_rd != 0) && (mem_wb_rd == if_id_rs2)) ? 1'b1 : 1'b0;

//Hazard 3c (rs3)
assign id_rs3_fwrd = (mem_wb_regWE && (mem_wb_rd != 0) && (mem_wb_rd == if_id_rs3)) ? 1'b1 : 1'b0;

endmodule
