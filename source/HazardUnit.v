//====================================================
// Project     : RV32IM 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v1.0
// First Updated: 29-06-2026
//
// Changes:
// 1. Removed jump port declaration
// 2. GSHARE: the flush is no longer generated here. With a branch
//   predictor, a flush happens ONLY on a MISPREDICTION, which is
//   detected in the MEM stage (mem_stage.mispredict). This unit now
//   produces only the load-use bubble.  -  12-07-2026
// 3. F extension: 6-bit register IDs {isFP, index}, so FLW -> FP-use
//    is interlocked as well  -  21-11-2026
// 4. Added rs3 for fused multiply-add  -  20-12-2026
// 5. Interlocks for the multi-cycle units  -  21-12-2026
// 6. muladd is one stage shorter  -  23-12-2026
//====================================================

//Register IDs of unused fields are 0, they never match
module hazardunit(
    //Instruction in ID
    input [5:0] if_id_rs1, if_id_rs2, if_id_rs3, if_id_rd,
    input [2:0] if_id_unit,
    //Instruction in EX
    input id_ex_memRE,
    input [2:0] id_ex_unit,
    input [5:0] id_ex_rd,
    //Operations in muladd {M4, M3, M2} and divsqrt
    input [2:0] ma_valid,
    input [5:0] ma_rd2, ma_rd3, ma_rd4,
    input ma_leaves,          //M4 result moves to MEM/WB
    input div_busy, div_FP,
    input [5:0] div_rd,
    input div_leaves,         //integer divsqrt result moves to MEM/WB
    output bubble
);

localparam U_MUL = 3'd1, U_FPU = 3'd2, U_FMA = 3'd3, U_DIV = 3'd4, U_FDIV = 3'd5, U_CSR = 3'd6;

wire [17:0] srcs;
assign srcs = {if_id_rs1, if_id_rs2, if_id_rs3};

//rd is a source operand of the instruction in ID (read after write)
function reads(input [5:0] rd, input [17:0] rs);
    reads = (rd != 0) && (rd == rs[17:12] || rd == rs[11:6] || rd == rs[5:0]);
endfunction

//The long operations finish out of order, so a younger write to the same register also has to wait
function uses(input [5:0] rd, input [17:0] rs, input [5:0] id_rd);
    uses = reads(rd, rs) || ((rd != 0) && (rd == id_rd));
endfunction

wire ex_late, ex_long;
assign ex_late = id_ex_memRE || id_ex_unit == U_MUL || id_ex_unit == U_FPU;              //result at the end of MEM
assign ex_long = id_ex_unit == U_FMA || id_ex_unit == U_DIV || id_ex_unit == U_FDIV;

//1. Load-use, also for MUL and the FPU
wire late_use;
assign late_use = ex_late && reads(id_ex_rd, srcs);

//2. The result is still being computed. A result that moves to MEM/WB now can be forwarded to EX in the next cycle
wire pending;
assign pending = (ex_long && uses(id_ex_rd, srcs, if_id_rd)) ||
                 (ma_valid[0] && uses(ma_rd2, srcs, if_id_rd)) ||
                 (ma_valid[1] && uses(ma_rd3, srcs, if_id_rd)) ||
                 (ma_valid[2] && !ma_leaves && uses(ma_rd4, srcs, if_id_rd)) ||
                 (div_busy && !div_leaves && uses(div_rd, srcs, if_id_rd));

//3. The unit cannot take the instruction. The multiplier is shared by MUL and the FP operations.
//   An FP operation in EX needs no check: it leaves a free slot in MEM/WB, so M4 moves on one cycle later
wire ma_full, div_full;
assign ma_full = (if_id_unit == U_MUL || if_id_unit == U_FMA) && (&ma_valid) && !ma_leaves;
assign div_full = (if_id_unit == U_DIV || if_id_unit == U_FDIV) &&
                  (id_ex_unit == U_DIV || id_ex_unit == U_FDIV || (div_busy && !div_leaves));

//4. CSR instructions wait until all exception flags are in fcsr
wire csr_wait;
assign csr_wait = if_id_unit == U_CSR && (id_ex_unit == U_FPU || id_ex_unit == U_FMA || id_ex_unit == U_FDIV ||
                                  (|ma_valid) || (div_busy && div_FP));

assign bubble = late_use || pending || ma_full || div_full || csr_wait;

endmodule
