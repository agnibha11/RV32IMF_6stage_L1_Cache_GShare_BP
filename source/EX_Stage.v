//====================================================
// Project     : RV32IM 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v1.0
// First Updated: 27-06-2026
//
// Changes:
// 1. Added output for PC+4 to be used in WB Stage  -  27-06-2026
// 2. Added output for ImmData to be used in WB Stage  -  27-06-2026
// 3. Added MUX of rs1/rs2 forwarding and Hazard Handling  -  29-06-2026
// 4. Passed rs1, rs2 to next stage  - 29-06-2026
// 5. Shifted Branch resolution from EX to MEM  -  29-06-2026
// 6. F extension: FPU beside the ALU, result merged into ALUResult;
//    6-bit register IDs  -  21-11-2026
// 7. Added CSR file (fflags, frm, fcsr), rm = DYN now uses frm  -  20-12-2026
// 8. Added rs3 and its forwarding MUX for fused multiply-add  -  20-12-2026
// 9. Multiplication, division and FP arithmetic moved out of the ALU and the
//    FPU into muladd and divsqrt, which run beside MEM and WB  -  21-12-2026
// 10. Separate address adder for the D-cache index  -  21-12-2026
// 11. One-hot operand selects decided in ID, FP operations other than the
//     arithmetic ones take two cycles: EX result is the ALU or the CSR
//     file only  -  21-12-2026
// 12. One result for the later stages: LUI and the link address come from the ALU.
//     Branch and JALR targets share one adder and are compared with the prediction
//     here. FPU moved to MEM, FDIV and FSQRT finish in muladd  -  23-12-2026
//====================================================

module ex_stage(input clk, reset, commit, csrEN, regWE_in, link, input [3:0] aSEL, bSEL, input [2:0] f1SEL, f2SEL, f3SEL, input [4:0] ALUControl, input [5:0] rd_reg_in, rs1_in, input [4:0] fpOp, input [2:0] rm, input [1:0] pcSEL, input [31:0] rd_out1, rd_out2, rd_out3, ImmData, pc, pred_target, wr_data_WB, wr_data_MEM,
input [2:0] exUnit, input ma_grant, div_grant, input [4:0] fpu_flags,
output [31:0] ALUResult, target, output target_ok, output [31:0] rd_out2_out, output regWE_out, output [2:0] rm_out,
output [4:0] dcache_index, output [31:0] mul_result, long_result, output [2:0] ma_valid, output [5:0] ma_rd2, ma_rd3, ma_rd4, div_rd, output div_busy, div_done, div_FP);

wire [31:0] mux_rs1, mux_rs2;
wire [31:0] alu_result, csr_data;
wire [31:0] ma_result, div_result;
wire [4:0] ma_flags;
wire [2:0] frm;

//Units, must match ControlUnit.v
localparam U_MUL = 3'd1, U_FMA = 3'd3, U_DIV = 3'd4, U_FDIV = 3'd5;
wire isLong;
assign isLong = exUnit == U_FMA || exUnit == U_DIV || exUnit == U_FDIV;

assign regWE_out = regWE_in && !isLong; //written later through long_result

//Forwarding rs1/rs2/rs3, the selects are one-hot {EX/MEM, MEM/WB, register}
wire [31:0] fwrd_mux_rs1, fwrd_mux_rs2, fwrd_mux_rs3;

function [31:0] onehot4(input [3:0] s, input [31:0] a, b, c, d);
    onehot4 = ({32{s[3]}} & a) | ({32{s[2]}} & b) | ({32{s[1]}} & c) | ({32{s[0]}} & d);
endfunction

assign fwrd_mux_rs1 = onehot4({1'b0, f1SEL}, 32'b0, wr_data_MEM, wr_data_WB, rd_out1);
assign fwrd_mux_rs2 = onehot4({1'b0, f2SEL}, 32'b0, wr_data_MEM, wr_data_WB, rd_out2);
assign fwrd_mux_rs3 = onehot4({1'b0, f3SEL}, 32'b0, wr_data_MEM, wr_data_WB, rd_out3);
assign rd_out2_out = fwrd_mux_rs2;

//ALU inputs: PC or forwarded rs1, immediate or forwarded rs2, in the same mux. Nothing selected gives 0,
//PC + 4 (link address) uses the 4
assign mux_rs1 = onehot4(aSEL, pc, wr_data_MEM, wr_data_WB, rd_out1);
assign mux_rs2 = onehot4(bSEL, ImmData, wr_data_MEM, wr_data_WB, rd_out2) | {29'b0, link, 2'b0};

//ALU
alu ALU(
    .A(mux_rs1),
    .B(mux_rs2),
    .ALUControl(ALUControl),
    .Result(alu_result)
);

//CSR data travels down the pipeline in the ALUResult slot
assign ALUResult = csrEN ? csr_data : alu_result;

//Target of branches and jumps, PC + ImmData or rs1 + ImmData (JALR)
wire [31:0] base, target_sum;
assign base = (pcSEL == 2'b01) ? fwrd_mux_rs1 : pc;
adder TARGET(
    .a(base),
    .b(ImmData),
    .result(target_sum)
);
assign target = {target_sum[31:1], 1'b0};

//base + ImmData == pred_target without a carry chain: the carry into each bit is
//known from the bit below, if that one is already equal
wire [31:0] t_x, t_c;
assign t_x = base ^ ImmData;
assign t_c = (base & ImmData) | ((base | ImmData) & ~{pred_target[31:1], t_x[0]});
assign target_ok = (t_x[31:1] ^ t_c[30:0]) == pred_target[31:1];

//D-cache index, so that the cache does not wait for the ALU
wire [9:0] dcache_addr;
assign dcache_addr = fwrd_mux_rs1[9:0] + ImmData[9:0];
assign dcache_index = dcache_addr[9:5];

//An instruction enters a unit only when it leaves EX, nothing has to be flushed afterwards
assign rm_out = (rm == 3'b111) ? frm : rm; //DYN

//FP result of divsqrt, finished in muladd
wire [28:0] div_man;
wire signed [10:0] div_exp;
wire [2:0] div_rm;
wire div_sig, div_nan, div_inf, div_nv, div_dz, div_ready;

//Multiplier and fused multiply-add
muladd MULADD(
    .clk(clk),
    .reset(reset),
    .mul_start(commit && exUnit == U_MUL),
    .fma_start(commit && exUnit == U_FMA),
    .isFP(exUnit == U_FMA),
    .ALUControl(ALUControl),
    .fpOp(fpOp),
    .rm(rm_out),
    .A(fwrd_mux_rs1),
    .B(fwrd_mux_rs2),
    .C(fwrd_mux_rs3),
    .rd_in(rd_reg_in),
    .div_valid(div_done && div_FP),
    .div_man(div_man),
    .div_exp(div_exp),
    .div_sig(div_sig),
    .div_nan(div_nan),
    .div_inf(div_inf),
    .div_nv(div_nv),
    .div_dz(div_dz),
    .div_rm(div_rm),
    .div_rd(div_rd),
    .div_ready(div_ready),
    .grant(ma_grant),
    .mul_result(mul_result),
    .valid(ma_valid),
    .rd_M2(ma_rd2),
    .rd_M3(ma_rd3),
    .rd_M4(ma_rd4),
    .Result(ma_result),
    .Flags(ma_flags)
);

//Divider and square root
divsqrt DIVSQRT(
    .clk(clk),
    .reset(reset),
    .start(commit && (exUnit == U_DIV || exUnit == U_FDIV)),
    .isFP(exUnit == U_FDIV),
    .ALUControl(ALUControl),
    .fpOp(fpOp),
    .rm(rm_out),
    .A(fwrd_mux_rs1),
    .B(fwrd_mux_rs2),
    .rd_in(rd_reg_in),
    .grant(div_grant || div_ready),
    .busy(div_busy),
    .done(div_done),
    .FP(div_FP),
    .rd(div_rd),
    .Result(div_result),
    .man(div_man),
    .exp(div_exp),
    .sig(div_sig),
    .nan(div_nan),
    .inf(div_inf),
    .nv(div_nv),
    .dz(div_dz),
    .rmode(div_rm)
);

//Results of the long operations, written to MEM/WB when granted
assign long_result = ma_valid[2] ? ma_result : div_result;

//CSR File (Zicsr), address is in ImmData and funct3 is in the rm field
csrfile CSRFILE(
    .clk(clk),
    .reset(reset),
    .commit(commit),
    .csrEN(csrEN),
    .funct3(rm),
    .addr(ImmData[11:0]),
    .rs1(rs1_in[4:0]),
    .rs1_data(fwrd_mux_rs1),
    .late_flags(fpu_flags | (ma_grant ? ma_flags : 5'b0)), //exception flags arrive after EX
    .rd_data(csr_data),
    .frm(frm)
);

endmodule
