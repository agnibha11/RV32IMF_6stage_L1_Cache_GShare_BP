//====================================================
// Project     : RV32IM 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v1.0
// First Updated: 30-06-2026
//
// Changes:
// - Added stall for cache miss from Memory  -  09-07-2026
// - GSHARE: thread next_pc[31:0] and pht_index[9:0] to MEM  - 12-07-2026
// - F extension: 6-bit register IDs, fpOp and rm  -  21-11-2026
// - Added csrEN for Zicsr  -  20-12-2026
// - Added rs3 for fused multiply-add  -  20-12-2026
// - Added exUnit  -  21-12-2026
// - rs1SEL/rs2SEL replaced by the one-hot operand selects aSEL, bSEL,
//   f1SEL, f2SEL, f3SEL from the Forwarding Unit  -  21-12-2026
// - pht_index carries the PHT counter too: {counter, index}  -  21-12-2026
// - PC+4 and regSEL removed, data is no longer reset or flushed  -  23-12-2026
//====================================================

module id_ex(
    input clk, reset, flush, stall,
    input dmemWE_in,
    input dmemRE_in,
    input regWE_in,
    input csrEN_in,
    input [2:0] exUnit_in,
    input [1:0] pcSEL_in,
    input pred_taken_in,
    input [3:0] aSEL_in,
    input [3:0] bSEL_in,
    input [2:0] f1SEL_in,
    input [2:0] f2SEL_in,
    input [2:0] f3SEL_in,
    input link_in,
    input [4:0] ALUControl_in,
    input [4:0] fpOp_in,
    input [2:0] rm_in,
    input [2:0] dmemMode_in,
    input [5:0] rd_reg_in,
    input [5:0] rs1_in,
    input [31:0] rd_out1_in,
    input [31:0] rd_out2_in,
    input [31:0] rd_out3_in,
    input [31:0] ImmData_in,
    input [31:0] pc_in,
    input [31:0] pred_target_in,
    input [11:0] pht_index_in,
    output reg dmemWE_out,
    output reg dmemRE_out,
    output reg regWE_out,
    output reg csrEN_out,
    output reg [2:0] exUnit_out,
    output reg [1:0] pcSEL_out,
    output reg pred_taken_out,
    output reg [3:0] aSEL_out,
    output reg [3:0] bSEL_out,
    output reg [2:0] f1SEL_out,
    output reg [2:0] f2SEL_out,
    output reg [2:0] f3SEL_out,
    output reg link_out,
    output reg [4:0] ALUControl_out,
    output reg [4:0] fpOp_out,
    output reg [2:0] rm_out,
    output reg [2:0] dmemMode_out,
    output reg [5:0] rd_reg_out,
    output reg [5:0] rs1_out,
    output reg [31:0] rd_out1_out,
    output reg [31:0] rd_out2_out,
    output reg [31:0] rd_out3_out,
    output reg [31:0] ImmData_out,
    output reg [31:0] pc_out,
    output reg [31:0] pred_target_out,
    output reg [11:0] pht_index_out
);

//Only the signals that change the state of the processor are reset and flushed
always @(posedge clk or posedge reset) begin
    if(reset) begin
        dmemWE_out <= 0;
        dmemRE_out <= 0;
        regWE_out <= 0;
        csrEN_out <= 0;
        exUnit_out <= 0;
        pcSEL_out <= 0;
        pred_taken_out <= 0;
    end
    else if(flush) begin
        dmemWE_out <= 0;
        dmemRE_out <= 0;
        regWE_out <= 0;
        csrEN_out <= 0;
        exUnit_out <= 0;
        pcSEL_out <= 0;
        pred_taken_out <= 0;
    end
    else if(!stall) begin
        dmemWE_out <= dmemWE_in;
        dmemRE_out <= dmemRE_in;
        regWE_out <= regWE_in;
        csrEN_out <= csrEN_in;
        exUnit_out <= exUnit_in;
        pcSEL_out <= pcSEL_in;
        pred_taken_out <= pred_taken_in;
    end
end

always @(posedge clk) begin
    if(!stall) begin
        aSEL_out <= aSEL_in;
        bSEL_out <= bSEL_in;
        f1SEL_out <= f1SEL_in;
        f2SEL_out <= f2SEL_in;
        f3SEL_out <= f3SEL_in;
        link_out <= link_in;
        ALUControl_out <= ALUControl_in;
        fpOp_out <= fpOp_in;
        rm_out <= rm_in;
        dmemMode_out <= dmemMode_in;
        rd_reg_out <= rd_reg_in;
        rs1_out <= rs1_in;
        rd_out1_out <= rd_out1_in;
        rd_out2_out <= rd_out2_in;
        rd_out3_out <= rd_out3_in;
        ImmData_out <= ImmData_in;
        pc_out <= pc_in;
        pred_target_out <= pred_target_in;
        pht_index_out <= pht_index_in;
    end
end

endmodule
