//====================================================
// Project     : RV32IM 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v1.0
// First Updated: 30-06-2026
//
// - Added stall for cache miss from Memory  -  09-07-2026
// - GSHARE: thread next_pc[31:0] and pht_index[9:0] to MEM  - 12-07-2026
// - Added exUnit  -  21-12-2026
// - pht_index carries the PHT counter too: {counter, index}  -  21-12-2026
//
// Changes:
// - ImmData, PC+4 and the predicted PC removed: the ALU result is the only result, the
//   prediction is checked in EX. Data is no longer reset or flushed  -  23-12-2026
//====================================================

module ex_mem(
    input clk, reset, flush, stall,
    input dmemWE_in,
    input dmemRE_in,
    input regWE_in,
    input [2:0] exUnit_in,
    input [1:0] pcSEL_in,
    input pred_taken_in,
    input [31:0] ALUResult_in,
    input [31:0] target_in,
    input target_ok_in,
    input [31:0] rd_out2_in,
    input [31:0] pc_in,
    input [4:0] fpOp_in,
    input [2:0] rm_in,
    input [2:0] dmemMode_in,
    input [5:0] rd_reg_in,
    input [11:0] pht_index_in,
    output reg dmemWE_out,
    output reg dmemRE_out,
    output reg regWE_out,
    output reg [2:0] exUnit_out,
    output reg [1:0] pcSEL_out,
    output reg pred_taken_out,
    output reg [31:0] ALUResult_out,
    output reg [31:0] target_out,
    output reg target_ok_out,
    output reg [31:0] rd_out2_out,
    output reg [31:0] pc_out,
    output reg [4:0] fpOp_out,
    output reg [2:0] rm_out,
    output reg [2:0] dmemMode_out,
    output reg [5:0] rd_reg_out,
    output reg [11:0] pht_index_out
);

//Only the signals that change the state of the processor are reset and flushed
always @(posedge clk or posedge reset) begin
    if(reset) begin
        dmemWE_out <= 0;
        dmemRE_out <= 0;
        regWE_out <= 0;
        exUnit_out <= 0;
        pcSEL_out <= 0;
        pred_taken_out <= 0;
    end
    else if(flush) begin
        dmemWE_out <= 0;
        dmemRE_out <= 0;
        regWE_out <= 0;
        exUnit_out <= 0;
        pcSEL_out <= 0;
        pred_taken_out <= 0;
    end
    else if(!stall) begin
        dmemWE_out <= dmemWE_in;
        dmemRE_out <= dmemRE_in;
        regWE_out <= regWE_in;
        exUnit_out <= exUnit_in;
        pcSEL_out <= pcSEL_in;
        pred_taken_out <= pred_taken_in;
    end
end

always @(posedge clk) begin
    if(!stall) begin
        ALUResult_out <= ALUResult_in;
        target_out <= target_in;
        target_ok_out <= target_ok_in;
        rd_out2_out <= rd_out2_in;
        pc_out <= pc_in;
        fpOp_out <= fpOp_in;
        rm_out <= rm_in;
        dmemMode_out <= dmemMode_in;
        rd_reg_out <= rd_reg_in;
        pht_index_out <= pht_index_in;
    end
end

endmodule
