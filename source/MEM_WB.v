//====================================================
// Project     : RV32IM 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v1.0
// First Updated: 30-06-2026
//
// Changes:
// - Added stall for cache miss from Memory, so that the instruction waiting
//   in EX does not lose the data forwarded from WB  -  20-12-2026
// - A result of muladd or divsqrt takes the place of an instruction that
//   writes no register (long_en)  -  21-12-2026
// - Holds the one value to write, selected in MEM, so WB needs no MUX  -  23-12-2026
//====================================================

module mem_wb(
    input clk, reset, stall,
    input regWE_in,
    input [5:0] rd_reg_in,
    input [31:0] wr_data_in,
    input long_en, //never together with stall or regWE_in
    input [5:0] long_rd,
    input [31:0] long_result,
    output reg regWE_out,
    output reg [5:0] rd_reg_out,
    output reg [31:0] wr_data_out
);

always @(posedge clk or posedge reset) begin
    if(reset) regWE_out <= 1'b0;
    else if(!stall) regWE_out <= regWE_in || long_en;
end

always @(posedge clk) begin
    if(!stall) begin
        rd_reg_out <= long_en ? long_rd : rd_reg_in;
        wr_data_out <= long_en ? long_result : wr_data_in;
    end
end

endmodule
