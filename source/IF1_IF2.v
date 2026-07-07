//====================================================
// Project     : RV32IM 5 Stage Pipelined Processor
// Author      : Agnibha Sarkar
//
// Revision    : v1.0
// First Updated: 07-07-2026
//====================================================

module if1_if2(input clk, reset, input [31:0] pc_in, PC_4_in, output reg [31:0] pc_out, PC_4_out);

// Pass the PC(s)
always @(posedge clk or posedge reset) begin
    if(reset) begin
        pc_out <= 0;
        PC_4_out <= 0;
    end
    else begin
        pc_out <= pc_in;
        PC_4_out <= PC_4_in;
    end
end

endmodule