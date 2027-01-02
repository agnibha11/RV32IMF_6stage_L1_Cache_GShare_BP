//====================================================
// Project     : RV32IM 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v1.0
// First Updated: 20-06-2026
//
// Changes:
// - Added not_equal    18-06-2026
// - Added M extension, extended ALUControl to 5 bits    20-06-2026
// - Multiplication and division moved to muladd and divsqrt    21-12-2026
// - One adder shared by ADD, SUB, JALR and the comparisons    21-12-2026
// - Removed JALR, its target has its own adder in EX    23-12-2026
//====================================================


module alu(input[31:0] A, B, input[4:0] ALUControl, output reg [31:0] Result, output Z);

//Zero Flag 
assign Z = ~(|Result);

//constants
localparam ADD = 5'b00000;
localparam SUB = 5'b00001;
localparam AND = 5'b00010;
localparam OR = 5'b00011;
localparam XOR = 5'b00100;
localparam SLL = 5'b00101; //Shift Left Logical
localparam SRL = 5'b00110; //Shift Right Logical (Fill MSBs with 0s)
localparam SRA = 5'b00111; //Shift Right Arithmatic (Fill MSBs with sign bit)
localparam equal = 5'b01000;
localparam SLT = 5'b01001; // Set Less than
localparam SLTU = 5'b01010; //Set Less than unsigned
localparam greater_equal = 5'b01011; //Greater Than or Equal
localparam greater_equal_sign = 5'b01100; //Greater Than or Equal Signed
localparam not_equal = 5'b01110; //Not equal for branch instructions

//One adder for ADD, SUB and the comparisons: A - B = A + ~B + 1, written as two operands
//so that no third carry input is needed. Equality uses its own XOR tree
wire sub;
wire [31:0] Bx, sum;
wire [33:0] sum_c;
wire cout, eq, ltu, lt;
assign sub = ALUControl != ADD;
assign Bx = B ^ {32{sub}};
assign sum_c = {1'b0, A, 1'b1} + {1'b0, Bx, sub};
assign sum = sum_c[32:1];
assign cout = sum_c[33];
assign eq = ~|(A ^ B);
assign ltu = ~cout;                            //borrow of A - B
assign lt = (A[31] ^ B[31]) ? A[31] : sum[31];

always @(*) begin
   case(ALUControl)
      ADD, SUB: Result = sum;
      AND: Result = A & B;
      OR: Result = A | B;
      XOR: Result = A ^ B;
      SLL: Result = A << B[4:0];
      SRL: Result = A >> B[4:0];
      SRA: Result = $signed(A) >>> B[4:0];
      equal: Result = {31'b0, eq};
      SLTU: Result = {31'b0, ltu};
      SLT: Result = {31'b0, lt};
      greater_equal: Result = {31'b0, ~ltu};
      greater_equal_sign: Result = {31'b0, ~lt};
      not_equal: Result = {31'b0, ~eq};
      default: Result = 32'hXXXXXXXX; //ALU can't retain a value, purely combinational
   endcase
end
endmodule
