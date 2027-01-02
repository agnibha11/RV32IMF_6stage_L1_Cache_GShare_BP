//====================================================
// Project     : RV32IMF 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v1.0
// First Updated: 20-12-2026
//
// Description
// - Zicsr access to fflags (0x001), frm (0x002) and fcsr (0x003).
// - Sits in EX. State changes only when the instruction leaves EX (commit),
//   so stalled and wrong-path instructions have no effect.
//
// Changes:
// - Added late_flags for the multi-cycle operations. hazardunit holds a CSR
//   instruction in ID until they are all in  -  21-12-2026
//====================================================

module csrfile(input clk, reset, commit, csrEN, input [2:0] funct3, input [11:0] addr, input [4:0] rs1, input [31:0] rs1_data, input [4:0] late_flags, output reg [31:0] rd_data, output reg [2:0] frm);

reg [4:0] fflags; //{NV, DZ, OF, UF, NX}

//CSR Addresses
localparam FFLAGS = 12'h001;
localparam FRM = 12'h002;
localparam FCSR = 12'h003;

//Read is Asynchronous (old value goes to rd)
always @(*) begin
    case(addr)
        FFLAGS: rd_data = {27'b0, fflags};
        FRM: rd_data = {29'b0, frm};
        FCSR: rd_data = {24'b0, frm, fflags};
        default: rd_data = 32'b0;
    endcase
end

//funct3[2] selects the 5-bit immediate, which is in the rs1 field
wire [31:0] src, wr_data;
assign src = funct3[2] ? {27'b0, rs1} : rs1_data;

assign wr_data = (funct3[1:0] == 2'b10) ? (rd_data | src) :  //CSRRS / CSRRSI
                 (funct3[1:0] == 2'b11) ? (rd_data & ~src) : //CSRRC / CSRRCI
                 src;                                        //CSRRW / CSRRWI

//CSRRS/CSRRC with rs1 = x0 (or imm = 0) only read
wire wr_en;
assign wr_en = csrEN && commit && (funct3[1:0] == 2'b01 || rs1 != 5'b0);

//Write is synchronous
always @(posedge clk or posedge reset) begin
    if(reset) begin
        fflags <= 5'b0;
        frm <= 3'b0;
    end
    else if(wr_en) begin
        case(addr)
            FFLAGS: fflags <= wr_data[4:0];
            FRM: frm <= wr_data[2:0];
            FCSR: {frm, fflags} <= wr_data[7:0];
            default: ;
        endcase
    end
    else
        fflags <= fflags | late_flags; //flags are sticky
end

endmodule
