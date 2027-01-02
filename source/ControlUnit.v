//====================================================
// Project     : RV32IM 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v1.0
// First Updated: 20-06-2026
//
// Changes:
// - Added M extension, extended ALUControl to 5 bits  -  20-06-2026
// - Added input to detect Hazard an insert Bubble -  29-06-2026
// - Added F extension decode: FLW, FSW, OP-FP (fpOp), register-file
//   select bits rdFP / rs1FP / rs2FP  -  21-11-2026
// - Added Zicsr decode (csrEN) for fflags, frm and fcsr  -  20-12-2026
// - Added fused multiply-add decode, rs3FP  -  20-12-2026
// - Added exUnit for the multi-cycle units, and rs1USE, rs2USE, rdUSE so that
//   unused register fields do not stall  -  21-12-2026
// - All FPU operations (not only conversions) are in the two-cycle class U_FPU
//   -  21-12-2026
// - LUI and the link address are calculated in the ALU, FCVT.S.W[U] in muladd  -  23-12-2026
//====================================================


module controlunit(input [31:0] Instr, input bubble, output reg [4:0] ALUControl, output reg [2:0] dmemMode, output reg [1:0] regSEL, pcSEL, output reg dmemWE, dmemRE, regWE, rs1SEL, rs2SEL, halt,
                   output reg [4:0] fpOp, output reg rdFP, rs1FP, rs2FP, rs3FP, csrEN,
                   output reg [2:0] exUnit, output reg rs1USE, rs2USE, rdUSE);

//ALU Definitions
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
localparam MUL = 5'b01111; //lower 32 bit returned (signed)
localparam MULH = 5'b10000; //upper 32 bit returned (signed)
localparam MULHSU = 5'b10001; //upper 32 bit returned (signed * unsigned)
localparam MULHU = 5'b10010; //upper 32 bit returned (unsigned)
localparam DIV = 5'b10011; //Signed division
localparam DIVU = 5'b10100; //Unsigned division 
localparam REM = 5'b10101; //Signed remainder
localparam REMU = 5'b10110; //Unsigned remainder

//FPU operation encodings (must match FPU.v)
localparam FP_NONE = 5'd0,  FP_ADD = 5'd1,  FP_SUB = 5'd2,  FP_MUL = 5'd3,  FP_DIV = 5'd4,
           FP_SQRT = 5'd5,  FP_SGNJ = 5'd6, FP_SGNJN = 5'd7, FP_SGNJX = 5'd8, FP_MIN = 5'd9,
           FP_MAX = 5'd10,  FP_EQ = 5'd11,  FP_LT = 5'd12,  FP_LE = 5'd13,  FP_CLASS = 5'd14,
           FP_CVT_W = 5'd15, FP_CVT_WU = 5'd16, FP_CVT_SW = 5'd17, FP_CVT_SWU = 5'd18,
           FP_MV_XW = 5'd19, FP_MV_WX = 5'd20, FP_MADD = 5'd21, FP_MSUB = 5'd22, FP_NMSUB = 5'd23,
           FP_NMADD = 5'd24;

//Unit that executes the instruction (must match HazardUnit.v and EX_Stage.v)
localparam U_SINGLE = 3'd0; //ALU and single-cycle FP operations, loads and stores
localparam U_MUL = 3'd1;    //result at the end of MEM
localparam U_FPU = 3'd2;    //FPU, result at the end of MEM
localparam U_FMA = 3'd3;    //pipelined, 4 cycles
localparam U_DIV = 3'd4;    //iterative, integer
localparam U_FDIV = 3'd5;   //iterative, FP (also square root)
localparam U_CSR = 3'd6;    //fcsr access, waits for the exception flags

//extract funct3 funct7 opcode
wire [6:0] funct7, opcode;
wire [2:0] funct3;

assign funct7 = Instr[31:25];
assign opcode = Instr[6:0];
assign funct3 = Instr[14:12];

//Initialize all control signals to 0 at the begining
initial begin
    dmemMode    = 3'b000;
    dmemWE      = 1'b0;
    dmemRE      = 1'b0;
    regWE       = 1'b0;
    rs1SEL      = 1'b0;
    rs2SEL      = 1'b0;
    regSEL      = 2'b00; //00-dmemData, 01-ALUResult, 10-0+ImmData (ALU), 11-PC+4 (ALU)
    pcSEL       = 2'b00; //00-PC+4, 01-rs1+ImmData, 10-PC+ImmData, 11-Branch
    ALUControl  = 5'b00000;
    halt        = 1'b0; //halt is active high instruction
    fpOp        = FP_NONE;
    rdFP        = 1'b0;
    rs1FP       = 1'b0;
    rs2FP       = 1'b0;
    rs3FP       = 1'b0;
    csrEN       = 1'b0;
    exUnit      = U_SINGLE;
    rs1USE      = 1'b0;
    rs2USE      = 1'b0;
    rdUSE       = 1'b0;
end

//Register file select bits (F extension), decoded from the instruction only.
//They form the upper bit of the 6-bit register IDs used by the Hazard and
//Forwarding units, so they must NOT depend on bubble (combinational loop).
always @(*) begin
    rdFP  = 1'b0; //rd  is in the FP register file
    rs1FP = 1'b0; //rs1 is read from the FP register file
    rs2FP = 1'b0; //rs2 is read from the FP register file
    rs3FP = 1'b0; //rs3 is used (always from the FP register file)
    case(opcode)
        7'b0000111: rdFP = 1'b1;                     //FLW
        7'b0100111: rs2FP = 1'b1;                    //FSW
        7'b1010011: begin                            //OP-FP
            rdFP  = !(funct7 == 7'b1010000 || funct7 == 7'b1100000 || funct7 == 7'b1110000); //compare, FCVT.W[U].S, FMV.X.W/FCLASS -> x rd
            rs1FP = !(funct7 == 7'b1101000 || funct7 == 7'b1111000);                         //FCVT.S.W[U], FMV.W.X <- x rs1
            rs2FP = 1'b1;
        end
        7'b1000011, 7'b1000111, 7'b1001011, 7'b1001111: begin //FMADD, FMSUB, FNMSUB, FNMADD
            rdFP  = 1'b1;
            rs1FP = 1'b1;
            rs2FP = 1'b1;
            rs3FP = 1'b1;
        end
        default: ;
    endcase
end

//Execution unit and used register fields, also decoded from the instruction only (the Hazard Unit needs them)
always @(*) begin
    exUnit = U_SINGLE;
    rs1USE = 1'b1;
    rs2USE = 1'b0;
    rdUSE  = 1'b1;
    case(opcode)
        7'b0110111, 7'b0010111, 7'b1101111: rs1USE = 1'b0;  //LUI, AUIPC, JAL
        7'b0100011, 7'b0100111, 7'b1100011: begin           //stores, branches
            rs2USE = 1'b1;
            rdUSE  = 1'b0;
        end
        7'b0110011: begin                                   //R Type
            rs2USE = 1'b1;
            if(funct7 == 7'b0000001) exUnit = funct3[2] ? U_DIV : U_MUL;
        end
        7'b1000011, 7'b1000111, 7'b1001011, 7'b1001111: begin //FMADD, FMSUB, FNMSUB, FNMADD
            rs2USE = 1'b1;
            if(Instr[26:25] == 2'b00) exUnit = U_FMA;
        end
        7'b1010011: begin                                   //OP-FP
            case(funct7)
                7'b0000000, 7'b0000100, 7'b0001000: begin exUnit = U_FMA; rs2USE = 1'b1; end
                7'b0001100: begin exUnit = U_FDIV; rs2USE = 1'b1; end
                7'b0101100: if(Instr[24:20] == 5'd0) exUnit = U_FDIV;
                7'b1100000: if(Instr[24:21] == 4'd0) exUnit = U_FPU;  //FCVT.W[U].S
                7'b1101000: if(Instr[24:21] == 4'd0) exUnit = U_FMA;  //FCVT.S.W[U]
                7'b1110000: if(Instr[24:20] == 5'd0 && funct3[2:1] == 2'b00) exUnit = U_FPU; //FMV.X.W, FCLASS
                7'b1111000: if(Instr[24:20] == 5'd0 && funct3 == 3'h0) exUnit = U_FPU;      //FMV.W.X
                7'b0010000: begin rs2USE = 1'b1; if(funct3 <= 3'h2) exUnit = U_FPU; end      //FSGNJ[N/X]
                7'b0010100: begin rs2USE = 1'b1; if(funct3 <= 3'h1) exUnit = U_FPU; end      //FMIN, FMAX
                7'b1010000: begin rs2USE = 1'b1; if(funct3 <= 3'h2) exUnit = U_FPU; end      //FEQ, FLT, FLE
                default: ;
            endcase
        end
        7'b1110011: begin                                   //Zicsr, the immediate forms have no rs1
            rs1USE = !funct3[2];
            if(funct3[1:0] != 2'b00) exUnit = U_CSR;
        end
        7'b0010011, 7'b0000011, 7'b1100111, 7'b0000111: ;   //I Type, loads, JALR
        default: begin
            rs1USE = 1'b0;
            rdUSE  = 1'b0;
        end
    endcase
end

always @(*) begin
    //F extension default: no FPU operation (overridden below by OP-FP)
    fpOp  = FP_NONE;
    csrEN = 1'b0;

    if(bubble) begin
        dmemMode    = 3'b000;
        dmemWE      = 1'b0;
        dmemRE      = 1'b0;
        regWE       = 1'b0;
        rs1SEL      = 1'b0;
        rs2SEL      = 1'b0;
        regSEL      = 2'b00; //00-dmemData, 01-ALUResult, 10-0+ImmData (ALU), 11-PC+4 (ALU)
        pcSEL       = 2'b00; //00-PC+4, 01-rs1+ImmData, 10-PC+ImmData, 11-Branch
        ALUControl  = 5'b0000;
        halt        = 1'b0; //halt is active high instruction
    end
    else begin
        case(opcode)
            // LUI
            7'b0110111: begin 
                dmemMode    = 3'b000; //Does not matter, memory not accessed
                dmemWE      = 1'b0; //Write disabled
                dmemRE      = 1'b0; //Read disabled
                regWE       = 1'b1; //Write enabled for REG File  
                rs1SEL      = 1'b0; //A i/p of ALU set to 0 by regSEL
                rs2SEL      = 1'b1; //B i/p of ALU set to ImmData
                regSEL      = 2'b10; //0 + ImmData
                pcSEL       = 2'b00; //set to normal PC+4 counter
                ALUControl  = ADD; //0 + ImmData
                halt        = 1'b0; //halt is active high instruction
            end

            //AUIPC (ALU used as PC+ImmData is not the next PC value)
            7'b0010111: begin
                dmemMode    = 3'b000; //Does not matter, memory not accessed
                dmemWE      = 1'b0; //Write disabled
                dmemRE      = 1'b0; //Read disabled
                regWE       = 1'b1; //Write enabled for REG File  
                rs1SEL      = 1'b1; //A i/p of ALU set to PC
                rs2SEL      = 1'b1; //B i/p of ALU set to ImmData
                regSEL      = 2'b01; //Write Back MUX set to ALUResult
                pcSEL       = 2'b00; //set to normal PC+4 counter
                ALUControl  = ADD; //ADD Operation
                halt        = 1'b0; //halt is active high instruction
            end

            //JAL (PC+ImmData is the next PC value, the ALU calculates PC+4)
            7'b1101111: begin
                dmemMode    = 3'b000; //Does not matter, memory not accessed
                dmemWE      = 1'b0; //Write disabled
                dmemRE      = 1'b0; //Read disabled
                regWE       = 1'b1; //Write enabled for REG File  
                rs1SEL      = 1'b1; //A i/p of ALU set to PC
                rs2SEL      = 1'b0; //B i/p of ALU set to 4 by regSEL
                regSEL      = 2'b11; //PC + 4
                pcSEL       = 2'b10; //set to PC+ImmData
                ALUControl  = ADD; //PC + 4
                halt        = 1'b0; //halt is active high instruction
            end

            //JALR (rs1+ImmData is the next PC value, the ALU calculates PC+4)
            7'b1100111: begin
                dmemMode    = 3'b000; //Does not matter, memory not accessed
                dmemWE      = 1'b0; //Write disabled
                dmemRE      = 1'b0; //Read disabled
                regWE       = 1'b1; //Write enabled for REG File  
                rs1SEL      = 1'b1; //A i/p of ALU set to PC
                rs2SEL      = 1'b0; //B i/p of ALU set to 4 by regSEL
                regSEL      = 2'b11; //PC + 4
                pcSEL       = 2'b01; //set to rs1+ImmData
                ALUControl  = ADD; //PC + 4
                halt        = 1'b0; //halt is active high instruction
            end

            //R Type
            7'b0110011: begin
                dmemMode    = 3'b000; //Does not matter, memory not accessed
                dmemWE      = 1'b0; //Write disabled
                dmemRE      = 1'b0; //Read disabled
                regWE       = 1'b1; //Write enabled for REG File  
                rs1SEL      = 1'b0; //A i/p set to rs1
                rs2SEL      = 1'b0; //B i/p set to rs2
                regSEL      = 2'b01; //Write Back MUX set to ALUResult
                pcSEL       = 2'b00; //set to normal PC+4 counter
                halt        = 1'b0; //halt is active high instruction

                case(funct3)
                    3'h0: ALUControl = (funct7 == 7'b0) ? ADD : (funct7 == 7'h20) ? SUB : (funct7 == 7'h01) ? MUL : 5'b11111;
                    3'h4: ALUControl = (funct7 == 7'b0) ? XOR : (funct7 == 7'h01) ? DIV : 5'b11111;
                    3'h6: ALUControl = (funct7 == 7'b0) ? OR : (funct7 == 7'h01) ? REM : 5'b11111;
                    3'h7: ALUControl = (funct7 == 7'b0) ? AND : (funct7 == 7'h01) ? REMU : 5'b11111;
                    3'h1: ALUControl = (funct7 == 7'b0) ? SLL : (funct7 == 7'h01) ? MULH : 5'b11111;
                    3'h5: ALUControl = (funct7 == 7'b0) ? SRL : (funct7 == 7'h20) ? SRA : (funct7 == 7'h01) ? DIVU : 5'b11111;
                    3'h2: ALUControl = (funct7 == 7'b0) ? SLT : (funct7 == 7'h01) ? MULHSU : 5'b11111;
                    3'h3: ALUControl = (funct7 == 7'b0) ? SLTU : (funct7 == 7'h01) ? MULHU : 5'b11111;
                    default: ALUControl = 5'b11111; //This sets the ALU o/p to XX..XXX
            endcase
            end

            // I Type ALU RegtoReg operations
            7'b0010011: begin
                dmemMode    = 3'b000; //Does not matter, memory not accessed
                dmemWE      = 1'b0; //Write disabled
                dmemRE      = 1'b0; //Read disabled
                regWE       = 1'b1; //Write enabled for REG File  
                rs1SEL      = 1'b0; //A i/p set to rs1
                rs2SEL      = 1'b1; //B i/p set to ImmData
                regSEL      = 2'b01; //Write Back MUX set to ALUResult
                pcSEL       = 2'b00; //set to normal PC+4 counter
                halt        = 1'b0; //halt is active high instruction

                case(funct3)
                    3'h0: ALUControl = ADD;
                    3'h4: ALUControl = XOR;
                    3'h6: ALUControl = OR;
                    3'h7: ALUControl = AND;
                    3'h1: ALUControl = (funct7 == 7'h0) ? SLL : 5'b11111;
                    3'h5: ALUControl = (funct7 == 7'h0) ? SRL : (funct7 == 7'h20) ? SRA : 5'b11111;
                    3'h2: ALUControl = SLT;
                    3'h3: ALUControl = SLTU;
                    default: ALUControl = 5'b11111;          
                endcase
            end

            //I Type Memory operations
            7'b0000011: begin
                dmemWE      = 1'b0; //Write disabled
                dmemRE      = 1'b1; //Read enabled
                regWE       = 1'b1; //Write enabled for REG File  
                rs1SEL      = 1'b0; //A i/p set to rs1
                rs2SEL      = 1'b1; //B i/p set to ImmData
                regSEL      = 2'b00; //Write Back MUX set to dmem output
                pcSEL       = 2'b00; //set to normal PC+4 counter
                ALUControl  = ADD; //ALL Operations need Addition only
                halt        = 1'b0; //halt is active high instruction

                case(funct3)
                    3'h0: dmemMode = 3'b100; //LB (sign extend)
                    3'h1: dmemMode = 3'b010; //LH (sign extend)
                    3'h2: dmemMode = 3'b000; //LW
                    3'h4: dmemMode = 3'b011; //LBU (zero extend)
                    3'h5: dmemMode = 3'b001; //LHU (zero extend)
                    default: dmemMode = 3'b111; //Default to 4 byte read
            endcase
            end

            //S Type
            7'b0100011: begin
                dmemWE      = 1'b1; //Write enabled
                dmemRE      = 1'b0; //Read disabled
                regWE       = 1'b0; //Write disabled for REG File  
                rs1SEL      = 1'b0; //A i/p set to rs1
                rs2SEL      = 1'b1; //B i/p set to ImmData
                regSEL      = 2'b00; //Write Back MUX does not matter
                pcSEL       = 2'b00; //set to normal PC+4 counter
                ALUControl  = ADD; // All instruction add rs1 + ImmData
                halt        = 1'b0; //halt is active high instruction

                case(funct3)
                    3'h0: dmemMode = 3'b011; //SB
                    3'h1: dmemMode = 3'b001; //SH
                    3'h2: dmemMode = 3'b000; //SW
                    default: dmemMode = 3'b111; //SW
                endcase
            end

            //B Type
            7'b1100011: begin
                dmemMode    = 3'b000; //does not matter
                dmemWE      = 1'b0; //Write disabled
                dmemRE      = 1'b0; //Read disabled
                regWE       = 1'b0; //Write disabled for REG File  
                rs1SEL      = 1'b0; //A i/p set to rs1
                rs2SEL      = 1'b0; //B i/p set to rs2
                regSEL      = 2'b00; //Write Back MUX does not matter
                pcSEL       = 2'b11; //set to Branch Instruction Path (logic for branch taken or not is decided outside Control Unit, in datapath)
                halt        = 1'b0; //halt is active high instruction

                case(funct3)
                    3'h0: ALUControl = equal; //BEQ
                    3'h1: ALUControl = not_equal; //BNE
                    3'h4: ALUControl = SLT; //BLT
                    3'h5: ALUControl = greater_equal_sign; //BGE
                    3'h6: ALUControl = SLTU; //BLTU
                    3'h7: ALUControl = greater_equal; //BGEU
                    default: ALUControl = 5'b11111;
            endcase
            end
            //FLW (I Type, rd in FP register file)
            7'b0000111: begin
                dmemMode    = 3'b000; //word access
                dmemWE      = 1'b0; //Write disabled
                dmemRE      = 1'b1; //Read enabled
                regWE       = 1'b1; //Write enabled for (FP) REG File
                rs1SEL      = 1'b0; //A i/p set to rs1
                rs2SEL      = 1'b1; //B i/p set to ImmData
                regSEL      = 2'b00; //Write Back MUX set to dmem output
                pcSEL       = 2'b00; //set to normal PC+4 counter
                ALUControl  = ADD; //address = rs1 + ImmData
                halt        = 1'b0;
                if(funct3 != 3'h2) begin //only the W (single precision) width exists in RV32F
                    regWE = 1'b0; dmemRE = 1'b0; ALUControl = 5'b11111;
                end
            end

            //FSW (S Type, store data from FP register file)
            7'b0100111: begin
                dmemMode    = 3'b000; //SW
                dmemWE      = 1'b1; //Write enabled
                dmemRE      = 1'b0; //Read disabled
                regWE       = 1'b0; //Write disabled for REG File
                rs1SEL      = 1'b0; //A i/p set to rs1
                rs2SEL      = 1'b1; //B i/p set to ImmData
                regSEL      = 2'b00; //does not matter
                pcSEL       = 2'b00; //set to normal PC+4 counter
                ALUControl  = ADD; //address = rs1 + ImmData
                halt        = 1'b0;
                if(funct3 != 3'h2) begin
                    dmemWE = 1'b0; ALUControl = 5'b11111;
                end
            end

            //OP-FP (R Type floating point, executed by the FPU in EX)
            7'b1010011: begin
                dmemMode    = 3'b000; //Does not matter, memory not accessed
                dmemWE      = 1'b0; //Write disabled
                dmemRE      = 1'b0; //Read disabled
                regWE       = 1'b1; //Write enabled (FP or integer REG File, see rdFP)
                rs1SEL      = 1'b0; //FPU takes the forwarded rs1/rs2 directly
                rs2SEL      = 1'b0;
                regSEL      = 2'b01; //Write Back MUX set to ALUResult (the FPU result is merged in MEM)
                pcSEL       = 2'b00; //set to normal PC+4 counter
                ALUControl  = ADD; //ALU result unused
                halt        = 1'b0;

                case(funct7)
                    7'b0000000: fpOp = FP_ADD;
                    7'b0000100: fpOp = FP_SUB;
                    7'b0001000: fpOp = FP_MUL;
                    7'b0001100: fpOp = FP_DIV;
                    7'b0101100: fpOp = (Instr[24:20] == 5'd0) ? FP_SQRT : FP_NONE;
                    7'b0010000: fpOp = (funct3 == 3'h0) ? FP_SGNJ : (funct3 == 3'h1) ? FP_SGNJN : (funct3 == 3'h2) ? FP_SGNJX : FP_NONE;
                    7'b0010100: fpOp = (funct3 == 3'h0) ? FP_MIN : (funct3 == 3'h1) ? FP_MAX : FP_NONE;
                    7'b1010000: begin //FEQ / FLT / FLE -> integer rd
                        fpOp = (funct3 == 3'h2) ? FP_EQ : (funct3 == 3'h1) ? FP_LT : (funct3 == 3'h0) ? FP_LE : FP_NONE;
                    end
                    7'b1100000: begin //FCVT.W.S / FCVT.WU.S -> integer rd
                        fpOp = (Instr[24:20] == 5'd0) ? FP_CVT_W : (Instr[24:20] == 5'd1) ? FP_CVT_WU : FP_NONE;
                    end
                    7'b1110000: begin //FMV.X.W / FCLASS.S -> integer rd
                        fpOp = (Instr[24:20] != 5'd0) ? FP_NONE : (funct3 == 3'h0) ? FP_MV_XW : (funct3 == 3'h1) ? FP_CLASS : FP_NONE;
                    end
                    7'b1101000: begin //FCVT.S.W / FCVT.S.WU <- integer rs1
                        fpOp = (Instr[24:20] == 5'd0) ? FP_CVT_SW : (Instr[24:20] == 5'd1) ? FP_CVT_SWU : FP_NONE;
                    end
                    7'b1111000: begin //FMV.W.X <- integer rs1
                        fpOp = (Instr[24:20] == 5'd0 && funct3 == 3'h0) ? FP_MV_WX : FP_NONE;
                    end
                    default: fpOp = FP_NONE;
                endcase

                //unsupported / reserved encodings behave as a NOP
                if(fpOp == FP_NONE) begin
                    regWE = 1'b0; ALUControl = 5'b11111;
                end
            end

            //FMADD / FMSUB / FNMSUB / FNMADD (R4 Type, executed by the FPU in EX)
            7'b1000011, 7'b1000111, 7'b1001011, 7'b1001111: begin
                dmemMode    = 3'b000; //Does not matter, memory not accessed
                dmemWE      = 1'b0; //Write disabled
                dmemRE      = 1'b0; //Read disabled
                regWE       = 1'b1; //Write enabled for FP REG File
                rs1SEL      = 1'b0; //FPU takes the forwarded rs1/rs2/rs3 directly
                rs2SEL      = 1'b0;
                regSEL      = 2'b01; //Write Back MUX set to ALUResult
                pcSEL       = 2'b00; //set to normal PC+4 counter
                ALUControl  = ADD; //ALU result unused
                halt        = 1'b0;

                case(opcode[3:2])
                    2'b00: fpOp = FP_MADD;
                    2'b01: fpOp = FP_MSUB;
                    2'b10: fpOp = FP_NMSUB;
                    2'b11: fpOp = FP_NMADD;
                endcase

                //only single precision (fmt = 00), other formats behave as a NOP
                if(Instr[26:25] != 2'b00) begin
                    fpOp = FP_NONE; regWE = 1'b0; ALUControl = 5'b11111;
                end
            end

            //SYSTEM (Zicsr: CSRRW/S/C and CSRRWI/SI/CI, executed by the CSR file in EX)
            7'b1110011: begin
                dmemMode    = 3'b000; //Does not matter, memory not accessed
                dmemWE      = 1'b0; //Write disabled
                dmemRE      = 1'b0; //Read disabled
                regWE       = 1'b1; //Write enabled for REG File
                rs1SEL      = 1'b0; //CSR file takes the forwarded rs1 directly
                rs2SEL      = 1'b0;
                regSEL      = 2'b01; //Write Back MUX set to ALUResult (EX merges the CSR data here)
                pcSEL       = 2'b00; //set to normal PC+4 counter
                ALUControl  = ADD; //ALU result unused
                halt        = 1'b0;
                csrEN       = (funct3[1:0] != 2'b00) && (Instr[31:20] >= 12'h001 && Instr[31:20] <= 12'h003); //fflags, frm, fcsr

                //other CSRs, ECALL and EBREAK behave as a NOP
                if(!csrEN) begin
                    regWE = 1'b0; ALUControl = 5'b11111;
                end
            end

            default: begin
                //check for halt instruction
                halt = (Instr == 32'hFFFFFFFF) ? 1'b1 : 1'b0;
                dmemMode    = 3'b000;
                dmemWE      = 1'b0;
                dmemRE      = 1'b0;
                regWE       = 1'b0;
                rs1SEL      = 1'b0;
                rs2SEL      = 1'b0;
                regSEL      = 2'b00;
                pcSEL       = 2'b00;
                ALUControl  = 5'b11111; //Corresponds to an Error Code for Testbench
            end
        endcase
    end
end


        
endmodule