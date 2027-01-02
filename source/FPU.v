//====================================================
// Project     : RV32IMF 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v2.0
// First Updated: 21-11-2026
//
// Description:
// - FSGNJ, FMIN/FMAX, FEQ/FLT/FLE, FCLASS, FMV and FCVT.W[U].S, the arithmetic and
//   FCVT.S.W[U] are in muladd and divsqrt.
// - Combinational, in MEM: the operands come from EX/MEM, result at the end of MEM like a load.
//
// Changes:
// - Added exception flags output for fflags  -  20-12-2026
// - Rounding modes for FADD/FSUB/FMUL/FDIV/FSQRT  -  20-12-2026
// - Fused multiply-add: FMADD/FMSUB/FNMSUB/FNMADD, C input  -  20-12-2026
// - Arithmetic moved to muladd and divsqrt, all operations take two cycles,
//   one adder for rounding of the conversions  -  21-12-2026
// - No registers of its own, FCVT.S.W[U] moved to muladd  -  23-12-2026
//====================================================

module FPU (
    input  wire [ 4:0] fpOp,        // operation select, 5'b0 = no FP operation
    input  wire [ 2:0] rm,          // rounding mode (instr[14:12])
    input  wire [31:0] A,           // rs1 (FP register, or integer register for FMV.W.X)
    input  wire [31:0] B,           // rs2 (FP register)
    output reg  [31:0] Result,
    output reg  [ 4:0] Flags        // {NV, DZ, OF, UF, NX}
);

    //operation encodings (shared with ControlUnit), the arithmetic ones are not used here
    localparam FP_SGNJ    = 5'd6;
    localparam FP_SGNJN   = 5'd7;
    localparam FP_SGNJX   = 5'd8;
    localparam FP_MIN     = 5'd9;
    localparam FP_MAX     = 5'd10;
    localparam FP_EQ      = 5'd11;
    localparam FP_LT      = 5'd12;
    localparam FP_LE      = 5'd13;
    localparam FP_CLASS   = 5'd14;
    localparam FP_CVT_W   = 5'd15; // FCVT.W.S   float -> signed int
    localparam FP_CVT_WU  = 5'd16; // FCVT.WU.S  float -> unsigned int
    localparam FP_MV_XW   = 5'd19; // FMV.X.W    raw bits FP -> int
    localparam FP_MV_WX   = 5'd20; // FMV.W.X    raw bits int -> FP

    localparam [31:0] CNAN = 32'h7FC00000; // RISC-V canonical NaN

    //operand classification
    wire       sA = A[31], sB = B[31];
    wire       A_expMax = &A[30:23], B_expMax = &B[30:23];
    wire       A_expZero = ~|A[30:23], B_expZero = ~|B[30:23];
    wire       A_manZero = ~|A[22:0], B_manZero = ~|B[22:0];

    wire       A_nan  = A_expMax & ~A_manZero,  B_nan  = B_expMax & ~B_manZero;
    wire       A_snan = A_nan & ~A[22],        B_snan = B_nan & ~B[22];
    wire       A_inf  = A_expMax & A_manZero;
    wire       A_zero = A_expZero & A_manZero,  B_zero = B_expZero & B_manZero;
    wire       A_sub  = A_expZero & ~A_manZero;

    //comparisons, MIN / MAX
    wire both_zero = A_zero & B_zero;
    wire magA_lt   = A[30:0] < B[30:0];
    wire magA_eq   = A[30:0] == B[30:0];
    wire magA_gt   = ~magA_lt & ~magA_eq;
    //ordering with -0 < +0 (used by MIN/MAX)
    wire lt_total  = (sA != sB) ? sA : (sA ? magA_gt : magA_lt);
    wire eq_ieee   = (magA_eq & (sA == sB)) | both_zero; // +0 == -0
    wire lt_ieee   = ~eq_ieee & lt_total;
    wire unordered = A_nan | B_nan;

    reg [31:0] min_res, max_res;
    always @(*) begin
        if (A_nan & B_nan) begin min_res = CNAN; max_res = CNAN; end
        else if (A_nan)    begin min_res = B;   max_res = B;   end
        else if (B_nan)    begin min_res = A;   max_res = A;   end
        else begin
            min_res = lt_total ? A : B;
            max_res = lt_total ? B : A;
        end
    end

    //FCLASS
    wire [9:0] fclass = {
        A_nan & ~A_snan,                 // 9 quiet NaN
        A_snan,                          // 8 signalling NaN
        ~sA & A_inf,                     // 7 +inf
        ~sA & ~A_expZero & ~A_expMax,    // 6 +normal
        ~sA & A_sub,                     // 5 +subnormal
        ~sA & A_zero,                    // 4 +0
         sA & A_zero,                    // 3 -0
         sA & A_sub,                     // 2 -subnormal
         sA & ~A_expZero & ~A_expMax,    // 1 -normal
         sA & A_inf                      // 0 -inf
    };

    //float -> integer: shift the integer part out, guard and sticky bit
    localparam RTZ = 3'b001, RDN = 3'b010, RUP = 3'b011, RMM = 3'b100; // anything else is RNE
    wire        c_uns  = (fpOp == FP_CVT_WU);
    //Bit 64 stands for 2^32, so for |A| >= 2 (exponent 100xxxxx) the shift is just the inverted low exponent bits
    wire        c_big  = A[30] & (|A[29:28] | &A[27:23]);    // |A| >= 2^32, infinity or NaN, surely out of range
    wire        c_tiny = ~A[30] & ~&A[29:28];                // |A| < 2^-31, only the sticky bit is left
    wire [ 5:0] c_rsh  = {~A[30], ~A[27:23] | {5{c_tiny}}};
    wire [33:0] c_sft  = {1'b1, A[22:0], 10'b0} >> c_rsh;
    wire [31:0] c_val  = c_sft[32:1];
    wire        rnd_g  = c_sft[0];
    //sticky bit from the mantissa itself, without waiting for the shift: bit i is shifted out below the guard bit
    reg  [23:0] c_out;
    integer i;
    always @(*) for (i = 0; i < 24; i = i + 1) c_out[i] = (c_rsh > i + 10);
    wire        rnd_s  = |({1'b1, A[22:0]} & c_out) & ~A_zero;
    reg         rnd_inc;
    always @(*) begin
        case (rm)
            RTZ:     rnd_inc = 1'b0;
            RDN:     rnd_inc = sA & (rnd_g | rnd_s);
            RUP:     rnd_inc = ~sA & (rnd_g | rnd_s);
            RMM:     rnd_inc = rnd_g;
            default: rnd_inc = rnd_g & (rnd_s | c_val[0]);
        endcase
    end

    //-(c_val + inc) = ~c_val + !inc. The increment is known late, so it only selects. Two halves for a short carry
    wire [31:0] c_one = c_val ^ {32{sA}};
    wire        up    = sA ^ rnd_inc;
    wire        up_hi = up & (&c_one[15:0]);
    wire [31:0] rounded;
    assign rounded[15:0]  = up    ? c_one[15:0]  + 16'd1 : c_one[15:0];
    assign rounded[31:16] = up_hi ? c_one[31:16] + 16'd1 : c_one[31:16];

    //Out of range is known from A: above 2^24 there are no fraction bits, so rounding cannot reach a limit.
    //FCVT.WU.S gives 0 for every negative number, invalid unless -0.x rounds to 0
    wire        c_top   = c_big | (A[30:23] == 8'd158 & ~c_uns & ~(sA & A_manZero)); // -2^31 still fits
    wire        c_neg   = c_uns & sA;
    wire        cvt_nv  = c_top | (c_neg & (A[30] | &A[29:23] | rnd_inc));
    //NaN saturates like +inf
    wire        c_pos   = A_nan | ~sA;
    wire [31:0] cvt_res = ~(c_top | c_neg) ? rounded : {c_uns ? c_pos : ~c_pos, {31{c_pos}}};

    //result select and exception flags {NV, DZ, OF, UF, NX}
    always @(*) begin
        Flags = 5'b0;
        case (fpOp)
            FP_SGNJ:        Result = {sB,       A[30:0]};
            FP_SGNJN:       Result = {~sB,      A[30:0]};
            FP_SGNJX:       Result = {sA ^ sB,  A[30:0]};
            FP_MIN:         Result = min_res;
            FP_MAX:         Result = max_res;
            FP_EQ:          Result = {31'b0, ~unordered & eq_ieee};
            FP_LT:          Result = {31'b0, ~unordered & lt_ieee};
            FP_LE:          Result = {31'b0, ~unordered & (lt_ieee | eq_ieee)};
            FP_CLASS:       Result = {22'b0, fclass};
            FP_CVT_W, FP_CVT_WU: Result = cvt_res;
            FP_MV_XW,
            FP_MV_WX:       Result = A;
            default:        Result = 32'b0;
        endcase
        case (fpOp)
            FP_MIN, FP_MAX, FP_EQ: Flags[4] = A_snan | B_snan;
            FP_LT, FP_LE:          Flags[4] = unordered;
            FP_CVT_W, FP_CVT_WU:   Flags = {cvt_nv, 3'b0, (rnd_g | rnd_s) & ~cvt_nv};
            default: ;
        endcase
    end

endmodule
