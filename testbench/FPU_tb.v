`timescale 1ns/1ps
//====================================================
// Project     : RV32IMF 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v1.0
// First Updated: 21-11-2026
//
// Description
// - Self-checking testbench for all RV32F operations: FPU.v, MulAdd.v and
//   DivSqrt.v. Each operation goes to the unit that executes it in the core.
// - Part 1: directed special-value checks (NaN, inf, signed zero, invalid
//   operations, saturating conversions, rounding modes).
// - Part 2: random vectors from the C reference model
//   (fp_ref/fpu_vectors.txt, regenerate with: fp_ref/fpu_ref 7200 > fp_ref/fpu_vectors.txt)
//   +vectors=FILE runs another vector file.
// - Part 3: the same vectors for the pipelined operations (add, multiply, fused, FCVT.S.W[U]),
//   one per cycle, while the results are granted at random.
// - All parts also check the exception flags.
//
// run from testbench/:
//   iverilog -g2012 -o sim FPU_tb.v ../source/FPU.v ../source/MulAdd.v \
//       ../source/DivSqrt.v ../source/LeadingZeroCounter.v && vvp sim
//====================================================

module FPU_tb;

    reg  [ 4:0] fpOp;
    reg  [ 2:0] rm;
    reg  [31:0] A, B, C = 32'h0;
    reg  [31:0] Result;
    reg  [ 4:0] Flags;

    reg         clk = 0, reset = 1;
    reg         fpu_start = 0, fma_start = 0, div_start = 0, ma_grant = 0;
    reg  [ 5:0] rd = 6'd0;
    wire [31:0] s_res, m_res;
    wire [ 4:0] s_flg, m_flg;
    wire [ 2:0] valid;
    wire [ 5:0] m_rd, d_rd;
    wire        busy, done, div_ready;
    wire [28:0] d_man;
    wire signed [10:0] d_exp;
    wire        d_sig, d_nan, d_inf, d_nv, d_dz;
    wire [ 2:0] d_rm;

    always #5 clk = ~clk;

    FPU fpu (.fpOp(fpOp), .rm(rm), .A(A), .B(B), .Result(s_res), .Flags(s_flg));

    muladd ma (.clk(clk), .reset(reset), .mul_start(1'b0), .fma_start(fma_start), .isFP(1'b1), .ALUControl(5'b0),
               .fpOp(fpOp), .rm(rm), .A(A), .B(B), .C(C), .rd_in(rd), .grant(ma_grant), .mul_result(), .valid(valid),
               .rd_M2(), .rd_M3(), .rd_M4(m_rd), .Result(m_res), .Flags(m_flg),
               .div_valid(done), .div_man(d_man), .div_exp(d_exp), .div_sig(d_sig), .div_nan(d_nan), .div_inf(d_inf),
               .div_nv(d_nv), .div_dz(d_dz), .div_rm(d_rm), .div_rd(d_rd), .div_ready(div_ready));

    // FDIV and FSQRT are rounded in muladd
    divsqrt div (.clk(clk), .reset(reset), .start(div_start), .isFP(1'b1), .ALUControl(5'b0), .fpOp(fpOp), .rm(rm),
                 .A(A), .B(B), .rd_in(rd), .grant(div_ready), .busy(busy), .done(done), .FP(), .rd(d_rd),
                 .Result(), .man(d_man), .exp(d_exp), .sig(d_sig), .nan(d_nan), .inf(d_inf), .nv(d_nv), .dz(d_dz), .rmode(d_rm));

    localparam ADD=1, SUB=2, MUL=3, DIV=4, SQRT=5, SGNJ=6, SGNJN=7, SGNJX=8, MIN=9, MAX=10,
               EQ=11, LT=12, LE=13, CLASS=14, CVT_W=15, CVT_WU=16, CVT_SW=17, CVT_SWU=18, MV_XW=19, MV_WX=20,
               MADD=21, MSUB=22, NMSUB=23, NMADD=24;
    localparam RNE=0, RTZ=1, RDN=2, RUP=3, RMM=4, DYN=7;

    localparam [31:0] PZ=32'h00000000, NZ=32'h80000000, PINF=32'h7F800000, NINF=32'hFF800000,
                      QNAN=32'h7FC00000, SNAN=32'h7F800001, ONE=32'h3F800000, MONE=32'hBF800000,
                      TWO=32'h40000000, MINSUB=32'h00000001, MAXF=32'h7F7FFFFF;

    integer passed = 0, failed = 0;

    // one operation from start to result, the operands of muladd and divsqrt are gone after the first cycle
    integer waited;
    reg [31:0] kA, kB, kC; reg [4:0] kop; reg [2:0] krm;
    task run;
        begin
            kA = A; kB = B; kC = C; kop = fpOp; krm = rm;
            waited = 0;
            begin
                @(negedge clk);
                fpu_start = (fpOp == 5'd0 || (fpOp >= 5'd6 && fpOp <= 5'd20 && fpOp != 5'd17 && fpOp != 5'd18));
                div_start = (fpOp == 5'd4 || fpOp == 5'd5);
                fma_start = !fpu_start && !div_start;
                if (fpu_start) begin #1 Result = s_res; Flags = s_flg; end // combinational
                @(negedge clk);
                A = ~A; B = ~B; C = ~C; rm = ~rm; fpOp = 5'd0;
                if (fpu_start) fpu_start = 0;
                else begin
                    fma_start = 0; div_start = 0;
                    while (!valid[2] && waited < 40) begin @(negedge clk); waited = waited + 1; end
                    Result = m_res; Flags = m_flg;
                    ma_grant = 1; @(negedge clk); ma_grant = 0;
                end
                if (waited >= 40) begin Result = 32'hx; Flags = 5'hx; end
            end
            A = kA; B = kB; C = kC; fpOp = kop; rm = krm;
        end
    endtask

    task check;
        input [4:0]  op;
        input [2:0]  r;
        input [31:0] a, b, expected;
        begin
            fpOp = op; rm = r; A = a; B = b;
            run;
            if (Result !== expected) begin
                failed = failed + 1;
                $display("FAIL: op=%0d rm=%0d A=%h B=%h -> %h | Expected: %h", op, r, a, b, Result, expected);
            end else
                passed = passed + 1;
        end
    endtask

    // flags = {NV, DZ, OF, UF, NX}
    task check_flags;
        input [4:0]  op;
        input [2:0]  r;
        input [31:0] a, b;
        input [4:0]  expected;
        begin
            fpOp = op; rm = r; A = a; B = b;
            run;
            if (Flags !== expected) begin
                failed = failed + 1;
                $display("FAIL: op=%0d rm=%0d A=%h B=%h flags=%b | Expected: %b", op, r, a, b, Flags, expected);
            end else
                passed = passed + 1;
        end
    endtask

    // fused multiply-add, result and flags
    task check_fma;
        input [4:0]  op;
        input [2:0]  r;
        input [31:0] a, b, c, expected;
        input [4:0]  exp_flags;
        begin
            fpOp = op; rm = r; A = a; B = b; C = c;
            run;
            if (Result !== expected || Flags !== exp_flags) begin
                failed = failed + 1;
                $display("FAIL: op=%0d rm=%0d A=%h B=%h C=%h -> %h flags=%b | Expected: %h %b", op, r, a, b, c, Result, Flags, expected, exp_flags);
            end else
                passed = passed + 1;
        end
    endtask

    reg [8*64:1] vec_file;
    integer fd, n_vec, f_vec, code, head, tail, cycles;
    reg more, have;
    reg [42:0] q [0:7]; // {rd, result, flags} in flight
    reg [7:0] v_op; reg [3:0] v_rm; reg [31:0] v_a, v_b, v_c, v_e; reg [4:0] v_f;

    initial begin
        $display("Starting FPU tests...\n");
        repeat (2) @(negedge clk);
        reset = 0;

        // --- ADD / SUB special values
        check(ADD,  RNE, PINF, NINF, QNAN);          // inf - inf = NaN (invalid)
        check(SUB,  RNE, PINF, PINF, QNAN);
        check(ADD,  RNE, PINF, ONE,  PINF);
        check(SUB,  RNE, ONE,  PINF, NINF);
        check(ADD,  RNE, PZ,   NZ,   PZ);            // +0 + -0 = +0
        check(ADD,  RNE, NZ,   NZ,   NZ);            // -0 + -0 = -0
        check(SUB,  RNE, NZ,   PZ,   NZ);            // -0 - +0 = -0
        check(ADD,  RNE, PZ,   MONE, MONE);
        check(SUB,  RNE, ONE,  ONE,  PZ);            // x - x = +0
        check(ADD,  RNE, SNAN, ONE,  QNAN);          // NaN -> canonical NaN
        check(ADD,  RNE, 32'hFFC12345, ONE, QNAN);
        check(ADD,  RNE, MAXF, MAXF, PINF);          // overflow
        check(ADD,  RNE, MINSUB, MINSUB, 32'h00000002);

        // --- MUL
        check(MUL,  RNE, PINF, PZ,   QNAN);          // inf * 0
        check(MUL,  RNE, NZ,   PINF, QNAN);
        check(MUL,  RNE, NINF, MONE, PINF);
        check(MUL,  RNE, NZ,   ONE,  NZ);
        check(MUL,  RNE, PZ,   MONE, NZ);
        check(MUL,  RNE, QNAN, PZ,   QNAN);
        check(MUL,  RNE, MAXF, TWO,  PINF);
        check(MUL,  RNE, MINSUB, 32'h3F000000, PZ);  // 2^-150 rounds to even (0)

        // --- DIV
        check(DIV,  RNE, PZ,   PZ,   QNAN);          // 0/0
        check(DIV,  RNE, PINF, NINF, QNAN);          // inf/inf
        check(DIV,  RNE, ONE,  PZ,   PINF);          // x/0 = inf
        check(DIV,  RNE, ONE,  NZ,   NINF);
        check(DIV,  RNE, MONE, PZ,   NINF);
        check(DIV,  RNE, PZ,   MONE, NZ);
        check(DIV,  RNE, ONE,  NINF, NZ);
        check(DIV,  RNE, NINF, TWO,  NINF);
        check(DIV,  RNE, ONE,  32'h40400000, 32'h3EAAAAAB); // 1/3

        // --- SQRT
        check(SQRT, RNE, NZ,   PZ,   NZ);            // sqrt(-0) = -0
        check(SQRT, RNE, PZ,   PZ,   PZ);
        check(SQRT, RNE, MONE, PZ,   QNAN);          // negative -> NaN
        check(SQRT, RNE, NINF, PZ,   QNAN);
        check(SQRT, RNE, PINF, PZ,   PINF);
        check(SQRT, RNE, SNAN, PZ,   QNAN);
        check(SQRT, RNE, 32'h40800000, PZ, TWO);     // sqrt(4) = 2
        check(SQRT, RNE, MINSUB, PZ, 32'h1A3504F3);  // sqrt(2^-149)

        // --- sign injection (raw bits, NaN payload kept)
        check(SGNJ,  RNE, ONE,  MONE, MONE);
        check(SGNJN, RNE, ONE,  MONE, ONE);
        check(SGNJX, RNE, MONE, MONE, ONE);
        check(SGNJN, RNE, SNAN, SNAN, 32'hFF800001);
        check(SGNJX, RNE, 32'hFFC00001, ONE, 32'hFFC00001);

        // --- MIN / MAX
        check(MIN,  RNE, PZ,   NZ,   NZ);            // -0 < +0
        check(MAX,  RNE, NZ,   PZ,   PZ);
        check(MIN,  RNE, QNAN, ONE,  ONE);           // one NaN -> other operand
        check(MAX,  RNE, MONE, SNAN, MONE);
        check(MIN,  RNE, SNAN, QNAN, QNAN);          // both NaN -> canonical
        check(MAX,  RNE, 32'hFFC00001, 32'h7FC00002, QNAN);
        check(MIN,  RNE, NINF, MAXF, NINF);
        check(MAX,  RNE, MONE, 32'hC0000000, MONE);

        // --- compares (NaN -> 0, +0 == -0)
        check(EQ,   RNE, PZ,   NZ,   1);
        check(LT,   RNE, NZ,   PZ,   0);
        check(LE,   RNE, NZ,   PZ,   1);
        check(EQ,   RNE, QNAN, QNAN, 0);
        check(LT,   RNE, QNAN, ONE,  0);
        check(LE,   RNE, ONE,  SNAN, 0);
        check(LT,   RNE, NINF, PINF, 1);
        check(LT,   RNE, MONE, 32'hC0000000, 0);
        check(LE,   RNE, ONE,  ONE,  1);

        // --- FCLASS (one-hot)
        check(CLASS, RNE, NINF, PZ, 32'h001);
        check(CLASS, RNE, MONE, PZ, 32'h002);
        check(CLASS, RNE, 32'h807FFFFF, PZ, 32'h004);
        check(CLASS, RNE, NZ,   PZ, 32'h008);
        check(CLASS, RNE, PZ,   PZ, 32'h010);
        check(CLASS, RNE, MINSUB, PZ, 32'h020);
        check(CLASS, RNE, ONE,  PZ, 32'h040);
        check(CLASS, RNE, PINF, PZ, 32'h080);
        check(CLASS, RNE, SNAN, PZ, 32'h100);
        check(CLASS, RNE, QNAN, PZ, 32'h200);

        // --- FCVT.W.S / FCVT.WU.S : rounding modes and saturation
        check(CVT_W,  RNE, 32'h40200000, PZ, 32'd2);          //  2.5 -> 2 (ties to even)
        check(CVT_W,  RNE, 32'h40600000, PZ, 32'd4);          //  3.5 -> 4
        check(CVT_W,  RMM, 32'h40200000, PZ, 32'd3);          //  2.5 -> 3 (ties away)
        check(CVT_W,  RTZ, 32'hC0700000, PZ, 32'hFFFFFFFD);   // -3.75 -> -3
        check(CVT_W,  RDN, 32'hC0700000, PZ, 32'hFFFFFFFC);   // -3.75 -> -4
        check(CVT_W,  RUP, 32'h3F000001, PZ, 32'd1);          //  0.50000006 -> 1
        check(CVT_W,  DYN, 32'h3F000000, PZ, 32'd0);          //  DYN behaves as RNE: 0.5 -> 0
        check(CVT_W,  RNE, 32'h4F000000, PZ, 32'h7FFFFFFF);   //  2^31 -> saturate
        check(CVT_W,  RNE, 32'hCF000000, PZ, 32'h80000000);   // -2^31 exact
        check(CVT_W,  RNE, 32'hCF000001, PZ, 32'h80000000);   // < -2^31 -> saturate
        check(CVT_W,  RNE, QNAN, PZ, 32'h7FFFFFFF);
        check(CVT_W,  RNE, NINF, PZ, 32'h80000000);
        check(CVT_W,  RNE, MINSUB, PZ, 32'd0);
        check(CVT_W,  RUP, MINSUB, PZ, 32'd1);
        check(CVT_W,  RNE, 32'h46FFFF00, PZ, 32'h00008000);   //  32767.5, carry stops at bit 15
        check(CVT_W,  RNE, 32'h477FFF80, PZ, 32'h00010000);   //  65535.5, carry into the upper half
        check(CVT_W,  RNE, 32'hC7000000, PZ, 32'hFFFF8000);   // -32768
        check(CVT_W,  RNE, 32'hC7800000, PZ, 32'hFFFF0000);   // -65536
        check(CVT_WU, RNE, 32'h4F7FFFFF, PZ, 32'hFFFFFF00);   //  largest float < 2^32
        check(CVT_WU, RNE, 32'h4F800000, PZ, 32'hFFFFFFFF);   //  2^32 -> saturate
        check(CVT_WU, RNE, MONE, PZ, 32'd0);                  //  negative -> 0
        check(CVT_WU, RTZ, 32'hBF7FFFFF, PZ, 32'd0);          // -0.99999994 -> 0
        check(CVT_WU, RNE, QNAN, PZ, 32'hFFFFFFFF);
        check(CVT_WU, RNE, PINF, PZ, 32'hFFFFFFFF);

        // --- FCVT.S.W / FCVT.S.WU
        check(CVT_SW,  RNE, 32'd0,        PZ, PZ);
        check(CVT_SW,  RNE, 32'hFFFFFFFF, PZ, MONE);
        check(CVT_SW,  RNE, 32'h80000000, PZ, 32'hCF000000);  // -2^31
        check(CVT_SW,  RNE, 32'h01000001, PZ, 32'h4B800000);  // 2^24+1 -> tie to even
        check(CVT_SW,  RUP, 32'h01000001, PZ, 32'h4B800001);
        check(CVT_SW,  RMM, 32'h01000001, PZ, 32'h4B800001);
        check(CVT_SW,  RDN, 32'hFEFFFFFF, PZ, 32'hCB800001);  // -(2^24+1) rounds down
        check(CVT_SW,  RTZ, 32'h7FFFFFFF, PZ, 32'h4EFFFFFF);
        check(CVT_SW,  RNE, 32'h7FFFFFFF, PZ, 32'h4F000000);
        check(CVT_SWU, RNE, 32'hFFFFFFFF, PZ, 32'h4F800000);
        check(CVT_SWU, RTZ, 32'hFFFFFFFF, PZ, 32'h4F7FFFFF);

        // --- moves (raw bits)
        check(MV_XW, RNE, SNAN, PZ, SNAN);
        check(MV_WX, RNE, 32'hDEADBEEF, PZ, 32'hDEADBEEF);
        check(0,     RNE, ONE, ONE, 32'h0);           // no operation -> 0

        // --- exception flags
        check_flags(ADD,  RNE, ONE,  TWO,  5'b00000);          // exact
        check_flags(ADD,  RNE, ONE,  32'h33000000, 5'b00001);  // 1 + 2^-25
        check_flags(ADD,  RNE, PINF, NINF, 5'b10000);
        check_flags(ADD,  RNE, QNAN, ONE,  5'b00000);          // quiet NaN is silent
        check_flags(ADD,  RNE, SNAN, ONE,  5'b10000);
        check_flags(ADD,  RNE, MAXF, MAXF, 5'b00101);          // overflow is also inexact
        check_flags(SUB,  RNE, 32'h00800001, 32'h00800000, 5'b00000); // exact subnormal, no UF
        check_flags(MUL,  RNE, PINF, PZ,   5'b10000);
        check_flags(MUL,  RNE, MAXF, TWO,  5'b00101);
        check_flags(MUL,  RNE, MINSUB, MINSUB, 5'b00011);      // underflow to 0
        check_flags(MUL,  RNE, 32'h00800000, 32'h3F000000, 5'b00000); // 2^-127 exact, no UF
        check_flags(MUL,  RNE, 32'h00FFFFFF, 32'h3F000000, 5'b00011); // rounds up to 2^-126 but tiny
        check_flags(MUL,  RNE, 32'h00800001, 32'h3F7FFFFE, 5'b00001); // rounds to 2^-126 at full precision, not tiny
        check_flags(DIV,  RNE, ONE,  PZ,   5'b01000);          // divide by zero
        check_flags(DIV,  RNE, PZ,   PZ,   5'b10000);          // 0/0 is invalid, not DZ
        check_flags(DIV,  RNE, PINF, PZ,   5'b00000);          // inf/0 is exact
        check_flags(DIV,  RNE, ONE,  32'h40400000, 5'b00001);
        check_flags(DIV,  RNE, MAXF, 32'h3F000000, 5'b00101);
        check_flags(SQRT, RNE, TWO,  PZ,   5'b00001);
        check_flags(SQRT, RNE, 32'h40800000, PZ, 5'b00000);
        check_flags(SQRT, RNE, MONE, PZ,   5'b10000);
        check_flags(SQRT, RNE, NZ,   PZ,   5'b00000);          // sqrt(-0) = -0
        check_flags(MIN,  RNE, QNAN, ONE,  5'b00000);
        check_flags(MAX,  RNE, SNAN, ONE,  5'b10000);
        check_flags(EQ,   RNE, QNAN, ONE,  5'b00000);          // FEQ is quiet
        check_flags(EQ,   RNE, SNAN, ONE,  5'b10000);
        check_flags(LT,   RNE, QNAN, ONE,  5'b10000);          // FLT/FLE are signalling
        check_flags(LE,   RNE, ONE,  QNAN, 5'b10000);
        check_flags(CLASS,RNE, SNAN, PZ,   5'b00000);
        check_flags(SGNJ, RNE, SNAN, SNAN, 5'b00000);
        check_flags(MV_XW,RNE, SNAN, PZ,   5'b00000);
        check_flags(CVT_W, RTZ, 32'h3FC00000, PZ, 5'b00001);   // 1.5
        check_flags(CVT_W, RNE, 32'h4F000000, PZ, 5'b10000);   // 2^31, NV without NX
        check_flags(CVT_W, RNE, 32'hCF000000, PZ, 5'b00000);   // -2^31 exact
        check_flags(CVT_W, RNE, QNAN, PZ,  5'b10000);
        check_flags(CVT_WU,RTZ, 32'hBF7FFFFF, PZ, 5'b00001);   // -0.99 -> 0 is only inexact
        check_flags(CVT_WU,RDN, 32'hBF000000, PZ, 5'b10000);   // -0.5 -> -1 is out of range
        check_flags(CVT_WU,RNE, MONE, PZ,  5'b10000);
        check_flags(CVT_SW,RNE, 32'h01000001, PZ, 5'b00001);
        check_flags(CVT_SW,RNE, 32'h80000000, PZ, 5'b00000);

        // --- rounding modes of the arithmetic operations
        check(ADD,  RNE, ONE, 32'h33000000, ONE); check_flags(ADD, RNE, ONE, 32'h33000000, 5'b00001); // 1 + 2^-25, below the tie
        check(ADD,  RTZ, ONE, 32'h33000000, ONE); check_flags(ADD, RTZ, ONE, 32'h33000000, 5'b00001);
        check(ADD,  RDN, ONE, 32'h33000000, ONE); check_flags(ADD, RDN, ONE, 32'h33000000, 5'b00001);
        check(ADD,  RUP, ONE, 32'h33000000, 32'h3F800001); check_flags(ADD, RUP, ONE, 32'h33000000, 5'b00001);
        check(ADD,  RMM, ONE, 32'h33000000, ONE); check_flags(ADD, RMM, ONE, 32'h33000000, 5'b00001);
        check(ADD,  RNE, ONE, 32'h33800000, ONE); check_flags(ADD, RNE, ONE, 32'h33800000, 5'b00001); // 1 + 2^-24, a tie
        check(ADD,  RTZ, ONE, 32'h33800000, ONE); check_flags(ADD, RTZ, ONE, 32'h33800000, 5'b00001);
        check(ADD,  RDN, ONE, 32'h33800000, ONE); check_flags(ADD, RDN, ONE, 32'h33800000, 5'b00001);
        check(ADD,  RUP, ONE, 32'h33800000, 32'h3F800001); check_flags(ADD, RUP, ONE, 32'h33800000, 5'b00001);
        check(ADD,  RMM, ONE, 32'h33800000, 32'h3F800001); check_flags(ADD, RMM, ONE, 32'h33800000, 5'b00001);
        check(ADD,  RNE, MONE, 32'hB3800000, MONE); check_flags(ADD, RNE, MONE, 32'hB3800000, 5'b00001); // -1 - 2^-24
        check(ADD,  RTZ, MONE, 32'hB3800000, MONE); check_flags(ADD, RTZ, MONE, 32'hB3800000, 5'b00001);
        check(ADD,  RDN, MONE, 32'hB3800000, 32'hBF800001); check_flags(ADD, RDN, MONE, 32'hB3800000, 5'b00001);
        check(ADD,  RUP, MONE, 32'hB3800000, MONE); check_flags(ADD, RUP, MONE, 32'hB3800000, 5'b00001);
        check(ADD,  RMM, MONE, 32'hB3800000, 32'hBF800001); check_flags(ADD, RMM, MONE, 32'hB3800000, 5'b00001);
        check(SUB,  RNE, ONE, 32'h32800000, ONE); check_flags(SUB, RNE, ONE, 32'h32800000, 5'b00001); // 1 - 2^-26
        check(SUB,  RTZ, ONE, 32'h32800000, 32'h3F7FFFFF); check_flags(SUB, RTZ, ONE, 32'h32800000, 5'b00001);
        check(SUB,  RDN, ONE, 32'h32800000, 32'h3F7FFFFF); check_flags(SUB, RDN, ONE, 32'h32800000, 5'b00001);
        check(SUB,  RUP, ONE, 32'h32800000, ONE); check_flags(SUB, RUP, ONE, 32'h32800000, 5'b00001);
        check(SUB,  RMM, ONE, 32'h32800000, ONE); check_flags(SUB, RMM, ONE, 32'h32800000, 5'b00001);
        check(SUB,  RNE, ONE, ONE, PZ); check_flags(SUB, RNE, ONE, ONE, 5'b00000); // x - x is -0 only in RDN
        check(SUB,  RTZ, ONE, ONE, PZ); check_flags(SUB, RTZ, ONE, ONE, 5'b00000);
        check(SUB,  RDN, ONE, ONE, NZ); check_flags(SUB, RDN, ONE, ONE, 5'b00000);
        check(SUB,  RUP, ONE, ONE, PZ); check_flags(SUB, RUP, ONE, ONE, 5'b00000);
        check(SUB,  RMM, ONE, ONE, PZ); check_flags(SUB, RMM, ONE, ONE, 5'b00000);
        check(ADD,  RNE, PZ, NZ, PZ); check_flags(ADD, RNE, PZ, NZ, 5'b00000);
        check(ADD,  RTZ, PZ, NZ, PZ); check_flags(ADD, RTZ, PZ, NZ, 5'b00000);
        check(ADD,  RDN, PZ, NZ, NZ); check_flags(ADD, RDN, PZ, NZ, 5'b00000);
        check(ADD,  RUP, PZ, NZ, PZ); check_flags(ADD, RUP, PZ, NZ, 5'b00000);
        check(ADD,  RMM, PZ, NZ, PZ); check_flags(ADD, RMM, PZ, NZ, 5'b00000);
        check(ADD,  RDN, PZ, PZ, PZ); check_flags(ADD, RDN, PZ, PZ, 5'b00000); // equal signs keep their sign
        check(ADD,  RNE, MAXF, MAXF, PINF); check_flags(ADD, RNE, MAXF, MAXF, 5'b00101); // overflow
        check(ADD,  RTZ, MAXF, MAXF, MAXF); check_flags(ADD, RTZ, MAXF, MAXF, 5'b00101);
        check(ADD,  RDN, MAXF, MAXF, MAXF); check_flags(ADD, RDN, MAXF, MAXF, 5'b00101);
        check(ADD,  RUP, MAXF, MAXF, PINF); check_flags(ADD, RUP, MAXF, MAXF, 5'b00101);
        check(ADD,  RMM, MAXF, MAXF, PINF); check_flags(ADD, RMM, MAXF, MAXF, 5'b00101);
        check(SUB,  RNE, 32'hFF7FFFFF, MAXF, NINF); check_flags(SUB, RNE, 32'hFF7FFFFF, MAXF, 5'b00101); // negative overflow
        check(SUB,  RTZ, 32'hFF7FFFFF, MAXF, 32'hFF7FFFFF); check_flags(SUB, RTZ, 32'hFF7FFFFF, MAXF, 5'b00101);
        check(SUB,  RDN, 32'hFF7FFFFF, MAXF, NINF); check_flags(SUB, RDN, 32'hFF7FFFFF, MAXF, 5'b00101);
        check(SUB,  RUP, 32'hFF7FFFFF, MAXF, 32'hFF7FFFFF); check_flags(SUB, RUP, 32'hFF7FFFFF, MAXF, 5'b00101);
        check(SUB,  RMM, 32'hFF7FFFFF, MAXF, NINF); check_flags(SUB, RMM, 32'hFF7FFFFF, MAXF, 5'b00101);
        check(ADD,  RNE, MAXF, 32'h73000000, PINF); check_flags(ADD, RNE, MAXF, 32'h73000000, 5'b00101); // MAX + half ulp, no overflow if it rounds back to MAX
        check(ADD,  RTZ, MAXF, 32'h73000000, MAXF); check_flags(ADD, RTZ, MAXF, 32'h73000000, 5'b00001);
        check(ADD,  RDN, MAXF, 32'h73000000, MAXF); check_flags(ADD, RDN, MAXF, 32'h73000000, 5'b00001);
        check(ADD,  RUP, MAXF, 32'h73000000, PINF); check_flags(ADD, RUP, MAXF, 32'h73000000, 5'b00101);
        check(ADD,  RMM, MAXF, 32'h73000000, PINF); check_flags(ADD, RMM, MAXF, 32'h73000000, 5'b00101);
        check(MUL,  RNE, MAXF, TWO, PINF); check_flags(MUL, RNE, MAXF, TWO, 5'b00101);
        check(MUL,  RTZ, MAXF, TWO, MAXF); check_flags(MUL, RTZ, MAXF, TWO, 5'b00101);
        check(MUL,  RDN, MAXF, TWO, MAXF); check_flags(MUL, RDN, MAXF, TWO, 5'b00101);
        check(MUL,  RUP, MAXF, TWO, PINF); check_flags(MUL, RUP, MAXF, TWO, 5'b00101);
        check(MUL,  RMM, MAXF, TWO, PINF); check_flags(MUL, RMM, MAXF, TWO, 5'b00101);
        check(MUL,  RNE, MINSUB, MINSUB, PZ); check_flags(MUL, RNE, MINSUB, MINSUB, 5'b00011); // 2^-298, only RUP leaves 0
        check(MUL,  RTZ, MINSUB, MINSUB, PZ); check_flags(MUL, RTZ, MINSUB, MINSUB, 5'b00011);
        check(MUL,  RDN, MINSUB, MINSUB, PZ); check_flags(MUL, RDN, MINSUB, MINSUB, 5'b00011);
        check(MUL,  RUP, MINSUB, MINSUB, MINSUB); check_flags(MUL, RUP, MINSUB, MINSUB, 5'b00011);
        check(MUL,  RMM, MINSUB, MINSUB, PZ); check_flags(MUL, RMM, MINSUB, MINSUB, 5'b00011);
        check(MUL,  RNE, 32'h80000001, MINSUB, NZ); check_flags(MUL, RNE, 32'h80000001, MINSUB, 5'b00011);
        check(MUL,  RTZ, 32'h80000001, MINSUB, NZ); check_flags(MUL, RTZ, 32'h80000001, MINSUB, 5'b00011);
        check(MUL,  RDN, 32'h80000001, MINSUB, 32'h80000001); check_flags(MUL, RDN, 32'h80000001, MINSUB, 5'b00011);
        check(MUL,  RUP, 32'h80000001, MINSUB, NZ); check_flags(MUL, RUP, 32'h80000001, MINSUB, 5'b00011);
        check(MUL,  RMM, 32'h80000001, MINSUB, NZ); check_flags(MUL, RMM, 32'h80000001, MINSUB, 5'b00011);
        check(MUL,  RNE, MINSUB, 32'h3F000000, PZ); check_flags(MUL, RNE, MINSUB, 32'h3F000000, 5'b00011); // 2^-150, a tie
        check(MUL,  RTZ, MINSUB, 32'h3F000000, PZ); check_flags(MUL, RTZ, MINSUB, 32'h3F000000, 5'b00011);
        check(MUL,  RDN, MINSUB, 32'h3F000000, PZ); check_flags(MUL, RDN, MINSUB, 32'h3F000000, 5'b00011);
        check(MUL,  RUP, MINSUB, 32'h3F000000, MINSUB); check_flags(MUL, RUP, MINSUB, 32'h3F000000, 5'b00011);
        check(MUL,  RMM, MINSUB, 32'h3F000000, MINSUB); check_flags(MUL, RMM, MINSUB, 32'h3F000000, 5'b00011);
        check(MUL,  RNE, 32'h00FFFFFF, 32'h3F000000, 32'h00800000); check_flags(MUL, RNE, 32'h00FFFFFF, 32'h3F000000, 5'b00011); // always tiny
        check(MUL,  RTZ, 32'h00FFFFFF, 32'h3F000000, 32'h007FFFFF); check_flags(MUL, RTZ, 32'h00FFFFFF, 32'h3F000000, 5'b00011);
        check(MUL,  RDN, 32'h00FFFFFF, 32'h3F000000, 32'h007FFFFF); check_flags(MUL, RDN, 32'h00FFFFFF, 32'h3F000000, 5'b00011);
        check(MUL,  RUP, 32'h00FFFFFF, 32'h3F000000, 32'h00800000); check_flags(MUL, RUP, 32'h00FFFFFF, 32'h3F000000, 5'b00011);
        check(MUL,  RMM, 32'h00FFFFFF, 32'h3F000000, 32'h00800000); check_flags(MUL, RMM, 32'h00FFFFFF, 32'h3F000000, 5'b00011);
        check(MUL,  RNE, 32'h00800001, 32'h3F7FFFFE, 32'h00800000); check_flags(MUL, RNE, 32'h00800001, 32'h3F7FFFFE, 5'b00001); // 2^-126 (1 - 2^-46), tiny only if rounded down
        check(MUL,  RTZ, 32'h00800001, 32'h3F7FFFFE, 32'h007FFFFF); check_flags(MUL, RTZ, 32'h00800001, 32'h3F7FFFFE, 5'b00011);
        check(MUL,  RDN, 32'h00800001, 32'h3F7FFFFE, 32'h007FFFFF); check_flags(MUL, RDN, 32'h00800001, 32'h3F7FFFFE, 5'b00011);
        check(MUL,  RUP, 32'h00800001, 32'h3F7FFFFE, 32'h00800000); check_flags(MUL, RUP, 32'h00800001, 32'h3F7FFFFE, 5'b00001);
        check(MUL,  RMM, 32'h00800001, 32'h3F7FFFFE, 32'h00800000); check_flags(MUL, RMM, 32'h00800001, 32'h3F7FFFFE, 5'b00001);
        check(MUL,  RNE, 32'h80800001, 32'h3F7FFFFE, 32'h80800000); check_flags(MUL, RNE, 32'h80800001, 32'h3F7FFFFE, 5'b00001);
        check(MUL,  RTZ, 32'h80800001, 32'h3F7FFFFE, 32'h807FFFFF); check_flags(MUL, RTZ, 32'h80800001, 32'h3F7FFFFE, 5'b00011);
        check(MUL,  RDN, 32'h80800001, 32'h3F7FFFFE, 32'h80800000); check_flags(MUL, RDN, 32'h80800001, 32'h3F7FFFFE, 5'b00001);
        check(MUL,  RUP, 32'h80800001, 32'h3F7FFFFE, 32'h807FFFFF); check_flags(MUL, RUP, 32'h80800001, 32'h3F7FFFFE, 5'b00011);
        check(MUL,  RMM, 32'h80800001, 32'h3F7FFFFE, 32'h80800000); check_flags(MUL, RMM, 32'h80800001, 32'h3F7FFFFE, 5'b00001);
        check(DIV,  RNE, ONE, 32'h40400000, 32'h3EAAAAAB); check_flags(DIV, RNE, ONE, 32'h40400000, 5'b00001); // 1/3
        check(DIV,  RTZ, ONE, 32'h40400000, 32'h3EAAAAAA); check_flags(DIV, RTZ, ONE, 32'h40400000, 5'b00001);
        check(DIV,  RDN, ONE, 32'h40400000, 32'h3EAAAAAA); check_flags(DIV, RDN, ONE, 32'h40400000, 5'b00001);
        check(DIV,  RUP, ONE, 32'h40400000, 32'h3EAAAAAB); check_flags(DIV, RUP, ONE, 32'h40400000, 5'b00001);
        check(DIV,  RMM, ONE, 32'h40400000, 32'h3EAAAAAB); check_flags(DIV, RMM, ONE, 32'h40400000, 5'b00001);
        check(DIV,  RNE, MONE, 32'h40400000, 32'hBEAAAAAB); check_flags(DIV, RNE, MONE, 32'h40400000, 5'b00001); // -1/3
        check(DIV,  RTZ, MONE, 32'h40400000, 32'hBEAAAAAA); check_flags(DIV, RTZ, MONE, 32'h40400000, 5'b00001);
        check(DIV,  RDN, MONE, 32'h40400000, 32'hBEAAAAAB); check_flags(DIV, RDN, MONE, 32'h40400000, 5'b00001);
        check(DIV,  RUP, MONE, 32'h40400000, 32'hBEAAAAAA); check_flags(DIV, RUP, MONE, 32'h40400000, 5'b00001);
        check(DIV,  RMM, MONE, 32'h40400000, 32'hBEAAAAAB); check_flags(DIV, RMM, MONE, 32'h40400000, 5'b00001);
        check(DIV,  RNE, MINSUB, MAXF, PZ); check_flags(DIV, RNE, MINSUB, MAXF, 5'b00011); // far below the subnormal range
        check(DIV,  RTZ, MINSUB, MAXF, PZ); check_flags(DIV, RTZ, MINSUB, MAXF, 5'b00011);
        check(DIV,  RDN, MINSUB, MAXF, PZ); check_flags(DIV, RDN, MINSUB, MAXF, 5'b00011);
        check(DIV,  RUP, MINSUB, MAXF, MINSUB); check_flags(DIV, RUP, MINSUB, MAXF, 5'b00011);
        check(DIV,  RMM, MINSUB, MAXF, PZ); check_flags(DIV, RMM, MINSUB, MAXF, 5'b00011);
        check(DIV,  RNE, MAXF, 32'hBF000000, NINF); check_flags(DIV, RNE, MAXF, 32'hBF000000, 5'b00101);
        check(DIV,  RTZ, MAXF, 32'hBF000000, 32'hFF7FFFFF); check_flags(DIV, RTZ, MAXF, 32'hBF000000, 5'b00101);
        check(DIV,  RDN, MAXF, 32'hBF000000, NINF); check_flags(DIV, RDN, MAXF, 32'hBF000000, 5'b00101);
        check(DIV,  RUP, MAXF, 32'hBF000000, 32'hFF7FFFFF); check_flags(DIV, RUP, MAXF, 32'hBF000000, 5'b00101);
        check(DIV,  RMM, MAXF, 32'hBF000000, NINF); check_flags(DIV, RMM, MAXF, 32'hBF000000, 5'b00101);
        check(DIV,  RNE, MAXF, 32'h3F000000, PINF); check_flags(DIV, RNE, MAXF, 32'h3F000000, 5'b00101);
        check(DIV,  RTZ, MAXF, 32'h3F000000, MAXF); check_flags(DIV, RTZ, MAXF, 32'h3F000000, 5'b00101);
        check(DIV,  RDN, MAXF, 32'h3F000000, MAXF); check_flags(DIV, RDN, MAXF, 32'h3F000000, 5'b00101);
        check(DIV,  RUP, MAXF, 32'h3F000000, PINF); check_flags(DIV, RUP, MAXF, 32'h3F000000, 5'b00101);
        check(DIV,  RMM, MAXF, 32'h3F000000, PINF); check_flags(DIV, RMM, MAXF, 32'h3F000000, 5'b00101);
        check(DIV,  RTZ, ONE, PZ, PINF); check_flags(DIV, RTZ, ONE, PZ, 5'b01000); // exact infinity, not an overflow
        check(DIV,  RUP, ONE, NZ, NINF); check_flags(DIV, RUP, ONE, NZ, 5'b01000);
        check(SQRT, RNE, TWO, PZ, 32'h3FB504F3); check_flags(SQRT, RNE, TWO, PZ, 5'b00001);
        check(SQRT, RTZ, TWO, PZ, 32'h3FB504F3); check_flags(SQRT, RTZ, TWO, PZ, 5'b00001);
        check(SQRT, RDN, TWO, PZ, 32'h3FB504F3); check_flags(SQRT, RDN, TWO, PZ, 5'b00001);
        check(SQRT, RUP, TWO, PZ, 32'h3FB504F4); check_flags(SQRT, RUP, TWO, PZ, 5'b00001);
        check(SQRT, RMM, TWO, PZ, 32'h3FB504F3); check_flags(SQRT, RMM, TWO, PZ, 5'b00001);
        check(SQRT, RNE, 32'h3F7FFFFF, PZ, 32'h3F7FFFFF); check_flags(SQRT, RNE, 32'h3F7FFFFF, PZ, 5'b00001); // RUP carries into the exponent
        check(SQRT, RTZ, 32'h3F7FFFFF, PZ, 32'h3F7FFFFF); check_flags(SQRT, RTZ, 32'h3F7FFFFF, PZ, 5'b00001);
        check(SQRT, RDN, 32'h3F7FFFFF, PZ, 32'h3F7FFFFF); check_flags(SQRT, RDN, 32'h3F7FFFFF, PZ, 5'b00001);
        check(SQRT, RUP, 32'h3F7FFFFF, PZ, ONE); check_flags(SQRT, RUP, 32'h3F7FFFFF, PZ, 5'b00001);
        check(SQRT, RMM, 32'h3F7FFFFF, PZ, 32'h3F7FFFFF); check_flags(SQRT, RMM, 32'h3F7FFFFF, PZ, 5'b00001);
        check(SQRT, RDN, NZ, PZ, NZ); check_flags(SQRT, RDN, NZ, PZ, 5'b00000);
        check(SQRT, RUP, 32'h40800000, PZ, TWO); check_flags(SQRT, RUP, 32'h40800000, PZ, 5'b00000); // exact
        check(MUL,  5, ONE, 32'hBF800001, 32'hBF800001); check_flags(MUL, 5, ONE, 32'hBF800001, 5'b00000); // reserved rm
        check(DIV,  6, ONE, 32'h40400000, 32'h3EAAAAAB); check_flags(DIV, 6, ONE, 32'h40400000, 5'b00001); // reserved rm is RNE

        // --- subnormal product whose sticky bits are shifted out
        check(MUL,  RNE, 32'h1C800035, 32'h1CC39FAF, 32'h0000030F);

        // --- fused multiply-add
        check_fma(MADD,  RNE, 32'h3F800001, 32'h3F800001, 32'hBF800002, 32'h28800000, 5'b00000); // 2^-46, a separate multiply and add gives 0
        check_fma(MSUB,  RNE, 32'h3F800001, 32'h3F800001, 32'h3F800002, 32'h28800000, 5'b00000);
        check_fma(NMSUB, RNE, 32'h3F800001, 32'h3F800001, 32'h3F800002, 32'hA8800000, 5'b00000);
        check_fma(NMADD, RNE, 32'h3F800001, 32'h3F800001, 32'hBF800002, 32'hA8800000, 5'b00000);
        check_fma(MADD,  RNE, TWO, 32'h40400000, ONE, 32'h40E00000, 5'b00000);
        check_fma(MSUB,  RNE, TWO, 32'h40400000, ONE, 32'h40A00000, 5'b00000);
        check_fma(NMSUB, RNE, TWO, 32'h40400000, ONE, 32'hC0A00000, 5'b00000);
        check_fma(NMADD, RNE, TWO, 32'h40400000, ONE, 32'hC0E00000, 5'b00000);
        check_fma(MADD,  RNE, ONE, ONE, MONE, PZ, 5'b00000); // exact cancellation
        check_fma(MSUB,  RNE, TWO, ONE, TWO, PZ, 5'b00000);
        check_fma(NMADD, RNE, ONE, ONE, MONE, PZ, 5'b00000);
        check_fma(MADD,  RNE, PZ, ONE, NZ, PZ, 5'b00000); // +0 + -0
        check_fma(NMSUB, RNE, PZ, ONE, PZ, PZ, 5'b00000);
        check_fma(MADD,  RNE, NZ, ONE, NZ, NZ, 5'b00000);
        check_fma(NMADD, RNE, PZ, ONE, PZ, NZ, 5'b00000);
        check_fma(MADD,  RTZ, ONE, ONE, MONE, PZ, 5'b00000); // exact cancellation
        check_fma(MSUB,  RTZ, TWO, ONE, TWO, PZ, 5'b00000);
        check_fma(NMADD, RTZ, ONE, ONE, MONE, PZ, 5'b00000);
        check_fma(MADD,  RTZ, PZ, ONE, NZ, PZ, 5'b00000); // +0 + -0
        check_fma(NMSUB, RTZ, PZ, ONE, PZ, PZ, 5'b00000);
        check_fma(MADD,  RTZ, NZ, ONE, NZ, NZ, 5'b00000);
        check_fma(NMADD, RTZ, PZ, ONE, PZ, NZ, 5'b00000);
        check_fma(MADD,  RDN, ONE, ONE, MONE, NZ, 5'b00000); // exact cancellation
        check_fma(MSUB,  RDN, TWO, ONE, TWO, NZ, 5'b00000);
        check_fma(NMADD, RDN, ONE, ONE, MONE, NZ, 5'b00000);
        check_fma(MADD,  RDN, PZ, ONE, NZ, NZ, 5'b00000); // +0 + -0
        check_fma(NMSUB, RDN, PZ, ONE, PZ, NZ, 5'b00000);
        check_fma(MADD,  RDN, NZ, ONE, NZ, NZ, 5'b00000);
        check_fma(NMADD, RDN, PZ, ONE, PZ, NZ, 5'b00000);
        check_fma(MADD,  RUP, ONE, ONE, MONE, PZ, 5'b00000); // exact cancellation
        check_fma(MSUB,  RUP, TWO, ONE, TWO, PZ, 5'b00000);
        check_fma(NMADD, RUP, ONE, ONE, MONE, PZ, 5'b00000);
        check_fma(MADD,  RUP, PZ, ONE, NZ, PZ, 5'b00000); // +0 + -0
        check_fma(NMSUB, RUP, PZ, ONE, PZ, PZ, 5'b00000);
        check_fma(MADD,  RUP, NZ, ONE, NZ, NZ, 5'b00000);
        check_fma(NMADD, RUP, PZ, ONE, PZ, NZ, 5'b00000);
        check_fma(MADD,  RMM, ONE, ONE, MONE, PZ, 5'b00000); // exact cancellation
        check_fma(MSUB,  RMM, TWO, ONE, TWO, PZ, 5'b00000);
        check_fma(NMADD, RMM, ONE, ONE, MONE, PZ, 5'b00000);
        check_fma(MADD,  RMM, PZ, ONE, NZ, PZ, 5'b00000); // +0 + -0
        check_fma(NMSUB, RMM, PZ, ONE, PZ, PZ, 5'b00000);
        check_fma(MADD,  RMM, NZ, ONE, NZ, NZ, 5'b00000);
        check_fma(NMADD, RMM, PZ, ONE, PZ, NZ, 5'b00000);
        check_fma(MADD,  RNE, PZ, TWO, MONE, MONE, 5'b00000); // zero product
        check_fma(MSUB,  RNE, TWO, NZ, ONE, MONE, 5'b00000);
        check_fma(MADD,  RNE, TWO, TWO, PZ, 32'h40800000, 5'b00000); // zero addend
        check_fma(MADD,  RNE, TWO, 32'hC0000000, PZ, 32'hC0800000, 5'b00000);
        check_fma(MADD,  RNE, MINSUB, 32'h3F000000, PZ, PZ, 5'b00011); // 2^-150
        check_fma(MADD,  RUP, MINSUB, 32'h3F000000, NZ, MINSUB, 5'b00011);
        check_fma(MADD,  RNE, PINF, ONE, NINF, QNAN, 5'b10000); // inf - inf
        check_fma(MSUB,  RNE, PINF, ONE, PINF, QNAN, 5'b10000);
        check_fma(NMSUB, RNE, PINF, ONE, PINF, QNAN, 5'b10000);
        check_fma(NMADD, RNE, PINF, ONE, NINF, QNAN, 5'b10000);
        check_fma(MADD,  RNE, PINF, ONE, PINF, PINF, 5'b00000);
        check_fma(NMADD, RNE, PINF, ONE, PINF, NINF, 5'b00000);
        check_fma(NMSUB, RNE, TWO, NINF, ONE, PINF, 5'b00000);
        check_fma(MSUB,  RNE, ONE, ONE, PINF, NINF, 5'b00000); // infinite addend
        check_fma(MADD,  RNE, PZ, ONE, NINF, NINF, 5'b00000);
        check_fma(MADD,  RNE, PINF, PZ, ONE, QNAN, 5'b10000); // inf * 0
        check_fma(MADD,  RNE, NZ, PINF, QNAN, QNAN, 5'b10000); // inf * 0 is invalid even with a quiet NaN addend
        check_fma(MADD,  RNE, QNAN, ONE, ONE, QNAN, 5'b00000);
        check_fma(MADD,  RNE, ONE, QNAN, ONE, QNAN, 5'b00000);
        check_fma(MADD,  RNE, ONE, ONE, QNAN, QNAN, 5'b00000);
        check_fma(MADD,  RNE, SNAN, ONE, ONE, QNAN, 5'b10000);
        check_fma(MADD,  RNE, ONE, SNAN, ONE, QNAN, 5'b10000);
        check_fma(NMADD, RNE, ONE, ONE, SNAN, QNAN, 5'b10000);
        check_fma(MADD,  RNE, PINF, QNAN, NINF, QNAN, 5'b00000);
        check_fma(MADD,  RNE, QNAN, PZ, PINF, QNAN, 5'b00000);
        check_fma(MADD,  RNE, ONE, 32'h33800000, ONE, ONE, 5'b00001); // tie
        check_fma(MADD,  RTZ, ONE, 32'h33800000, ONE, ONE, 5'b00001); // tie
        check_fma(MADD,  RDN, ONE, 32'h33800000, ONE, ONE, 5'b00001); // tie
        check_fma(MADD,  RUP, ONE, 32'h33800000, ONE, 32'h3F800001, 5'b00001); // tie
        check_fma(MADD,  RMM, ONE, 32'h33800000, ONE, 32'h3F800001, 5'b00001); // tie
        check_fma(MADD,  RNE, 32'h3F800001, 32'h33800000, ONE, 32'h3F800001, 5'b00001); // just above the tie
        check_fma(MADD,  RMM, 32'h3F7FFFFF, 32'h33800000, ONE, ONE, 5'b00001); // just below the tie
        check_fma(NMSUB, RNE, 32'h00800000, 32'h00800000, ONE, ONE, 5'b00001); // 1 - tiny
        check_fma(NMSUB, RTZ, 32'h00800000, 32'h00800000, ONE, 32'h3F7FFFFF, 5'b00001); // 1 - tiny
        check_fma(NMSUB, RDN, 32'h00800000, 32'h00800000, ONE, 32'h3F7FFFFF, 5'b00001); // 1 - tiny
        check_fma(NMSUB, RUP, 32'h00800000, 32'h00800000, ONE, ONE, 5'b00001); // 1 - tiny
        check_fma(NMSUB, RMM, 32'h00800000, 32'h00800000, ONE, ONE, 5'b00001); // 1 - tiny
        check_fma(MADD,  RNE, ONE, ONE, MINSUB, ONE, 5'b00001); // 1 + tiny
        check_fma(MADD,  RTZ, ONE, ONE, MINSUB, ONE, 5'b00001); // 1 + tiny
        check_fma(MADD,  RDN, ONE, ONE, MINSUB, ONE, 5'b00001); // 1 + tiny
        check_fma(MADD,  RUP, ONE, ONE, MINSUB, 32'h3F800001, 5'b00001); // 1 + tiny
        check_fma(MADD,  RMM, ONE, ONE, MINSUB, ONE, 5'b00001); // 1 + tiny
        check_fma(MSUB,  RTZ, ONE, ONE, MINSUB, 32'h3F7FFFFF, 5'b00001);
        check_fma(MSUB,  RUP, ONE, ONE, MINSUB, ONE, 5'b00001);
        check_fma(MADD,  RNE, MINSUB, 32'h7F000000, 32'h28800000, 32'h34800000, 5'b00001); // subnormal multiplicand, tie
        check_fma(MADD,  RUP, MINSUB, 32'h7F000000, 32'h28800000, 32'h34800001, 5'b00001);
        check_fma(MADD,  RNE, 32'h7F000000, MINSUB, 32'h28800001, 32'h34800001, 5'b00001);
        check_fma(MADD,  RNE, MAXF, TWO, ONE, PINF, 5'b00101); // overflow
        check_fma(MADD,  RTZ, MAXF, TWO, ONE, MAXF, 5'b00101); // overflow
        check_fma(MADD,  RDN, MAXF, TWO, ONE, MAXF, 5'b00101); // overflow
        check_fma(MADD,  RUP, MAXF, TWO, ONE, PINF, 5'b00101); // overflow
        check_fma(MADD,  RMM, MAXF, TWO, ONE, PINF, 5'b00101); // overflow
        check_fma(NMADD, RNE, MAXF, TWO, ONE, NINF, 5'b00101);
        check_fma(NMADD, RTZ, MAXF, TWO, ONE, 32'hFF7FFFFF, 5'b00101);
        check_fma(NMADD, RDN, MAXF, TWO, ONE, NINF, 5'b00101);
        check_fma(NMADD, RUP, MAXF, TWO, ONE, 32'hFF7FFFFF, 5'b00101);
        check_fma(NMADD, RMM, MAXF, TWO, ONE, NINF, 5'b00101);
        check_fma(MSUB,  RNE, MAXF, TWO, MAXF, MAXF, 5'b00000); // 2 * MAX - MAX does not overflow
        check_fma(MSUB,  RNE, 32'h00800000, ONE, MINSUB, 32'h007FFFFF, 5'b00000); // exact subnormal
        check_fma(NMSUB, RNE, 32'h00000001, 32'h3E800000, 32'h00800000, 32'h00800000, 5'b00001); // 2^-126 - 2^-151 is a tie with 24 bits and rounds up to 2^-126: not tiny
        check_fma(NMSUB, RUP, 32'h00800000, 32'h00800000, 32'h00800000, 32'h00800000, 5'b00001); // not tiny after rounding
        check_fma(NMSUB, RDN, 32'h00800000, 32'h00800000, 32'h00800000, 32'h007FFFFF, 5'b00011);
        check_fma(NMSUB, RNE, 32'h00800000, 32'h00800000, 32'h00800000, 32'h00800000, 5'b00001);
        check_fma(MADD,  RUP, 32'h00800000, 32'h00800000, PZ, MINSUB, 5'b00011); // far below the range
        check_fma(NMSUB, RDN, 32'h00800000, 32'h00800000, NZ, 32'h80000001, 5'b00011);
        check_fma(MADD,  RNE, 32'h00800000, 32'h00800000, PZ, PZ, 5'b00011);
        check_fma(MADD,  RTZ, 32'h00800000, 32'h00800000, MINSUB, MINSUB, 5'b00011);
        check_fma(MADD,  RUP, 32'h00800000, 32'h00800000, MINSUB, 32'h00000002, 5'b00011);
        check_fma(MADD,  5, ONE, 32'h33800000, ONE, ONE, 5'b00001); // reserved rm is RNE
        // product with few bits (subnormal operand) and an addend far below it: only a sticky bit
        check_fma(MADD,  RNE, MINSUB, 32'h7F000000, 32'h1B800000, 32'h34800000, 5'b00001);
        check_fma(MADD,  RUP, MINSUB, 32'h7F000000, 32'h1B800000, 32'h34800001, 5'b00001);
        check_fma(MSUB,  RNE, MINSUB, 32'h7F000000, 32'h1B800000, 32'h34800000, 5'b00001);
        check_fma(MSUB,  RTZ, MINSUB, 32'h7F000000, 32'h1B800000, 32'h347FFFFF, 5'b00001);
        check_fma(MADD,  RUP, MINSUB, 32'h7F000000, MINSUB, 32'h34800001, 5'b00001);

        $display("Directed: %0d passed, %0d failed", passed, failed);

        // --- random vectors from the C reference model
        n_vec = 0; f_vec = 0;
        if (!$value$plusargs("vectors=%s", vec_file)) vec_file = "fp_ref/fpu_vectors.txt";
        fd = $fopen(vec_file, "r");
        if (fd == 0) begin
            failed = failed + 1;
            $display("FAIL: %0s not found, random vectors not run", vec_file);
        end
        else begin
            while ($fscanf(fd, "%h %h %h %h %h %h %h\n", v_op, v_rm, v_a, v_b, v_c, v_e, v_f) == 7) begin
                fpOp = v_op[4:0]; rm = v_rm[2:0]; A = v_a; B = v_b; C = v_c;
                run;
                if (Result !== v_e || Flags !== v_f) begin
                    f_vec = f_vec + 1;
                    if (f_vec <= 20) $display("FAIL(vec): op=%0d rm=%0d A=%h B=%h C=%h -> %h flags=%b | Expected: %h %b", fpOp, rm, A, B, C, Result, Flags, v_e, v_f);
                end
                n_vec = n_vec + 1;
            end
            $display("Random  : %0d vectors, %0d failed", n_vec, f_vec);
            failed = failed + f_vec;
            passed = passed + n_vec - f_vec;

            // --- back to back through the multiply-add pipeline
            code = $rewind(fd);
            n_vec = 0; f_vec = 0; head = 0; tail = 0; more = 1; have = 0; cycles = 0;
            while (more || have || head != tail) begin
                while (more && !have) begin
                    if ($fscanf(fd, "%h %h %h %h %h %h %h\n", v_op, v_rm, v_a, v_b, v_c, v_e, v_f) == 7)
                        have = (v_op >= 1 && v_op <= 3) || v_op == 17 || v_op == 18 || v_op >= 21;
                    else more = 0;
                end
                @(negedge clk);
                cycles = cycles + 1;
                ma_grant = (n_vec % 512 < 256) ? 1'b1 : ($random % 3 == 0); // full speed, then a busy write port
                fma_start = 0;
                #1;
                if (valid[2] && ma_grant) begin
                    if ({m_rd, m_res, m_flg} !== q[tail % 8]) begin
                        f_vec = f_vec + 1;
                        if (f_vec <= 20) $display("FAIL(stream %0d): %h rd=%h flags=%b | Expected: %h", tail, m_res, m_rd, m_flg, q[tail % 8]);
                    end
                    tail = tail + 1;
                end
                if (have && (valid != 3'b111 || ma_grant)) begin
                    fpOp = v_op[4:0]; rm = v_rm[2:0]; A = v_a; B = v_b; C = v_c; rd = n_vec[5:0];
                    q[head % 8] = {rd, v_e, v_f};
                    fma_start = 1; have = 0; head = head + 1; n_vec = n_vec + 1;
                end
            end
            $fclose(fd);
            $display("Stream  : %0d vectors in %0d cycles, %0d failed", n_vec, cycles, f_vec);
            failed = failed + f_vec;
            passed = passed + n_vec - f_vec;
        end

        $display("\nFPU TEST SUMMARY");
        $display("Total tests : %0d", passed + failed);
        $display("Failed      : %0d", failed);
        if (failed == 0) $display("ALL TESTS PASSED");
        $finish;
    end

endmodule
