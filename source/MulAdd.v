//====================================================
// Project     : RV32IMF 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v2.0
// First Updated: 21-12-2026
//
// Description:
// - Pipelined multiplier and fused multiply-add, one 33 x 33 multiplier and one adder.
//   MUL* use EX and M2 (result at the end of MEM). FADD, FSUB, FMUL, FMA and FCVT.S.W[U]
//   use EX to M4 and round once. FADD is A * 1 + B, FMUL is A * B + 0, FCVT is |A| * 1 + 0.
// - EX: Booth partial products, carry-save. M2: addend alignment, addition.
//   M3: normalising. M4: rounding, waits for a free MEM/WB slot.
// - FDIV and FSQRT results from divsqrt enter M2 as a finished product, so they
//   are normalised and rounded here too.
// - The 48-bit product sits at the bottom of a 78-bit window, the addend is
//   shifted right from the top, bits below the window only give the sticky bit.
//
// Changes:
// - Carry-save multiplier, two-operand adders, MSB-first normalising shift and
//   rounding carry in parallel, for a shorter clock period  -  21-12-2026
// - Product and addend added in one step (4 cycles instead of 5), also used by
//   MUL, FCVT.S.W[U], FDIV and FSQRT  -  23-12-2026
//====================================================

module muladd(
    input clk, reset,
    input mul_start, fma_start,       //instruction leaves EX this cycle
    input isFP,                       //FP operation in EX
    input [4:0] ALUControl, fpOp,
    input [2:0] rm,
    input [31:0] A, B, C,
    input [5:0] rd_in,
    input div_valid,                  //FDIV or FSQRT result waits for M2
    input [28:0] div_man,             //quotient or root, the lowest bit is the sticky bit
    input signed [10:0] div_exp,
    input div_sig, div_nan, div_inf, div_nv, div_dz,
    input [2:0] div_rm,
    input [5:0] div_rd,
    output div_ready,                 //it enters M2 this cycle
    input grant,                      //M4 result is taken by MEM/WB
    output [31:0] mul_result,         //valid while the MUL is in MEM
    output [2:0] valid,               //{M4, M3, M2}
    output [5:0] rd_M2, rd_M3, rd_M4,
    output [31:0] Result,
    output [4:0] Flags                //{NV, DZ, OF, UF, NX}
);

//ALU and FPU operations used here (same encoding as ControlUnit)
localparam MUL = 5'b01111, MULH = 5'b10000, MULHSU = 5'b10001;
localparam FP_ADD = 5'd1, FP_SUB = 5'd2, FP_MUL = 5'd3, FP_CVT_SW = 5'd17, FP_CVT_SWU = 5'd18, FP_MSUB = 5'd22, FP_NMSUB = 5'd23, FP_NMADD = 5'd24;
localparam RTZ = 3'b001, RDN = 3'b010, RUP = 3'b011, RMM = 3'b100; //anything else is RNE

//EX: operands
wire isAdd, isMul, isCvt, A_neg;
wire [31:0] fA, fB, fC;
assign isAdd = (fpOp == FP_ADD || fpOp == FP_SUB);
assign isMul = (fpOp == FP_MUL);
assign isCvt = (fpOp == FP_CVT_SW || fpOp == FP_CVT_SWU);
assign A_neg = (fpOp == FP_CVT_SW) && A[31]; //a negative integer is multiplied by -1

assign fA = {A[31] ^ (fpOp == FP_NMSUB || fpOp == FP_NMADD), A[30:0]};
assign fB = isAdd ? 32'h3F800000 : B;
assign fC = isAdd ? {B[31] ^ (fpOp == FP_SUB), B[30:0]} :
            isMul ? {A[31] ^ B[31], 31'b0} : //zero with the sign of the product
            isCvt ? {A_neg, 31'b0} :
            {C[31] ^ (fpOp == FP_MSUB || fpOp == FP_NMADD), C[30:0]};

//special cases, a zero product or addend needs none
wire A_max, B_max, C_max, A_nan, B_nan, C_nan, A_zero, B_zero, p_inf, c_inf, inv, snan, p_sig;
assign A_max = &fA[30:23] && !isCvt;
assign B_max = &fB[30:23] && !isCvt;
assign C_max = &fC[30:23];
assign A_nan = A_max && |fA[22:0];
assign B_nan = B_max && |fB[22:0];
assign C_nan = C_max && |fC[22:0];
assign A_zero = ~|fA[30:0] && !isCvt;
assign B_zero = ~|fB[30:0] && !isCvt;
assign p_inf = (A_max && !A_nan) || (B_max && !B_nan);
assign c_inf = C_max && !C_nan;
assign p_sig = isCvt ? A_neg : (fA[31] ^ fB[31]);
assign snan = (A_nan && !fA[22]) || (B_nan && !fB[22]) || (C_nan && !fC[22]);
assign inv = (p_inf && (A_zero || B_zero)) ||                                         //inf * 0, also if C is a quiet NaN
             (p_inf && !A_nan && !B_nan && c_inf && (fA[31] ^ fB[31] ^ fC[31]));      //inf - inf

//exponents, the exponent field 0 counts as 1. p_exp belongs to the lowest bit of the product
wire signed [10:0] A_exp, B_exp, C_exp, p_exp;
assign A_exp = {3'b0, fA[30:24], fA[23] | ~|fA[30:23]};
assign B_exp = {3'b0, fB[30:24], fB[23] | ~|fB[30:23]};
assign C_exp = {3'b0, fC[30:24], fC[23] | ~|fC[30:23]};
assign p_exp = isCvt ? 11'sd150 : A_exp + B_exp - 11'sd150;

//33 x 33 signed multiplier: radix-4 Booth, 17 partial products + corrections, 5 levels of carry-save adders
//here, the 6th one in M2 where it is done before the addend is aligned.
//The partial products are sign-extended to the adder width of M2
localparam W = 75;
wire [32:0] mA, mB;
assign mA = !isFP ? {A[31] && (ALUControl == MULH || ALUControl == MULHSU), A} :
            isCvt ? {A_neg, A} : {9'b0, |fA[30:23], fA[22:0]};
assign mB = !isFP ? {B[31] && (ALUControl == MULH), B} :
            isCvt ? {{32{A_neg}}, 1'b1} : {9'b0, |fB[30:23], fB[22:0]};

function [2*W-1:0] csa; //{sum, carry}
    input [W-1:0] a, b, c;
    csa = {a ^ b ^ c, (((a ^ b) & c) | (~(a ^ b) & a)) << 1};
endfunction

wire [W-1:0] Aw, corr;
wire [33:0] B34;
wire [W*18-1:0] l0;
wire [W*12-1:0] l1;
wire [W*8-1:0] l2;
wire [W*6-1:0] l3;
wire [W*4-1:0] l4;
wire [W*3-1:0] l5;
assign Aw = {{(W-33){mA[32]}}, mA};
assign B34 = {mB[32], mB};

genvar g;
generate
    for(g = 0; g < 17; g = g + 1) begin : BOOTH
        wire b2, b1, b0, one, two;
        wire [W-1:0] mag;
        assign b2 = B34[2*g+1];
        assign b1 = B34[2*g];
        if(g == 0) assign b0 = 1'b0; else assign b0 = B34[2*g-1];
        assign one = b1 ^ b0;
        assign two = (b2 & ~b1 & ~b0) | (~b2 & b1 & b0);
        assign mag = one ? Aw : two ? {Aw[W-2:0], 1'b0} : {W{1'b0}};
        assign l0[W*g +: W] = (mag ^ {W{b2}}) << (2*g); //negative: inverted here, +1 in corr
        assign corr[2*g] = b2;
        assign corr[2*g+1] = 1'b0;
    end
    for(g = 0; g < 6; g = g + 1) begin : L1
        assign l1[2*W*g +: 2*W] = csa(l0[3*W*g +: W], l0[3*W*g+W +: W], l0[3*W*g+2*W +: W]);
    end
    for(g = 0; g < 4; g = g + 1) begin : L2
        assign l2[2*W*g +: 2*W] = csa(l1[3*W*g +: W], l1[3*W*g+W +: W], l1[3*W*g+2*W +: W]);
    end
    for(g = 0; g < 2; g = g + 1) begin : L3
        assign l3[2*W*g +: 2*W] = csa(l2[3*W*g +: W], l2[3*W*g+W +: W], l2[3*W*g+2*W +: W]);
    end
    for(g = 0; g < 2; g = g + 1) begin : L4
        assign l4[2*W*g +: 2*W] = csa(l3[3*W*g +: W], l3[3*W*g+W +: W], l3[3*W*g+2*W +: W]);
    end
endgenerate
assign corr[W-1:34] = 0;
assign l0[W*17 +: W] = corr;
assign l3[W*4 +: 2*W] = l2[W*6 +: 2*W];
assign l5[0 +: 2*W] = csa(l4[0 +: W], l4[W +: W], l4[2*W +: W]);
assign l5[2*W +: W] = l4[3*W +: W];

//M2: alignment and addition
wire start, go_M2, go_M3; //the stage can hand over its operation
reg v_M2, v_M3, v_M4;

reg [W-1:0] p0_M2, p1_M2, p2_M2; //the product is the sum of the three
reg mul_low;
reg [23:0] C24_M2;
reg signed [10:0] lim_M2; //normalising shift that reaches the smallest exponent
reg [6:0] sh_M2;
reg isSub_M2, P_sig_M2, nan_M2, inf_M2, inf_sig_M2, nv_M2, dz_M2;
reg [2:0] rm_M2;
reg [5:0] rd2;

//A quotient only enters when the stages behind have a free place, so that M2 is empty again
//for an instruction that is in ID now
assign start = mul_start || fma_start;

//The addend starts 50 bits above the product and is shifted right by rs
wire signed [10:0] rs, div_rs;
wire C_far, C_low;
assign rs = A_exp + B_exp - C_exp - 11'sd100;
assign C_far = !isCvt && (rs[10] || A_zero || B_zero); //the product is only a sticky bit
assign C_low = isCvt || rs > 11'sd77;                  //the addend is only a sticky bit
assign div_rs = div_exp + 11'sd49;
assign div_ready = div_valid && !start && !v_M2 && !(v_M3 && v_M4);

always @(posedge clk) begin
    if(start) begin
        p0_M2 <= l5[0 +: W];
        p1_M2 <= l5[W +: W];
        p2_M2 <= l5[2*W +: W];
        mul_low <= (ALUControl == MUL);
        C24_M2 <= isFP ? {|fC[30:23], fC[22:0]} : 24'b0;
        lim_M2 <= C_far ? C_exp : p_exp + 11'sd50;
        sh_M2 <= C_far ? 7'd0 : C_low ? 7'd77 : rs[6:0];
        isSub_M2 <= isFP && (p_sig ^ fC[31]);
        P_sig_M2 <= p_sig;
        nan_M2 <= A_nan || B_nan || C_nan || inv;
        inf_M2 <= p_inf || c_inf;
        inf_sig_M2 <= p_inf ? p_sig : fC[31];
        nv_M2 <= snan || inv;
        dz_M2 <= 1'b0;
        rm_M2 <= rm;
        rd2 <= rd_in;
    end
    else if(div_ready) begin
        p0_M2 <= {{(W-29){1'b0}}, div_man};
        p1_M2 <= {W{1'b0}};
        p2_M2 <= {W{1'b0}};
        C24_M2 <= 24'b0;
        lim_M2 <= div_rs[10] ? 11'sd1 : div_exp + 11'sd50; //far below the range
        sh_M2 <= 7'd0;
        isSub_M2 <= 1'b0;
        P_sig_M2 <= div_sig;
        nan_M2 <= div_nan;
        inf_M2 <= div_inf;
        inf_sig_M2 <= div_sig;
        nv_M2 <= div_nv;
        dz_M2 <= div_dz;
        rm_M2 <= div_rm;
        rd2 <= div_rd;
    end
end

wire [100:0] C_sft;
wire [77:0] C_al, C_inv;
assign C_sft = {C24_M2, 77'b0} >> sh_M2;
assign C_al = {C_sft[100:24], |C_sft[23:0]};
assign C_inv = C_al ^ {78{isSub_M2}};

//P + C, or P - C = P + ~C + 1 and C - P = ~(P + ~C). The product has nothing in the 4 lowest bits,
//so the +1 reaches the upper bits only if ~C has ones there. The sticky bit then only selects
wire [W-1:0] ps, pc, add_s, add_c, sum0, sum1;
wire [W:0] sum1_c;
wire [78:0] res_man;
wire P_big, up;
assign {ps, pc} = csa(p0_M2, p1_M2, p2_M2);
assign add_s = ps ^ pc ^ {1'b0, C_inv[77:4]};
assign add_c = ((ps & pc) | ((ps | pc) & {1'b0, C_inv[77:4]})) << 1;
assign sum0 = add_s + add_c;
assign sum1_c = {add_s, 1'b1} + {add_c, 1'b1};
assign sum1 = sum1_c[W:1];
assign P_big = sum0[W-1];
assign up = &C_inv[3:0];
assign res_man = !isSub_M2 ? {sum0, C_inv[3:0]} :
                 !P_big    ? {1'b0, ~sum0[W-2:0], ~C_inv[3:0]} :
                             {1'b0, up ? sum1[W-2:0] : sum0[W-2:0], C_inv[3:0] + 4'd1};

assign mul_result = mul_low ? sum0[31:0] : sum0[63:32];

//M3: normalising
reg [78:0] man_M3;
reg signed [10:0] lim_M3;
reg sig_M3, isSub_M3, nan_M3, inf_M3, inf_sig_M3, nv_M3, dz_M3;
reg [2:0] rm_M3;
reg [5:0] rd3;

always @(posedge clk) begin
    if(v_M2 && go_M2) begin
        man_M3 <= res_man;
        lim_M3 <= lim_M2;
        sig_M3 <= P_sig_M2 ^ (isSub_M2 && !P_big);
        {isSub_M3, nan_M3, inf_M3, inf_sig_M3, nv_M3, dz_M3} <= {isSub_M2, nan_M2, inf_M2, inf_sig_M2, nv_M2, dz_M2};
        rm_M3 <= rm_M2;
        rd3 <= rd2;
    end
end

//a marker bit stops the shift at the smallest exponent, for subnormal results.
//highest count bit first, each step starts as soon as its count bit is known
wire [7:0] lz;
wire [78:0] marker, nrm, n6, n5, n4, n3, n2, n1;
assign marker = (lim_M3 > 11'sd78) ? 79'b0 : ({1'b1, 78'b0} >> lim_M3[6:0]);
LeadingZeroCounter #(.N(128)) LZC (.X({man_M3 | marker, 49'h1ffffffffffff}), .Y(lz));
assign n6 = lz[6] ? {man_M3[14:0], 64'b0} : man_M3;
assign n5 = lz[5] ? {n6[46:0], 32'b0} : n6;
assign n4 = lz[4] ? {n5[62:0], 16'b0} : n5;
assign n3 = lz[3] ? {n4[70:0], 8'b0} : n4;
assign n2 = lz[2] ? {n3[74:0], 4'b0} : n3;
assign n1 = lz[1] ? {n2[76:0], 2'b0} : n2;
assign nrm = lz[0] ? {n1[77:0], 1'b0} : n1;

//M4: rounding
reg [25:0] nrm_M4;  //hidden bit, mantissa, guard and one more bit
reg [8:0] low_M4;   //the 53 bits below, ORed in groups of 6
reg [10:0] exp_M4;
reg sig_M4, nan_M4, inf_M4, inf_sig_M4, nv_M4, dz_M4;
reg [2:0] rm_M4;
reg [5:0] rd4;

always @(posedge clk) begin
    if(v_M3 && go_M3) begin
        nrm_M4 <= nrm[78:53];
        low_M4 <= {|nrm[52:48], |nrm[47:42], |nrm[41:36], |nrm[35:30], |nrm[29:24], |nrm[23:18], |nrm[17:12], |nrm[11:6], |nrm[5:0]};
        exp_M4 <= lim_M3 + 11'sd1 - {3'b0, lz};
        //exact cancellation gives +0, only RDN gives -0 (IEEE 754 6.3)
        sig_M4 <= (isSub_M3 && ~|man_M3) ? (rm_M3 == RDN) : sig_M3;
        {nan_M4, inf_M4, inf_sig_M4, nv_M4, dz_M4} <= {nan_M3, inf_M3, inf_sig_M3, nv_M3, dz_M3};
        rm_M4 <= rm_M3;
        rd4 <= rd3;
    end
end

wire [10:0] exp_preRnd, r_exp;
wire [22:0] mantissa, mantissa_r;
wire rnd_g, rnd_s, ulp_g, ulp_s, carry;
reg rnd_inc, ovf_inf, ulp_inc;

assign exp_preRnd = nrm_M4[25] ? exp_M4 : 11'd0; //subnormal or 0
assign mantissa = nrm_M4[24:2];
assign rnd_g = nrm_M4[1];
assign rnd_s = nrm_M4[0] | ulp_s;
//tininess after rounding: rounding to 24 bits without exponent limit may reach the smallest normal
assign ulp_g = nrm_M4[0];
assign ulp_s = |low_M4;

//rounding increment and overflow result (MAX or infinity) for each rounding mode
always @(*) begin
    case(rm_M4)
        RTZ:     begin rnd_inc = 1'b0; ovf_inf = 1'b0; ulp_inc = 1'b0; end
        RDN:     begin rnd_inc = sig_M4 & (rnd_g | rnd_s); ovf_inf = sig_M4; ulp_inc = sig_M4 & (ulp_g | ulp_s); end
        RUP:     begin rnd_inc = ~sig_M4 & (rnd_g | rnd_s); ovf_inf = ~sig_M4; ulp_inc = ~sig_M4 & (ulp_g | ulp_s); end
        RMM:     begin rnd_inc = rnd_g; ovf_inf = 1'b1; ulp_inc = ulp_g; end
        default: begin rnd_inc = rnd_g & (rnd_s | mantissa[0]); ovf_inf = 1'b1; ulp_inc = ulp_g; end
    endcase
end

//carry out only for an all ones mantissa, so exponent and overflow are known in parallel
assign mantissa_r = mantissa + {22'b0, rnd_inc};
assign carry = rnd_inc & (&mantissa);
assign r_exp = carry ? exp_preRnd + 11'd1 : exp_preRnd;

wire ovf, tiny, inexact;
assign ovf = carry ? (exp_preRnd >= 11'd254) : (exp_preRnd >= 11'd255);
assign tiny = ~nrm_M4[25] & ~((&mantissa) & rnd_g & ulp_inc);
assign inexact = rnd_g | rnd_s;

assign Result = nan_M4 ? 32'h7FC00000 :
                inf_M4 ? {inf_sig_M4, 8'hFF, 23'b0} :
                ovf    ? {sig_M4, {7{1'b1}}, ovf_inf, {23{~ovf_inf}}} :
                {sig_M4, r_exp[7:0], mantissa_r};
assign Flags = (nan_M4 || inf_M4) ? {nv_M4, dz_M4, 3'b0} : {2'b0, ovf, tiny & inexact, ovf | inexact};

//Pipeline control
assign go_M3 = !v_M4 || grant;
assign go_M2 = !v_M3 || go_M3;

always @(posedge clk or posedge reset) begin
    if(reset) begin
        v_M2 <= 1'b0;
        v_M3 <= 1'b0;
        v_M4 <= 1'b0;
    end
    else begin
        v_M2 <= fma_start || div_ready || (v_M2 && !go_M2);
        if(go_M2) v_M3 <= v_M2;
        if(go_M3) v_M4 <= v_M3;
    end
end

assign valid = {v_M4, v_M3, v_M2};
assign rd_M2 = rd2;
assign rd_M3 = rd3;
assign rd_M4 = rd4;

endmodule
