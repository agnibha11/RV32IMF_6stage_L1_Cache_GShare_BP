//====================================================
// Project     : RV32IMF 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v2.0
// First Updated: 21-12-2026
//
// Description:
// - Iterative DIV, DIVU, REM, REMU, FDIV and FSQRT on one shared recurrence (radix-2 SRT),
//   N result bits per cycle (N = 1, 2 or 4).
// - The remainder w is kept in carry-save form, so a step has no carry chain:
//   its 5 top bits choose the next digit 1, 0 or -1, then w = 2w - digit * divisor
//   (root: w = 2w - digit * 2 * root - digit^2 * K, K is the weight of the digit).
//   Q collects the digits, QM is always Q - 1 in the last place, so a digit -1 needs no borrow.
// - States: IDLE, ABS (|B|, integers only), PREB (leading zeros of B out, |A|), PREA (leading zeros
//   of A out), ITER, SUM (w to normal form), FIX (negative remainder: Q - 1), POST (integer result), DONE.
// - FP results are normalised and rounded in muladd, integer results wait for a free MEM/WB slot.
//
// Changes:
// - 1 bit per cycle and PREP split in two, for a shorter clock period  -  21-12-2026
// - Carry-save SRT recurrence with N bits per cycle, integer quotients only take the
//   cycles they need, rounding moved to muladd  -  23-12-2026
//====================================================

module divsqrt #(parameter N = 2)(
    input clk, reset,
    input start,                      //instruction leaves EX this cycle
    input isFP,
    input [4:0] ALUControl, fpOp,
    input [2:0] rm,
    input [31:0] A, B,
    input [5:0] rd_in,
    input grant,                      //result is taken by MEM/WB (integer) or by muladd (FP)
    output busy, done,
    output reg FP,                    //FP operation in the unit
    output reg [5:0] rd,
    output [31:0] Result,             //integer result
    //FP result for muladd
    output [28:0] man,                //quotient or root, the lowest bit is the sticky bit
    output reg signed [10:0] exp,     //belongs to the lowest bit of man
    output reg sig, nan, inf, nv, dz,
    output reg [2:0] rmode
);

localparam DIV = 5'b10011, REM = 5'b10101, REMU = 5'b10110, FP_SQRT = 5'd5;
//One bit each for ABS, PREB and POST, so that the adder operands are selected without decoding
localparam IDLE = 5'b00000, ABS = 5'b00001, PREB = 5'b00010, PREA = 5'b00110, ITER = 5'b00100,
           SUM = 5'b01100, FIX = 5'b01000, POST = 5'b10000, DONE = 5'b11000;
localparam W = 36 + N; //remainder: sign, 3 integer bits, 32 + N fraction bits

reg [4:0] state;
reg sqrt, isSigned, isRem, rem_sig, zero;
reg onB;              //the zero count works on B
reg [W-1:0] ws, wc;   //remainder = ws + wc, holds A at first
reg [31:0] den;       //divisor
reg [31:0] Q, QM, K;  //K marks the place of the next digit
reg [5:0] B_lz;       //leading zeros of the divisor

//ws and den hold the operands A and B
wire [31:0] num;
assign num = ws[N +: 32];

//FP special cases
wire A_max, B_max, A_nan, B_nan, A_zero, B_zero, inv, snan;
assign A_max = &num[30:23];
assign B_max = &den[30:23] && !sqrt;
assign A_nan = A_max && |num[22:0];
assign B_nan = B_max && |den[22:0];
assign A_zero = ~|num[30:0];
assign B_zero = ~|den[30:0] && !sqrt;
assign snan = (A_nan && !num[22]) || (B_nan && !den[22]);
assign inv = sqrt ? (num[31] && !A_zero && !A_nan) :                                       //root of a negative number
             (A_max && !A_nan && B_max && !B_nan) || (A_zero && B_zero);                  //inf / inf, 0 / 0

//One adder: ws + wc in SUM and FIX, negation in ABS (B), PREB (A) and POST (integer result), wc is 0 there
wire add_neg;
wire [W-1:0] add_x, w_sum;
assign add_x = state[0]             ? {4'b0, den, {N{1'b0}}} :
               (state[4] && !isRem) ? {4'b0, Q, {N{1'b0}}} : ws;
assign add_neg = (state[0] && isSigned && den[31]) || (state[1] && isSigned && num[31]) ||
                 (state[4] && (isRem ? rem_sig : sig));
assign w_sum = (add_x ^ {W{add_neg}}) + wc + {{(W-1){1'b0}}, add_neg};

//One zero count and shift: B in PREB, A in PREA
wire y_nrm;
wire [31:0] y, y_man, y_sft;
wire [5:0] lz;
wire signed [10:0] y_exp;
wire signed [6:0] len; //quotient bits - 1, negative for A < B
assign y = onB ? den : num;
assign y_nrm = |y[30:23];
assign y_man = FP ? {y_nrm, y[22:0], 8'b0} : y;
LeadingZeroCounter #(.N(32)) LZC (.X(y_man), .Y(lz));
assign y_sft = y_man << lz[4:0];
assign y_exp = $signed({3'b0, y[30:24], y[23] | ~y_nrm}) - $signed({5'b0, lz});
assign len = $signed({1'b0, B_lz}) - $signed({1'b0, lz});

//ITER: N steps
wire [W-1:0] s [0:N], c [0:N];
wire [31:0] q [0:N], qm [0:N], k [0:N];
assign s[0] = ws;
assign c[0] = wc;
assign q[0] = Q;
assign qm[0] = QM;
assign k[0] = K;

genvar i;
generate
    for(i = 0; i < N; i = i + 1) begin : STEP
        wire [W-1:0] s2, c2, dp, dn, add; //2w and the multiple that is added
        wire [4:0] est;
        wire pos, neg;
        assign s2 = s[i] << 1;
        assign c2 = c[i] << 1;
        assign est = s2[W-1 -: 5] + c2[W-1 -: 5];
        assign pos = !est[4];                //2w >= 0:  digit 1
        assign neg = est[4] && !(&est[3:0]); //2w <= -1: digit -1, 0 in between
        assign dp = sqrt ? {3'b0, q[i][28:0], {(N+4){1'b0}}} << 1 | {4'b0, k[i][27:0], {(N+4){1'b0}}} :
                           {4'b0, den, {N{1'b0}}};
        assign dn = sqrt ? {3'b0, qm[i][28:0], {(N+4){1'b0}}} << 1 | {4'b0, k[i][27:0], {(N+4){1'b0}}} | {3'b0, k[i][27:0], {(N+5){1'b0}}} :
                           {4'b0, den, {N{1'b0}}};
        assign add = ({W{pos}} & ~dp) | ({W{neg}} & dn);
        assign s[i+1] = s2 ^ c2 ^ add;
        assign c[i+1] = {(s2[W-2:0] & c2[W-2:0]) | ((s2[W-2:0] | c2[W-2:0]) & add[W-2:0]), pos}; //-x = ~x + 1
        assign q[i+1] = (neg ? qm[i] : q[i]) | (k[i] & {32{pos | neg}});
        assign qm[i+1] = pos ? q[i] : qm[i] | (k[i] & {32{!neg}});
        assign k[i+1] = k[i] >> 1;
    end
endgenerate

//Control and registers
always @(posedge clk or posedge reset) begin
    if(reset) state <= IDLE;
    else begin
        case(state)
            IDLE: if(start) state <= isFP ? PREB : ABS;
            ABS:  state <= PREB;
            PREB: state <= (FP && (A_max || A_zero || B_max || B_zero || inv)) ? DONE : PREA;
            PREA: state <= (!FP && (len < 0 || B_lz[5])) ? POST : ITER;
            ITER: if(K[N-1]) state <= SUM;
            SUM:  state <= FIX;
            FIX:  state <= FP ? DONE : POST;
            POST: state <= DONE;
            DONE: if(grant) state <= IDLE;
            default: state <= IDLE;
        endcase
    end
end

always @(posedge clk) begin
    onB <= (state == IDLE) || (state == ABS); //PREB follows
    case(state)
        IDLE: if(start) begin
            ws <= {4'b0, A, {N{1'b0}}};
            den <= B;
            rd <= rd_in;
            FP <= isFP;
            sqrt <= isFP && (fpOp == FP_SQRT);
            isSigned <= !isFP && (ALUControl == DIV || ALUControl == REM);
            isRem <= (ALUControl == REM || ALUControl == REMU);
            rmode <= rm;
            wc <= 0;
        end
        ABS: begin
            den <= w_sum[N +: 32];
            sig <= isSigned && (num[31] ^ den[31]);
            rem_sig <= isSigned && num[31];
        end
        PREB: begin
            Q <= 32'b0;
            QM <= 32'b0;
            if(FP) sig <= num[31] ^ (den[31] && !sqrt);
            else ws[N +: 32] <= w_sum[N +: 32];
            nan <= A_nan || B_nan || inv;
            inf <= A_max || B_zero;
            zero <= A_zero || B_max;
            nv <= snan || inv;
            dz <= B_zero && !A_max && !A_zero;
            den <= y_sft;
            B_lz <= lz;
            exp <= sqrt ? 11'sd0 : 11'sd122 - y_exp;
        end
        PREA: begin
            if(FP) begin
                exp <= sqrt ? ((y_exp + 11'sd1) >>> 1) + 11'sd58 : exp + y_exp;
                K <= 32'h08000000; //28 digits
                if(sqrt) begin     //w = x - 1, x in [1/4, 1) so that the exponent is even
                    ws <= {4'b1111, y_exp[0] ? {1'b0, y_sft} : {y_sft, 1'b0}, {(N-1){1'b0}}};
                    Q <= 32'h10000000;
                end
                else ws <= {5'b0, y_sft, {(N-1){1'b0}}};
            end
            else if(B_lz[5] || len < 0) begin //quotient 0 (-1 for division by 0), remainder A
                Q <= {32{B_lz[5]}};
                sig <= sig && !B_lz[5];
                B_lz <= 6'd0;
            end
            else begin             //the digits come in groups of N, the first ones are 0
                ws <= {4'b0, y_sft, {N{1'b0}}} >> (N - (len & (N-1)));
                K <= 1 << (len | (N-1));
            end
        end
        ITER: begin
            ws <= s[N];
            wc <= c[N];
            Q <= q[N];
            QM <= qm[N];
            K <= k[N];
        end
        SUM: begin
            ws <= w_sum;
            wc <= sqrt ? {3'b0, QM[28:0], {(N+4){1'b0}}} << 1 | {{(W-N-5){1'b0}}, 1'b1, {(N+4){1'b0}}} : {4'b0, den, {N{1'b0}}};
        end
        FIX: begin
            if(ws[W-1]) begin
                ws <= w_sum;
                Q <= QM;
            end
            wc <= 0;
        end
        POST: ws <= w_sum;
        default: ;
    endcase
end

assign busy = (state != IDLE);
assign done = (state == DONE);
//the remainder is aligned with the shifted divisor
wire signed [32:0] rem;
assign rem = $signed(ws[N +: 33]) >>> B_lz[4:0];
assign Result = isRem ? rem[31:0] : num;
assign man = {Q[27:0], |ws && !zero};

endmodule
