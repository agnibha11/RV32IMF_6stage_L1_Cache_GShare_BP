`timescale 1ns/1ps
//====================================================
// Project     : RV32IMF 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v1.0
// First Updated: 21-12-2026
//
// Description
// - Self-checking testbench for the integer side of MulAdd.v and DivSqrt.v
//   (MUL, MULH, MULHSU, MULHU, DIV, DIVU, REM, REMU). FPU_tb covers the FP side.
// - Directed corner cases, then random operands. A MUL is started every cycle,
//   also between FMULs, and its result is checked one cycle later.
// - Also checks the latency of the divider.
//
// run from testbench/:
//   iverilog -g2012 -o sim MulDiv_tb.v ../source/MulAdd.v ../source/DivSqrt.v \
//       ../source/LeadingZeroCounter.v && vvp sim
//====================================================

module MulDiv_tb;

    reg clk = 0, reset = 1;
    reg mul_start = 0, fma_start = 0, div_start = 0, div_grant = 0;
    reg [4:0] op = 0;
    reg [31:0] A = 0, B = 0;
    reg [5:0] rd = 0;
    wire [31:0] mul_result, fma_result, div_result;
    wire [2:0] valid;
    wire [4:0] fma_flags;
    wire [5:0] div_rd;
    wire busy, done;

    always #5 clk = ~clk;

    muladd ma(.clk(clk), .reset(reset), .mul_start(mul_start), .fma_start(fma_start), .isFP(fma_start), .ALUControl(op),
              .fpOp(5'd3), .rm(3'd0), .A(A), .B(B), .C(32'h0), .rd_in(6'd33), .grant(1'b1), .mul_result(mul_result),
              .valid(valid), .rd_M2(), .rd_M3(), .rd_M4(), .div_valid(1'b0), .Result(fma_result), .Flags(fma_flags));

    divsqrt div(.clk(clk), .reset(reset), .start(div_start), .isFP(1'b0), .ALUControl(op), .fpOp(5'd0), .rm(3'd0),
                .A(A), .B(B), .rd_in(rd), .grant(div_grant), .busy(busy), .done(done), .FP(), .rd(div_rd),
                .Result(div_result));

    localparam MUL = 5'b01111, MULH = 5'b10000, MULHSU = 5'b10001, MULHU = 5'b10010,
               DIV = 5'b10011, DIVU = 5'b10100, REM = 5'b10101, REMU = 5'b10110;
    localparam [31:0] MIN = 32'h80000000, MAX = 32'h7FFFFFFF, M1 = 32'hFFFFFFFF;

    integer passed = 0, failed = 0, i, j, k, cycles;
    reg [31:0] corner [0:7];

    function [31:0] golden(input [4:0] f, input [31:0] a, b);
        reg signed [65:0] p;
        begin
            p = $signed({(f != MULHU) & a[31], a}) * $signed({(f == MULH) & b[31], b});
            case (f)
                MUL:                  golden = a * b;
                MULH, MULHSU, MULHU:  golden = p[63:32];
                //no ?: here, an unsigned operand would make the whole division unsigned
                DIV:  if (b == 0) golden = M1; else if (a == MIN && b == M1) golden = MIN; else golden = $signed(a) / $signed(b);
                DIVU: golden = (b == 0) ? M1 : a / b;
                REM:  if (b == 0) golden = a; else if (a == MIN && b == M1) golden = 0; else golden = $signed(a) % $signed(b);
                default: golden = (b == 0) ? a : a % b;
            endcase
        end
    endfunction

    task expect32(input [31:0] got, want, input [4:0] f, input [31:0] a, b);
        if (got !== want) begin
            failed = failed + 1;
            if (failed <= 20) $display("FAIL: op=%b A=%h B=%h -> %h | Expected: %h", f, a, b, got, want);
        end else passed = passed + 1;
    endtask

    // ends at a negedge, so that the next call starts in the following cycle
    reg [31:0] pa, pb; reg [4:0] pf;
    task mul(input [4:0] f, input [31:0] a, b);
        begin
            op = f; A = a; B = b; mul_start = 1; fma_start = 0;
            pa = a; pb = b; pf = f;
            @(negedge clk);
            mul_start = 0; op = ~f; A = ~a; B = ~b;
            #1 expect32(mul_result, golden(pf, pa, pb), pf, pa, pb);
        end
    endtask

    // max = highest allowed number of cycles from EX to the result, 0 = not checked
    task divide(input [4:0] f, input [31:0] a, b, input integer max);
        begin
            op = f; A = a; B = b; rd = a[5:0]; div_start = 1;
            @(negedge clk);
            div_start = 0; op = ~f; A = ~a; B = ~b; rd = ~rd;
            cycles = 1;
            while (!done && cycles < 60) begin @(negedge clk); cycles = cycles + 1; end
            if (a[0]) @(negedge clk); // the result waits for the grant
            expect32(done ? div_result : 32'hx, golden(f, a, b), f, a, b);
            if (div_rd !== a[5:0] || (max != 0 && cycles > max)) begin
                failed = failed + 1;
                $display("FAIL: op=%b A=%h B=%h rd=%h cycles=%0d", f, a, b, div_rd, cycles);
            end
            div_grant = 1; @(negedge clk); div_grant = 0;
            if (busy) begin failed = failed + 1; $display("FAIL: divider still busy after the grant"); end
        end
    endtask

    function [31:0] operand(input integer sel);
        case (sel & 3)
            0: operand = corner[$random & 7];
            1: operand = $unsigned($random) >> ($random & 31);
            2: operand = -($unsigned($random) >> ($random & 31));
            default: operand = $random;
        endcase
    endfunction

    reg [31:0] ra, rb;
    integer fmuls = 0, results = 0;
    always @(posedge clk) if (!reset) begin // 2.0 * 1.5 = 3.0, started between the MULs
        if (fma_start) fmuls = fmuls + 1;
        if (valid[2]) begin
            results = results + 1;
            if (fma_result !== 32'h40400000 || fma_flags !== 5'b0) begin
                failed = failed + 1;
                $display("FAIL: FMUL next to MUL -> %h", fma_result);
            end
        end
    end

    initial begin
        corner[0] = 0; corner[1] = 1; corner[2] = M1; corner[3] = MIN;
        corner[4] = MAX; corner[5] = 32'h80000001; corner[6] = 32'h0000FFFF; corner[7] = 32'h00010000;
        repeat (2) @(negedge clk);
        reset = 0;

        for (i = 0; i < 8; i = i + 1)
            for (j = 0; j < 8; j = j + 1)
                for (k = 0; k < 4; k = k + 1) begin
                    mul(MUL + k, corner[i], corner[j]);
                    divide(DIV + k, corner[i], corner[j], 24);
                end

        divide(DIV,  32'd20, 32'd6, 9);      // 3 quotient bits: 2 steps
        divide(REM,  -32'd20, 32'd6, 9);
        divide(DIVU, 32'd0, 32'd6, 6);       // no steps at all
        divide(REMU, 32'h12345678, 32'd0, 6);

        for (i = 0; i < 40000; i = i + 1) begin
            ra = operand($random); rb = operand($random);
            mul(MUL + ($random & 3), ra, rb);
            if (i % 3 == 0) begin
                A = 32'h40000000; B = 32'h3FC00000; fma_start = 1;
                @(negedge clk);
                fma_start = 0;
            end
        end
        for (i = 0; i < 20000; i = i + 1) divide(DIV + ($random & 3), operand($random), operand($random), 24);

        if (fmuls == 0 || fmuls != results) begin failed = failed + 1; $display("FAIL: %0d FMULs, %0d results", fmuls, results); end

        $display("MULTIPLY / DIVIDE TEST SUMMARY");
        $display("Total tests : %0d", passed + failed);
        $display("Failed      : %0d", failed);
        if (failed == 0) $display("ALL TESTS PASSED");
        $finish;
    end

endmodule
