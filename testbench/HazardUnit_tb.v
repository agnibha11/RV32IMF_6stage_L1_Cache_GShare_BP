`timescale 1ns/1ps
//====================================================
// Project     : RV32IM(F) 6-Stage Pipelined Processor
// License     : GNU GPL v3.0 (see LICENSE)
//
// Self-checking testbench for hazardunit.
// Updated 21-11-2026: the unit no longer produces flush (that moved to the
// MEM-stage mispredict logic on 12-07-2026), so the old TB did not compile.
//
// Updated 20-12-2026: rs3 input for fused multiply-add.
// Updated 21-12-2026: multi-cycle units. Directed cases, then random ones
// against a model that walks through the list of pending results.
//
// Register IDs are {isFP, index}; integer x0 (6'b000000), also used for a field
// that is not a register, never causes a bubble, FP f0 (6'b100000) does.
//====================================================

module hazardunit_tb;

localparam ALU = 3'd0, MUL = 3'd1, CVT = 3'd2, FMA = 3'd3, DIV = 3'd4, FDIV = 3'd5, CSR = 3'd6;

reg  [5:0] rs1, rs2, rs3, rd, ex_rd, rd2, rd3, rd4, div_rd;
reg  [2:0] unit, ex_unit;
reg  [2:0] valid;
reg        ex_memRE, ma_leaves, div_busy, div_FP, div_leaves;
wire       bubble;

hazardunit dut(
    .if_id_rs1(rs1), .if_id_rs2(rs2), .if_id_rs3(rs3), .if_id_rd(rd), .if_id_unit(unit),
    .id_ex_memRE(ex_memRE), .id_ex_unit(ex_unit), .id_ex_rd(ex_rd),
    .ma_valid(valid), .ma_rd2(rd2), .ma_rd3(rd3), .ma_rd4(rd4), .ma_leaves(ma_leaves),
    .div_busy(div_busy), .div_FP(div_FP), .div_rd(div_rd), .div_leaves(div_leaves),
    .bubble(bubble)
);

integer test_count = 0, fail_count = 0, i, k;

//pending results: {late only (result can be forwarded one cycle later), rd}
reg [6:0] list [0:5];
reg       on   [0:5];
reg       model;
task run_model;
    begin
        on[0] = ex_memRE || (ex_unit >= MUL && ex_unit <= FDIV);
        list[0] = {ex_memRE || ex_unit == MUL || ex_unit == CVT, ex_rd};
        on[1] = valid[0];                list[1] = {1'b0, rd2};
        on[2] = valid[1];                list[2] = {1'b0, rd3};
        on[3] = valid[2] && !ma_leaves;  list[3] = {1'b0, rd4};
        on[4] = div_busy && !div_leaves; list[4] = {1'b0, div_rd};
        model = 0;
        for (k = 0; k < 5; k = k + 1)
            if (on[k] && list[k][5:0] != 0)
                if (list[k][5:0] == rs1 || list[k][5:0] == rs2 || list[k][5:0] == rs3 || (!list[k][6] && list[k][5:0] == rd))
                    model = 1;
        case (unit)
            MUL, FMA:  if (valid == 3'b111 && !ma_leaves) model = 1;
            DIV, FDIV: if (ex_unit == DIV || ex_unit == FDIV || (div_busy && !div_leaves)) model = 1;
            CSR:       if (ex_unit == CVT || ex_unit == FMA || ex_unit == FDIV || valid != 0 || (div_busy && div_FP)) model = 1;
            default: ;
        endcase
    end
endtask

task check(input expected);
    begin
        #1;
        test_count = test_count + 1;
        if (bubble !== expected) begin
            fail_count = fail_count + 1;
            if (fail_count <= 20) $display("FAIL %0d: ID unit=%0d rs=%b %b %b rd=%b | EX unit=%0d memRE=%b rd=%b | M=%b %b %b %b leaves=%b | DIV busy=%b FP=%b rd=%b leaves=%b | bubble=%b expected=%b",
                test_count, unit, rs1, rs2, rs3, rd, ex_unit, ex_memRE, ex_rd, valid, rd2, rd3, rd4, ma_leaves, div_busy, div_FP, div_rd, div_leaves, bubble, expected);
        end
    end
endtask

task clear;
    begin
        rs1 = 0; rs2 = 0; rs3 = 0; rd = 0; ex_rd = 0; rd2 = 0; rd3 = 0; rd4 = 0; div_rd = 0; unit = ALU; ex_unit = ALU;
        valid = 0; ex_memRE = 0; ma_leaves = 0; div_busy = 0; div_FP = 0; div_leaves = 0;
    end
endtask

//instruction in ID, instruction in EX
task id(input [2:0] u, input [5:0] d, a, b, c); begin unit = u; rd = d; rs1 = a; rs2 = b; rs3 = c; end endtask
task ex(input [2:0] u, input mem, input [5:0] d); begin ex_unit = u; ex_memRE = mem; ex_rd = d; end endtask

localparam [5:0] X0 = 0, X5 = 5, X6 = 6, X7 = 7, F0 = 32, F5 = 37, F6 = 38, F7 = 39;
reg [5:0] pool [0:7];

initial begin
    $display("Starting Hazard Unit tests...");
    clear; check(0);

    // load-use
    id(ALU, X7, X5, X6, X0); ex(ALU, 1, X5); check(1);  // LW x5 -> rs1
    id(ALU, X7, X6, X5, X0);                 check(1);  // ... rs2
    ex(ALU, 0, X5);                          check(0);  // not a load
    ex(ALU, 1, X0); id(ALU, X7, X0, X0, X0); check(0);  // x0
    ex(ALU, 1, X5); id(ALU, X5, X6, X7, X0); check(0);  // only overwrites x5: in order
    ex(ALU, 1, F5); id(FMA, F7, F5, F6, X0); check(1);  // FLW f5
    id(FMA, F7, F6, F6, F5);                 check(1);  // ... rs3
    id(ALU, X7, X5, X5, X0);                 check(0);  // x5 is not f5
    ex(ALU, 1, F0); id(ALU, F7, F0, F6, X0); check(1);  // f0 is a real register
    // MUL and conversions behave like loads
    ex(MUL, 0, X5); id(ALU, X7, X5, X6, X0); check(1);
    id(ALU, X5, X6, X7, X0);                 check(0);
    id(MUL, X6, X7, X7, X0);                 check(0);  // one MUL per cycle
    ex(CVT, 0, F5); id(FMA, F7, F5, F6, X0); check(1);
    // multiply-add pipeline
    clear;
    ex(FMA, 0, F5); id(FMA, F7, F5, F6, X0); check(1);  // RAW
    id(FMA, F5, F6, F7, X0);                 check(1);  // WAW
    id(FMA, F7, F6, F6, F6);                 check(0);  // independent: one per cycle
    ex(ALU, 0, X0);
    valid = 3'b001; rd2 = F5; id(ALU, X7, F5, F6, X0);  check(1);
    valid = 3'b010; rd3 = F5; rd2 = 0;                 check(1);
    valid = 3'b100; rd4 = F5; rd3 = 0;                 check(1);
    ma_leaves = 1;                                      check(0);  // moves to MEM/WB, forwarded next cycle
    ma_leaves = 0; id(ALU, F5, F6, F7, X0);             check(1);  // WAW with a short operation
    valid = 3'b000;                                     check(0);  // stale rd of an empty stage
    valid = 3'b111; id(FMA, F7, F6, F6, X0);           check(1);  // full
    ma_leaves = 1;                                      check(0);
    ma_leaves = 0; id(MUL, X7, X6, X6, X0);             check(1);  // MUL needs the multiplier as well
    id(ALU, X7, X6, X6, X0);                            check(0);
    id(DIV, X7, X6, X6, X0);                            check(0);
    valid = 3'b011; id(FMA, F7, F6, F6, X0);            check(0);
    // divider
    clear;
    ex(DIV, 0, X5); id(ALU, X7, X5, X6, X0);            check(1);  // RAW
    id(ALU, X5, X6, X7, X0);                            check(1);  // WAW
    id(FDIV, F7, F6, F6, X0);                           check(1);  // shared by DIV and FDIV
    id(ALU, X7, X6, X6, X0);                            check(0);
    ex(ALU, 0, X0); div_busy = 1; div_rd = X5;
    id(ALU, X7, X5, X6, X0);                            check(1);
    id(DIV, X7, X6, X6, X0);                            check(1);
    id(FMA, F7, F6, F6, X0);                            check(0);
    div_leaves = 1; id(DIV, X7, X5, X6, X0);            check(0);
    // CSR instructions wait for the FP flags
    clear;
    id(CSR, X7, X6, X0, X0); check(0);
    div_busy = 1;            check(0);  // an integer division has no flags
    div_FP = 1;              check(1);
    div_leaves = 1;          check(1);  // the flags are in fcsr one cycle later
    clear; id(CSR, X7, X6, X0, X0);
    valid = 3'b100; ma_leaves = 1; check(1);
    valid = 3'b000; ma_leaves = 0; ex(CVT, 0, F5); check(1);
    ex(FMA, 0, F5);          check(1);
    ex(FDIV, 0, F5);         check(1);
    ex(DIV, 0, X5);          check(0);
    ex(MUL, 0, X5);          check(0);

    // random, few registers so that matches are frequent
    pool[0] = X0; pool[1] = X5; pool[2] = X6; pool[3] = X7; pool[4] = F0; pool[5] = F5; pool[6] = F6; pool[7] = F7;
    for (i = 0; i < 100000; i = i + 1) begin
        id($unsigned($random) % 7, pool[$random & 7], pool[$random & 7], pool[$random & 7], ($random & 3) ? X0 : pool[4 + ($random & 3)]);
        ex(($random & 1) ? ALU : $unsigned($random) % 7, 0, pool[$random & 7]);
        if (ex_unit == ALU) ex_memRE = $random;
        rd2 = pool[$random & 7]; rd3 = pool[$random & 7]; rd4 = pool[$random & 7]; div_rd = pool[$random & 7];
        valid = ($random & 1) ? $random : ($random & 1) ? 3'b111 : 3'b000;
        ma_leaves = valid[2] && ($random & 1);
        div_busy = ($random & 3) == 0; div_FP = $random;
        div_leaves = div_busy && !ma_leaves && ($random & 1);
        if (i % 4 == 0) begin rs1 = $random; ex_rd = $random; rd3 = ($random & 1) ? rs1 : $random; end // all register IDs
        #1 run_model;
        check(model);
    end

    $display("\nHAZARD UNIT TEST SUMMARY");
    $display("Total tests : %0d", test_count);
    $display("Passed      : %0d", test_count - fail_count);
    $display("Failed      : %0d", fail_count);
    if (fail_count == 0) $display("ALL TESTS PASSED");
    else                 $display("SOME TESTS FAILED");
    $finish;
end

endmodule
