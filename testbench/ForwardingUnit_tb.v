`timescale 1ns/1ps

//====================================================
// Self-checking testbench for forwardunit
// - The EX selects are decided while the instruction is in ID: rd of the
//   instruction in EX (next EX/MEM) and the next MEM/WB rd are compared with
//   the ID source registers. Selects are one-hot.
// - Directed cases, then random vectors with 6-bit IDs {isFP, index} drawn
//   from a few values so that they collide often.
//====================================================

module forwardunit_tb;

reg  [5:0] if_id_rs1, if_id_rs2, if_id_rs3;
reg        if_id_rs1SEL, if_id_rs2SEL, if_id_LUI = 0, if_id_rs2ZERO = 0;
reg  [5:0] id_ex_rd, next_wb_rd, mem_wb_rd;
reg        id_ex_regWE, next_wb_regWE, mem_wb_regWE;

wire [3:0] aSEL, bSEL;
wire [2:0] f1SEL, f2SEL, f3SEL;
wire       id_rs1_fwrd, id_rs2_fwrd, id_rs3_fwrd;

forwardunit dut(
    .if_id_rs1(if_id_rs1), .if_id_rs2(if_id_rs2), .if_id_rs3(if_id_rs3),
    .if_id_rs1SEL(if_id_rs1SEL), .if_id_rs2SEL(if_id_rs2SEL),
    .if_id_LUI(if_id_LUI), .if_id_rs2ZERO(if_id_rs2ZERO),
    .id_ex_rd(id_ex_rd), .id_ex_regWE(id_ex_regWE),
    .next_wb_rd(next_wb_rd), .next_wb_regWE(next_wb_regWE),
    .mem_wb_rd(mem_wb_rd), .mem_wb_regWE(mem_wb_regWE),
    .aSEL(aSEL), .bSEL(bSEL), .f1SEL(f1SEL), .f2SEL(f2SEL), .f3SEL(f3SEL),
    .id_rs1_fwrd(id_rs1_fwrd), .id_rs2_fwrd(id_rs2_fwrd), .id_rs3_fwrd(id_rs3_fwrd)
);

integer passed = 0, failed = 0, i;

//one-hot {EX/MEM, MEM/WB, register}, the younger EX/MEM result wins
function [2:0] model_sel(input [5:0] rs);
    if (id_ex_regWE && id_ex_rd != 0 && id_ex_rd == rs)              model_sel = 3'b100;
    else if (next_wb_regWE && next_wb_rd != 0 && next_wb_rd == rs)   model_sel = 3'b010;
    else                                                             model_sel = 3'b001;
endfunction

function model_wb(input [5:0] rs);
    model_wb = mem_wb_regWE && mem_wb_rd != 0 && mem_wb_rd == rs;
endfunction

task check(input [8*24:1] what);
    reg [2:0] e1, e2, e3;
    reg [3:0] ea, eb;
    begin
        #1;
        e1 = model_sel(if_id_rs1); e2 = model_sel(if_id_rs2); e3 = model_sel(if_id_rs3);
        ea = if_id_LUI ? 4'b0000 : if_id_rs1SEL ? 4'b1000 : {1'b0, e1};
        eb = if_id_rs2ZERO ? 4'b0000 : if_id_rs2SEL ? 4'b1000 : {1'b0, e2};
        if ({f1SEL, f2SEL, f3SEL, aSEL, bSEL} !== {e1, e2, e3, ea, eb} ||
            {id_rs1_fwrd, id_rs2_fwrd, id_rs3_fwrd} !==
            {model_wb(if_id_rs1), model_wb(if_id_rs2), model_wb(if_id_rs3)}) begin
            failed = failed + 1;
            if (failed <= 20)
                $display("FAIL %0s: rs=%h,%h,%h ex_rd=%h/%b wb_next=%h/%b wb=%h/%b -> f=%b,%b,%b a=%b b=%b id=%b%b%b | Expected f=%b,%b,%b a=%b b=%b",
                         what, if_id_rs1, if_id_rs2, if_id_rs3, id_ex_rd, id_ex_regWE, next_wb_rd, next_wb_regWE,
                         mem_wb_rd, mem_wb_regWE, f1SEL, f2SEL, f3SEL, aSEL, bSEL,
                         id_rs1_fwrd, id_rs2_fwrd, id_rs3_fwrd, e1, e2, e3, ea, eb);
        end else
            passed = passed + 1;
    end
endtask

function [5:0] pick(input integer r);
    case (r % 6)
        0: pick = 6'd0;   // x0
        1: pick = 6'd5;   // x5
        2: pick = 6'h25;  // f5, same index as x5
        3: pick = 6'h20;  // f0
        4: pick = 6'd7;
        default: pick = $random;
    endcase
endfunction

initial begin
    if_id_rs1 = 6'd1; if_id_rs2 = 6'd2; if_id_rs3 = 6'd0; if_id_rs1SEL = 0; if_id_rs2SEL = 0;
    id_ex_rd = 0; next_wb_rd = 0; mem_wb_rd = 0;
    id_ex_regWE = 0; next_wb_regWE = 0; mem_wb_regWE = 0;
    check("no hazard");

    id_ex_rd = 6'd1; id_ex_regWE = 1;                 check("EX/MEM rs1");
    if_id_rs2 = 6'd1;                                 check("EX/MEM rs1 and rs2");
    if_id_rs1SEL = 1; if_id_rs2SEL = 1;               check("PC and immediate win");
    if_id_LUI = 1; if_id_rs2ZERO = 1;                 check("0 wins");
    if_id_LUI = 0; if_id_rs2ZERO = 0;
    if_id_rs1SEL = 0; if_id_rs2SEL = 0;
    next_wb_rd = 6'd1; next_wb_regWE = 1;             check("EX/MEM younger than MEM/WB");
    id_ex_regWE = 0;                                  check("MEM/WB rs1 and rs2");
    id_ex_rd = 6'd0; id_ex_regWE = 1; if_id_rs1 = 6'd0;
    next_wb_rd = 6'd0;                                check("x0 never forwarded");
    id_ex_rd = 6'h20; if_id_rs3 = 6'h20;              check("f0 forwarded (rs3)");
    if_id_rs3 = 6'd0;                                 check("x0 is not f0");
    id_ex_rd = 6'h21; if_id_rs1 = 6'd1;               check("f1 is not x1");
    mem_wb_rd = 6'd3; mem_wb_regWE = 1;               check("WB to nothing");
    if_id_rs1 = 6'd3;                                 check("WB to ID");

    for (i = 0; i < 20000; i = i + 1) begin
        if_id_rs1 = pick($random & 255); if_id_rs2 = pick($random & 255); if_id_rs3 = pick($random & 255);
        id_ex_rd = pick($random & 255); next_wb_rd = pick($random & 255); mem_wb_rd = pick($random & 255);
        {id_ex_regWE, next_wb_regWE, mem_wb_regWE, if_id_rs1SEL, if_id_rs2SEL} = $random;
        if_id_LUI = ($random & 7) == 0; if_id_rs2ZERO = ($random & 7) == 0;
        check("random");
    end

    $display("\nFORWARDING UNIT TEST SUMMARY");
    $display("Total tests : %0d", passed + failed);
    $display("Failed      : %0d", failed);
    if (failed == 0) $display("ALL TESTS PASSED");
    $finish;
end

endmodule
