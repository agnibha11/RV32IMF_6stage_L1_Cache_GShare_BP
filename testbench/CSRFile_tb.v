`timescale 1ns/1ps
//====================================================
// Project     : RV32IMF 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v1.0
// First Updated: 20-12-2026
//
// Description
// - Self-checking testbench for CSRFile.v.
// - Directed checks, then random operations against a behavioural model.
//
// run from testbench/:
//   iverilog -g2012 -o sim CSRFile_tb.v ../source/CSRFile.v && vvp sim
//====================================================

module CSRFile_tb;

    reg clk, reset, commit, csrEN;
    reg [2:0] funct3;
    reg [11:0] addr;
    reg [4:0] rs1;
    reg [4:0] late_in = 5'b0;
    reg [4:0] late = 5'b0; // flags of the multi-cycle operations, independent of commit
    reg [31:0] rs1_data;
    wire [31:0] rd_data;
    wire [2:0] frm;

    csrfile dut(.clk(clk), .reset(reset), .commit(commit), .csrEN(csrEN), .funct3(funct3), .addr(addr), .rs1(rs1),
                .rs1_data(rs1_data), .late_flags(late), .rd_data(rd_data), .frm(frm));

    localparam RW = 3'd1, RS = 3'd2, RC = 3'd3, RWI = 3'd5, RSI = 3'd6, RCI = 3'd7;

    reg [7:0] model; //{frm, fflags}
    integer passed = 0, failed = 0, i;

    initial clk = 0;
    always #5 clk = ~clk;

    function [31:0] model_read(input [11:0] a);
        model_read = (a == 12'h001) ? model[4:0] : (a == 12'h002) ? model[7:5] : (a == 12'h003) ? model : 0;
    endfunction

    task expect32(input [31:0] got, want, input [8*12:1] what);
        if (got !== want) begin
            failed = failed + 1;
            $display("FAIL %0s: op=%0d addr=%h rs1=%0d data=%h commit=%b -> %h | Expected: %h", what, funct3, addr, rs1, rs1_data, commit, got, want);
        end else passed = passed + 1;
    endtask

    //one cycle in EX: either a CSR instruction or (en = 0) an FP instruction raising fl one cycle later
    task step(input en, input [2:0] f3, input [11:0] a, input [4:0] r, input [31:0] d, input [4:0] fl, input com);
        reg [31:0] old, src, nw;
        begin
            @(negedge clk);
            csrEN = en; funct3 = f3; addr = a; rs1 = r; rs1_data = d; commit = com;
            late = en ? 5'b0 : (late_in | (com ? fl : 5'b0)); // hazardunit keeps them apart from CSR instructions
            #1;
            old = model_read(a);
            if (en) expect32(rd_data, old, "read");
            src = f3[2] ? r : d;
            nw = (f3[1:0] == 2) ? (old | src) : (f3[1:0] == 3) ? (old & ~src) : src;
            if (com && en && (f3[1:0] == 1 || r != 0)) begin
                if (a == 12'h001) model[4:0] = nw[4:0];
                if (a == 12'h002) model[7:5] = nw[2:0];
                if (a == 12'h003) model = nw[7:0];
            end
            model[4:0] = model[4:0] | late;
            @(posedge clk); #1;
            csrEN = 0; commit = 0; late = 0;
            addr = 12'h003; #1;
            expect32(rd_data, {24'b0, model}, "state");
            expect32({29'b0, frm}, {29'b0, model[7:5]}, "frm");
        end
    endtask

    initial begin
        reset = 1; commit = 0; csrEN = 0; funct3 = 0; addr = 0; rs1 = 0; rs1_data = 0; model = 0;
        #12 reset = 0;

        step(0, 0,   12'h000, 0,  0,            5'b00001, 1); // FP op sets NX
        step(0, 0,   12'h000, 0,  0,            5'b01000, 1); // sticky: DZ | NX
        step(0, 0,   12'h000, 0,  0,            5'b10000, 0); // stalled or squashed: ignored
        late_in = 5'b00100;
        step(0, 0,   12'h000, 0,  0,            5'b10000, 0); // late flags count also while EX is stalled
        late_in = 5'b00000;
        step(1, RS,  12'h001, 0,  32'hFFFFFFFF, 0, 1);        // rs1 = x0: read only
        step(1, RC,  12'h003, 0,  32'hFFFFFFFF, 0, 1);
        step(1, RW,  12'h002, 5,  32'hFFFFFFFB, 0, 1);        // only 3 bits of frm
        step(1, RW,  12'h001, 5,  32'hFFFFFFE4, 0, 1);        // fflags write keeps frm
        step(1, RS,  12'h003, 5,  32'h00000000, 0, 1);        // value 0 in a real register
        step(1, RC,  12'h001, 5,  32'h00000004, 0, 1);
        step(1, RWI, 12'h003, 31, 32'h0,        0, 1);        // immediate, frm cleared
        step(1, RSI, 12'h002, 3,  32'hFFFFFFFF, 0, 1);        // rs1 data must be ignored
        step(1, RCI, 12'h001, 17, 32'hFFFFFFFF, 0, 1);
        step(1, RW,  12'h003, 5,  32'hFFFFFFFF, 0, 0);        // not committed
        step(1, RWI, 12'h003, 0,  32'hFFFFFFFF, 0, 1);        // CSRRWI with 0 does write
        step(1, RW,  12'h003, 0,  32'h0,        0, 1);        // CSRRW with x0 does write

        for (i = 0; i < 20000; i = i + 1) begin
            late_in = ($random & 3) ? 5'b0 : $random;
            if ($random & 1)
                step(0, $random, $random, $random, $random, $random, ($random & 3) != 0);
            else
                step(1, {$random} % 2 * 4 + 1 + {$random} % 3, 1 + {$random} % 3, ($random & 3) ? $random : 0, $random, 0, ($random & 3) != 0);
        end

        reset = 1; #1 model = 0; addr = 12'h003; #1;
        expect32(rd_data, 0, "reset");

        $display("CSR FILE TEST SUMMARY");
        $display("Total tests : %0d", passed + failed);
        $display("Failed      : %0d", failed);
        if (failed == 0) $display("ALL TESTS PASSED");
        $finish;
    end

endmodule
