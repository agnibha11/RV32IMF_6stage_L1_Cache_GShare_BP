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
// - Self-checking full-core testbench for the F extension programs.
// - Runs a program until the HALT word (0xFFFFFFFF) has been sitting in ID
//   for 64 cycles (so everything older has drained), then checks the
//   signature register: x31 = 0x600D means every check in the program passed,
//   any other value is the number of the first failing check.
// - Prints the integer and FP register files at the end.
//
// Program select (default is the F ISA test):
//   iverilog -g2012 -DPROG=\"../programs/split_F_hazard_test.dat\" ...
//
// run from testbench/:
//   iverilog -g2012 -o sim TOP_F_tb.v ../source/*.v && vvp sim
//   optional: +max_cycles=N  (default 200000) before declaring a timeout
//====================================================

`ifndef PROG
`define PROG "../programs/split_F_ISA_test.dat"
`endif

module top_f_tb;

    reg clk, reset;
    integer i, cycles, halt_cycles;

    top DUT(.clk(clk), .reset(reset));
    defparam DUT.IF2.imem.INITIAL_DATA_PATH = `PROG;

    initial clk = 0;
    always #5 clk = ~clk;

    integer MAX_CYCLES;

    initial begin
        if (!$value$plusargs("max_cycles=%d", MAX_CYCLES)) MAX_CYCLES = 200000;
        reset = 1;
        cycles = 0;
        halt_cycles = 0;
        #20 reset = 0;

        while (halt_cycles < 64 && cycles < MAX_CYCLES) begin
            @(posedge clk);
            cycles = cycles + 1;
            halt_cycles = DUT.halt_ID ? halt_cycles + 1 : 0;
        end

        $display("");
        $display("========================================");
        $display("Program : %s", `PROG);
        $display("Cycles  : %0d", cycles);
        $display("========================================");
        for (i = 0; i < 32; i = i + 1)
            $display("x%-2d = %h    f%-2d = %h", i, DUT.ID.REGFILE.REGS[i], i, DUT.ID.FREGFILE.REGS[i]);
        $display("========================================");

        if (cycles >= MAX_CYCLES)
            $display("RESULT: FAIL (timeout, HALT never reached)");
        else if (DUT.ID.REGFILE.REGS[31] == 32'h600D)
            $display("RESULT: PASS (signature x31 = 0x600D)");
        else
            $display("RESULT: FAIL at check %0d (x31)", DUT.ID.REGFILE.REGS[31]);
        $display("========================================");
        $finish;
    end

endmodule
