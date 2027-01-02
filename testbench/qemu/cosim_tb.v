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
// - Runs +prog=FILE (one byte per line) until HALT has been in ID for 64
//   cycles, then prints both register files. Used by run.sh.
// - Also checks the rules the multi-cycle units rely on in every cycle:
//   M2 is free when an operation enters the multiplier, the divider is idle
//   when it starts, and a long result only takes a free slot in MEM/WB.
//====================================================

module cosim_tb;

    reg clk = 0, reset = 1;
    integer i, cycles = 0, halt_cycles = 0;
    reg [8*200:1] prog;

    top DUT(.clk(clk), .reset(reset));

    always #5 clk = ~clk;

    integer errors = 0;
    always @(posedge clk) if (!reset) begin
        if ((DUT.EX.MULADD.mul_start || DUT.EX.MULADD.fma_start) && DUT.EX.MULADD.v_M2 && !DUT.EX.MULADD.go_M2) errors = errors + 1;
        if (DUT.EX.DIVSQRT.start && DUT.div_busy) errors = errors + 1;
        if ((DUT.ma_grant || DUT.div_grant) && (DUT.regWE_EXMEM || DUT.cache_miss_MEM)) errors = errors + 1;
    end

    initial begin
        if (!$value$plusargs("prog=%s", prog)) $finish;
        #1 for (i = 0; i < 8192; i = i + 1) DUT.IF2.imem.mem[i] = 0;
        $readmemh(prog, DUT.IF2.imem.mem);
        #20 reset = 0;
        while (halt_cycles < 64 && cycles < 200000) begin
            @(posedge clk);
            cycles = cycles + 1;
            halt_cycles = DUT.halt_ID ? halt_cycles + 1 : 0;
        end
        for (i = 0; i < 32; i = i + 1) $display("x%0d %h", i, DUT.ID.REGFILE.REGS[i]);
        for (i = 0; i < 32; i = i + 1) $display("f%0d %h", i, DUT.ID.FREGFILE.REGS[i]);
        $display("cycles %0d %s", cycles, halt_cycles < 64 ? "TIMEOUT" : errors != 0 ? "ASSERT" : "ok");
        $finish;
    end

endmodule
