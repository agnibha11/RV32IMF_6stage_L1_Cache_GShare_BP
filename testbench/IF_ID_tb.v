`timescale 1ns/1ps
//====================================================
// Project     : RV32IM 6-Stage Pipelined Processor
// Testbench   : if_id_tb
// License     : GNU GPL v3.0 (see LICENSE)
//
// Self-checking TB for the IF/ID pipeline register (if_id).
// Rewritten 21-11-2026: the previous TB instantiated the old single-stage
// if_stage (split into if1_stage / if2_stage in July) and an if_id without
// the halt / stall / predictor ports, so it no longer compiled.
//
// Reference semantics (checked every cycle):
//   * reset (async) or flush (sync)  : instruction, predecode and taken bit cleared (NOP)
//   * halt or bubble or stall        : outputs hold
//   * otherwise                      : outputs capture the inputs
//   flush has priority over halt / bubble / stall.
//====================================================

module if_id_tb;

    reg         clk, reset, flush, halt, bubble, stall;
    reg  [31:0] Instr_in, pc_in, pred_target_in;
    reg  [11:0] pht_index_in;
    reg         pred_taken_in;
    reg  [26:0] predecode_in;
    wire        pred_taken_out;
    wire [26:0] predecode_out;
    wire [31:0] Instr_out, pc_out, pred_target_out;
    wire [11:0] pht_index_out;

    if_id dut (
        .clk(clk), .reset(reset), .flush(flush), .halt(halt), .bubble(bubble), .stall(stall),
        .Instr_in(Instr_in), .pc_in(pc_in), .pred_taken_in(pred_taken_in), .predecode_in(predecode_in),
        .pred_target_in(pred_target_in), .pht_index_in(pht_index_in),
        .Instr_out(Instr_out), .pc_out(pc_out), .pred_taken_out(pred_taken_out), .predecode_out(predecode_out),
        .pred_target_out(pred_target_out), .pht_index_out(pht_index_out)
    );

    // ---- reference model ----
    reg [31:0] r_instr, r_pc, r_pred;
    reg [11:0] r_pht;
    reg        r_taken;
    reg [26:0] r_dec;
    reg        empty; // reset or flushed: the other fields are not used

    always @(posedge clk or posedge reset) begin
        if (reset || flush) begin
            r_instr = 0; r_taken = 0; r_dec = 0; empty = 1;
        end else if (!halt && !bubble && !stall) begin
            r_instr = Instr_in; r_pc = pc_in; r_taken = pred_taken_in; r_dec = predecode_in; empty = 0;
            r_pred = pred_target_in; r_pht = pht_index_in;
        end
    end

    integer test_count, pass_count, fail_count, i;

    task check;
        input [8*24-1:0] tag;
        begin
            test_count = test_count + 1;
            if ({Instr_out, pred_taken_out, predecode_out} !== {r_instr, r_taken, r_dec} ||
                (!empty && {pc_out, pred_target_out, pht_index_out} !== {r_pc, r_pred, r_pht})) begin
                fail_count = fail_count + 1;
                $display("FAIL %0s test=%0d fl=%b h=%b bu=%b st=%b  got instr=%h pc=%h taken=%b target=%h pht=%h | exp instr=%h pc=%h taken=%b target=%h pht=%h",
                         tag, test_count, flush, halt, bubble, stall,
                         Instr_out, pc_out, pred_taken_out, pred_target_out, pht_index_out,
                         r_instr, r_pc, r_taken, r_pred, r_pht);
            end else
                pass_count = pass_count + 1;
        end
    endtask

    // apply one cycle of inputs, clock, compare
    task step;
        input [8*24-1:0] tag;
        input fl, h, bu, st;
        input [31:0] instr, pc;
        input [11:0] pht;
        begin
            @(negedge clk);
            flush = fl; halt = h; bubble = bu; stall = st;
            Instr_in = instr; pc_in = pc; pred_taken_in = pc[2]; predecode_in = $random;
            pred_target_in = pc + 32'h40; pht_index_in = pht;
            @(posedge clk);
            #1;
            check(tag);
        end
    endtask

    initial clk = 0;
    always #5 clk = ~clk;

    initial begin
        test_count = 0; pass_count = 0; fail_count = 0;
        {flush, halt, bubble, stall} = 4'b0;
        Instr_in = 0; pc_in = 0; pred_taken_in = 0; predecode_in = 0; pred_target_in = 0; pht_index_in = 0;

        // ---- reset clears ----
        reset = 1;
        @(posedge clk); #1; check("reset");
        @(negedge clk); reset = 0;

        // ---- normal capture ----
        step("capture",   0,0,0,0, 32'h00a00093, 32'h00000000, 10'h001);
        step("capture",   0,0,0,0, 32'h00100113, 32'h00000004, 10'h002);

        // ---- each hold source on its own ----
        step("halt",      0,1,0,0, 32'hdeadbeef, 32'h00000008, 10'h3ff);
        step("bubble",    0,0,1,0, 32'hdeadbeef, 32'h00000008, 10'h3ff);
        step("stall",     0,0,0,1, 32'hdeadbeef, 32'h00000008, 10'h3ff);
        step("all hold",  0,1,1,1, 32'hdeadbeef, 32'h00000008, 10'h3ff);
        step("release",   0,0,0,0, 32'h002081b3, 32'h00000008, 10'h004);

        // ---- flush clears, and wins over every hold source ----
        step("flush",     1,0,0,0, 32'h11111111, 32'h0000000c, 10'h005);
        step("capture",   0,0,0,0, 32'h40208233, 32'h00000010, 10'h006);
        step("flush+halt",1,1,0,0, 32'h22222222, 32'h00000014, 10'h007);
        step("capture",   0,0,0,0, 32'h00000013, 32'h00000018, 10'h008);
        step("flush+bub", 1,0,1,0, 32'h33333333, 32'h0000001c, 10'h009);
        step("capture",   0,0,0,0, 32'h00000013, 32'h00000020, 10'h00a);
        step("flush+stl", 1,0,0,1, 32'h44444444, 32'h00000024, 10'h00b);

        // ---- async reset mid-stream ----
        step("capture",   0,0,0,0, 32'h12345678, 32'h00000028, 10'h00c);
        #2 reset = 1; #1 check("async reset"); #2 reset = 0;

        // ---- random ----
        for (i = 0; i < 5000; i = i + 1)
            step("random", ($random & 15) == 0, ($random & 7) == 0, ($random & 7) == 0, ($random & 7) == 0,
                 $random, $random & 32'hfffffffc, $random);

        $display("--------------------------------------------------");
        $display("IF/ID REGISTER TEST SUMMARY");
        $display("Total tests : %0d", test_count);
        $display("Passed      : %0d", pass_count);
        $display("Failed      : %0d", fail_count);
        $display("--------------------------------------------------");
        if (fail_count == 0) $display("ALL TESTS PASSED");
        else                 $display("SOME TESTS FAILED");
        $finish;
    end

endmodule
