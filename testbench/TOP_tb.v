`timescale 1ns/1ps

module top_tb;

    reg clk;
    reg reset;

    integer i, fail_count;

    // DUT
    top DUT(
        .clk(clk),
        .reset(reset)
    );

    // Clock generation : 10 ns period
    initial
        clk = 0;

    always
        #5 clk = ~clk;


    // Final values worked out by hand in programs/MegaTest.txt (the default program)
    task check_reg;
        input [4:0]  r;
        input [31:0] expected;
        begin
            if (DUT.ID.REGFILE.REGS[r] !== expected) begin
                fail_count = fail_count + 1;
                $display("FAIL: x%0d = %h | Expected: %h", r, DUT.ID.REGFILE.REGS[r], expected);
            end
        end
    endtask

    // Main test
    initial begin

        // Apply reset
        reset = 1;
        #20;
        reset = 0;

        // Run processor
        #9000000; 

        // Print register file
        $display("");
        $display("========================================");
        $display("FINAL REGISTER STATE");
        $display("========================================");

        for(i = 0; i < 32; i = i + 1) begin
            $display(
                "x%0d = %h",
                i,
                DUT.ID.REGFILE.REGS[i]
            );
        end

        $display("========================================");
        $display("Final PC = %h", DUT.IF1.pc);
        $display("========================================");

        // Print data memory as 32-bit words, little-endian
        $display("");
        $display("========================================");
        $display("FINAL DATA MEMORY STATE");
        $display("========================================");
        $display("Format: [byte address] = 32-bit word");
        $display("");

        for(i = 0; i < 8192; i = i + 4) begin
            $display(
                "mem[%03h] = %02h %02h %02h %02h   (word = %08h)",
                i,
                DUT.MEM.DMEMORY.mem[i],
                DUT.MEM.DMEMORY.mem[i+1],
                DUT.MEM.DMEMORY.mem[i+2],
                DUT.MEM.DMEMORY.mem[i+3],
                {DUT.MEM.DMEMORY.mem[i+3], DUT.MEM.DMEMORY.mem[i+2], DUT.MEM.DMEMORY.mem[i+1], DUT.MEM.DMEMORY.mem[i]}
            );
        end

        $display("========================================");
        $display("");

        fail_count = 0;
        check_reg(2,  32'h0000_0002); // reached the epilogue
        check_reg(24, 32'h0000_00AA); // A[0], after eviction
        check_reg(25, 32'h0000_00BB); // B[0], after eviction
        check_reg(26, 32'h0000_005A); // A[1]
        check_reg(27, 32'h0000_28B0); // ARR sum, 0^2 + ... + 31^2 = 10416
        check_reg(28, 32'h0000_03C1); // ARR[31] = 31^2
        check_reg(29, 32'h3412_CDAB); // sub-word merged word
        check_reg(30, 32'h0000_0030); // BASE[0]
        check_reg(31, 32'h0000_003B); // BASE[11]
        if (fail_count == 0) $display("ALL TESTS PASSED");
        else                 $display("SOME TESTS FAILED");

        $finish;

    end


    // Waveform dumping
    initial begin
        $dumpfile("top_tb.vcd");
        $dumpvars(0, top_tb);
    end
endmodule