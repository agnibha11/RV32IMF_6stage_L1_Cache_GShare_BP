`timescale 1ns/1ps

module LeadingZeroCounter_tb;

    reg [31:0] X;
    wire [5:0] Y;

    integer i, test_count, fail_count;

    LeadingZeroCounter #(.N(32)) uut (
        .X(X),
        .Y(Y)
    );

    //Golden model: shift left until the MSB is 1
    function [5:0] golden;
        input [31:0] v;
        begin
            golden = 6'd0;
            while (golden < 32 && !v[31]) begin
                v = v << 1;
                golden = golden + 6'd1;
            end
        end
    endfunction

    task check;
        input [31:0] v;
        begin
            X = v; #1;
            test_count = test_count + 1;
            if (Y !== golden(v)) begin
                fail_count = fail_count + 1;
                $display("FAIL: X=%h Y=%0d | Expected: %0d", v, Y, golden(v));
            end
        end
    endtask

    initial begin
        test_count = 0; fail_count = 0;

        check(32'h0000_0000);
        check(32'h0fff_ffff);
        check(32'h04ff_ffff);

        //Every leading one position, alone, with all lower bits set, and with random lower bits
        for (i = 0; i < 32; i = i + 1) begin
            check(32'h8000_0000 >> i);
            check(32'hffff_ffff >> i);
            repeat (100) check((32'h8000_0000 | $random) >> i);
        end

        $display("Total checks : %0d  Failed : %0d", test_count, fail_count);
        if (fail_count == 0) $display("ALL TESTS PASSED");
        else                 $display("SOME TESTS FAILED");
        $finish;
    end

endmodule