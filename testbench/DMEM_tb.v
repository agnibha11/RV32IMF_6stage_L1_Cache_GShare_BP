`timescale 1ns/1ps

module dmem_tb;

reg clk;
reg reset;
reg w_en;
reg rd_en;
reg [2:0] mode;
reg [31:0] addr;
reg [31:0] w_data;

wire [31:0] rd_data;

// DUT
dmem dut (
    .clk(clk),
    .reset(reset),
    .w_en(w_en),
    .rd_en(rd_en),
    .mode(mode),
    .addr(addr),
    .w_data(w_data),
    .rd_data(rd_data)
);

// Golden memory model: 1KB byte-addressable
reg [7:0] golden_mem [0:1023];

// Statistics
integer i;
integer test_count;
integer pass_count;
integer fail_count;

// Clock generation
initial clk = 0;
always #5 clk = ~clk;

// ----------------------------
// Helpers
// ----------------------------

task init_golden;
begin
    for (i = 0; i < 1024; i = i + 1)
        golden_mem[i] = 8'h00;
end
endtask

task do_reset;
begin
    reset = 1'b1;
    w_en  = 1'b0;
    rd_en = 1'b0;
    mode  = 3'b000;
    addr  = 32'b0;
    w_data = 32'b0;

    #12;
    reset = 1'b0;
    #2;
end
endtask

task write_golden;
input [2:0] m;
input [31:0] a;
input [31:0] d;
begin
    case (m)
        3'b000: begin
            // Word write, little-endian
            if (a <= 32'd1020) begin
                golden_mem[a[9:0]     ] = d[7:0];
                golden_mem[a[9:0] + 1 ] = d[15:8];
                golden_mem[a[9:0] + 2 ] = d[23:16];
                golden_mem[a[9:0] + 3 ] = d[31:24];
            end
        end

        3'b001, 3'b010: begin
            // Halfword write, little-endian
            if (a <= 32'd1022) begin
                golden_mem[a[9:0]     ] = d[7:0];
                golden_mem[a[9:0] + 1 ] = d[15:8];
            end
        end

        3'b011, 3'b100: begin
            // Byte write
            golden_mem[a[9:0]] = d[7:0];
        end

        default: begin
            if (a <= 32'd1020) begin
                golden_mem[a[9:0]     ] = d[7:0];
                golden_mem[a[9:0] + 1 ] = d[15:8];
                golden_mem[a[9:0] + 2 ] = d[23:16];
                golden_mem[a[9:0] + 3 ] = d[31:24];
            end
        end
    endcase
end
endtask

task calc_expected_read;
input [2:0] m;
input [31:0] a;
output [31:0] exp;
begin
    exp = 32'b0;

    case (m)
        3'b000: begin
            // Word read, little-endian
            if (a <= 32'd1020)
                exp = {golden_mem[a[9:0] + 3], golden_mem[a[9:0] + 2], golden_mem[a[9:0] + 1], golden_mem[a[9:0]]};
        end

        3'b001: begin
            // Halfword unsigned
            if (a <= 32'd1022)
                exp = {16'b0, golden_mem[a[9:0] + 1], golden_mem[a[9:0]]};
        end

        3'b010: begin
            // Halfword signed
            if (a <= 32'd1022)
                exp = {{16{golden_mem[a[9:0] + 1][7]}}, golden_mem[a[9:0] + 1], golden_mem[a[9:0]]};
        end

        3'b011: begin
            // Byte unsigned
            exp = {24'b0, golden_mem[a[9:0]]};
        end

        3'b100: begin
            // Byte signed
            exp = {{24{golden_mem[a[9:0]][7]}}, golden_mem[a[9:0]]};
        end

        default: begin
            if (a <= 32'd1020)
                exp = {golden_mem[a[9:0] + 3], golden_mem[a[9:0] + 2], golden_mem[a[9:0] + 1], golden_mem[a[9:0]]};
        end
    endcase
end
endtask

task check_read;
input [2:0] m;
input [31:0] a;
reg [31:0] expected;
begin
    test_count = test_count + 1;

    rd_en  = 1'b1;
    w_en   = 1'b0;
    mode   = m;
    addr   = a;
    w_data = 32'b0;

    #1; // allow combinational read to settle
    calc_expected_read(m, a, expected);

    if (rd_data !== expected) begin
        fail_count = fail_count + 1;
        $display("FAIL READ  test=%0d mode=%b addr=%h exp=%h got=%h time=%0t",
                 test_count, m, a, expected, rd_data, $time);
    end else begin
        pass_count = pass_count + 1;
        $display("PASS READ  test=%0d mode=%b addr=%h data=%h",
                 test_count, m, a, rd_data);
    end
end
endtask

task do_write;
input [2:0] m;
input [31:0] a;
input [31:0] d;
begin
    test_count = test_count + 1;

    rd_en  = 1'b0;
    w_en   = 1'b1;
    mode   = m;
    addr   = a;
    w_data = d;

    @(posedge clk);
    #1;
    write_golden(m, a, d);

    pass_count = pass_count + 1;
    $display("WRITE      test=%0d mode=%b addr=%h data=%h", test_count, m, a, d);
end
endtask

task check_rd_zero_when_disabled;
begin
    test_count = test_count + 1;

    rd_en  = 1'b0;
    w_en   = 1'b0;
    mode   = 3'b000;
    addr   = 32'h00000010;
    w_data = 32'h12345678;

    #1;

    if (rd_data !== 32'b0) begin
        fail_count = fail_count + 1;
        $display("FAIL RD_EN=0 test=%0d expected=0 got=%h time=%0t", test_count, rd_data, $time);
    end else begin
        pass_count = pass_count + 1;
        $display("PASS RD_EN=0 test=%0d", test_count);
    end
end
endtask

// ----------------------------
// Main test
// ----------------------------
initial begin
    $dumpfile("dmem_tb.vcd");
    $dumpvars(0, dmem_tb);

    test_count = 0;
    pass_count = 0;
    fail_count = 0;

    init_golden();
    do_reset();

    // Basic directed tests
    do_write(3'b000, 32'd16, 32'h12345678);
    check_read(3'b000, 32'd16);

    do_write(3'b001, 32'd32, 32'h0000ABCD); // halfword write
    check_read(3'b001, 32'd32);             // unsigned halfword read
    check_read(3'b010, 32'd32);             // signed halfword read

    do_write(3'b011, 32'd48, 32'h00000080); // byte write
    check_read(3'b011, 32'd48);             // unsigned byte read
    check_read(3'b100, 32'd48);             // signed byte read

    check_rd_zero_when_disabled();

    // Random testing
    for (i = 0; i < 1000; i = i + 1) begin
        // Random address within 1KB range
        addr = {$random} & 32'h000003FF;

        // Random data
        w_data = $random;

        // Randomly choose an operation
        case ($unsigned($random) % 2)
            0: begin
                // WRITE
                case ($unsigned($random) % 3)
                    0: mode = 3'b000; // word
                    1: mode = 3'b001; // halfword
                    2: mode = 3'b011; // byte
                endcase

                // Avoid out-of-bounds for the chosen access size
                if (mode == 3'b000) addr = $unsigned($random) % 1021; // 0..1020
                else if (mode == 3'b001) addr = $unsigned($random) % 1023; // 0..1022
                else addr = $unsigned($random) % 1024; // 0..1023

                do_write(mode, addr, w_data);
            end

            1: begin
                // READ
                case ($unsigned($random) % 5)
                    0: mode = 3'b000; // word
                    1: mode = 3'b001; // half unsigned
                    2: mode = 3'b010; // half signed
                    3: mode = 3'b011; // byte unsigned
                    4: mode = 3'b100; // byte signed
                endcase

                if (mode == 3'b000) addr = $unsigned($random) % 1021;
                else if (mode == 3'b001 || mode == 3'b010) addr = $unsigned($random) % 1023;
                else addr = $unsigned($random) % 1024;

                check_read(mode, addr);
            end
        endcase
    end

    $display("------------------------------------");
    $display("DMEM TEST SUMMARY");
    $display("Total Tests : %0d", test_count);
    $display("Passed      : %0d", pass_count);
    $display("Failed      : %0d", fail_count);
    $display("------------------------------------");

    if (fail_count == 0)
        $display("ALL TESTS PASSED");
    else
        $display("SOME TESTS FAILED");

    #20;
    $finish;
end

endmodule