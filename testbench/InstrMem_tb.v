`timescale 1ns/1ps

module instrmem_tb;

reg [31:0] addr;
wire [31:0] rd_instr;
localparam COUNT = 67;

instrmem #(.INSTR_COUNT(COUNT)) dut(
    .Addr(addr),
    .rd_instr(rd_instr)
);

integer i;

//testbench
initial begin
    $dumpfile("instrmem_tb.vcd");
    $dumpvars(0,instrmem_tb);

    addr = 0;

    #10;

    for(i = 0; i < COUNT; i = i+1) begin
        $display("Instruction: %d :: %h", i, rd_instr);
        addr = addr + 4;
        #5;
    end
end

endmodule