module dmem(input clk, reset, w_en, rd_en, input [2:0] mode, input [31:0] addr, w_data, output reg [31:0] rd_data);
//addr is always 32 bit since RISC V CPU has address space that is 32 bit wide (4GB of space)

reg [7:0] mem [1023:0]; //1KB of data memory
parameter ADDR_WIDTH = 10; //Actual size of the address bus -> log2(1024)

wire [ADDR_WIDTH-1:0] a ;
assign a = addr[ADDR_WIDTH-1:0]; //internal adddress bus

//Little Endian

integer i;
always @(posedge clk or posedge reset) begin
    if(reset) begin
        for(i = 0; i < 1024; i = i+1)
            mem[i] <= 0;
    end
    else if(w_en) begin
        case(mode)
            3'b000: {mem[a+3],mem[a+2],mem[a+1],mem[a]} <= w_data; //4 byte write
            3'b001, 3'b010: {mem[a+1],mem[a]} <= w_data[15:0]; //2 byte write
            3'b011, 3'b100: mem[a] <= w_data[7:0]; //1 byte write
            default: {mem[a+3],mem[a+2],mem[a+1],mem[a]} <= w_data; //4 byte write //This is a safer choice
        endcase
    end
end

//Read operation is purely combinational
always @(*) begin
    if(rd_en) begin
        case(mode)
            3'b000: rd_data = {mem[a+3], mem[a+2], mem[a+1], mem[a]}; //4 byte read
            3'b001: rd_data = {16'b0, mem[a+1], mem[a]}; //2 byte read no sign extend
            3'b010: rd_data = {{16{mem[a+1][7]}}, mem[a+1], mem[a]}; //2 byte read and sign extend
            3'b011: rd_data = {24'b0, mem[a]}; //1 byte read no sign extend
            3'b100: rd_data = {{24{mem[a][7]}}, mem[a]}; //1 byte read and sign extend
            default: rd_data = {mem[a+3], mem[a+2], mem[a+1], mem[a]}; //4 byte read
        endcase
    end
    else
        rd_data = 0; //clear the data bus
end

endmodule

//Later implementations: Load Address Misalign, Store Address Misalign Execptions and Address Out of Bounds Exception