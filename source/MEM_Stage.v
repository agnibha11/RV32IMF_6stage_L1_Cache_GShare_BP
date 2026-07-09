//====================================================
// Project     : RV32IM 5 Stage Pipelined Processor
// Author      : Agnibha Sarkar
//
// Revision    : v1.0
// First Updated: 27-06-2026
//
// Changes:
// 1. Added output for PC+4 to be used in WB Stage  -  27-06-2026
// 2. Added output for ImmData to be used in WB Stage
// 3. Added MUX for Hazard Control and forwarding  -  29-06-2026
// 4. Removed - (Passed rs2 to next stage stage)  -  30-06-2026
// 5. Shifted Branch resolution from EX to MEM  -  29-06-2026
// 6. Added output for wr_data from MEM stage  -  30/06/2026
// 7. Added Data Cache Memory and Data Cache Controller  -  09-07-2026
//====================================================

module mem_stage(input clk, reset, dmemWE_in, dmemRE_in, mem_rs2_fwrd, input [2:0] dmemMode_in, input [31:0] ALUREsult_direct, data, ALUResult_in, PC_4_in, PC_Imm_in, ImmData_in, wr_data_WB, input regWE_in, input [1:0] regSEL_in, pcSEL_in, input [4:0] rd_reg_in, 
output [31:0] ALUResult_out, PC_Imm_out, memData, PC_4_out, ImmData_out, wr_data , output regWE_out, cache_miss, output [1:0] regSEL_out, pcSEL_out, output [4:0] rd_reg_out);
//Wires for Cache Controller
wire dcache_miss;

//Forward signals from previous stage

//To WB Stage with detection of a NOP due to cache miss
assign ALUResult_out = dcache_miss ? 32'b0 : ALUResult_in;
assign PC_4_out      = dcache_miss ? 32'b0 : PC_4_in;
assign ImmData_out   = dcache_miss ? 32'b0 : ImmData_in;
assign regSEL_out    = dcache_miss ? 2'b0  : regSEL_in;
assign rd_reg_out    = dcache_miss ? 5'b0  : rd_reg_in;
assign regWE_out     = regWE_in && !dcache_miss;
//assign rs2_out = rs2_in;

//TO EX Stage for Forwarding
assign wr_data = (regSEL_in == 2'b01) ? ALUResult_in :
                 (regSEL_in == 2'b10) ? ImmData_in :
                 (regSEL_in == 2'b11) ? PC_4_in :
                 32'hXXXXXXXX;


/* Branch resolution is performed in MEM stage itself, so 
PC+ImmData, ALUResult[0], and pcSEL is passed immediately to IF Stage
*/

//To IF Stage (not staged)
assign pcSEL_out = pcSEL_in;
assign PC_Imm_out = PC_Imm_in;

wire [31:0] fwrd_data;

// Hazard Forwarding
assign fwrd_data = mem_rs2_fwrd ? wr_data_WB : data;

//L1 Data Cache
wire [260:0] cache_data, cache_refill;
wire [255:0] block_dmem, dmem_wr_data;
wire [31:0] dmem_addr;
wire [4:0] cache_wr_index;
wire dmemRE, dmemWE, cacheWE;

//Cache SRAM
dcache_mem DCACHE(
    .clk(clk),
    .reset(reset),
    .we(cacheWE),
    .rd_index(ALUREsult_direct[9:5]),
    .wr_index(cache_wr_index),
    .wr_data(cache_refill),
    .rd_data(cache_data)
);

//Cache Controller
dcache_ctrl DCACHECTRL(
    .clk(clk),
    .reset(reset),
    .dmemRE_in(dmemRE_in),
    .dmemWE_in(dmemWE_in),
    .dmemMode(dmemMode_in),
    .addr(ALUResult_in),
    .st_fwrd_data(fwrd_data),
    .cache_data(cache_data),
    .block_dmem(block_dmem),
    .data(memData),
    .dmem_addr(dmem_addr),
    .cache_miss(dcache_miss),
    .dmemRE_out(dmemRE),
    .dmemWE_out(dmemWE),
    .cacheWE(cacheWE),
    .dmem_wr_data(dmem_wr_data),
    .cache_wr_index(cache_wr_index),
    .cache_refill(cache_refill)
);

assign cache_miss = dcache_miss;

//Data Memory DRAM
dmem DMEMORY(
    .clk(clk),
    .reset(reset),
    .w_en(dmemWE),
    .rd_en(dmemRE),
    .addr(dmem_addr),
    .w_data(dmem_wr_data),
    .rd_data(block_dmem)
);

endmodule