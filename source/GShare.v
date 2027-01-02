//====================================================
// Project     : RV32IM 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v1.0
// First Updated: 12-07-2026
//
// Changes:
// - The counter read at prediction travels with the branch in pht_index[11:10],
//   the update writes its next value, no PHT read in MEM  -  21-12-2026
//====================================================
//10 Bit GHR with 1024 entries of 2 bit PHT, so 2 Kb (256 Bytes) of PHT
module gshare(input clk, reset, update_en, update_taken, input [31:0] pc, input [11:0] update_index,
output [11:0] pht_index, output taken); //{counter, index}

//pht_taken is the MSB of the 2 bit counter
//update_taken is the actual outcome
//update_en comes from the MEM stage

localparam ENTRIES = 1024; //Entries in PHT

reg [9:0] GHR;
reg [1:0] PHT [0:ENTRIES-1];

integer i;

//this is staged till the MEM stage and then returned in the event of a PHT update
wire [9:0] index;
assign index = GHR ^ pc[11:2]; //this is because all instruction are always 4 byte aligned, so lower t bits always 0
assign pht_index = {PHT[index], index};
assign taken = pht_index[11];

//Next counter value, from the counter read at prediction
wire [1:0] ctr;
reg [1:0] ctr_next;
assign ctr = update_index[11:10];
always @(*) begin
    if(update_taken) ctr_next = (ctr == 2'b11) ? 2'b11 : ctr + 2'b01; //Increase confidence
    else             ctr_next = (ctr == 2'b00) ? 2'b00 : ctr - 2'b01;
end

always @(posedge clk or posedge reset) begin
    if(reset) begin
        GHR <= 10'b0;
        for(i = 0; i < ENTRIES; i = i + 1)
            PHT[i] <= 2'b01; //The initial state is weakly not-taken
    end
    else if (update_en) begin
        //Update the GHR and PHT after the Branch resolution in MEM Stage
        PHT[update_index[9:0]] <= ctr_next;
        //Update the GHR
        GHR <= {GHR[8:0],update_taken};
    end
end

endmodule