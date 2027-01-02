//====================================================
// Project     : RV32IM 6-Stage Pipelined Processor
// Author      : Agnibha Sarkar
// License     : GNU GPL v3.0 (see LICENSE)
//
// Revision    : v1.0
// First Updated: 12-07-2026
//
// Changes:
// - 8-bit tag and word-aligned target, 1248 bits instead of 1888  -  23-12-2026
//====================================================
//32 Entries BTB Cache, so 156 Bytes of BTB
module btb (input clk, reset, update_en, input [31:0] pc, update_pc, target_in,
output hit, output [31:0] target_out);

localparam ENTRIES = 32;
localparam TAG = 8; //two branches 32 KB apart share an entry, the wrong target is found in EX

// The Branch Target Buffer Cache
reg [ENTRIES-1:0] valid;
reg [TAG-1:0] tag_btb [0:ENTRIES-1];
reg [29:0] target [0:ENTRIES-1]; //word address

// Check for hits using current PC
wire [4:0] index_current, index_update;
assign index_current = pc[6:2];
assign index_update = update_pc[6:2];
assign hit = valid[index_current] && (pc[7 +: TAG] == tag_btb[index_current]);
assign target_out = {target[index_current], 2'b00};

//This update is after resolution in MEM stage
always @(posedge clk or posedge reset) begin
    if(reset) valid <= {ENTRIES{1'b0}};
    else if(update_en) valid[index_update] <= 1'b1;
end

always @(posedge clk) begin
    if(update_en) begin
        tag_btb[index_update] <= update_pc[7 +: TAG];
        target[index_update] <= target_in[31:2];
    end
end

endmodule
