`timescale 1ns/1ps

module audio_pcm_fingerprint #(
 parameter [31:0] EXPECTED=32'h537a7f31
)(input wire clk,rst_n,valid,input wire [31:0] data,output reg [1:0] result);
 reg [13:0] count;
 reg [31:0] hash;
 wire [31:0] next_hash={hash[30:0],hash[31]} ^ data;
 always @(posedge clk or negedge rst_n) begin
  if(!rst_n)begin count<=0;hash<=0;result<=0;end
  else if(valid && result==0)begin
   hash<=next_hash;
   if(count==14'd16383)result <= next_hash==EXPECTED ? 2'd1 : 2'd2;
   else count<=count+1'b1;
  end
 end
endmodule
