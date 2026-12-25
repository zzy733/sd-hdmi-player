`timescale 1ns/1ps

module track_fade_lead #(parameter integer SAMPLES=2880000,PER_FRAME=801)(
 input wire clk,rst_n,pop,input wire [1:0] speed,output wire near_end);
 reg [21:0] played;
 wire [21:0] lead=(speed==0 ? 33 : speed==1 ? 65 : 129)*PER_FRAME;
 wire [21:0] threshold=SAMPLES>lead ? SAMPLES-lead : 0;
 assign near_end=played>=threshold;
 always @(posedge clk or negedge rst_n)begin
  if(!rst_n)played<=0;
  else if(pop && played<SAMPLES)played<=played+1'b1;
 end
endmodule
