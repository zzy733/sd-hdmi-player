`timescale 1ns/1ps

module audio_scope #(parameter X0=368,Y0=368,W=256,H=64,
 parameter [15:0] GRID=16'h4208, WAVE=16'h07e0)
(input wire clk, input wire reset, input wire signed [15:0] smp16, input wire smp_tick,
 input wire [9:0] x,y, input wire de, output reg [15:0] px, output reg hit);
 reg [7:0] samples [0:255]; reg [7:0] wr; reg [8:0] count;
 reg [7:0] sample_q; reg [9:0] dx_d,dy_d; reg valid_d,grid_d;
 wire in_region=de && x>=X0 && x<X0+W && y>=Y0 && y<Y0+H;
 wire [7:0] dx=x-X0;

 wire [7:0] rdaddr=(count==256)?wr+dx:dx;
 wire valid_now=in_region && ((count==256)||(dx<count));
 always @(posedge clk) begin
  if(reset) begin wr<=0; count<=0; end
  else if(smp_tick) begin samples[wr]<=smp16[15:8]; wr<=wr+1'b1; if(count<256) count<=count+1'b1; end
  sample_q<=samples[rdaddr]; dx_d<=x-X0; dy_d<=y-Y0;
  valid_d<=valid_now; grid_d<=in_region && (((x-X0)&63)==0 || ((y-Y0)&15)==0);
 end

 wire [5:0] wave_y=6'd31-$signed(sample_q[7:2]);
 always @* begin
  hit=0; px=0;
  if(grid_d) begin hit=1; px=GRID; end
  if(valid_d && dy_d==wave_y) begin hit=1; px=WAVE; end
 end
endmodule
