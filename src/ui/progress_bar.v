`timescale 1ns/1ps

module progress_bar #(parameter X0=16,Y0=472,W=256,H=5, ICON_X=600, ICON_Y=448,
 parameter [15:0] TRACK=16'h4208, FILL=16'h07ff, ICON=16'hffff)
(input wire [9:0] x,y, input wire de, input wire [15:0] px_in,
 input wire [7:0] progress, input wire [1:0] play_state,
 output reg [15:0] px_out, output reg hit);
 reg [9:0] dx,dy; reg filled, shape;
 always @* begin
  hit=0; px_out=px_in; dx=0; dy=0; filled=0; shape=0;
  if(de && x>=X0 && x<X0+W && y>=Y0 && y<Y0+H) begin
   dx=x-X0; filled=(progress==255)||(dx<progress); hit=1; px_out=filled?FILL:TRACK;
  end
  if(de && x>=ICON_X && x<ICON_X+12 && y>=ICON_Y && y<ICON_Y+12) begin
   dx=x-ICON_X; dy=y-ICON_Y;
   case(play_state)
    1: shape=(dx==0 || dx==11 || dy==0 || dy==11);
    2: shape=(dx<9 && dy>=dx/2 && dy<12-dx/2);
    3: shape=((dx>=1 && dx<=4)||(dx>=7 && dx<=10)) && dy>=1 && dy<=10;
    default: shape=0;
   endcase
   if(shape) begin hit=1; px_out=ICON; end
  end
 end
endmodule
