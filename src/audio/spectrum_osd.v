`timescale 1ns/1ps

module spectrum_osd #(
 parameter integer REGISTER_OUTPUT=0,
 parameter [9:0] BAR_X0=440,parameter [8:0] BAR_Y0=376,
 parameter [8:0] BAR_H=80,parameter [4:0] BAR_W=22,BAR_GAP=2,
 parameter integer PEAK_EN=0,parameter [7:0] PEAK_DECAY=2
)(input wire clk_pixel,rst_n,en,input wire [9:0] hpos,input wire [8:0] line_cnt,
 input wire [23:0] px_in,input wire px_de,input wire [63:0] bar,
 output reg [23:0] osd_rgb,output reg osd_de);
 reg [7:0] level[0:7];integer i;
 wire tick=px_de && hpos==639 && line_cnt==479;
 always @(posedge clk_pixel or negedge rst_n)begin
  if(!rst_n)for(i=0;i<8;i=i+1)level[i]<=0;
  else if(tick)for(i=0;i<8;i=i+1)begin
   if(bar[i*8+:8]>level[i]) level[i]<=level[i]+(({1'b0,bar[i*8+:8]}-level[i]+9'd1)>>1);
   else if({1'b0,level[i]}>{1'b0,bar[i*8+:8]}+9'd3)level[i]<=level[i]-3;
   else level[i]<=bar[i*8+:8];
  end
 end
 wire [9:0] dx=hpos-BAR_X0;
 reg [2:0] phase;reg [4:0] col;
 always @(posedge clk_pixel or negedge rst_n)begin
  if(!rst_n)begin phase<=0;col<=0;end
  else if(!px_de || hpos<BAR_X0 || hpos>=BAR_X0+160)begin phase<=0;col<=0;end
  else if(phase==4)begin phase<=0;col<=col+1'b1;end
  else phase<=phase+1'b1;
 end
 wire [2:0] band=col[4:2];
 wire [7:0] a=level[band],b=level[band==7 ? 7 : band+1'b1];
 wire [9:0] mix=col[1:0]==0 ? {a,2'b0} : col[1:0]==1 ? ({a,1'b0}+a+b) :
  col[1:0]==2 ? ({a,1'b0}+{b,1'b0}) : (a+{b,1'b0}+b);

 function [6:0] display_height;
  input [7:0] v;
  begin
   if(v<16)display_height={3'd0,v[3:0]}+{4'd0,v[3:1]};
   else if(v<64)display_height=7'd24+((v-8'd16)>>1);
   else if(v<128)display_height=7'd48+((v-8'd64)>>2);
   else display_height=7'd64+((v-8'd128)>>3);
  end
 endfunction
 wire [6:0] height=display_height(mix[9:2]);
 wire [8:0] dy=line_cnt-BAR_Y0;
 wire [8:0] up=BAR_H-1-dy;
 wire in_bars=dx<160 && dy<BAR_H;
 wire top=up+1==height;
 wire lit=in_bars && up<height && phase<4 && (!top || (phase!=0 && phase!=3));

wire [23:0] result=(en && px_de && lit) ? 24'h0f1c4a : px_in;
 generate if(REGISTER_OUTPUT)begin:g_reg
  always @(posedge clk_pixel or negedge rst_n)begin
   if(!rst_n)begin osd_rgb<=0;osd_de<=0;end else begin osd_rgb<=result;osd_de<=px_de;end
  end
 end else begin:g_comb
  always @*begin osd_rgb=rst_n ? result : 0;osd_de=rst_n && px_de;end
 end endgenerate
endmodule
