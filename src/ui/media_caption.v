`timescale 1ns/1ps

module media_caption(
 input wire clk_pixel,rst_n,en,frame_tick,
 input wire [2:0] track,input wire [9:0] hpos,input wire [8:0] line_cnt,
 input wire [23:0] px_in,input wire px_de,output wire [23:0] px_out
);
 reg [1:0] track_q;
 always @(posedge clk_pixel or negedge rst_n)
  if(!rst_n)track_q<=0;else if(frame_tick)track_q<=track[1:0];
 wire [9:0] nx=hpos+10'd1-10'd28;
 wire [8:0] ty=line_cnt-9'd400;
 wire [14:0] addr={track_q,ty[5:0],nx[8:2]};
 wire [7:0] bits;
 caption_rom u_rom(.clk(clk_pixel),.addr(addr),.bits(bits));
 wire [9:0] tx=hpos-10'd28;
 wire text_area=hpos>=28 && hpos<412 && line_cnt>=400 && line_cnt<452;
 wire [1:0] coverage=bits[(3-tx[1:0])*2+:2];
 reg [23:0] ink;
 always @*case(coverage)
  0:ink=24'h111a24;
  1:ink=24'h5c636c;
  2:ink=24'ha7adb4;
  3:ink=24'hf2f6fc;
 endcase
 wire corner=(line_cnt==390 || line_cnt==467) && (hpos<22 || hpos>=418);
 wire panel=hpos>=16 && hpos<424 && line_cnt>=390 && line_cnt<468 && !corner;
 wire accent=hpos>=28 && hpos<52 && line_cnt>=460 && line_cnt<462;
 assign px_out=(en && rst_n && px_de && panel) ?
   (accent ? 24'h536a91 : text_area ? ink : 24'h111a24) : px_in;
endmodule
