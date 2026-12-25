`timescale 1ns/1ps
module viewing_status #(parameter integer START_HOLD_FRAMES=60)(
 input wire clk_pixel,rst_n,en,frame_tick,
 input wire [9:0] hpos,input wire [8:0] line_cnt,
 input wire [23:0] px_in,input wire px_de,
 input wire [3:0] contrast,brightness,input wire [2:0] volume,resolution_mode,resolution,
 input wire [1:0] speed,zoom,input wire aspect,spectrum,slide_mode,picture_mode,
 output wire [5:0] font_code,output wire [4:0] font_row,input wire [47:0] font_bits,
 output wire [23:0] px_out
);
 reg [3:0] cq,bq;reg [2:0] vq,rmq,rq;
 reg [1:0] sq,zq;reg aq,fq,tq,pq;
 always @(posedge clk_pixel or negedge rst_n)begin
  if(!rst_n)begin cq<=0;bq<=8;vq<=0;rmq<=0;rq<=0;sq<=1;zq<=0;aq<=0;fq<=1;tq<=0;pq<=0;end
  else if(frame_tick)begin
   cq<=contrast;bq<=brightness;vq<=volume;rmq<=resolution_mode;rq<=resolution;
   sq<=speed;zq<=zoom;aq<=aspect;fq<=spectrum;tq<=slide_mode;pq<=picture_mode;
  end
 end

 reg [6:0] scroll_col;
 reg [4:0] scroll_px;
 reg [6:0] hold_frames;
 always @(posedge clk_pixel or negedge rst_n)begin
  if(!rst_n)begin scroll_col<=0;scroll_px<=0;hold_frames<=0;end
  else if(frame_tick && en)begin
   if(hold_frames<START_HOLD_FRAMES)hold_frames<=hold_frames+1'b1;
   else if(scroll_px==23)begin
    scroll_px<=0;scroll_col<=scroll_col==83 ? 0 : scroll_col+1'b1;
   end else scroll_px<=scroll_px+1'b1;
  end
 end

 reg [6:0] fetch_col;
 reg [4:0] fetch_px,draw_px;
 always @(posedge clk_pixel or negedge rst_n)begin
  if(!rst_n)begin fetch_col<=0;fetch_px<=0;draw_px<=0;end
  else if(!px_de || hpos<31 || hpos>=608)begin
   fetch_col<=scroll_col;fetch_px<=scroll_px;draw_px<=scroll_px;
  end else begin
   draw_px<=fetch_px;
   if(fetch_px==23)begin
    fetch_px<=0;fetch_col<=fetch_col==83 ? 0 : fetch_col+1'b1;
   end else fetch_px<=fetch_px+1'b1;
  end
 end
 wire row=fetch_col>=36 && fetch_col<72;
 wire glyph_y=line_cnt>=22 && line_cnt<46;
 wire [8:0] fy=line_cnt-9'd22;
 assign font_row=glyph_y ? fy[4:0] : 0;
 wire [287:0] text;
 viewing_status_text u_text(.row(row),.contrast(cq),.brightness(bq),.volume(vq),
  .resolution_mode(rmq),.resolution(rq),.speed(sq),.zoom(zq),.aspect(aq),.spectrum(fq),.slide_mode(tq),.text(text));

 wire [5:0] local_col=row ? fetch_col-7'd36 : fetch_col[5:0];

 wire [63:0] mode_text=pq ? 64'h3b3c003e3f000000 : 64'h3b3c003d15000000;
 wire [7:0] code=fetch_col<72 ? text[(35-local_col)*8+:8] :
    fetch_col<80 ? mode_text[(79-fetch_col)*8+:8] : 0;
 assign font_code=code[5:0];
 wire [1:0] coverage=font_bits[(23-draw_px)*2+:2];
 reg [23:0] ink;
 always @*case(coverage)
  0:ink=24'h111a24;1:ink=24'h596471;2:ink=24'ha1aebb;3:ink=24'he9f3fb;
 endcase
 wire panel=hpos>=16 && hpos<624 && line_cnt>=12 && line_cnt<56;
 wire corner=(line_cnt==12 || line_cnt==55) && (hpos<22 || hpos>=618);
 wire accent=hpos>=22 && hpos<24 && line_cnt>=22 && line_cnt<46;
 wire text_area=hpos>=32 && hpos<608 && glyph_y;
 assign px_out=(en && rst_n && px_de && panel && !corner) ?
  (accent ? 24'h536a91 : text_area ? ink : 24'h111a24) : px_in;
endmodule
