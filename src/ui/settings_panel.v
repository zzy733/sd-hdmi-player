`timescale 1ns/1ps

module settings_panel(
 input wire clk_pixel,rst_n,en,frame_tick,
 input wire [9:0] hpos,input wire [8:0] line_cnt,
 input wire [23:0] px_in,input wire px_de,
 input wire [3:0] selected,contrast,brightness,
 input wire [2:0] volume,resolution_mode,resolution,
 input wire [1:0] speed,zoom,input wire aspect,spectrum,slide_mode,picture_mode,
 output wire [23:0] px_out,output wire px_de_out,
 input wire [5:0] status_font_code,input wire [4:0] status_font_row,
 output wire [47:0] status_font_bits
);
 reg [3:0] sel_q,gain_q,bright_q;
 reg [2:0] vol_q,rmode_q,res_q;
 reg [1:0] speed_q,zoom_q;
 reg aspect_q,spectrum_q,slide_q,picture_q;
 always @(posedge clk_pixel or negedge rst_n)begin
  if(!rst_n)begin
   sel_q<=0;gain_q<=0;bright_q<=8;vol_q<=0;rmode_q<=0;res_q<=0;
   speed_q<=1;zoom_q<=0;aspect_q<=0;spectrum_q<=1;slide_q<=0;picture_q<=0;
  end else if(frame_tick)begin
   sel_q<=selected;gain_q<=contrast;bright_q<=brightness;vol_q<=volume;
   rmode_q<=resolution_mode;res_q<=resolution;speed_q<=speed;zoom_q<=zoom;
   aspect_q<=aspect;spectrum_q<=spectrum;slide_q<=slide_mode;picture_q<=picture_mode;
  end
 end
 reg [4:0] fx;
 reg [3:0] cx;
 reg [3:0] ax;
 reg [4:0] ac;
 always @(posedge clk_pixel or negedge rst_n)begin
  if(!rst_n)begin fx<=0;cx<=0;end
  else if(!px_de || hpos<95 || hpos>=543)begin fx<=0;cx<=0;end
  else if(hpos==95)begin fx<=0;cx<=0;end
  else if(fx==27)begin fx<=0;cx<=cx+1'b1;end
  else fx<=fx+1'b1;
 end
 always @(posedge clk_pixel or negedge rst_n)begin
  if(!rst_n)begin ax<=0;ac<=0;end
  else if(!px_de || hpos<95 || hpos>=543)begin ax<=0;ac<=0;end
  else if(hpos==95)begin ax<=0;ac<=0;end
  else if(ax==13)begin ax<=0;ac<=ac+1'b1;end
  else ax<=ax+1'b1;
 end
 wire body=(line_cnt>=68 && line_cnt<420);
 wire header=(line_cnt>=28 && line_cnt<52);
 wire footer=(line_cnt>=436 && line_cnt<460);
 wire [8:0] by=line_cnt-9'd68;
 wire [3:0] row=by[8:5];
 wire [127:0] body_text;
 settings_text u_text(.row(row),.contrast(gain_q),.brightness(bright_q),.volume(vol_q),
  .speed(speed_q),.zoom(zoom_q),.aspect(aspect_q),.spectrum(spectrum_q),.slide_mode(slide_q),.picture_mode(picture_q),
  .resolution_mode(rmode_q),.resolution(res_q),.text(body_text));
 wire [127:0] text_row=header ? 128'h01020000000000000000000304050607 :
  footer ? 128'h1a1b0000000000001c1d000000000000 : body ? body_text : 128'd0;
 wire ascii_value=body && (row==0 || row==1 || row==3 || row==4 || row==7 || (row==5 && rmode_q!=0));
 wire half_draw=(ascii_value && hpos>=432 && hpos<544) ||
   (footer && ((hpos>=180 && hpos<222) || (hpos>=404 && hpos<446)));
 wire half_fetch=(ascii_value && hpos>=430 && hpos<544) ||
   (footer && ((hpos>=178 && hpos<222) || (hpos>=402 && hpos<446)));
 wire [4:0] fetch_col=ac+(ax>=12 ? 5'd1 : 5'd0);
 reg [7:0] footer_code;
 always @*case(fetch_col)
  6,22:footer_code=8'h32;
  7,23:footer_code=8'h2a;
  8:footer_code=8'h27;
  24:footer_code=8'h26;
  default:footer_code=0;
 endcase
 wire [7:0] code=half_fetch ? (footer ? footer_code : text_row[(15-fetch_col[3:0])*8+:8]) : text_row[(15-cx)*8+:8];
 wire glyph_y=header || footer || (body && by[4:0]>=4 && by[4:0]<28);
 wire [4:0] font_row=header ? (line_cnt-9'd28) : footer ? (line_cnt-9'd436) :
  glyph_y ? (by[4:0]-5'd4) : 5'd0;
 wire [47:0] font_bits;
 settings_font_rom u_font(.clk(clk_pixel),.code(en ? code[5:0] : status_font_code),
  .row(en ? font_row : status_font_row),.bits(font_bits));
 assign status_font_bits=font_bits;
 reg [47:0] glyph_shift;
 reg [27:0] ascii_shift;
 always @(posedge clk_pixel or negedge rst_n)begin
  if(!rst_n)glyph_shift<=0;
  else if(fx==1)glyph_shift<=font_bits;
  else if(fx>=2 && fx<26)glyph_shift<={glyph_shift[45:0],2'd0};
  else glyph_shift<=0;
 end
 always @(posedge clk_pixel or negedge rst_n)begin
  if(!rst_n)ascii_shift<=0;
  else if(ax==13)ascii_shift<=font_bits[37:10];
  else ascii_shift<={ascii_shift[25:0],2'd0};
 end
 wire footer_wide_char=!footer || cx==0 || cx==1 || cx==8 || cx==9;
 wire glyph_x=half_draw || (hpos>=96 && hpos<544 && fx>=2 && fx<26 &&
    !(ascii_value && cx>=9) && footer_wide_char);
 wire [1:0] coverage=half_draw ? ascii_shift[27:26] : glyph_shift[47:46];
 wire is_selected=body && row==sel_q;
 wire [2:0] style=header ? (cx<2 ? 3'd4 : 3'd5) : footer ? (half_draw ? 3'd6 : 3'd5) :
  cx>=9 ? (is_selected?3'd3:3'd2) : (is_selected?3'd1:3'd0);
 wire [23:0] ink;
 settings_palette u_palette(.style(style),.coverage(coverage),.color(ink));
 reg [2:0] inset;
 always @* begin
  if(line_cnt==12 || line_cnt==467)inset=6;
  else if(line_cnt==13 || line_cnt==466)inset=3;
  else if(line_cnt==14 || line_cnt==465)inset=2;
  else if(line_cnt==15 || line_cnt==464 || line_cnt==16 || line_cnt==463)inset=1;
  else inset=0;
 end
 wire panel=line_cnt>=12 && line_cnt<468 && hpos>=72+inset && hpos<568-inset;
 wire border=hpos==72+inset || hpos==567-inset || line_cnt==12 || line_cnt==467;
 wire separator=(line_cnt==64 || line_cnt==428) && hpos>=96 && hpos<544;
 wire highlight=is_selected && hpos>=88 && hpos<552 && by[4:0]>=1 && by[4:0]<31;
 wire accent=highlight && hpos<91 && by[4:0]>=4 && by[4:0]<28;
 wire keycap=line_cnt>=432 && line_cnt<464 &&
  ((hpos>=174 && hpos<228) || (hpos>=398 && hpos<452));
 wire [23:0] panel_color=border ? 24'h2b394a : separator ? 24'h253347 :
  accent ? 24'h5cc7e2 : highlight ? 24'h21354a : keycap ? 24'h223145 : 24'h111a24;
 wire [23:0] dim={1'b0,px_in[23:17],1'b0,px_in[15:9],1'b0,px_in[7:1]};
 assign px_out=(en && px_de) ? (panel ? ((glyph_x && glyph_y && coverage!=0) ? ink : panel_color) : dim) : px_in;
 assign px_de_out=px_de;
endmodule
