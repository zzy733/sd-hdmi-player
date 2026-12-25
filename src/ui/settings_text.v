`timescale 1ns/1ps
module settings_text(input wire [3:0] row,input wire [3:0] contrast,brightness,input wire [2:0] volume,
input wire [1:0] speed,zoom,input wire aspect,spectrum,slide_mode,picture_mode,input wire [2:0] resolution_mode,resolution,
output reg [127:0] text);
 localparam [7:0] ZERO=8'd37;
 always @* begin
  text=0;
  case(row)
   4'd0: begin
    text=128'h08090a00000000000000000000000000;
    text[7:0]=ZERO+contrast;
   end
   4'd1: begin
    text=128'h0b0a0000000000000000000000000000;
    text[7:0]=ZERO+(brightness>=10 ? brightness-10 : brightness);
    if(brightness>=10)text[15:8]=ZERO+1;
   end
   4'd2: begin
    text=128'h0c0d0e0a000000000000000000000000;
    text[7:0]=speed==0 ? 8'd34 : speed==1 ? 8'd35 : 8'd36;
   end
   4'd3: begin
    text=128'h0f100000000000000000000000000000;
    text[23:0]=zoom==0 ? 24'h262f26 : zoom==1 ? 24'h002731 : 24'h263027;
   end
   4'd4: begin
    text=128'h03040911000000000000000000000000;
    text[31:0]=aspect ? 32'h262b2f2e : 32'h00292f28;
   end
   4'd5: begin
    text=128'h12131400000000000000000000000000;
    case(resolution)

     3'd0:text[55:0]=56'h2b292531292d25;
     3'd1:text[55:0]=56'h292d2531282b25;
     3'd2:text[55:0]=56'h28272531272925;
     3'd3:text[55:0]=56'h2b292531282b25;
     3'd4:text[55:0]=56'h282b2531292d25;
     3'd5:text[55:0]=56'h2d2525312b2525;
     3'd6:text[55:0]=56'h262b2531262725;
     default:text[55:0]=0;
    endcase
    if(resolution_mode==0)text[55:0]=56'h00000000001e1f;
   end
   4'd6: begin
    text=128'h15160000000000000000000000000000;
    text[7:0]=spectrum ? 8'd32 : 8'd33;
   end
   4'd7: begin
    text=128'h07170000000000000000000000000000;
    text[7:0]=ZERO+volume;
   end
   4'd8: begin
    text=128'h33343536000000000000000000000000;
    text[15:0]=slide_mode ? 16'h371f : 16'h3839;
   end
   4'd9: begin
    text=128'h3a103b3c000000000000000000000000;
    text[15:0]=picture_mode ? 16'h3e3f : 16'h3d15;
   end
   4'd10: begin
    text=128'h18190000000000000000000000000000;
   end
   default:text=0;
  endcase
 end
endmodule
