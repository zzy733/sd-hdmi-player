`timescale 1ns/1ps

module text_overlay #(
 parameter FONT_FILE="src/ui/font8x16.hex", X0=16, Y0=16, BOTTOM_Y=448,
 parameter [15:0] COLOR=16'hffff
)(input wire clk, input wire [9:0] x,y, input wire de, input wire [15:0] px_in,
 input wire [7:0] cur_idx, media_total, input wire [15:0] cur_frame, frame_total,
 input wire [1:0] play_state, input wire seek_show, seek_forward,
 output reg [15:0] px_out, output reg hit);

 wire [7:0] rom_bits;
 reg  [7:0] bits; reg [2:0] col_d; reg active_d; reg [15:0] px_d;
 reg [6:0] ch; reg active; reg [4:0] charpos; reg [3:0] row;
 function [6:0] digit; input [15:0] n; begin digit=7'd48+(n%10); end endfunction
 always @* begin
  ch=7'd32; active=0; charpos=0; row=0;
  if(de && x>=X0 && x<X0+48 && y>=Y0 && y<Y0+16) begin
   active=1; charpos=(x-X0)>>3; row=y-Y0;
   case(play_state)
    2'd3: case(charpos) 0:ch="P"; 1:ch="A"; 2:ch="U"; 3:ch="S"; 4:ch="E"; endcase
    2'd2: case(charpos) 0:ch="P"; 1:ch="L"; 2:ch="A"; 3:ch="Y"; endcase
    default: case(charpos) 0:ch="L"; 1:ch="O"; 2:ch="A"; 3:ch="D"; endcase
   endcase
  end else if(de && x>=X0 && x<X0+72 && y>=Y0+16 && y<Y0+32) begin
   active=1; charpos=(x-X0)>>3; row=y-Y0-16;
   case(charpos)
    0:ch="S"; 1:ch="C"; 2:ch="H"; 3:ch=" ";
    4:ch=digit((cur_idx+16'd1)/10); 5:ch=digit(cur_idx+16'd1);
    6:ch="/"; 7:ch=digit(media_total/10); 8:ch=digit(media_total);
   endcase
  end else if(de && seek_show && x>=308 && x<332 && y>=232 && y<248) begin
   active=1; charpos=(x-308)>>3; row=y-232;
   case(charpos) 0:ch=seek_forward ? "+" : "-"; 1:ch="1"; 2:ch="0"; endcase
  end else if(de && x>=X0 && x<X0+56 && y>=BOTTOM_Y && y<BOTTOM_Y+16) begin
   active=1; charpos=(x-X0)>>3; row=y-BOTTOM_Y;
   case(charpos)
    0:ch=digit(cur_frame/100); 1:ch=digit(cur_frame/10); 2:ch=digit(cur_frame);
    3:ch="/"; 4:ch=digit(frame_total/100); 5:ch=digit(frame_total/10); 6:ch=digit(frame_total);
   endcase
  end
 end
 font_rom8x16 u_rom (.ch(ch), .row(row), .bits(rom_bits));
 always @(posedge clk) begin
  bits<=rom_bits; col_d<=((seek_show && x>=308 && x<332 && y>=232 && y<248) ? (x-308) : (x-X0)) & 7; active_d<=active; px_d<=px_in;
 end
 always @* begin hit=active_d && bits[7-col_d]; px_out=hit ? COLOR : px_d; end
endmodule
