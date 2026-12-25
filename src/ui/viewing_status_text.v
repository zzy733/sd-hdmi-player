`timescale 1ns/1ps
module viewing_status_text(input wire row,input wire [3:0] contrast,brightness,
 input wire [2:0] volume,resolution_mode,resolution,input wire [1:0] speed,zoom,
 input wire aspect,spectrum,slide_mode,output reg [287:0] text);
 localparam [7:0] ZERO=8'd37;
 always @* begin
  if(!row)begin
   text=288'h08090a00250000000b0a00252d00000007170025000000151600200000000e0a00230000;
   text[248 +: 8]=ZERO+contrast;
   text[192 +: 8]=ZERO+(brightness>=10);
   text[184 +: 8]=ZERO+(brightness>=10 ? brightness-10 : brightness);
   text[128 +: 8]=ZERO+volume;
   text[72 +: 8]=spectrum ? 8'd32 : 8'd33;
   text[16 +: 8]=speed==0 ? 8'd34 : speed==1 ? 8'd35 : 8'd36;
  end else begin
   text=288'h0f1000262f260000091100292f280000121314001e1f0000000000003536003839000000;
   text[240 +: 24]=zoom==0 ? 24'h262f26 : zoom==1 ? 24'h002731 : 24'h263027;
   text[176 +: 32]=aspect ? 32'h262b2f2e : 32'h00292f28;
   if(resolution_mode!=0)begin
    case(resolution)
     3'd0:begin    text[72 +: 56]=56'h2b292531292d25; end
     3'd1:begin    text[72 +: 56]=56'h292d2531282b25; end
     3'd2:begin    text[72 +: 56]=56'h28272531272925; end
     3'd3:begin    text[72 +: 56]=56'h2b292531282b25; end
     3'd4:begin    text[72 +: 56]=56'h282b2531292d25; end
     3'd5:begin    text[72 +: 56]=56'h2d2525312b2525; end
     3'd6:begin    text[72 +: 56]=56'h262b2531262725; end
     default:;
    endcase
   end
   text[24 +: 16]=slide_mode ? 16'h371f : 16'h3839;
  end
 end
endmodule
