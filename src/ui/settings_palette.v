`timescale 1ns/1ps
module settings_palette(input wire [2:0] style,input wire [1:0] coverage,output reg [23:0] color);
 always @* case({style,coverage})
  5'd0:color=24'h111a24;
  5'd1:color=24'h575f69;
  5'd2:color=24'h9da4ae;
  5'd3:color=24'he3eaf4;
  5'd4:color=24'h21354a;
  5'd5:color=24'h667585;
  5'd6:color=24'hacb5c0;
  5'd7:color=24'hf2f6fc;
  5'd8:color=24'h111a24;
  5'd9:color=24'h434f5d;
  5'd10:color=24'h768596;
  5'd11:color=24'ha9bbd0;
  5'd12:color=24'h21354a;
  5'd13:color=24'h3f697e;
  5'd14:color=24'h5e9eb2;
  5'd15:color=24'h7dd3e6;
  5'd16:color=24'h111a24;
  5'd17:color=24'h5c636c;
  5'd18:color=24'ha7acb4;
  5'd19:color=24'hf2f6fc;
  5'd20:color=24'h111a24;
  5'd21:color=24'h3a4552;
  5'd22:color=24'h637181;
  5'd23:color=24'h8c9db0;
  5'd24:color=24'h223145;
  5'd25:color=24'h55677c;
  5'd26:color=24'h889eb4;
  5'd27:color=24'hbcd5ec;
  default:color=24'h111a24;
 endcase
endmodule
