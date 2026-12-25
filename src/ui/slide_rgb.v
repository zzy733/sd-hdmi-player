`timescale 1ns/1ps

module slide_rgb(input wire [23:0] rgb_in,input wire [8:0] gain,
 output wire [23:0] rgb_out);
 (* use_dsp="yes" *) wire [16:0] r=rgb_in[23:16]*gain;
 (* use_dsp="yes" *) wire [16:0] g=rgb_in[15:8]*gain;
 (* use_dsp="yes" *) wire [16:0] b=rgb_in[7:0]*gain;
 assign rgb_out={r[15:8],g[15:8],b[15:8]};
endmodule
