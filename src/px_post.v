`timescale 1ns / 1ps

module px_post #(
    parameter integer REGISTER_OUTPUT = 1
) (
    input wire clk_pixel,
    input wire rst_n,
    input wire en,
    input wire [3:0] gain,
    input wire [3:0] offset,
    input wire [23:0] px_in,
    input wire px_de,
    output reg [23:0] px_out,
    output reg px_de_out
);
    wire signed [4:0] factor = 5'sd4 + $signed({1'b0, (gain > 7 ? 4'd7 : gain)});
    wire signed [8:0] dr = $signed({1'b0, px_in[23:16]}) - 9'sd128;
    wire signed [8:0] dg = $signed({1'b0, px_in[15:8]}) - 9'sd128;
    wire signed [8:0] db = $signed({1'b0, px_in[7:0]}) - 9'sd128;

    (* use_dsp = "yes" *) wire signed [13:0] mr = dr * factor;
    (* use_dsp = "yes" *) wire signed [13:0] mg = dg * factor;
    (* use_dsp = "yes" *) wire signed [13:0] mb = db * factor;
    wire signed [13:0] brightness = ($signed({10'd0, offset}) - 14'sd8) <<< 2;
    wire signed [13:0] rr = (mr >>> 2) + 14'sd128 + brightness;
    wire signed [13:0] rg = (mg >>> 2) + 14'sd128 + brightness;
    wire signed [13:0] rb = (mb >>> 2) + 14'sd128 + brightness;
    function [7:0] clamp;
        input signed [13:0] value;
        begin
            if (value < 0) clamp = 8'd0;
            else if (value > 255) clamp = 8'd255;
            else clamp = value[7:0];
        end
    endfunction
    wire [23:0] result = en ? {clamp(rr), clamp(rg), clamp(rb)} : px_in;
    generate
        if (REGISTER_OUTPUT != 0) begin : g_registered
            always @(posedge clk_pixel or negedge rst_n) begin
                if (!rst_n) begin
                    px_out <= 24'd0;
                    px_de_out <= 1'b0;
                end else begin
                    px_out <= result;
                    px_de_out <= px_de;
                end
            end
        end else begin : g_combinational
            always @(*) begin
                px_out = rst_n ? result : 24'd0;
                px_de_out = rst_n && px_de;
            end
        end
    endgenerate
endmodule
