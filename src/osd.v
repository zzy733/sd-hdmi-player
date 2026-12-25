`timescale 1ns / 1ps

module osd #(
    parameter integer REGISTER_OUTPUT = 1,
    parameter integer DIM_BACKGROUND = 0,
    parameter integer X0   = 8,
    parameter integer Y0   = 8,
    parameter integer COLS = 16
) (
    input wire clk_pixel,
    input wire rst_n,
    input wire en,
    input wire [9:0] hpos,
    input wire [8:0] line_cnt,
    input wire [23:0] px_in,
    input wire px_de,
    input wire [127:0] line0_text,
    input wire [127:0] line1_text,
    input wire text_valid,
    output reg [23:0] osd_rgb,
    output reg osd_de
);
    wire in_box = hpos >= X0[9:0] && hpos < (X0 + COLS * 8) &&
                  line_cnt >= Y0[8:0] && line_cnt < (Y0 + 32);
    wire [9:0] x = hpos - X0[9:0];
    wire [8:0] y = line_cnt - Y0[8:0];
    wire [6:0] cx = x[9:3];
    wire [2:0] bx = x[2:0];
    wire [3:0] by = y[3:0];
    wire [127:0] cur_line = y[4] ? line1_text : line0_text;
    wire [7:0] ch = (cx > 7'd15) ? 8'd32 : cur_line[8*cx +: 8];
    wire [7:0] rom_bits;
    font_rom u_font (.char_code(ch[7] ? 7'd0 : ch[6:0]), .row(by), .bits(rom_bits));

    wire [23:0] background = DIM_BACKGROUND ?
        {3'b000, px_in[23:19], 3'b000, px_in[15:11], 3'b000, px_in[7:3]} : 24'd0;
    wire [23:0] result = (en && px_de && text_valid && in_box) ?
        (rom_bits[7-bx] ? 24'hffffff : (en ? 24'h0A1420 : background)) : px_in;
    generate
        if (REGISTER_OUTPUT != 0) begin : g_registered
            always @(posedge clk_pixel or negedge rst_n) begin
                if (!rst_n) begin
                    osd_rgb <= 24'd0;
                    osd_de <= 1'b0;
                end else begin
                    osd_rgb <= result;
                    osd_de <= px_de;
                end
            end
        end else begin : g_combinational
            always @(*) begin
                osd_rgb = rst_n ? result : 24'd0;
                osd_de = rst_n && px_de;
            end
        end
    endgenerate
endmodule
