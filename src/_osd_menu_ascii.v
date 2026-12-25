module osd_menu_ascii #(
    parameter integer X0 = 40,
    parameter integer Y0 = 48,
    parameter integer LINES = 4,
    parameter integer COLS  = 16
) (
    input  wire        clk_pixel,
    input  wire        rst_n,
    input  wire        en,
    input  wire [9:0]  hpos,
    input  wire [8:0]  line_cnt,
    input  wire [23:0] px_in,
    input  wire        px_de,
    input  wire [LINES*COLS*8-1:0] text_flat,
    input  wire [2:0]  sel_line,
    output wire [23:0] px_out,
    output wire        px_de_out
);

    localparam integer BOX_W = COLS * 8;
    localparam integer BOX_H = LINES * 16;

    wire in_box = (hpos    >= X0[9:0]) && (hpos    <  (X0 + BOX_W)) &&
                  (line_cnt >= Y0[8:0]) && (line_cnt <  (Y0 + BOX_H));

    wire [9:0] bx = hpos    - X0[9:0];
    wire [8:0] by = line_cnt - Y0[8:0];

    wire [2:0]  cur_line = by[6:4];
    wire [8:0]  y_in_cell = {1'b0, by[3:0]};

    wire [5:0]  cx = {1'b0, bx[6:3]};
    wire [2:0]  fx = bx[2:0];

    wire [COLS*8-1:0] cur_text = text_flat[cur_line*COLS*8 +: COLS*8];
    wire [7:0]        ch       = cur_text[cx*8 +: 8];

    wire [7:0] rom_bits;
    font_rom_menu u_font (
        .char_code (ch[7] ? 7'd0 : ch[6:0]),
        .row       (y_in_cell[3:0]),
        .bits      (rom_bits)
    );

    wire is_sel   = (cur_line == sel_line);
    wire is_title = (cur_line == 3'd0);
    wire dot      = rom_bits[7 - fx];

    wire border_o = (bx == 10'd0) || (bx == (BOX_W[9:0] - 10'd1)) ||
                    (by == 9'd0) || (by == (BOX_H[8:0] - 9'd1));
    wire border_i = (bx == 10'd1) || (bx == (BOX_W[9:0] - 10'd2)) ||
                    (by == 9'd1) || (by == (BOX_H[8:0] - 9'd2));

    wire [23:0] sel_bg = (bx < 10'd24) ? 24'hFFE040 :
                         (bx < 10'd64) ? 24'hFFC020 : 24'hE09000;

    wire [23:0] bg_col = is_title ? 24'h103060 :
                         is_sel   ? sel_bg   : 24'h001028;
    wire [23:0] fg_col = is_title ? 24'hFFFFFF :
                         is_sel   ? 24'h000000 : 24'hFFFFFF;

    wire sel_bar = is_sel && (bx >= 10'd2) && (bx < 10'd5);

    wire draw = en && px_de && in_box;

    wire [9:0] shx = hpos - X0[9:0];
    wire [8:0] shy = line_cnt - Y0[8:0];
    wire in_shadow = en && px_de && !in_box &&
                     (hpos >= (X0[9:0] + 10'd3)) && (hpos < (X0[9:0] + BOX_W[9:0] + 10'd3)) &&
                     (line_cnt >= (Y0[8:0] + 9'd3)) && (line_cnt < (Y0[8:0] + BOX_H[8:0] + 9'd3));
    wire [23:0] shadow_col = {2'b00, px_in[23:18], 2'b00, px_in[15:10], 2'b00, px_in[7:2]};

    assign px_out = draw ? (border_o ? 24'h80C0E0 :
                            border_i ? 24'h203850 :
                            sel_bar  ? 24'hFFFFFF :
                            (dot ? fg_col : bg_col))
                         : (in_shadow ? shadow_col : px_in);
    assign px_de_out = px_de;

endmodule
