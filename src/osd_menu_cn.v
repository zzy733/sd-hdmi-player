module osd_menu #(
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
    output wire        px_de_out,

    output wire [7:0]  font_code,
    output wire [4:0]  font_row,
    input  wire [31:0] font_bits
);

    localparam integer BOX_W = COLS * 32;
    localparam integer BOX_H = LINES * 32 + 8;

    wire in_box = (hpos    >= X0[9:0]) && (hpos    <  (X0 + BOX_W)) &&
                  (line_cnt >= Y0[8:0]) && (line_cnt <  (Y0 + BOX_H));

    wire [9:0] bx = hpos    - X0[9:0];
    wire [8:0] by = line_cnt - Y0[8:0];

    wire [2:0]  cur_line = by[7:5];
    wire [8:0]  y_in_cell = {1'b0, by[4:0]};

    wire [5:0]  cx = bx[8:5];
    wire [4:0]  fx = bx[4:0];

    wire [COLS*8-1:0] cur_text = text_flat[cur_line*COLS*8 +: COLS*8];
    wire [7:0]        ch       = cur_text[(COLS-1-cx)*8 +: 8];

    assign font_code = ch;
    assign font_row  = y_in_cell[4:0];
    wire [31:0] rom_bits = font_bits;

    wire is_sel = (cur_line == sel_line);
    wire dot    = rom_bits[31 - fx];

    wire dotL = (fx > 5'd0)  ? rom_bits[31 - fx + 1] : 1'b0;
    wire dotR = (fx < 5'd31) ? rom_bits[31 - fx - 1] : 1'b0;
    wire halo = !dot && (dotL || dotR);

    wire [23:0] dim = {1'b0, px_in[23:1]};

    wire [23:0] row_bg = is_sel ? 24'h18C8B8 : dim;
    wire [23:0] row_fg = is_sel ? 24'h002028 : 24'hFFFFFF;

    wire bd_l = (hpos == X0[9:0]) || (hpos == (X0 + 1));
    wire bd_r = (hpos == (X0 + BOX_W - 1)) || (hpos == (X0 + BOX_W - 2));
    wire bd_t = (line_cnt == Y0[8:0]) || (line_cnt == (Y0 + 1));
    wire bd_b = (line_cnt == (Y0 + BOX_H - 1)) || (line_cnt == (Y0 + BOX_H - 2));
    wire border_px = bd_l || bd_r || bd_t || bd_b;

    wire sep_px    = (line_cnt == (Y0 + 32)) || (line_cnt == (Y0 + 33));

    wire draw = en && px_de && in_box;

    wire [23:0] halo_col = {
        (row_fg[23:17] + row_bg[23:17]) >> 1,
        (row_fg[15:9]  + row_bg[15:9])  >> 1,
        (row_fg[7:1]   + row_bg[7:1])   >> 1
    };

    assign px_out = draw ? (border_px ? 24'hFFFFFF :
                            sep_px    ? 24'hC0E8E0 :
                            dot       ? row_fg :
                            halo      ? halo_col : row_bg)
                         : px_in;
    assign px_de_out = px_de;

endmodule
