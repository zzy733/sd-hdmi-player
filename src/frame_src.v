`timescale 1ns / 1ps

module frame_src #(
    parameter integer EN_EFFECT  = 1,
    parameter integer EN_SCALE   = 1,
    parameter integer SLIDE_STEP = 16
)(
    input  wire        clk_pixel,
    input  wire        rst_n,

    input  wire [9:0]  hpos,
    input  wire [8:0]  line_cnt,
    input  wire [9:0]  px_cnt,
    input  wire        de,
    input  wire        vs,
    input  wire        de_rise,
    input  wire        vs_fall,

    input  wire [15:0] img_pixel,
    input  wire        img_ready,

    input  wire        src_sel,
    input  wire [23:0] vga_rgb,
    input  wire        vga_de,

    input  wire        slide_start,

    input  wire [1:0]  scale_sel,
    input  wire [1:0]  speed_sel,

    input  wire [10:0] src_w,
    input  wire [10:0] src_h,
    input  wire [16:0] sx_q16,
    input  wire [16:0] sy_q16,

    input  wire [9:0]  off_x,
    input  wire [8:0]  off_y,
    input  wire [10:0] dst_w,
    input  wire [9:0]  dst_h,

    output reg  [9:0]  rd_x,
    output reg         rd_line,
    output reg  [8:0]  req_row,
    output reg         req_par,
    output reg         req_toggle,

    output reg  [9:0]  slide_off,

    output reg  [23:0] px_out,
    output reg         px_de,
    output reg         px_border,
    output reg         slide_busy
);

    localparam integer H_ACTIVE = 640;
    localparam integer V_ACTIVE = 480;

    localparam integer STEP_FAST = 40;
    localparam integer STEP_MID  = 16;
    localparam integer STEP_SLOW = 8;

    wire [5:0] speed_step = (speed_sel == 2'd0) ? STEP_FAST :
                            (speed_sel == 2'd1) ? STEP_MID  : STEP_SLOW;

    reg [9:0] off;
    reg       act;

    reg [5:0] step_lat;

    always @(posedge clk_pixel or negedge rst_n) begin
        if (!rst_n) begin
            off        <= 10'd0;
            act        <= 1'b0;
            slide_busy <= 1'b0;
            slide_off  <= 10'd0;
            step_lat   <= STEP_MID;
        end else if (EN_EFFECT == 0) begin
            off        <= 10'd0;
            act        <= 1'b0;
            slide_busy <= 1'b0;
            slide_off  <= 10'd0;
            step_lat   <= STEP_MID;
        end else begin
            if (slide_start && !act) begin
                off        <= H_ACTIVE;
                act        <= 1'b1;
                slide_busy <= 1'b1;
                slide_off  <= H_ACTIVE;
                step_lat   <= speed_step;
            end else if (act && vs_fall) begin

                if (off <= step_lat) begin
                    off        <= 10'd0;
                    act        <= 1'b0;
                    slide_busy <= 1'b0;
                    slide_off  <= 10'd0;
                end else begin
                    off        <= off - step_lat;
                    slide_off  <= off - step_lat;
                end
            end
        end
    end

    wire [10:0] base_x = {1'b0, hpos} + 11'd1;

    wire [10:0] slide_x = base_x;

    wire        scale_x2 = (scale_sel == 2'd1) && (EN_SCALE != 0);
    wire        scale_d2 = (scale_sel == 2'd2) && (EN_SCALE != 0);

    wire [10:0] off_x_w  = {1'b0, off_x};
    wire [10:0] rect_r   = off_x_w + dst_w;
    wire        in_rect_x = (slide_x >= off_x_w) && (slide_x < rect_r);
    wire [10:0] lx        = slide_x - off_x_w;

    wire [31:0] src_x_mul = {21'd0, lx} * sx_q16;
    wire [10:0] src_x_raw = src_x_mul[26:16];

    wire [10:0] x2_base = ((src_w >> 1) > (dst_w >> 2)) ? ((src_w >> 1) - (dst_w >> 2)) : 11'd0;
    wire [10:0] xh_base = ((dst_w >> 1) > (src_w >> 2)) ? ((dst_w >> 1) - (src_w >> 2)) : 11'd0;
    wire [8:0]  y2_base = ((src_h >> 1) > (dst_h >> 2)) ? ((src_h >> 1) - (dst_h >> 2)) : 9'd0;
    wire [8:0]  yh_base = ((dst_h >> 1) > (src_h >> 2)) ? ((dst_h >> 1) - (src_h >> 2)) : 9'd0;
    wire [10:0] src_x_z = scale_x2 ? (x2_base + {1'b0, src_x_raw[10:1]}) :
                          scale_d2 ? ((src_x_raw < xh_base) ? src_w : ((src_x_raw - xh_base) << 1)) :
                                     src_x_raw;

    wire h_active = in_rect_x && (src_x_z < src_w);

    wire [10:0] dcol_w   = {1'b0, hpos} - 11'd1;
    wire        in_rect_x_px = (dcol_w >= off_x_w) &&
                               (dcol_w < (off_x_w + dst_w));

    wire [10:0] dcol_lx  = dcol_w - off_x_w;
    wire [31:0] px_mul   = {21'd0, dcol_lx} * sx_q16;
    wire [10:0] px_src_x = px_mul[26:16];
    wire [10:0] px_src_z = scale_x2 ? (x2_base + {1'b0, px_src_x[10:1]}) :
                           scale_d2 ? ((px_src_x < xh_base) ? src_w : ((px_src_x - xh_base) << 1)) :
                                      px_src_x;
    wire        src_ok_px = (px_src_z < src_w);

    always @(*) begin
        rd_x = h_active ? src_x_z[9:0] : 10'd0;
    end

    always @(*) begin
        rd_line = line_cnt[0];
    end

    wire [8:0]  disp_row_n = line_cnt + 1'b1;

    wire [8:0]  off_y_w   = off_y;
    wire [9:0]  rect_b    = {1'b0, off_y_w} + {1'b0, dst_h};
    wire        in_rect_y = (disp_row_n >= off_y_w) &&
                            ({1'b0, disp_row_n} < rect_b);
    wire [8:0]  ly        = disp_row_n - off_y_w;

    wire [31:0] src_row_mul = {23'd0, ly} * sy_q16;
    wire [8:0]  src_row_n   = src_row_mul[24:16];

    wire [8:0]  src_row_z   = scale_x2 ? (y2_base + (src_row_n >> 1)) :
                              scale_d2 ? ((src_row_n < yh_base) ? src_h[8:0] :
                                         ((src_row_n - yh_base) << 1)) :
                                         src_row_n;

    wire req_par_now = disp_row_n[0];

    always @(posedge clk_pixel or negedge rst_n) begin
        if (!rst_n) begin
            req_row    <= 9'd0;
            req_par    <= 1'b0;
            req_toggle <= 1'b0;
        end else begin
            if (vs_fall) begin
                req_row    <= 9'd0;
                req_par    <= 1'b0;
                req_toggle <= ~req_toggle;
            end else if (de_rise && (line_cnt != V_ACTIVE - 1)) begin

                req_row    <= !in_rect_y ? 9'd0 :
                              (src_row_z >= src_h) ? (src_h - 1) : src_row_z;
                req_par    <= req_par_now;
                req_toggle <= ~req_toggle;
            end
        end
    end

    wire [23:0] img_rgb = {
        img_pixel[15:11], img_pixel[15:13],
        img_pixel[10:5],  img_pixel[10:9],
        img_pixel[4:0],   img_pixel[4:2]
    };

    wire v_active = (line_cnt >= off_y) &&
                    ({1'b0, line_cnt} < ({1'b0, off_y} + {1'b0, dst_h}));

    wire [8:0]  lcur_px  = line_cnt - off_y;
    wire [31:0] py_mul   = {23'd0, lcur_px} * sy_q16;
    wire [8:0]  py_src   = py_mul[24:16];
    wire [8:0]  py_z     = scale_x2 ? (y2_base + (py_src >> 1)) :
                           scale_d2 ? ((py_src < yh_base) ? src_h[8:0] : ((py_src - yh_base) << 1)) :
                                      py_src;
    wire        py_ok    = (py_z < src_h);

    always @(*) begin
        px_out    = (img_ready && in_rect_x_px && src_ok_px && v_active && py_ok) ? img_rgb : 24'h000000;
        px_de     = img_ready;

        px_border = (scale_d2 && (hpos >= (H_ACTIVE / 2 - 2)) &&
                                  (hpos <  (H_ACTIVE / 2)));
    end

endmodule
