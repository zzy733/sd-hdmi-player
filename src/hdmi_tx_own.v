`timescale 1ns / 1ps

module hdmi_tx_own
(
    input  wire        clk_pixel,
    input  wire        clk_pixel_5x,
    input  wire        rst_n,

    input  wire        vga_hs,
    input  wire        vga_vs,
    input  wire        vga_de,
    input  wire [23:0] vga_rgb,

    output wire        HDMI_CLK_P,
    output wire        HDMI_D0_P,
    output wire        HDMI_D1_P,
    output wire        HDMI_D2_P
);

    wire [9:0] code_b;
    wire [9:0] code_g;
    wire [9:0] code_r;

    tmds_encoder u_enc_b (
        .clk   (clk_pixel),
        .rst_n (rst_n),
        .de    (vga_de),
        .din   (vga_rgb[7:0]),
        .c0    (vga_hs),
        .c1    (vga_vs),
        .dout  (code_b)
    );

    tmds_encoder u_enc_g (
        .clk   (clk_pixel),
        .rst_n (rst_n),
        .de    (vga_de),
        .din   (vga_rgb[15:8]),
        .c0    (1'b0),
        .c1    (1'b0),
        .dout  (code_g)
    );

    tmds_encoder u_enc_r (
        .clk   (clk_pixel),
        .rst_n (rst_n),
        .de    (vga_de),
        .din   (vga_rgb[23:16]),
        .c0    (1'b0),
        .c1    (1'b0),
        .dout  (code_r)
    );

    reg pix_toggle;
    always @(posedge clk_pixel or negedge rst_n) begin
        if (!rst_n) pix_toggle <= 1'b0;
        else        pix_toggle <= ~pix_toggle;
    end

    reg t1, t2, t3;
    always @(posedge clk_pixel_5x or negedge rst_n) begin
        if (!rst_n) begin
            t1 <= 1'b0;
            t2 <= 1'b0;
            t3 <= 1'b0;
        end else begin
            t1 <= pix_toggle;
            t2 <= t1;
            t3 <= t2;
        end
    end

    wire load = t2 ^ t3;

    tmds_serializer u_ser_clk (
        .clk5x (clk_pixel_5x),
        .rst_n (rst_n),
        .load  (load),
        .code  (10'b1111100000),
        .serial(HDMI_CLK_P)
    );

    tmds_serializer u_ser_b (
        .clk5x (clk_pixel_5x),
        .rst_n (rst_n),
        .load  (load),
        .code  (code_b),
        .serial(HDMI_D0_P)
    );

    tmds_serializer u_ser_g (
        .clk5x (clk_pixel_5x),
        .rst_n (rst_n),
        .load  (load),
        .code  (code_g),
        .serial(HDMI_D1_P)
    );

    tmds_serializer u_ser_r (
        .clk5x (clk_pixel_5x),
        .rst_n (rst_n),
        .load  (load),
        .code  (code_r),
        .serial(HDMI_D2_P)
    );

endmodule
