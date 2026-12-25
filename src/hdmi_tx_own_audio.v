`timescale 1ns / 1ps

module hdmi_tx_own_audio
#(
    parameter AUDIO_EN = 1'b1,
    parameter [2:0] TONE_DEFAULT = 3'd1,
    parameter SEND_AIF = 1'b1,
    parameter SEND_AVI = 1'b1,
parameter integer SKEW = -1,

    parameter EN_RUNTIME_AUDIO = 1'b0,
    parameter EN_VOLUME        = 1'b0,
    parameter EN_EXT_STEREO    = 1'b0,
    parameter EN_STREAM_FLUSH  = 1'b0
)
(
    input  wire        clk_pixel,
    input  wire        clk_pixel_5x,
    input  wire        rst_n,

    input  wire        vga_hs,
    input  wire        vga_vs,
    input  wire        vga_de,
    input  wire [23:0] vga_rgb,

    input  wire [2:0]  tone_sel,
    input  wire [2:0]  vol_shift,
    input  wire        mute,
    input  wire        ext_en,
    input  wire [15:0] ext_smp,

    output wire [15:0] smp16,
    output wire        smp_tick,

    output wire        HDMI_CLK_P,
    output wire        HDMI_D0_P,
    output wire        HDMI_D1_P,
    output wire        HDMI_D2_P,
    input wire [15:0] ext_smp_r,
    input wire stream_flush
);

    wire [2:0]  pull_cnt;
    wire        pull;
    wire [2:0]  avail;
    wire [23:0] q0_l, q0_r, q1_l, q1_r, q2_l, q2_r, q3_l, q3_r;
    wire [7:0]  fc;
    wire [31:0] sample_cnt;

    wire        di_en, grd_en;

    wire [2:0]  tone;

    generate
        if (EN_RUNTIME_AUDIO != 0) begin : g_runtime_tone
            reg [2:0] tone_lat;
            always @(posedge clk_pixel or negedge rst_n) begin
                if (!rst_n)
                    tone_lat <= TONE_DEFAULT;
                else if (!di_en && !grd_en)
                    tone_lat <= AUDIO_EN ? tone_sel : TONE_DEFAULT;
            end
            assign tone = tone_lat;
        end else begin : g_static_tone

            assign tone = TONE_DEFAULT;
        end
    endgenerate

    wire       isl_active;

    audio_src #(.EN_EXT_STEREO(EN_EXT_STEREO)) u_audio (
        .clk        (clk_pixel),
        .rst_n      (rst_n && !(EN_STREAM_FLUSH && stream_flush && ext_en)),
        .tone_sel   (tone),
        .active     (isl_active),
        .mute       (mute),
        .ext_en     (ext_en),
        .ext_smp    (ext_smp),
        .ext_smp_r  (ext_smp_r),
        .pull_cnt   (pull_cnt),
        .pull       (pull),
        .avail      (avail),
        .q0_l       (q0_l), .q0_r (q0_r),
        .q1_l       (q1_l), .q1_r (q1_r),
        .q2_l       (q2_l), .q2_r (q2_r),
        .q3_l       (q3_l), .q3_r (q3_r),
        .frame_cnt  (fc),
        .sample_cnt (sample_cnt),
        .smp16      (smp16),
        .smp_tick_o (smp_tick)
    );

    function signed [23:0] vol_apply;
        input signed [23:0] x;
        input        [2:0]  lv;
        reg   signed [23:0] b;
        begin
            b = x >>> (lv >> 1);
            vol_apply = lv[0] ? (b - (b >>> 2)) : b;
        end
    endfunction
    wire signed [23:0] qv0_l, qv0_r, qv1_l, qv1_r;
    wire signed [23:0] qv2_l, qv2_r, qv3_l, qv3_r;

    generate
        if (EN_VOLUME != 0) begin : g_runtime_vol
            reg [2:0] vol_lat;
            always @(posedge clk_pixel or negedge rst_n) begin
                if (!rst_n)
                    vol_lat <= 3'd0;
                else if (!di_en && !grd_en)
                    vol_lat <= vol_shift;
            end
            assign qv0_l = vol_apply(q0_l, vol_lat);
            assign qv0_r = vol_apply(q0_r, vol_lat);
            assign qv1_l = vol_apply(q1_l, vol_lat);
            assign qv1_r = vol_apply(q1_r, vol_lat);
            assign qv2_l = vol_apply(q2_l, vol_lat);
            assign qv2_r = vol_apply(q2_r, vol_lat);
            assign qv3_l = vol_apply(q3_l, vol_lat);
            assign qv3_r = vol_apply(q3_r, vol_lat);
        end else begin : g_bypass_vol

            assign qv0_l = q0_l;
            assign qv0_r = q0_r;
            assign qv1_l = q1_l;
            assign qv1_r = q1_r;
            assign qv2_l = q2_l;
            assign qv2_r = q2_r;
            assign qv3_l = q3_l;
            assign qv3_r = q3_r;
        end
    endgenerate

    wire [3:0]  sym_b, sym_g, sym_r;
    wire [9:0]  grd_b, grd_g, grd_r;
    wire        ctl1_c0, ctl2_c0;
    wire [9:0]  dbg_px, dbg_py;

    data_island #(
        .SEND_AIF  (SEND_AIF),
        .SEND_AVI  (SEND_AVI),
        .SKEW      (SKEW)
    ) u_di (
        .clk       (clk_pixel),
        .rst_n     (rst_n),
        .hs        (vga_hs),
        .vs        (vga_vs),
        .avail     (avail),
        .q0_l      (qv0_l), .q0_r (qv0_r),
        .q1_l      (qv1_l), .q1_r (qv1_r),
        .q2_l      (qv2_l), .q2_r (qv2_r),
        .q3_l      (qv3_l), .q3_r (qv3_r),
        .fc_in     (fc),
        .pull_cnt  (pull_cnt),
        .pull      (pull),
        .px_o      (dbg_px),
        .py_o      (dbg_py),
        .di_en     (di_en),
        .grd_en    (grd_en),
        .sym_b     (sym_b), .sym_g (sym_g), .sym_r (sym_r),
        .grd_b     (grd_b), .grd_g (grd_g), .grd_r (grd_r),
        .ctl1_c0   (ctl1_c0),
        .ctl2_c0   (ctl2_c0),
        .o_isl_active (isl_active)
    );

    wire [9:0] code_b, code_g, code_r;

    wire enc_b_c0 = vga_hs;
    wire enc_b_c1 = vga_vs;
    wire enc_g_c0 = AUDIO_EN ? ctl1_c0 : 1'b0;
    wire enc_g_c1 = 1'b0;
    wire enc_r_c0 = AUDIO_EN ? ctl2_c0 : 1'b0;
    wire enc_r_c1 = 1'b0;
    tmds_encoder u_enc_b (
        .clk   (clk_pixel),
        .rst_n (rst_n),
        .de    (vga_de),
        .din   (vga_rgb[7:0]),
        .c0    (enc_b_c0),
        .c1    (enc_b_c1),
        .dout  (code_b)
    );

    tmds_encoder u_enc_g (
        .clk   (clk_pixel),
        .rst_n (rst_n),
        .de    (vga_de),
        .din   (vga_rgb[15:8]),
        .c0    (enc_g_c0),
        .c1    (enc_g_c1),
        .dout  (code_g)
    );

    tmds_encoder u_enc_r (
        .clk   (clk_pixel),
        .rst_n (rst_n),
        .de    (vga_de),
        .din   (vga_rgb[23:16]),
        .c0    (enc_r_c0),
        .c1    (enc_r_c1),
        .dout  (code_r)
    );

    wire [9:0] t4_b, t4_g, t4_r;

    terc4_enc u_t4_b (.din (sym_b), .dout (t4_b));
    terc4_enc u_t4_g (.din (sym_g), .dout (t4_g));
    terc4_enc u_t4_r (.din (sym_r), .dout (t4_r));

    wire use_di  = AUDIO_EN & di_en;
    wire use_grd = AUDIO_EN & grd_en;

    wire [9:0] final_b = use_di ? t4_b : (use_grd ? grd_b : code_b);
    wire [9:0] final_g = use_di ? t4_g : (use_grd ? grd_g : code_g);
    wire [9:0] final_r = use_di ? t4_r : (use_grd ? grd_r : code_r);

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
        .code  (final_b),
        .serial(HDMI_D0_P)
    );

    tmds_serializer u_ser_g (
        .clk5x (clk_pixel_5x),
        .rst_n (rst_n),
        .load  (load),
        .code  (final_g),
        .serial(HDMI_D1_P)
    );

    tmds_serializer u_ser_r (
        .clk5x (clk_pixel_5x),
        .rst_n (rst_n),
        .load  (load),
        .code  (final_r),
        .serial(HDMI_D2_P)
    );

endmodule
