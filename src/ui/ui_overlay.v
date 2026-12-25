`timescale 1ns/1ps

module ui_overlay #(
    parameter integer X0 = 16,
    parameter integer Y0 = 16,

    parameter FONT_FILE = "font8x16.hex"
) (
    input  wire        clk_pixel,
    input  wire        rst_n,

    input  wire        hs_in,
    input  wire        vs_in,
    input  wire        de_in,
    input  wire [23:0] rgb_in,
    input  wire [9:0]  x_in,
    input  wire [9:0]  y_in,

    input  wire [7:0]  cur_idx,
    input  wire [7:0]  media_total,
    input  wire [15:0] cur_frame,
    input  wire [15:0] frame_total,
    input  wire        playing,

    input wire paused,
    input wire seek_next,
    input wire seek_prev,

    input  wire signed [15:0] smp16,
    input  wire        smp_tick,

    output wire        hs_out,
    output wire        vs_out,
    output wire        de_out,
    output wire [23:0] rgb_out,
    output wire [7:0]  dbg_progress
);

    wire [9:0] x_p1 = (x_in >= 10'd857) ? 10'd0 : (x_in + 10'd1);

    wire [15:0] rgb565 = {rgb_in[23:19], rgb_in[15:10], rgb_in[7:3]};

    reg  [15:0] step_r;
    reg  [15:0] prog_acc;
    reg  [15:0] ft_d;
    reg  [15:0] cf_d;

    reg  [16:0] dv_rem;
    reg  [16:0] dv_quo;
    reg         dv_busy;
    reg  [15:0] dv_n;

    always @(posedge clk_pixel or negedge rst_n) begin
        if (!rst_n) begin
            step_r   <= 16'd0;
            prog_acc <= 16'd0;
            ft_d     <= 16'd0;
            cf_d     <= 16'd0;
            dv_rem   <= 17'd0;
            dv_quo   <= 17'd0;
            dv_busy  <= 1'b0;
            dv_n     <= 16'd0;
        end else begin
            if (frame_total != ft_d) begin

                ft_d     <= frame_total;
                cf_d     <= cur_frame;
                dv_n     <= frame_total;
                dv_rem   <= 17'd0;
                dv_quo   <= 17'd0;
                dv_busy  <= (frame_total > 16'd1);
                if (frame_total <= 16'd1) begin
                    step_r   <= 16'd0;
                    prog_acc <= 16'hFF00;
                end else begin
                    prog_acc <= 16'd0;
                end
            end else if (dv_busy) begin
                if ((dv_rem + {1'b0, dv_n}) >= 17'd65536) begin
                    dv_busy <= 1'b0;
                    step_r  <= dv_quo[15:0] + 16'd1;
                end else begin
                    dv_rem <= dv_rem + {1'b0, dv_n};
                    dv_quo <= dv_quo + 17'd1;
                end
            end else if (cur_frame != cf_d) begin
                cf_d <= cur_frame;
                if (cur_frame < cf_d)
                    prog_acc <= 16'd0;
                else if ((prog_acc + step_r) < prog_acc)
                    prog_acc <= 16'hFF00;
                else
                    prog_acc <= prog_acc + step_r;
            end
        end
    end

    wire [31:0] prog32 = {16'd0, cur_frame} * {16'd0, step_r};
    wire [7:0] progress = (frame_total <= 16'd1) ? 8'hFF :
                          (prog32[31:8] > 24'd255) ? 8'hFF : prog32[15:8];
    assign dbg_progress = progress;

    wire [1:0] play_state = paused ? 2'd3 : playing ? 2'd2 : 2'd1;

    reg [23:0] seek_timer;
    reg seek_forward;
    always @(posedge clk_pixel or negedge rst_n) begin
        if (!rst_n) begin seek_timer <= 0; seek_forward <= 0; end
        else if (seek_next || seek_prev) begin
            seek_timer <= 24'd13500000;
            seek_forward <= seek_next;
        end else if (seek_timer != 0) seek_timer <= seek_timer - 1'b1;
    end

    wire [15:0] txt_px;
    wire        txt_hit;
    wire [15:0] bar_px;
    wire        bar_hit;
    wire [15:0] scp_px;
    wire        scp_hit;

    text_overlay #(
        .FONT_FILE (FONT_FILE),
        .X0        (X0),
        .Y0        (Y0)
    ) u_text (
        .clk         (clk_pixel),
        .x           (x_p1),
        .y           (y_in),
        .de          (de_in),
        .px_in       (rgb565),
        .cur_idx     (cur_idx),
        .media_total (media_total),
        .cur_frame   (cur_frame),
        .frame_total (frame_total),
        .play_state  (play_state),
        .seek_show   (seek_timer != 0),
        .seek_forward(seek_forward),
        .px_out      (txt_px),
        .hit         (txt_hit)
    );

    progress_bar #(.TRACK(16'h10c4), .FILL(16'h260e), .ICON(16'h260e)) u_bar (
        .x          (x_in),
        .y          (y_in),
        .de         (de_in),
        .px_in       (rgb565),
        .progress   (progress),
        .play_state (play_state),
        .px_out     (bar_px),
        .hit        (bar_hit)
    );

    audio_scope #(.GRID(16'h10c4), .WAVE(16'h260e)) u_scope (
        .clk      (clk_pixel),
        .reset    (~rst_n),
        .smp16    (smp16),
        .smp_tick (smp_tick),
        .x        (x_p1),
        .y        (y_in),
        .de       (de_in),
        .px       (scp_px),
        .hit      (scp_hit)
    );

    wire [23:0] txt_888 = {txt_px[15:11], txt_px[15:13],
                           txt_px[10:5],  txt_px[10:9],
                           txt_px[4:0],   txt_px[4:2]};
    wire [23:0] bar_888 = {bar_px[15:11], bar_px[15:13],
                           bar_px[10:5],  bar_px[10:9],
                           bar_px[4:0],   bar_px[4:2]};
    wire [23:0] scp_888 = {scp_px[15:11], scp_px[15:13],
                           scp_px[10:5],  scp_px[10:9],
                           scp_px[4:0],   scp_px[4:2]};

    wire plate_top  = (x_in >= 10'd12) && (x_in < 10'd176) &&
                      (y_in >= 10'd12) && (y_in < 10'd52);
    wire plate_bot  = (x_in >= 10'd12) && (x_in < 10'd78) &&
                      (y_in >= 10'd444) && (y_in < 10'd468);
    wire [23:0] plate = (plate_top || plate_bot) ? 24'h101820 : 24'h000000;

    wire plate_seek = (seek_timer != 0) && (x_in >= 10'd300) && (x_in < 10'd340) &&
                      (y_in >= 10'd228) && (y_in < 10'd252);

    reg  [7:0] ci_d;
    reg  [2:0] fade_sub;
    reg  [2:0] fade_idx;
    reg        vs_d;

    always @(posedge clk_pixel or negedge rst_n) begin
        if (!rst_n) begin
            ci_d     <= 8'hFF;
            fade_sub <= 3'd0;
            fade_idx <= 3'd0;
            vs_d     <= 1'b0;
        end else begin
            vs_d <= vs_in;
            if (vs_in & ~vs_d) begin
                if (cur_idx != ci_d) begin
                    ci_d     <= cur_idx;
                    fade_sub <= 3'd0;
                    fade_idx <= 3'd0;
                end else if (fade_idx != 3'd5) begin
                    if (fade_sub == 3'd7) begin
                        fade_sub <= 3'd0;
                        fade_idx <= fade_idx + 3'd1;
                    end else begin
                        fade_sub <= fade_sub + 3'd1;
                    end
                end
            end
        end
    end

    function [7:0] fade_att;
        input [7:0] v;
        input [2:0] lv;
        begin
            case (lv)
                3'd0:    fade_att = 8'd0;
                3'd1:    fade_att = v >> 3;
                3'd2:    fade_att = v >> 2;
                3'd3:    fade_att = v >> 1;
                3'd4:    fade_att = (v >> 1) + (v >> 2);
                default: fade_att = v;
            endcase
        end
    endfunction

    wire [15:0] rem16      = (frame_total > cur_frame) ? (frame_total - cur_frame) : 16'd0;

    wire [2:0]  fadeout_lvl = (frame_total <= 16'd1) ? 3'd5 :
                              (cur_frame == 16'd0)   ? 3'd0 :
                              (rem16 >= 16'd5)       ? 3'd5 :
                              (rem16 <= 16'd1)       ? 3'd0 : (rem16[2:0] - 3'd1);
    wire [2:0]  fade_lvl    = (fadeout_lvl < fade_idx) ? fadeout_lvl : fade_idx;

    wire [23:0] mix_all = txt_hit ? 24'hE8F0F8 :
                          bar_hit ? ((bar_px == 16'h10c4) ? 24'h101820 : 24'h20C0D0) :
                          scp_hit ? ((scp_px == 16'h10c4) ? 24'h101820 : 24'h20C0D0) :
                          (plate_top || plate_bot || plate_seek) ? 24'h101820 : rgb_in;

    wire [23:0] rgb_fade = {fade_att(mix_all[23:16], fade_lvl),
                            fade_att(mix_all[15:8],  fade_lvl),
                            fade_att(mix_all[7:0],   fade_lvl)};

    assign rgb_out = de_in ? rgb_fade : 24'h000000;
    assign hs_out  = hs_in;
    assign vs_out  = vs_in;
    assign de_out  = de_in;

endmodule
