module img_display_top
#(
    parameter integer POR_CYCLES  = 2_400_000,
    parameter integer KEY_CNT_MAX = 480_000,
    parameter integer CLKS_PER_BIT = 26,
    parameter integer MAX_LEN      = 4096,

    parameter integer K0_DOUBLE_CYCLES = 7_200_000,
    parameter integer DEMO_CYCLES = 135_000_000,
    parameter integer EN_TRACK_SYNC = 1,
    parameter integer EN_PICTURE_FADE = 1,
    parameter integer TRACK_COUNT = 4,
    parameter integer FADE_STEP       = 8,
    parameter integer SCROLL_MS       = 120,
    parameter [319:0] SCROLL_MSG      = "D14 DISPLAY DEMO 640X480P 60HZ ANLU 2026",
    parameter integer LONG_MS      = 600,
    parameter integer SLIDE_STEP   = 16,

    parameter integer EN_EFFECT    = 1,
    parameter integer EN_SCALE     = 1,
    parameter integer EN_OSD       = 1,
    parameter integer EN_POST      = 1,
    parameter [3:0]   POST_GAIN    = 4'd0,
    parameter [3:0]   POST_OFFSET  = 4'd8,
    parameter integer OSD_DIM_BACKGROUND = 0,

    parameter integer EN_AUDIO     = 1,
    parameter [2:0]   TONE_SEL     = 3'd0,
    parameter integer SEND_AIF     = 1,
    parameter integer SEND_AVI     = 1,

    parameter integer EN_SPEC_BAR  = 1,
    parameter integer EN_SPEC_AGC  = 0,

    parameter [1:0]   SPEED_SEL_INIT = 2'd1,

    parameter integer EN_SD_TEST   = 0,
    parameter integer EN_SD_PINTEST = 0,
`ifdef D14_VIDEO
    parameter integer EN_VIDEO       = 1,
`else
    parameter integer EN_VIDEO       = 0,
`endif
    parameter integer EN_SD_DUMP     = 0,

    parameter integer EN_PARAM_NV     = 1,
    parameter integer NV_MANUAL_SAVE  = 0,
    parameter integer NV_STABLE_CYC = 24_000_000,
    parameter [23:0]  NV_SLOT_A    = 24'h1FE000,
    parameter [23:0]  NV_SLOT_B    = 24'h1FF000
)
(
    input  wire clk_24m,
    input  wire key0_n,
    input  wire key1_n,
    input  wire fpga_rxd,
    output wire fpga_txd,

    output wire HDMI_CLK_P,
    output wire HDMI_D0_P,
    output wire HDMI_D1_P,
    output wire HDMI_D2_P,

    output wire sdcard_cs_n,
    output wire sdcard_sclk,
    output wire sdcard_mosi,
    input  wire sdcard_miso

    ,

    output wire param_flash_cs_n,
    output wire param_flash_sclk,
    output wire param_flash_mosi,
    input  wire param_flash_miso

);

    localparam integer H_ACTIVE       = 640;
    localparam integer V_ACTIVE       = 480;
    localparam integer WORDS_PER_LINE = 320;

    reg [21:0] por_cnt  = 22'd0;
    reg        por_done = 1'b0;

    always @(posedge clk_24m) begin
        if (por_cnt != POR_CYCLES[21:0]) begin
            por_cnt  <= por_cnt + 1'b1;
            por_done <= 1'b0;
        end else begin
            por_done <= 1'b1;
        end
    end

    wire clk_pixel;
    wire clk_pixel_5x;
    wire pll_locked;

    sys_pll u_sys_pll (
        .refclk   (clk_24m),
        .reset    (~por_done),
        .extlock  (pll_locked),
        .clk0_out (clk_pixel),
        .clk1_out (clk_pixel_5x)
    );

    wire por_rst_n = por_done & pll_locked;

    localparam [7:0] RST_CYCLES = 8'd255;

    reg [7:0] rst_cnt = 8'd0;

    always @(posedge clk_pixel or negedge por_rst_n) begin
        if (!por_rst_n)
            rst_cnt <= 8'd0;
        else if (rst_cnt != RST_CYCLES)
            rst_cnt <= rst_cnt + 1'b1;
    end

    wire sys_rst_n = (rst_cnt == RST_CYCLES);

    wire [9:0]  rd_x_b;
    wire        rd_line_b;
    wire [8:0]  req_row_b;
    wire        req_toggle_b;
    wire [23:0] px_b;
    wire        px_b_de;
    wire        px_b_border;
    wire        slide_busy_b;
    wire [9:0]  slide_off_b;

    reg ir_s1, ir_s2;
    reg src_s1, src_sel_s;

    wire k0_press, k1_press;
    wire k0_level, k0_release, k1_level, k1_release;

    key_debounce #(.CNT_MAX(KEY_CNT_MAX[23:0])) u_key0 (
        .clk(clk_24m), .rst_n(por_done), .key_n(key0_n),
        .key_level(k0_level), .key_press(k0_press), .key_release(k0_release)
    );
    key_debounce #(.CNT_MAX(KEY_CNT_MAX[23:0])) u_key1 (
        .clk(clk_24m), .rst_n(por_done), .key_n(key1_n),
        .key_level(k1_level), .key_press(k1_press), .key_release(k1_release)
    );

    reg mode = 1'b1;

    localparam integer LONG_CNT      = 24_000 * LONG_MS;

    reg [26:0] k1_hold_cnt;
    reg        k1_long_fired;
    reg        k1_short_evt;

    wire k1_down = ~k1_level;

    always @(posedge clk_24m or negedge por_rst_n) begin
        if (!por_rst_n) begin
            k1_hold_cnt   <= 27'd0;
            k1_long_fired <= 1'b0;
            k1_short_evt  <= 1'b0;
        end else begin
            k1_short_evt <= 1'b0;

            if (k1_down) begin

                if (k1_hold_cnt < LONG_CNT)
                    k1_hold_cnt <= k1_hold_cnt + 27'd1;

                if (k1_hold_cnt == LONG_CNT - 1)
                    k1_long_fired <= 1'b1;
            end else begin

                if (k1_hold_cnt != 27'd0 && !k1_long_fired)
                    k1_short_evt <= 1'b1;
                k1_hold_cnt   <= 27'd0;
                k1_long_fired <= 1'b0;
            end
        end
    end

    wire k1_long_evt = (k1_hold_cnt == LONG_CNT - 1) && k1_down && !k1_long_fired;

    localparam integer LONG_CNT_K0 = 24_000 * 800;

    reg [26:0] k0_hold_cnt;
    reg        k0_long_fired;
    wire       k0_down = ~k0_level;

    always @(posedge clk_24m or negedge por_rst_n) begin
        if (!por_rst_n) begin
            k0_hold_cnt   <= 27'd0;
            k0_long_fired <= 1'b0;
        end else if (k0_down) begin
            if (k0_hold_cnt < LONG_CNT_K0)
                k0_hold_cnt <= k0_hold_cnt + 27'd1;
            if (k0_hold_cnt == LONG_CNT_K0 - 1)
                k0_long_fired <= 1'b1;
        end else begin
            k0_hold_cnt   <= 27'd0;
            k0_long_fired <= 1'b0;
        end
    end

    wire k0_long_evt = (k0_hold_cnt == LONG_CNT_K0 - 1) && k0_down && !k0_long_fired;

    reg [1:0] osd_page;
    reg       k0_wait;
    reg       k0_click_evt;
    reg       menu_mode;
    reg [31:0] k0_click_cnt;
    reg        demo_on;
    reg        demo_px;
    reg [27:0] demo_div;
    always @(posedge clk_pixel or negedge sys_rst_n) begin
        if (!sys_rst_n) demo_px <= 1'b0;
        else            demo_px <= demo_on;
    end
    always @(posedge clk_24m or negedge por_rst_n) begin
        if (!por_rst_n) begin
            mode         <= 1'b1;
            osd_page     <= 2'd0;
            k0_wait      <= 1'b0;
            k0_click_cnt <= 32'd0;
            k0_click_evt <= 1'b0;
            demo_on      <= (EN_TRACK_SYNC != 0);
        end else begin
            k0_click_evt <= 1'b0;

            if (k0_wait) begin
                if (k0_press && k0_click_cnt < K0_DOUBLE_CYCLES - 1) begin

                    osd_page     <= (osd_page == 2'd3) ? 2'd0 : osd_page + 2'd1;
                    k0_wait      <= 1'b0;
                    k0_click_cnt <= 32'd0;
                end else if (k0_click_cnt >= K0_DOUBLE_CYCLES - 1) begin

                    if (!k0_down && !k0_long_fired) begin

                        if (!menu_mode) demo_on <= ~demo_on;
                        k0_click_evt <= 1'b1;
                    end

                    k0_wait      <= (k0_down && !k0_long_fired) || k0_press;
                    k0_click_cnt <= 32'd0;
                end else begin
                    k0_click_cnt <= k0_click_cnt + 32'd1;
                end
            end else if (k0_press) begin
                k0_wait      <= 1'b1;
                k0_click_cnt <= 32'd0;
            end
        end
    end

    localparam integer MENU_AUTOEXIT    = 0;
    localparam integer MENU_ITEMS       = 11;
    localparam [3:0]   MENU_LAST        = 4'd10;
    localparam [3:0]   MENU_PAGE1_BASE  = 4'd15;

    reg  [1:0]  speed_sel   = SPEED_SEL_INIT;
    reg  [2:0]  res_mode    = 3'd0;

    reg [10:0] mw [0:7];
    reg [10:0] mh [0:7];
    integer mi;
    reg  [1:0]  scale_sel_r = 2'd0;
    reg         asp_sel_r   = 1'b0;
    wire        fade_busy, fade_swap;
    wire [1:0]  fade_st;
    wire [8:0]  fade_gain;
    reg picture_fade_req;
    reg [2:0] fade_target;
    reg fade_wait_audio;
    wire wav_near_end;
    reg        fade_trig = 1'b0;
    reg        spd_req   = 1'b0;
    reg [2:0]  res_seen  = 3'd0;
    reg [1:0]  scl_seen  = 2'd0;

    localparam integer NV_OK=(EN_PARAM_NV!=0);

    wire        nv_load_valid;
    wire [3:0]  nv_load_pgain;
    wire [3:0]  nv_load_poff;
    wire        nv_busy;
    reg  [1:0]  nv_save_res;

    reg        nv_save_req;
    reg [3:0]  menu_item;
    reg [3:0]  m_gain, m_offset;
    reg [2:0]  m_tone;
    reg [2:0]  m_vol;
    reg        m_bar;
    reg m_slide;
    reg m_picture;
    wire av_unavailable;
    wire av_lowres;
    reg media_picture_seen;
    reg [5:0] media_restart_count;
    wire media_rst_n = por_rst_n && media_restart_count==0;
    always @(posedge clk_24m or negedge por_rst_n) begin
      if(!por_rst_n)begin media_picture_seen<=0;media_restart_count<=63;end
      else if(EN_PARAM_NV && !settings_load_once)media_restart_count<=63;
      else if(media_picture_seen!=m_picture)begin
        media_picture_seen<=m_picture;media_restart_count<=63;
      end else if(media_restart_count!=0)media_restart_count<=media_restart_count-1'b1;
    end
    wire nv_valid,nv_save_done,nv_save_fail,nv_id_ok;
    wire [3:0] nv_gain,nv_offset,nv_status;
    wire [23:0] nv_jedec;
    wire [31:0] nv_extra;
    reg settings_load_once,settings_user_changed;
    reg settings_pixel_ready1,settings_pixel_ready2;
    always @(posedge clk_24m or negedge por_rst_n)begin
      if(!por_rst_n)begin settings_pixel_ready1<=0;settings_pixel_ready2<=0;end
      else begin settings_pixel_ready1<=sys_rst_n;settings_pixel_ready2<=settings_pixel_ready1;end
    end
    reg [1:0] nv_speed_value;
    reg nv_speed_toggle;
    reg [1:0] nv_speed_back1,nv_speed_back2;
    always @(posedge clk_24m or negedge por_rst_n)begin
      if(!por_rst_n)begin nv_speed_back1<=SPEED_SEL_INIT;nv_speed_back2<=SPEED_SEL_INIT;end
      else begin nv_speed_back1<=speed_sel;nv_speed_back2<=nv_speed_back1;end
    end
    reg [27:0] menu_idle_cnt;
    reg        menu_param_evt;

    always @(posedge clk_24m or negedge por_rst_n) begin
        if (!por_rst_n) begin
            settings_load_once<=0;settings_user_changed<=0;
            nv_speed_value<=SPEED_SEL_INIT;nv_speed_toggle<=0;
            scale_sel_r<=0;asp_sel_r<=0;res_mode<=0;spd_req<=0;
            menu_mode      <= 1'b0;
            menu_item      <= 3'd0;
            m_gain         <= POST_GAIN;
            m_offset       <= POST_OFFSET;
            m_tone         <= 3'd0;
            m_vol          <= 3'd0;
            m_bar          <= (EN_SPEC_BAR != 0);
            m_slide <= 0;
            m_picture <= 0;
            menu_idle_cnt  <= 28'd0;
            menu_param_evt <= 1'b0;
            nv_save_req    <= 1'b0;
        end else begin
            menu_param_evt <= 1'b0;
            nv_save_req    <= 1'b0;

            if (res_seen != res_mode) begin
                res_seen  <= res_mode;
                fade_trig <= ~fade_trig;
            end
            if (scl_seen != scale_sel_r) begin
                scl_seen  <= scale_sel_r;
                fade_trig <= ~fade_trig;
            end

            if (k0_long_evt) begin
                menu_mode     <= ~menu_mode;
                menu_item     <= 4'd0;
                menu_idle_cnt <= 28'd0;
            end else if (menu_mode) begin
                if (MENU_AUTOEXIT != 0 && menu_idle_cnt >= 24_000 * 10_000) begin
                    menu_mode <= 1'b0;
                end else begin
                    menu_idle_cnt <= menu_idle_cnt + 28'd1;
                    if (k1_short_evt) begin
                        menu_item     <= (menu_item == MENU_LAST) ? 4'd0 : menu_item + 4'd1;
                        menu_idle_cnt <= 28'd0;
                    end else if (k0_click_evt) begin
                        menu_idle_cnt  <= 28'd0;

                        if (menu_item == MENU_LAST) begin
                            menu_mode <= 1'b0;
                        end else if (1'b0) begin

                        end else begin
                            menu_param_evt <= 1'b1;
                            settings_user_changed<=1;
                            case (menu_item)
                                4'd0: m_gain   <= (m_gain   == 4'd7 ) ? 4'd0  : m_gain   + 4'd1;
                                4'd1: m_offset <= (m_offset == 4'd15) ? 4'd0  : m_offset + 4'd1;
                                4'd2: spd_req      <= ~spd_req;
                                4'd3: scale_sel_r  <= (scale_sel_r  == 2'd2) ? 2'd0 : scale_sel_r  + 2'd1;
                                4'd4: asp_sel_r    <= ~asp_sel_r;
                                4'd5: res_mode     <= (res_mode     == 3'd6) ? 3'd0 : res_mode     + 3'd1;
                                4'd6: m_bar        <= ~m_bar;
                                4'd7: m_vol        <= (m_vol  == 3'd7) ? 3'd0 : m_vol  + 3'd1;
                                4'd8: m_slide <= ~m_slide;
                                4'd9: m_picture <= ~m_picture;
                                default: ;
                            endcase
                        end
                    end
                end
            end
            if(EN_PARAM_NV && nv_valid && settings_pixel_ready2 && !settings_load_once)begin
              settings_load_once<=1;
              if(!settings_user_changed && !(menu_mode && k0_click_evt))begin
                m_gain<=nv_gain;m_offset<=nv_offset;
                scale_sel_r<=nv_extra[3:2];asp_sel_r<=nv_extra[4];res_mode<=nv_extra[7:5];
                m_bar<=nv_extra[8];m_vol<=nv_extra[11:9];m_slide<=nv_extra[12];
                m_picture<=nv_extra[13];
                nv_speed_value<=nv_extra[1:0];nv_speed_toggle<=~nv_speed_toggle;
                menu_param_evt<=1;
              end
            end
            if(av_unavailable && !m_picture)begin
              m_picture<=1;settings_user_changed<=1;
            end
        end
    end

    wire disp_mode = (mode == 1'b1);

    reg [3:0] long_stretch, short_stretch;

    always @(posedge clk_24m or negedge por_rst_n) begin
        if (!por_rst_n) begin
            long_stretch  <= 4'd0;
            short_stretch <= 4'd0;
        end else begin
            if (k1_long_evt && !menu_mode)  long_stretch  <= 4'd15;
            else if (long_stretch != 0) long_stretch  <= long_stretch - 1'b1;

            if (k1_short_evt && !menu_mode) short_stretch <= 4'd15;
            else if (short_stretch != 0) short_stretch <= short_stretch - 1'b1;
        end
    end

    wire long_lvl  = (long_stretch  != 4'd0);
    wire short_lvl = (short_stretch != 4'd0);

    reg ls1, ls2, ls3;
    reg ss1, ss2, ss3;

    always @(posedge clk_pixel or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            ls1 <= 1'b0; ls2 <= 1'b0; ls3 <= 1'b0;
            ss1 <= 1'b0; ss2 <= 1'b0; ss3 <= 1'b0;
        end else begin
            ls1 <= long_lvl;   ls2 <= ls1;   ls3 <= ls2;
            ss1 <= short_lvl;  ss2 <= ss1;   ss3 <= ss2;
        end
    end

    wire long_pix  = ls2 & ~ls3;
    wire short_pix = ss2 & ~ss3;

    reg [3:0] sel_pix;

    reg [2:0] frame_slot;
    wire wav_track_finished;
    wire wav_stream_flush_px;
    wire [2:0] wav_active_track_px;
    wire wav_using_fallback_px;
    reg track_end_handled;

    reg [2:0] rmode_s1, rmode_s2;
    reg       asp_s1, asp_s2;
    always @(posedge clk_pixel or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            rmode_s1 <= 3'd0;
            rmode_s2 <= 3'd0;
            asp_s1 <= 1'b0; asp_s2 <= 1'b0;
        end else begin
            rmode_s1 <= res_mode;
            rmode_s2 <= rmode_s1;
            asp_s1 <= asp_sel_r; asp_s2 <= asp_s1;
        end
    end

    wire        mp_mem_we;
    wire [20:0] mp_mem_addr;
    wire [31:0] mp_mem_wdata;
    wire [2:0]  mp_disp_slot;
    wire        mp_disp_valid;
    wire [15:0] mp_media_w, mp_media_h, mp_media_n;
    wire        mp_ready;
    wire [7:0]  mp_fps;
    wire [15:0] mp_err_cnt, mp_underrun;

    wire media_on = (EN_VIDEO != 0) && mp_ready;

    wire        av_media_on;
    wire [15:0] av_spf;
    wire        av_frame_done;
    wire        av_pcm_pair_we;
    wire [2:0]  av_disp_slot;
    wire [15:0] av_shown_cnt;
    wire        av_underrun;

    reg         av_on_s1, av_on_s2;
    reg picture_s1,picture_s2,picture_applied;
    reg av_lowres_s1,av_lowres_s2;
    always @(posedge clk_pixel or negedge sys_rst_n)begin
      if(!sys_rst_n)begin picture_s1<=0;picture_s2<=0;av_lowres_s1<=0;av_lowres_s2<=0;end
      else begin picture_s1<=m_picture;picture_s2<=picture_s1;av_lowres_s1<=av_lowres;av_lowres_s2<=av_lowres_s1;end
    end
    always @(posedge clk_pixel or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            av_on_s1 <= 1'b0;
            av_on_s2 <= 1'b0;
        end else begin
            av_on_s1 <= av_media_on;
            av_on_s2 <= av_on_s1;
        end
    end
    wire av_video_on = av_on_s2;

    wire [10:0] cur_w = media_on ? mp_media_w[10:0] : mw[frame_slot];
    wire [10:0] cur_h = media_on ? mp_media_h[10:0] : mh[frame_slot];

    reg [2:0] auto_sel;
    always @(*) begin
        if      (cur_w == 11'd640 && cur_h == 11'd480) auto_sel = 3'd0;
        else if (cur_w == 11'd480 && cur_h == 11'd360) auto_sel = 3'd1;
        else if (cur_w == 11'd320 && cur_h == 11'd240) auto_sel = 3'd2;
        else if (cur_w == 11'd640 && cur_h == 11'd360) auto_sel = 3'd3;
        else if (cur_w == 11'd360 && cur_h == 11'd480) auto_sel = 3'd4;
        else if (cur_w == 11'd800 && cur_h == 11'd600) auto_sel = 3'd5;
        else                                            auto_sel = 3'd0;
    end

    reg [2:0] res_sel_px_r;
    always @(posedge clk_pixel or negedge sys_rst_n) begin
        if (!sys_rst_n) res_sel_px_r <= 3'd0;

        else            res_sel_px_r <= av_video_on ? (av_lowres_s2 ? 3'd6 : 3'd2)
                                      : ((rmode_s2 == 3'd0) ? auto_sel : (rmode_s2 - 3'd1));
    end
    wire [2:0] res_sel_px = res_sel_px_r;
    reg [2:0] slide_old_slot;
    reg [2:0] slide_new_slot;
    reg       slide_pend;
    reg       slide_go;

  wire ldr_active;
  wire [7:0] loaded_images;
  reg [7:0] loaded_images_s1,loaded_images_px;
  always @(posedge clk_pixel or negedge sys_rst_n) begin
    if(!sys_rst_n)begin loaded_images_s1<=0;loaded_images_px<=0;end
    else begin loaded_images_s1<=loaded_images;loaded_images_px<=loaded_images_s1;end
  end
  wire [15:0] ldr_bytes;
  wire [3:0]  wav_err, wav_dbg;

  wire reader_rst_n = por_done & disp_mode & ~ldr_active;

  wire writer_rst_n = por_done;

    wire       src_img = (sel_pix < 4'd8);
    wire [1:0] pat_sel = sel_pix[1:0];

    wire        vga_hs, vga_vs, vga_de;
    wire [23:0] vga_rgb;

    video_gen u_video_gen (
        .clk   (clk_pixel),
        .rst_n (sys_rst_n),
        .mode  (pat_sel),
        .hs    (vga_hs),
        .vs    (vga_vs),
        .de    (vga_de),
        .rgb   (vga_rgb)
    );

    reg [9:0] px_cnt;
    reg [8:0] line_cnt;
    reg       de_r;

    reg       vs_r;

    always @(posedge clk_pixel or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            px_cnt   <= 10'd0;
            line_cnt <= 9'd0;
            de_r     <= 1'b0;
            vs_r     <= 1'b1;
        end else begin
            de_r <= vga_de;
            vs_r <= vga_vs;

            if (!vga_de)
                px_cnt <= 10'd0;
            else if (px_cnt != H_ACTIVE - 1)
                px_cnt <= px_cnt + 1'b1;

            if (de_r && !vga_de)
                line_cnt <= (line_cnt == V_ACTIVE - 1) ? 9'd0 : line_cnt + 1'b1;
        end
    end

    wire de_rise = ~de_r &  vga_de;
    wire vs_fall =  vs_r & ~vga_vs;

    reg [24:0] fps_win;
    reg [7:0]  fps_cnt, fps_val;
    always @(posedge clk_pixel or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            fps_win <= 25'd0; fps_cnt <= 8'd0; fps_val <= 8'd0;
        end else if (fps_win >= 25'd25_000_000) begin
            fps_val <= fps_cnt;
            fps_cnt <= 8'd0;
            fps_win <= 25'd0;
        end else begin
            fps_win <= fps_win + 25'd1;
            if (vs_fall) fps_cnt <= fps_cnt + 8'd1;
        end
    end
    wire [3:0] fps_ten = (fps_val >= 8'd50) ? 4'd5 : (fps_val >= 8'd40) ? 4'd4 :
                        (fps_val >= 8'd30) ? 4'd3 : (fps_val >= 8'd20) ? 4'd2 :
                        (fps_val >= 8'd10) ? 4'd1 : 4'd0;

    wire [3:0] available_tracks=(TRACK_COUNT==4 && !loaded_images_px[3]) ? 4'd3 : TRACK_COUNT;
    wire [7:0] track_count_char = 8'd48 + available_tracks;
    wire [3:0] next_sel = EN_TRACK_SYNC ?
        ((sel_pix >= available_tracks-1) ? 4'd0 : sel_pix+4'd1) :
        ((sel_pix == 4'd11) ? 4'd0 : sel_pix+4'd1);
    wire [2:0] next_slide_slot = (EN_TRACK_SYNC && sel_pix[2:0]>=available_tracks-1) ?
        3'd0 : sel_pix[2:0]+3'd1;

    reg [2:0] slot_s1, slot_s2;

    reg slide_mode_s1,slide_mode_px;
    always @(posedge clk_pixel or negedge sys_rst_n) begin
        if(!sys_rst_n)begin slide_mode_s1<=0;slide_mode_px<=0;end
        else begin slide_mode_s1<=m_slide;slide_mode_px<=slide_mode_s1;end
    end
    wire use_fade = EN_PICTURE_FADE && !slide_mode_px;

    reg        spr_s1 = 1'b0, spr_s2 = 1'b0, spr_s3 = 1'b0;
    always @(posedge clk_pixel or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            spr_s1 <= 1'b0; spr_s2 <= 1'b0; spr_s3 <= 1'b0;
        end else begin
            spr_s1 <= spd_req;
            spr_s2 <= spr_s1;
            spr_s3 <= spr_s2;
        end
    end
    wire spd_inc_px = spr_s2 & ~spr_s3;

    reg nv_speed_req1,nv_speed_req2,nv_speed_ack;
    always @(posedge clk_pixel or negedge sys_rst_n)begin
      if(!sys_rst_n)begin nv_speed_req1<=0;nv_speed_req2<=0;end
      else begin nv_speed_req1<=nv_speed_toggle;nv_speed_req2<=nv_speed_req1;end
    end

    always @(posedge clk_pixel or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            nv_speed_ack<=0;
            sel_pix        <= 4'd0;
            demo_div <= 0;
            slot_s1        <= 3'd0;
            slot_s2        <= 3'd0;
            frame_slot     <= 3'd0;
            slide_old_slot <= 3'd0;
            slide_new_slot <= 3'd1;
            slide_pend     <= 1'b0;
            slide_go       <= 1'b0;
            speed_sel      <= SPEED_SEL_INIT;
            track_end_handled <= 0;
            picture_fade_req <= 0;
            fade_target <= 0;
            fade_wait_audio <= 0;
            picture_applied <= 0;
        end else begin

            slot_s1 <= sel_pix[2:0];
            slot_s2 <= slot_s1;

            slide_go <= 1'b0;
            picture_fade_req <= 0;
            if(EN_PICTURE_FADE ? wav_stream_flush_px : !wav_track_finished)
                track_end_handled <= 0;

            if (!av_video_on && short_pix && !slide_busy_b && !slide_pend && !fade_busy) begin
                if(use_fade) begin
                    fade_target <= next_sel[2:0];
                    picture_fade_req <= 1;
                    fade_wait_audio <= 0;
                end else if(EN_PICTURE_FADE && EN_EFFECT) begin
                    slide_old_slot <= sel_pix[2:0];
                    slide_new_slot <= next_sel[2:0];
                    slide_pend <= 1;
                end else sel_pix <= next_sel;
            end

            if (demo_div == (DEMO_CYCLES - 1)) demo_div <= 28'd0;
            else                             demo_div <= demo_div + 28'd1;

            if (!av_video_on && demo_px && (EN_TRACK_SYNC ? ((wav_track_finished || (use_fade && wav_near_end)) && !track_end_handled) :
                demo_div == (DEMO_CYCLES - 1)) &&
                !slide_busy_b && !slide_pend && !fade_busy && !short_pix && !long_pix) begin
                if(EN_TRACK_SYNC) track_end_handled <= 1;
                if(use_fade) begin
                    fade_target <= next_slide_slot;
                    picture_fade_req <= 1;
                    fade_wait_audio <= (EN_TRACK_SYNC != 0);
                end else if (sel_pix < 8 && EN_EFFECT != 0) begin
                    slide_old_slot <= sel_pix[2:0];
                    slide_new_slot <= next_slide_slot;
                    slide_pend <= 1'b1;
                end else sel_pix <= EN_TRACK_SYNC ? next_sel :
                    ((sel_pix >= 4'd7) ? 4'd0 : sel_pix + 4'd1);
            end

            if (!av_video_on && long_pix && (sel_pix < 4'd8) && !slide_busy_b && !slide_pend && !fade_busy) begin
                if(use_fade) begin
                    fade_target <= next_slide_slot;
                    picture_fade_req <= 1;
                    fade_wait_audio <= 0;
                end else begin
                    slide_old_slot <= sel_pix[2:0];
                    slide_new_slot <= next_slide_slot;
                    slide_pend <= 1'b1;
                end
            end

            else if ((long_pix && (sel_pix >= 4'd8) && !slide_busy_b && !slide_pend) || spd_inc_px) begin
                if (speed_sel == 2'd2)
                    speed_sel <= 2'd0;
                else
                    speed_sel <= speed_sel + 2'd1;
            end

            if (vs_fall) begin
                if(picture_applied!=picture_s2)begin
                    picture_applied<=picture_s2;
                    frame_slot<=0;sel_pix<=0;slot_s1<=0;slot_s2<=0;
                    slide_pend<=0;slide_go<=0;picture_fade_req<=0;
                    track_end_handled<=0;fade_wait_audio<=0;
                end else if (av_video_on) begin

                    frame_slot <= av_disp_slot;
                    sel_pix    <= {1'b0, av_disp_slot};
                end else if(EN_PICTURE_FADE && fade_swap) begin
                    frame_slot <= fade_target;
                    sel_pix <= {1'b0,fade_target};
                end else if (slide_pend) begin
                    slide_pend <= 1'b0;
                    slide_go   <= 1'b1;
                    frame_slot <= media_on ? mp_disp_slot : slide_new_slot;
                    sel_pix    <= {1'b0, slide_new_slot};
                end else if(!EN_PICTURE_FADE) begin
                    frame_slot <= media_on ? mp_disp_slot : slot_s2;
                end else if(media_on) begin
                    frame_slot <= mp_disp_slot;
                end
            end
            if(nv_speed_req2!=nv_speed_ack)begin
              nv_speed_ack<=nv_speed_req2;
              if(!spd_inc_px)speed_sel<=nv_speed_value;
            end
        end
    end

    reg [9:0] hpos = 10'd0;

    always @(posedge clk_pixel or negedge sys_rst_n) begin
        if (!sys_rst_n)
            hpos <= 10'd0;
        else
            hpos <= (hpos == 10'd857) ? 10'd0 : (hpos + 1'b1);
    end

    wire [10:0] rd_x_wide = {1'b0, hpos} + 11'd1;
    wire [9:0]  rd_x      = (rd_x_wide >= H_ACTIVE) ? 10'd0 : rd_x_wide[9:0];

    wire       req_toggle = req_toggle_b;
    wire [8:0] req_row    = req_row_b;

    wire        req_par_b;

    wire [1:0]  scale_sel_c = scale_sel_r;

    reg  [10:0] src_w_r = 11'd640, src_h_r = 11'd480;
    reg  [16:0] sx_q16_r = 17'd65536, sy_q16_r = 17'd65536;
    reg  [9:0]  off_x_r = 10'd0, dst_w_r = 10'd640;
    reg  [8:0]  off_y_r = 9'd0;
    reg  [9:0]  dst_h_r = 10'd480;

    wire [10:0] src_w   = src_w_r;
    wire [10:0] src_h   = src_h_r;
    wire [9:0]  src_wpl = src_w[10:1];
    wire [9:0]  off_x   = off_x_r;
    wire [8:0]  off_y   = off_y_r;
    wire [10:0] dst_w   = {1'b0, dst_w_r};
    wire [9:0]  dst_h   = dst_h_r;

    always @(*) begin

        case (res_sel_px)
            3'd0:    begin src_w_r=11'd640; src_h_r=11'd480; end
            3'd1:    begin src_w_r=11'd480; src_h_r=11'd360; end
            3'd2:    begin src_w_r=11'd320; src_h_r=11'd240; end
            3'd3:    begin src_w_r=11'd640; src_h_r=11'd360; end
            3'd4:    begin src_w_r=11'd360; src_h_r=11'd480; end
            3'd5:    begin src_w_r=11'd800; src_h_r=11'd600; end
            3'd6:    begin src_w_r=11'd160; src_h_r=11'd120; end
            default: begin src_w_r=11'd640; src_h_r=11'd480; end
        endcase

        if (asp_s2 == 1'b0) begin

            case (res_sel_px)
                3'd0:    begin sx_q16_r=17'd65536; sy_q16_r=17'd65536; off_x_r=10'd0;   off_y_r=9'd0;  dst_w_r=10'd640; dst_h_r=10'd480; end
                3'd1:    begin sx_q16_r=17'd49152; sy_q16_r=17'd49152; off_x_r=10'd0;   off_y_r=9'd0;  dst_w_r=10'd640; dst_h_r=10'd480; end
                3'd2:    begin sx_q16_r=17'd32768; sy_q16_r=17'd32768; off_x_r=10'd0;   off_y_r=9'd0;  dst_w_r=10'd640; dst_h_r=10'd480; end
                3'd3:    begin sx_q16_r=17'd65536; sy_q16_r=17'd65536; off_x_r=10'd0;   off_y_r=9'd60; dst_w_r=10'd640; dst_h_r=10'd360; end
                3'd4:    begin sx_q16_r=17'd65536; sy_q16_r=17'd65536; off_x_r=10'd140; off_y_r=9'd0;  dst_w_r=10'd360; dst_h_r=10'd480; end
                3'd5:    begin sx_q16_r=17'd81920; sy_q16_r=17'd81920; off_x_r=10'd0;   off_y_r=9'd0;  dst_w_r=10'd640; dst_h_r=10'd480; end
                3'd6:    begin sx_q16_r=17'd16384; sy_q16_r=17'd16384; off_x_r=10'd0; off_y_r=9'd0; dst_w_r=10'd640; dst_h_r=10'd480; end
                default: begin sx_q16_r=17'd65536; sy_q16_r=17'd65536; off_x_r=10'd0;   off_y_r=9'd0;  dst_w_r=10'd640; dst_h_r=10'd480; end
            endcase
        end else begin

            off_x_r = 10'd80;
            off_y_r = 9'd60;
            dst_w_r = 10'd480;
            dst_h_r = 10'd360;
            case (res_sel_px)
                3'd0:    begin sx_q16_r=17'd49152; sy_q16_r=17'd49152; end
                3'd1:    begin sx_q16_r=17'd65536; sy_q16_r=17'd65536; end
                3'd2:    begin sx_q16_r=17'd98304; sy_q16_r=17'd98304; end
                3'd3:    begin sx_q16_r=17'd49152; sy_q16_r=17'd49152; end
                3'd4:    begin sx_q16_r=17'd65536; sy_q16_r=17'd65536; end
                3'd5:    begin sx_q16_r=17'd39322; sy_q16_r=17'd39322; end
                3'd6:    begin sx_q16_r=17'd21846; sy_q16_r=17'd21846; end
                default: begin sx_q16_r=17'd49152; sy_q16_r=17'd49152; end
            endcase
        end
    end

    wire [31:0] sdram_dq;

    reg [2:0] tgl_sync;
    reg [8:0] row_s1, row_s2;

    reg [2:0] fs_s1,  fs_s2;
    reg [2:0] osl_s1, osl_s2;
    reg [2:0] nsl_s1, nsl_s2;
    reg [9:0] off_s1, off_s2;

    wire req_edge = tgl_sync[2] ^ tgl_sync[1];

    localparam [2:0] PF_IDLE   = 3'd0,
                     PF_WAIT_S = 3'd1,
                     PF_WAIT_1 = 3'd2,
                     PF_REQ_2  = 3'd3,
                     PF_WAIT_2 = 3'd4;

    reg [2:0]  pf_st;
    reg        rd_start  = 1'b0;
    reg [8:0]  lat_row   = 9'd0;
    reg        par_s1, par_s2;
    reg        lat_par   = 1'b0;
    reg [2:0]  lat_slot  = 3'd0;
    reg [8:0]  col_lat   = 9'd0;
    reg [8:0]  wrd_lat   = 9'd320;
    reg [9:0]  off_lat   = 10'd0;
    reg [10:0] wr_idx    = 11'd0;
    reg        img_ready = 1'b0;

    wire        rd_ready, rd_valid, rd_busy, rd_done;

    reg  [15:0] fetch_done_cnt;
    always @(posedge clk_24m or negedge reader_rst_n) begin
        if (!reader_rst_n) fetch_done_cnt <= 16'd0;
        else if (rd_done)  fetch_done_cnt <= fetch_done_cnt + 16'd1;
    end

    wire [31:0] rd_data;

    always @(posedge clk_24m or negedge reader_rst_n) begin
        if (!reader_rst_n) begin
            tgl_sync  <= 3'd0;
            row_s1    <= 9'd0;
            row_s2    <= 9'd0;
            fs_s1     <= 3'd0;  fs_s2  <= 3'd0;
            osl_s1    <= 3'd0;  osl_s2 <= 3'd0;
            nsl_s1    <= 3'd1;  nsl_s2 <= 3'd1;
            off_s1    <= 10'd0; off_s2 <= 10'd0;
            rd_start  <= 1'b0;
            pf_st     <= PF_IDLE;
            lat_row   <= 9'd0;
            lat_slot  <= 3'd0;
            col_lat   <= 9'd0;
            wrd_lat   <= src_wpl;
            off_lat   <= 10'd0;
            wr_idx    <= 11'd0;

            img_ready <= 1'b1;
        end else begin
            tgl_sync <= {tgl_sync[1:0], req_toggle};
            row_s1   <= req_row;
            row_s2   <= row_s1;

            fs_s1    <= frame_slot;       fs_s2  <= fs_s1;
            osl_s1   <= slide_old_slot;   osl_s2 <= osl_s1;
            nsl_s1   <= slide_new_slot;   nsl_s2 <= nsl_s1;
            off_s1   <= av_media_on ? 10'd0 : slide_off_b; off_s2 <= off_s1;
            par_s1   <= req_par_b;        par_s2 <= par_s1;

            rd_start <= 1'b0;

            if (rd_valid && (wr_idx != src_wpl - 1))
                wr_idx <= wr_idx + 1'b1;

            case (pf_st)

                PF_IDLE: begin
                    if (req_edge && rd_ready && !rd_busy) begin
                        lat_row  <= row_s2;
                        lat_par  <= par_s2;
                        off_lat  <= off_s2;
                        wr_idx   <= 11'd0;
                        rd_start <= 1'b1;

                        if (off_s2 == 10'd0 || off_s2[9:1] == 10'd0) begin

                            lat_slot <= fs_s2;
                            col_lat  <= 9'd0;
                            wrd_lat  <= src_wpl;
                            pf_st    <= PF_WAIT_S;
                        end else if (off_s2 >= 10'd640) begin

                            lat_slot <= osl_s2;
                            col_lat  <= 9'd0;
                            wrd_lat  <= src_wpl;
                            pf_st    <= PF_WAIT_S;
                        end else begin

                            lat_slot <= osl_s2;
                            col_lat  <= 9'd320 - off_s2[9:1];
                            wrd_lat  <= off_s2[9:1];
                            pf_st    <= PF_WAIT_1;
                        end
                    end
                end

                PF_WAIT_S: begin
                    if (rd_done) begin
                        img_ready <= 1'b1;
                        pf_st     <= PF_IDLE;
                    end
                end

                PF_WAIT_1: begin
                    if (rd_done) begin
                        lat_slot <= nsl_s2;
                        col_lat  <= 9'd0;
                        wrd_lat  <= 9'd320 - off_lat[9:1];
                        wr_idx   <= {1'b0, off_lat[9:1]};
                        pf_st    <= PF_REQ_2;
                    end
                end

                PF_REQ_2: begin
                    if (rd_ready && !rd_busy) begin
                        rd_start <= 1'b1;
                        pf_st    <= PF_WAIT_2;
                    end
                end

                PF_WAIT_2: begin
                    if (rd_done) begin
                        img_ready <= 1'b1;
                        pf_st     <= PF_IDLE;
                    end
                end

                default: pf_st <= PF_IDLE;
            endcase
        end
    end

    wire [17:0] row_off    = lat_row * src_wpl;
    wire [20:0] fetch_base = {lat_slot, 18'd0} + {3'd0, row_off} + {12'd0, col_lat};

    wire [10:0] sd_addr;
    wire [1:0]  sd_ba;
    wire        sd_cs_n, sd_ras_n, sd_cas_n, sd_we_n, sd_cke;
    wire [3:0]  sd_dm;

    wire [20:0] brg_base;
    wire [10:0] brg_total;
    wire        brg_start, brg_valid, brg_ready, brg_busy, brg_done;
    wire [31:0] brg_data;
    wire [3:0]  brg_dm;
    wire [7:0]  brg_level;
    wire        brg_ovf;

    sdram_ctrl #(
        .CHUNK    (512),
        .WR_CHUNK (256),
        .RD_LAT   (5)
    ) u_sdram_ctrl (
        .clk        (clk_24m),
        .rst_n      (por_rst_n),
        .ready      (rd_ready),
        .start      (rd_start),
        .base_word  (fetch_base),
        .total_words({23'd0, wrd_lat}),
        .data       (rd_data),
        .data_valid (rd_valid),
        .busy       (rd_busy),
        .done       (rd_done),
        .wr_start   (brg_start),
        .wr_base    (brg_base),
        .wr_total   (brg_total),
        .wr_data    (brg_data),
        .wr_dm      (brg_dm),
        .wr_valid   (brg_valid),
        .wr_ready   (brg_ready),
        .wr_busy    (brg_busy),
        .wr_done    (brg_done),
        .o_addr     (sd_addr),
        .o_ba       (sd_ba),
        .o_cs_n     (sd_cs_n),
        .o_ras_n    (sd_ras_n),
        .o_cas_n    (sd_cas_n),
        .o_we_n     (sd_we_n),
        .o_cke      (sd_cke),
        .o_dm       (sd_dm),
        .dq         (sdram_dq)
    );

    wire [7:0] rx_data;
    wire       rx_valid, rx_frame_err;

    wire [7:0]  p_cmd;
    wire [15:0] p_len;
    wire [7:0]  p_byte;
    wire        p_byte_valid;
    wire        p_ok, p_err, p_active, p_cmd_valid;

    wire        w_valid, w_ready, w_init_done;
    wire [31:0] w_addr, w_wdata;
    wire [3:0]  w_wstrb;

    wire [1:0]  w_state;
    wire [3:0]  w_slot, w_err;
    wire [31:0] w_word_count, w_xor, w_exp_words, w_exp_xor;
    wire        w_overrun;
    wire [10:0] w_meta_w;
    wire [10:0] w_meta_h;
    wire [2:0]  w_meta_slot;
    wire        w_meta_we;

  wire [7:0] dbg_ldr;

  wire        img_cmd;
  wire [7:0]  img_cmd_byte;
  wire        img_byte_valid;
  wire [7:0]  img_byte_data;

  img_writer u_writer (
        .clk             (clk_24m),
        .rst_n           (writer_rst_n),
        .cmd_valid       (img_cmd),
        .cmd             (img_cmd_byte),
        .byte_valid      (img_byte_valid),
                .byte_data       (img_byte_data),
        .sdram_valid     (w_valid),
        .sdram_ready     (w_ready),
        .sdram_addr      (w_addr),
        .sdram_wdata     (w_wdata),
        .sdram_wstrb     (w_wstrb),
        .sdram_init_done (w_init_done),
        .state           (w_state),
        .slot            (w_slot),
        .word_count      (w_word_count),
        .xor_acc         (w_xor),
        .expect_words    (w_exp_words),
        .expect_xor      (w_exp_xor),
        .err_code        (w_err),
        .byte_overrun    (w_overrun),
        .meta_w          (w_meta_w),
        .meta_h          (w_meta_h),
        .meta_slot       (w_meta_slot),
        .meta_we         (w_meta_we)
    );

    always @(posedge clk_24m or negedge por_rst_n) begin
        if (!por_rst_n) begin
            for (mi = 0; mi < 8; mi = mi + 1) begin
                mw[mi] <= 11'd640;
                mh[mi] <= 11'd480;
            end
        end else if (w_meta_we) begin
            mw[w_meta_slot] <= w_meta_w;
            mh[w_meta_slot] <= w_meta_h;
        end
    end

    wire        fifo_s_valid = media_on ? mp_mem_we     : w_valid;
    wire [31:0] fifo_s_addr  = media_on ? {9'd0, mp_mem_addr, 2'b00} : w_addr;
    wire [31:0] fifo_s_wdata = media_on ? mp_mem_wdata  : w_wdata;
    wire [3:0]  fifo_s_wstrb = media_on ? 4'hF          : w_wstrb;

    sdram_wr_fifo #(
        .FIFO_AW     (7),
        .BURST_LEN   (64),
        .IDLE_TO  (16)
    ) u_wr_fifo (
        .clk      (clk_24m),
        .rst_n    (por_rst_n),
        .s_valid  (fifo_s_valid),
        .s_ready  (w_ready),
        .s_addr   (fifo_s_addr),
        .s_wdata  (fifo_s_wdata),
        .s_wstrb  (fifo_s_wstrb),
        .flush    (p_ok),
        .b_start  (brg_start),
        .b_base   (brg_base),
        .b_total  (brg_total),
        .b_data   (brg_data),
        .b_dm     (brg_dm),
        .b_valid  (brg_valid),
        .b_ready  (brg_ready),
        .b_busy   (brg_busy),
        .b_done   (brg_done),
        .level    (brg_level),
        .ovf      (brg_ovf)
    );

    assign w_init_done = rd_ready;

    EG_PHY_SDRAM_2M_32 u_sdram (
        .clk   (clk_24m),
        .ras_n (sd_ras_n),
        .cas_n (sd_cas_n),
        .we_n  (sd_we_n),
        .addr  (sd_addr),
        .ba    (sd_ba),
        .dq    (sdram_dq),
        .cs_n  (sd_cs_n),
        .dm0   (sd_dm[0]),
        .dm1   (sd_dm[1]),
        .dm2   (sd_dm[2]),
        .dm3   (sd_dm[3]),
        .cke   (sd_cke)
    );

    wire [15:0] img_pixel;

    line_buffer #(

        .PIXELS (800),
        .LINES  (2)
    ) u_linebuf (
        .wr_clk      (clk_24m),
        .wr_en       (rd_valid),
        .wr_line     (lat_par),
        .wr_word_idx (wr_idx[8:0]),
        .wr_data     (rd_data),
        .rd_clk      (clk_pixel),
        .rd_line     (rd_line_b),
        .rd_pixel_x  (rd_x_b),
        .rd_pixel    (img_pixel)
    );

    frame_src #(
        .EN_EFFECT  (1),
        .EN_SCALE   (1),
        .SLIDE_STEP (SLIDE_STEP)
    ) u_frame_src (
        .clk_pixel   (clk_pixel),
        .rst_n       (sys_rst_n),
        .hpos        (hpos),
        .line_cnt    (line_cnt),
        .px_cnt      (px_cnt),
        .de          (vga_de),
        .vs          (vga_vs),
        .de_rise     (de_rise),
        .vs_fall     (vs_fall),
        .img_pixel   (img_pixel),
        .img_ready   (ir_s2),
        .src_sel     (src_sel_s),
        .vga_rgb     (vga_rgb),
        .vga_de      (vga_de),
                .slide_start (slide_go & ~av_video_on),
        .scale_sel   (scale_sel_c),
        .speed_sel   (speed_sel),
        .src_w       (src_w),
        .src_h       (src_h),
        .sx_q16      (sx_q16_r),
        .sy_q16      (sy_q16_r),
        .off_x       (off_x),
        .off_y       (off_y),
        .dst_w       (dst_w),
        .dst_h       (dst_h),
        .rd_x        (rd_x_b),
        .rd_line     (rd_line_b),
        .req_row     (req_row_b),
        .req_par     (req_par_b),
        .req_toggle  (req_toggle_b),
        .slide_off   (slide_off_b),
        .px_out      (px_b),
        .px_de       (px_b_de),
        .px_border   (px_b_border),
        .slide_busy  (slide_busy_b)
    );

    always @(posedge clk_pixel or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            ir_s1     <= 1'b0;
            ir_s2     <= 1'b0;
            src_s1    <= 1'b0;
            src_sel_s <= 1'b0;
        end else begin
            ir_s1     <= img_ready;
            ir_s2     <= ir_s1;
            src_s1    <= src_img;
            src_sel_s <= src_s1;
        end
    end

    wire [23:0] img_out = px_b;

    function [7:0] hexch;
        input [3:0] v;
        begin
            hexch = (v < 4'd10) ? (8'd48 + {4'd0, v}) : (8'd55 + {4'd0, v});
        end
    endfunction

    wire [10:0] dbg_mw = mw[frame_slot[2:0]];
    wire [10:0] dbg_mh = mh[frame_slot[2:0]];

    localparam integer DBG_BARS = 0;
    wire [23:0] dbg_bar_col = (px_cnt[9:7] == 3'd0) ? 24'hFFFFFF :
                              (px_cnt[9:7] == 3'd1) ? 24'hFFFF00 :
                              (px_cnt[9:7] == 3'd2) ? 24'h00FFFF :
                              (px_cnt[9:7] == 3'd3) ? 24'h00FF00 :
                              (px_cnt[9:7] == 3'd4) ? 24'hFF00FF :
                              (px_cnt[9:7] == 3'd5) ? 24'hFF0000 :
                              (px_cnt[9:7] == 3'd6) ? 24'h0000FF : 24'h202020;
    wire [23:0] px_src = (DBG_BARS != 0) ? dbg_bar_col :
                         (src_sel_s ? img_out : vga_rgb);

    wire [3:0] post_gain, post_offset;
    wire       post_command_ok, post_control_busy;

    generate if(EN_PARAM_NV)begin:g_nv
      param_store #(.SLOT_A_ADDR(NV_SLOT_A),.SLOT_B_ADDR(NV_SLOT_B),
        .DEF_GAIN(POST_GAIN),.DEF_OFFSET(POST_OFFSET),
        .DEF_EXTRA({19'd0,1'b0,3'd0,(EN_SPEC_BAR!=0),3'd0,1'b0,2'd0,SPEED_SEL_INIT}),
        .STABLE_CYC(NV_STABLE_CYC),.MANUAL_SAVE(0)) u_param_store(
        .clk(clk_24m),.rst_n(por_rst_n),.apply_ready(settings_load_once),.live_gain(m_gain),.live_offset(m_offset),
        .live_extra({18'd0,m_picture,m_slide,m_vol,m_bar,res_mode,asp_sel_r,scale_sel_r,nv_speed_back2}),
        .param_valid(nv_valid),.param_gain(nv_gain),.param_offset(nv_offset),.param_extra(nv_extra),
        .save_req(1'b0),.busy(nv_busy),.save_done(nv_save_done),.save_fail(nv_save_fail),
        .status(nv_status),.jedec_id(nv_jedec),.id_ok(nv_id_ok),
        .flash_cs_n(param_flash_cs_n),.flash_sclk(param_flash_sclk),
        .flash_mosi(param_flash_mosi),.flash_miso(param_flash_miso));
    end else begin:g_nv_stub
      assign nv_valid=0;assign nv_gain=POST_GAIN;assign nv_offset=POST_OFFSET;assign nv_extra=0;
      assign nv_busy=0;assign nv_save_done=0;assign nv_save_fail=0;assign nv_status=0;assign nv_jedec=0;assign nv_id_ok=0;
      assign param_flash_cs_n=1;assign param_flash_sclk=0;assign param_flash_mosi=1;
    end endgenerate
    assign nv_load_valid=0;
    assign nv_load_pgain=m_gain;
    assign nv_load_poff=m_offset;

    post_control #(.DEFAULT_GAIN(POST_GAIN), .DEFAULT_OFFSET(POST_OFFSET)) u_post_control (

        .clk_control(clk_24m), .clk_pixel(clk_pixel), .rst_n(sys_rst_n),
        .packet_rst_n(writer_rst_n), .cmd_valid(p_cmd_valid), .cmd(p_cmd),
        .packet_len(p_len), .byte_valid(p_byte_valid), .byte_data(p_byte),
        .frame_ok(p_ok), .frame_boundary(vs_fall),
        .command_ok(post_command_ok), .busy(post_control_busy),
        .load_valid(nv_load_valid | menu_param_evt), .load_gain(nv_load_pgain), .load_offset(nv_load_poff),
        .gain(post_gain), .offset(post_offset)
    );

    function [127:0] pack_text;
        input [127:0] text_msb_first;
        integer i;
        begin
            for (i = 0; i < 16; i = i + 1)
                pack_text[8*i +: 8] = text_msb_first[8*(15-i) +: 8];
        end
    endfunction

    reg [1:0] osd_page_mailbox;
    reg       osd_page_req;
    reg       osd_ack_s1, osd_ack_s2;
    reg       osd_page_ack;
    always @(posedge clk_24m or negedge por_rst_n) begin
        if (!por_rst_n) begin
            osd_page_mailbox <= 2'd0;
            osd_page_req     <= 1'b0;
            osd_ack_s1       <= 1'b0;
            osd_ack_s2       <= 1'b0;
        end else begin
            osd_ack_s1 <= osd_page_ack;
            osd_ack_s2 <= osd_ack_s1;
            if (osd_page_req == osd_ack_s2 && osd_page != osd_page_mailbox) begin
                osd_page_mailbox <= osd_page;
                osd_page_req     <= ~osd_page_req;
            end
        end
    end

    reg osd_req_s1, osd_req_s2;
    reg [1:0] osd_page_pending, osd_page_active;
    always @(posedge clk_pixel or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            osd_req_s1       <= 1'b0;
            osd_req_s2       <= 1'b0;
            osd_page_ack     <= 1'b0;
            osd_page_pending <= 2'd0;
            osd_page_active  <= 2'd0;
        end else begin
            osd_req_s1 <= osd_page_req;
            osd_req_s2 <= osd_req_s1;
            if (osd_req_s2 != osd_page_ack) begin
                osd_page_pending <= osd_page_mailbox;
                osd_page_ack     <= osd_req_s2;
            end

            if (vs_fall)
                osd_page_active <= osd_page_pending;
        end
    end

    reg        menu_mode_s1, menu_mode_s2;
    reg [3:0]  menu_item_s1, menu_item_s2;
    reg [3:0]  m_gain_s1, m_gain_s2, m_off_s1, m_off_s2;
    reg [2:0]  m_tone_s1, m_tone_s2;
    reg [2:0]  m_vol_s1,  m_vol_s2;
    reg        m_bar_s1,  m_bar_s2;

    always @(posedge clk_pixel or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            menu_mode_s1 <= 1'b0; menu_mode_s2 <= 1'b0;
            menu_item_s1 <= 4'd0; menu_item_s2 <= 4'd0;
            m_gain_s1 <= POST_GAIN;   m_gain_s2 <= POST_GAIN;
            m_off_s1  <= POST_OFFSET; m_off_s2  <= POST_OFFSET;

            m_tone_s1 <= TONE_SEL;    m_tone_s2 <= TONE_SEL;
            m_vol_s1  <= 3'd0;        m_vol_s2  <= 3'd0;
            m_bar_s1  <= (EN_SPEC_BAR != 0); m_bar_s2 <= (EN_SPEC_BAR != 0);
        end else begin
            menu_mode_s1 <= menu_mode;   menu_mode_s2 <= menu_mode_s1;
            menu_item_s1 <= menu_item;   menu_item_s2 <= menu_item_s1;
            m_gain_s1    <= m_gain;      m_gain_s2    <= m_gain_s1;
            m_off_s1     <= m_offset;    m_off_s2     <= m_off_s1;
            m_tone_s1    <= m_tone;      m_tone_s2    <= m_tone_s1;
            m_vol_s1     <= m_vol;       m_vol_s2     <= m_vol_s1;
            m_bar_s1     <= m_bar;       m_bar_s2     <= m_bar_s1;
        end
    end
    reg  [63:0] menu_name;

    wire [31:0] tone_name =
        (TONE_SEL == 3'd0) ? "440H" :
        (TONE_SEL == 3'd1) ? "480H" :
        (TONE_SEL == 3'd2) ? "1KHZ" :
        (TONE_SEL == 3'd3) ? "MUTE" :
        (TONE_SEL == 3'd4) ? "SWEP" :
        (TONE_SEL == 3'd5) ? "BEEP" : "480H";

    localparam integer SEC_CYCLES    = 24_000_000;
    localparam integer SCROLL_CYCLES = 24_000 * SCROLL_MS;
    localparam integer MSG_LEN       = 40;

    reg  [26:0] sec_cnt;
    reg  [5:0]  sec_s, min_s;
    reg  [4:0]  hour_s;
    reg  [19:0] ts_mail;
    reg         ts_req, ts_ack, ts_ack_s1, ts_ack_s2;
    wire        sec_tick = (sec_cnt == SEC_CYCLES - 1);
    wire [19:0] ts_next  = {3'd0, hour_s, min_s, sec_s};

    always @(posedge clk_24m or negedge por_rst_n) begin
        if (!por_rst_n) begin
            sec_cnt   <= 27'd0;
            sec_s     <= 6'd0;
            min_s     <= 6'd0;
            hour_s    <= 5'd0;
            ts_mail   <= 20'd0;
            ts_req    <= 1'b0;
            ts_ack_s1 <= 1'b0;
            ts_ack_s2 <= 1'b0;
        end else begin
            ts_ack_s1 <= ts_ack;
            ts_ack_s2 <= ts_ack_s1;
            if (sec_tick) begin
                sec_cnt <= 27'd0;
                if (sec_s == 6'd59) begin
                    sec_s <= 6'd0;
                    if (min_s == 6'd59) begin
                        min_s  <= 6'd0;
                        hour_s <= (hour_s == 5'd23) ? 5'd0 : hour_s + 5'd1;
                    end else min_s <= min_s + 6'd1;
                end else sec_s <= sec_s + 6'd1;
            end else sec_cnt <= sec_cnt + 1'b1;

            if (sec_tick && (ts_req == ts_ack_s2)) begin
                ts_mail <= ts_next;
                ts_req  <= ~ts_req;
            end
        end
    end

    function [15:0] d2;
        input [5:0] v;
        reg [3:0] ten;
        reg [5:0] one;
        begin
            if      (v >= 6'd50) ten = 4'd5;
            else if (v >= 6'd40) ten = 4'd4;
            else if (v >= 6'd30) ten = 4'd3;
            else if (v >= 6'd20) ten = 4'd2;
            else if (v >= 6'd10) ten = 4'd1;
            else                 ten = 4'd0;

            one = v - {2'd0, ten} * 6'd10;
            d2  = {8'd48 + {4'd0, ten}, 8'd48 + {2'd0, one}};
        end
    endfunction

    reg  [19:0] ts_shadow, ts_active;
    reg         ts_req_s1, ts_req_s2;

    always @(posedge clk_pixel or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            ts_req_s1 <= 1'b0; ts_req_s2 <= 1'b0;
            ts_ack    <= 1'b0;
            ts_shadow <= 20'd0; ts_active <= 20'd0;
        end else begin
            ts_req_s1 <= ts_req;
            ts_req_s2 <= ts_req_s1;
            if (ts_req_s2 != ts_ack) begin
                ts_shadow <= ts_mail;
                ts_ack    <= ts_req_s2;
            end
            if (vs_fall) ts_active <= ts_shadow;
        end
    end

    wire [255:0] buf_init;
    genvar gj;
    generate
        for (gj = 0; gj < 32; gj = gj + 1) begin : g_buf_init
            assign buf_init[8*gj +: 8] = SCROLL_MSG[8*(MSG_LEN-1-gj) +: 8];
        end
    endgenerate
    wire [127:0] win_init = buf_init[127:0];

    reg  [26:0]  scroll_cnt;
    reg  [255:0] scroll_buf;
    reg  [5:0]   msg_idx;
    reg  [127:0] scroll_mail;
    reg          sc_req;
    reg          sc_ack, sc_ack_s1, sc_ack_s2;

    wire [7:0]   msg_char    = SCROLL_MSG[8*(MSG_LEN-1-msg_idx) +: 8];
    wire [255:0] scroll_next = {msg_char, scroll_buf[255:8]};
    wire         scroll_tick = (scroll_cnt == SCROLL_CYCLES - 1);

    always @(posedge clk_24m or negedge por_rst_n) begin
        if (!por_rst_n) begin
            scroll_cnt  <= 27'd0;
            scroll_buf  <= buf_init;
            msg_idx     <= MSG_LEN[5:0];
            scroll_mail <= win_init;
            sc_req      <= 1'b0;
            sc_ack_s1   <= 1'b0;
            sc_ack_s2   <= 1'b0;
        end else begin
            sc_ack_s1 <= sc_ack;
            sc_ack_s2 <= sc_ack_s1;
            if (scroll_tick && (sc_req == sc_ack_s2)) begin
                scroll_buf  <= scroll_next;
                msg_idx     <= (msg_idx == MSG_LEN-1) ? 6'd0 : (msg_idx + 6'd1);
                scroll_mail <= scroll_next[127:0];
                sc_req      <= ~sc_req;
                scroll_cnt  <= 27'd0;
            end else if (scroll_cnt != SCROLL_CYCLES - 1) begin
                scroll_cnt  <= scroll_cnt + 1'b1;
            end
        end
    end

    reg  [127:0] scroll_shadow, scroll_active;
    reg          sc_req_s1p, sc_req_s2p;

    always @(posedge clk_pixel or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            sc_req_s1p <= 1'b0; sc_req_s2p <= 1'b0;
            sc_ack     <= 1'b0;
            scroll_shadow <= win_init;
            scroll_active <= win_init;
        end else begin
            sc_req_s1p <= sc_req;
            sc_req_s2p <= sc_req_s1p;
            if (sc_req_s2p != sc_ack) begin
                scroll_shadow <= scroll_mail;
                sc_ack        <= sc_req_s2p;
            end
            if (vs_fall) scroll_active <= scroll_shadow;
        end
    end

    wire [127:0] ts_text = {"T=",
        d2({1'b0, ts_active[16:12]}),
        8'd58,
        d2(ts_active[11:6]),
        8'd58,
        d2(ts_active[5:0]),
        48'd0};

    wire [23:0] w_txt = (cur_w == 11'd640) ? 24'h363430 :
                        (cur_w == 11'd480) ? 24'h343830 :
                        (cur_w == 11'd320) ? 24'h333230 :
                        (cur_w == 11'd360) ? 24'h333630 :
                        (cur_w == 11'd800) ? 24'h383030 :
                                            24'h2D2D2D;
    wire [23:0] h_txt = (cur_h == 11'd480) ? 24'h343830 :
                        (cur_h == 11'd360) ? 24'h333630 :
                        (cur_h == 11'd240) ? 24'h323430 :
                        (cur_h == 11'd600) ? 24'h363030 :
                                            24'h2D2D2D;

    reg [127:0] osd_line0, osd_line1;

    wire [7:0] sd_rate_tens_ch, sd_rate_ones_ch;

    always @(*) begin

        if (menu_mode_s2) begin

            case (menu_item_s2)
                3'd0:    menu_name = "GAIN    ";
                3'd1:    menu_name = "BRIGHT  ";
                3'd2:    menu_name = "SPEED   ";
                3'd3:    menu_name = "SCALE   ";
                3'd4:    menu_name = "RES     ";
                3'd5:    menu_name = "FADE    ";
                default: menu_name = "EXIT    ";
            endcase
            osd_line0         = 128'd0;
            osd_line0[8*0 +: 8] = 8'd49 + {5'd0, menu_item_s2};
            osd_line0[8*1 +: 8] = 8'd47;
            osd_line0[8*2 +: 8] = 8'd48 + MENU_ITEMS[7:0];
            osd_line0[8*3 +: 8] = 8'd32;

            osd_line0[8*4  +: 8] = menu_name[63:56];
            osd_line0[8*5  +: 8] = menu_name[55:48];
            osd_line0[8*6  +: 8] = menu_name[47:40];
            osd_line0[8*7  +: 8] = menu_name[39:32];
            osd_line0[8*8  +: 8] = menu_name[31:24];
            osd_line0[8*9  +: 8] = menu_name[23:16];
            osd_line0[8*10 +: 8] = menu_name[15:8];
            osd_line0[8*11 +: 8] = menu_name[7:0];
            osd_line0[8*12 +: 8] = (menu_item_s2 == 3'd6) ? 8'd32 : 8'd91;
            osd_line0[8*15 +: 8] = (menu_item_s2 == 3'd6) ? 8'd32 : 8'd93;

            case (menu_item_s2)
                3'd0: begin
                    osd_line0[8*13 +: 8] = 8'd32;
                    osd_line0[8*14 +: 8] = 8'd48 + {4'd0, m_gain_s2};
                end
                3'd1: begin
                    osd_line0[8*13 +: 8] = (m_off_s2 >= 4'd10) ? 8'd49 : 8'd32;
                    osd_line0[8*14 +: 8] = (m_off_s2 >= 4'd10)
                                         ? (8'd48 + {4'd0, m_off_s2} - 8'd10)
                                         : (8'd48 + {4'd0, m_off_s2});
                end

                3'd2: begin
                    osd_line0[8*13 +: 8] = 8'd32;
                    osd_line0[8*14 +: 8] = (speed_sel == 2'd0) ? 8'd70 :
                                           (speed_sel == 2'd1) ? 8'd77 :
                                                                 8'd83;
                end
                3'd3: begin
                    osd_line0[8*13 +: 8] = 8'd32;
                    osd_line0[8*14 +: 8] = (scale_sel_r == 2'd0) ? 8'd49 :
                                           (scale_sel_r == 2'd1) ? 8'd88 :
                                                                   8'd47;
                end
                3'd4: begin
                    osd_line0[8*13 +: 8] = 8'd32;
                    osd_line0[8*14 +: 8] = 8'd48 + {5'd0, res_sel_px};
                end
                3'd5: begin
                    osd_line0[8*13 +: 8] = 8'd32;
                    osd_line0[8*14 +: 8] = (fade_st == 2'd0) ? 8'd45 : 8'd82;
                end

                default: ;
            endcase
            osd_line1 = pack_text("P51:OK P52:NEXT ");
        end else case (osd_page_active)
            2'd1: begin

                osd_line0 = pack_text("FPS 00 SLOT  1/8");
                osd_line0[8*4 +: 8] = 8'd48 + {4'd0, fps_ten};
                osd_line0[8*5 +: 8] = 8'd48 + (fps_val - {2'd0, fps_ten} * 8'd10);
                osd_line0[8*13 +: 8] = 8'd49 + {5'd0, frame_slot};
                if(EN_TRACK_SYNC) osd_line0[8*15 +: 8] = track_count_char;

                osd_line1 = pack_text("SD 0.0 MB/S     ");
                osd_line1[8*3 +: 8] = sd_rate_tens_ch;
                osd_line1[8*5 +: 8] = sd_rate_ones_ch;
            end
            2'd3: begin

                osd_line0 = pack_text(ts_text);
                osd_line1 = scroll_active;
            end
            2'd2: begin

                if (EN_AUDIO == 0)
                    osd_line0 = pack_text("AUDIO OFF       ");
                else begin
                    osd_line0 = pack_text("SD AUDIO 48K WAV");
                end
                osd_line1 = (EN_SPEC_BAR != 0) ?
                    pack_text("SPEC 8BAND ON   ") : pack_text("SPEC 8BAND OFF  ");
            end
            default: begin

                if (src_sel_s) osd_line0 = pack_text("IMG 1/8 000x000 ");
                else           osd_line0 = pack_text("TEST    640x480 ");
                osd_line0[8*4 +: 8] = 8'd49 + {5'd0, frame_slot};
                if (src_sel_s) begin
                    if(EN_TRACK_SYNC) osd_line0[8*6 +: 8] = track_count_char;
                    osd_line0[8*8  +: 8] = w_txt[23:16];
                    osd_line0[8*9  +: 8] = w_txt[15:8];
                    osd_line0[8*10 +: 8] = w_txt[7:0];
                    osd_line0[8*11 +: 8] = 8'd120;
                    osd_line0[8*12 +: 8] = h_txt[23:16];
                    osd_line0[8*13 +: 8] = h_txt[15:8];
                    osd_line0[8*14 +: 8] = h_txt[7:0];
                end
                osd_line1 = pack_text("CONT 0 BRIGHT 08");
                osd_line1[8*5  +: 8] = 8'd48 + {4'd0, post_gain};
                osd_line1[8*14 +: 8] = (post_offset >= 10) ? 8'd49 : 8'd48;
                osd_line1[8*15 +: 8] = 8'd48 +
                    ((post_offset >= 10) ? post_offset - 4'd10 : post_offset);

            osd_line0[8*0 +: 8] = 8'd83;
            osd_line0[8*1 +: 8] = 8'd48 + {2'd0, wav_dbg};
            osd_line0[8*3 +: 8] = 8'd69;
            osd_line0[8*4 +: 8] = 8'd48 + {4'd0, wav_err};
            osd_line1[8*0 +: 8] = 8'd66;
            osd_line1[8*1 +: 8] = 8'd32;
            osd_line1[8*2 +: 8] = hexch(ldr_bytes[15:12]);
            osd_line1[8*3 +: 8] = hexch(ldr_bytes[11:8]);
            osd_line1[8*4 +: 8] = hexch(ldr_bytes[7:4]);
            osd_line1[8*5 +: 8] = hexch(ldr_bytes[3:0]);
            end
        endcase
    end

    wire [23:0] px_post_rgb, osd_rgb, spec_rgb;
    wire        px_post_de,  osd_de,  spec_de;

    px_post #(.REGISTER_OUTPUT(0)) u_px_post (
        .clk_pixel (clk_pixel), .rst_n (sys_rst_n), .en (EN_POST != 0),
        .gain (post_gain), .offset (post_offset),
        .px_in (px_src), .px_de (vga_de),
        .px_out (px_post_rgb), .px_de_out (px_post_de)
    );

    osd #(.REGISTER_OUTPUT(0), .DIM_BACKGROUND(OSD_DIM_BACKGROUND),
         .X0(0), .Y0(0), .COLS(80)) u_osd (
        .clk_pixel (clk_pixel), .rst_n (sys_rst_n), .en ((EN_OSD != 0) && !menu_mode_s2 && osd_page_active!=0),

        .hpos     (px_cnt),
        .line_cnt (line_cnt),
        .px_in (px_post_rgb), .px_de (px_post_de),
        .line0_text (osd_line0), .line1_text (osd_line1), .text_valid (1'b1),
        .osd_rgb (osd_rgb), .osd_de (osd_de)
    );

    wire [15:0] aud_smp;
    wire        aud_smp_tick;
    wire [63:0] spec_bar;

    spectrum_bar #(.EN_AGC(EN_SPEC_AGC)) u_spec (
        .clk      (clk_pixel),
        .rst_n    (sys_rst_n),
        .smp      (aud_smp),
        .smp_tick (aud_smp_tick),
        .bar      (spec_bar),
        .env      ()
    );

    spectrum_osd #(.REGISTER_OUTPUT(0), .BAR_X0(10'd440), .BAR_Y0(9'd376),
                 .BAR_H(9'd80), .BAR_W(5'd22), .BAR_GAP(5'd2)) u_spec_osd (
        .clk_pixel (clk_pixel), .rst_n (sys_rst_n), .en (m_bar_s2 && !menu_mode_s2),
        .hpos (px_cnt), .line_cnt (line_cnt),
        .px_in (osd_rgb), .px_de (osd_de),
        .bar (spec_bar),
        .osd_rgb (spec_rgb), .osd_de (spec_de)
    );

    wire [23:0] out_rgb = (!vga_de || !disp_mode) ? 24'h000000 : spec_rgb;

    wire [23:0] out_rgb_dim;
    generate if(EN_PICTURE_FADE) begin : g_picture_fade
        reg loader_s1,loader_s2;
        always @(posedge clk_pixel or negedge sys_rst_n) begin
            if(!sys_rst_n)begin loader_s1<=1;loader_s2<=1;end
            else begin loader_s1<=ldr_active;loader_s2<=loader_s1;end
        end
        slideshow_fade u_fade(.clk(clk_pixel),.rst_n(sys_rst_n),.frame_tick(vs_fall),
            .request(picture_fade_req),.speed(speed_sel),
            .next_ready(!loader_s2 && (!fade_wait_audio || wav_track_finished)),
            .gain(fade_gain),.state(fade_st),.busy(fade_busy),.swap_req(fade_swap));
        slide_rgb u_fade_rgb(.rgb_in(out_rgb),.gain(fade_gain),.rgb_out(out_rgb_dim));
    end else begin : g_no_picture_fade
        assign fade_gain=9'd256;
        assign fade_st=0;
        assign fade_busy=0;
        assign fade_swap=0;
        assign out_rgb_dim=out_rgb;
    end endgenerate

    wire [23:0] out_rgb_osd;
    wire out_de_osd;
    wire [5:0] status_font_code;
    wire [4:0] status_font_row;
    wire [47:0] status_font_bits;
    reg [1:0] scale_ui_s1, scale_ui_s2;
    always @(posedge clk_pixel or negedge sys_rst_n) begin
        if(!sys_rst_n) begin scale_ui_s1<=0;scale_ui_s2<=0;end
        else begin scale_ui_s1<=scale_sel_r;scale_ui_s2<=scale_ui_s1;end
    end
    settings_panel u_osd_menu (
        .clk_pixel(clk_pixel), .rst_n(sys_rst_n),
        .en(menu_mode_s2 && disp_mode), .frame_tick(vs_fall),
        .hpos(px_cnt), .line_cnt(line_cnt), .px_in(out_rgb_dim), .px_de(vga_de),
        .selected(menu_item_s2), .contrast(m_gain_s2), .brightness(m_off_s2),
        .volume(m_vol_s2), .speed(speed_sel), .zoom(scale_ui_s2),
        .aspect(asp_s2), .spectrum(m_bar_s2), .slide_mode(slide_mode_px),
        .picture_mode(picture_s2),
        .resolution_mode(rmode_s2), .resolution(res_sel_px),
        .px_out(out_rgb_osd), .px_de_out(out_de_osd),
        .status_font_code(status_font_code),.status_font_row(status_font_row),.status_font_bits(status_font_bits)
    );

    wire [23:0] out_rgb_info;
    wire [15:0] wav_underflows;
    wire [1:0] wav_source_check, wav_pixel_check;

    wire [95:0]  cap_sp12 = {12{8'd32}};
  wire [7:0] wav_source_char = wav_source_check == 0 ? "W" : wav_source_check == 1 ? "Y" : "N";
  wire [7:0] wav_pixel_char = wav_pixel_check == 0 ? "W" : wav_pixel_check == 1 ? "Y" : "N";
  wire [127:0] cap_audio_debug = EN_TRACK_SYNC ?
      (wav_using_fallback_px ? pack_text("AUDIO BASE      ") :
       pack_text({"AUDIO ",8'd49+{5'd0,wav_active_track_px},"/",track_count_char,"       "})) :
      pack_text({"U:",wav_underflows[0] ? 8'h31 : 8'h30,
      " S:",wav_source_char," P:",wav_pixel_char,40'h2020202020});
  wire [319:0] cap_line0 = {cap_sp12, pack_text(ts_text), cap_audio_debug[95:0]};

  reg [5:0]  scr_pos;
  reg [23:0] scr_div;
  always @(posedge clk_pixel or negedge sys_rst_n) begin
      if (!sys_rst_n) begin
          scr_pos <= 6'd0;
          scr_div <= 24'd0;
      end else if (scr_div == 24'd8_000_000) begin
          scr_div <= 24'd0;
          scr_pos <= (scr_pos == 6'd16) ? 6'd0 : scr_pos + 6'd1;
      end else begin
          scr_div <= scr_div + 24'd1;
      end
  end

  wire [9:0]   cap_win_top = 10'd319 - {scr_pos, 3'b0};
  wire [191:0] cap_win     = SCROLL_MSG[cap_win_top -: 192];

  wire [191:0] cap_sub;
  genvar gi;
  generate
      for (gi = 0; gi < 24; gi = gi + 1) begin : g_sub_rev
          assign cap_sub[gi*8 +: 8] = cap_win[(23-gi)*8 +: 8];
      end
  endgenerate
  wire [63:0]  cap_sp8 = {8{8'd32}};
  wire [319:0] cap_line1 = {cap_sp8, cap_sub, cap_sp8};

  media_caption u_osd_info (
        .clk_pixel(clk_pixel),.rst_n(sys_rst_n),
        .en(disp_mode && !menu_mode_s2 && picture_s2 && !av_video_on),
        .frame_tick(vs_fall),.track(frame_slot),.hpos(px_cnt),.line_cnt(line_cnt),
        .px_in(out_rgb_osd),.px_de(vga_de),.px_out(out_rgb_info)
    );
    wire [23:0] out_rgb_status;
    viewing_status u_viewing_status(
      .clk_pixel(clk_pixel),.rst_n(sys_rst_n),.en(disp_mode && !menu_mode_s2),.frame_tick(vs_fall),
      .hpos(px_cnt),.line_cnt(line_cnt),.px_in(out_rgb_info),.px_de(vga_de),
      .contrast(m_gain_s2),.brightness(m_off_s2),.volume(m_vol_s2),
      .resolution_mode(rmode_s2),.resolution(res_sel_px),.speed(speed_sel),.zoom(scale_ui_s2),
      .aspect(asp_s2),.spectrum(m_bar_s2),.slide_mode(slide_mode_px),
      .picture_mode(picture_s2),
      .font_code(status_font_code),.font_row(status_font_row),.font_bits(status_font_bits),.px_out(out_rgb_status)
    );

    wire        wav_ext_en;
    wire [15:0] wav_ext_smp;
    wire [15:0] wav_ext_smp_r;

    reg [23:0] hdmi_rgb_q;
    reg hdmi_hs_q, hdmi_vs_q, hdmi_de_q;
    always @(posedge clk_pixel or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            hdmi_rgb_q <= 24'd0;
            hdmi_hs_q <= 1'b1; hdmi_vs_q <= 1'b1; hdmi_de_q <= 1'b0;
        end else begin
            hdmi_rgb_q <= out_rgb_status;
            hdmi_hs_q <= vga_hs; hdmi_vs_q <= vga_vs; hdmi_de_q <= vga_de;
        end
    end

    hdmi_tx_own_audio #(
        .AUDIO_EN     (EN_AUDIO != 0),
        .TONE_DEFAULT (TONE_SEL),
        .SEND_AIF     (SEND_AIF != 0),
        .SEND_AVI     (SEND_AVI != 0),
        .EN_RUNTIME_AUDIO (1'b1),
        .EN_VOLUME        (1'b1),
        .EN_EXT_STEREO    (1'b0),
        .EN_STREAM_FLUSH  (EN_TRACK_SYNC != 0)
    ) u_hdmi_tx (
        .clk_pixel     (clk_pixel),
        .clk_pixel_5x  (clk_pixel_5x),
        .rst_n         (sys_rst_n),

        .vga_hs        (hdmi_hs_q),
        .vga_vs        (hdmi_vs_q),
        .vga_de        (hdmi_de_q),
        .vga_rgb       (hdmi_rgb_q),

        .tone_sel      (m_tone_s2),
        .vol_shift     (3'd7 - m_vol_s2),
        .ext_en        (wav_ext_en),
        .ext_smp       (wav_ext_smp),
        .ext_smp_r     (wav_ext_smp_r),
        .stream_flush  (wav_stream_flush_px),
        .mute          (1'b0),

        .smp16         (aud_smp),
        .smp_tick      (aud_smp_tick),

        .HDMI_CLK_P    (HDMI_CLK_P),
        .HDMI_D0_P     (HDMI_D0_P),
        .HDMI_D1_P     (HDMI_D1_P),
        .HDMI_D2_P     (HDMI_D2_P)
    );

    localparam [7:0] CMD_END = 8'h32;
    localparam [1:0] ST_DONE = 2'd2;

    reg is_end_frame;

    always @(posedge clk_24m or negedge writer_rst_n) begin
        if (!writer_rst_n)
            is_end_frame <= 1'b0;
        else if (p_cmd_valid)
            is_end_frame <= (p_cmd == CMD_END);
    end

    wire check_pass = (!is_end_frame) || (w_state == ST_DONE);
    wire ack_evt    = p_ok  && check_pass;
    wire nack_evt   = p_err || (p_ok && !check_pass);

    reg        ack_pend, nack_pend;
    reg        tx_send;
    reg  [7:0] tx_data;
    wire       tx_busy;
    reg  [1:0] snd_state;

    always @(posedge clk_24m or negedge writer_rst_n) begin
        if (!writer_rst_n) begin
            ack_pend  <= 1'b0;
            nack_pend <= 1'b0;
            tx_send   <= 1'b0;
            tx_data   <= 8'd0;
            snd_state <= 2'd0;
        end else begin
            if (ack_evt)  ack_pend  <= 1'b1;
            if (nack_evt) nack_pend <= 1'b1;

            case (snd_state)
                2'd0: begin
                    tx_send <= 1'b0;
                    if (!tx_busy) begin
                        if (ack_pend) begin
                            tx_data   <= 8'h06;
                            ack_pend  <= 1'b0;
                            tx_send   <= 1'b1;
                            snd_state <= 2'd1;
                        end else if (nack_pend) begin
                            tx_data   <= 8'h15;
                            nack_pend <= 1'b0;
                            tx_send   <= 1'b1;
                            snd_state <= 2'd1;
                        end
                    end
                end
                default: begin
                    tx_send <= 1'b0;
                    if (tx_busy) snd_state <= 2'd0;
                end
            endcase
        end
    end

    generate
    if (EN_SD_TEST != 0) begin : g_sd
        assign mp_mem_we = 1'b0; assign mp_mem_addr = 21'd0;
        assign mp_mem_wdata = 32'd0; assign mp_disp_slot = 3'd1;
        assign mp_disp_valid = 1'b0; assign mp_ready = 1'b0;
        assign mp_media_w = 16'd0; assign mp_media_h = 16'd0;
        assign mp_media_n = 16'd0; assign mp_fps = 8'd0;
        assign mp_err_cnt = 16'd0; assign mp_underrun = 16'd0;

        wire clk_sd = clk_pixel_5x;
        localparam integer SD_DIV_INIT = 169;
        localparam integer SD_DIV_FAST = 2;
        localparam integer SD_TX_CLKS  = 146;

        reg [15:0] sck_win, sck_acc;
        reg [7:0]  sck_cnt;
        reg        sck_s1;

        wire        sd_init_start, sd_init_done, sd_init_fail, sd_is_sdhc, sd_ctrl_busy;
        wire        sd_rd_start, sd_rd_done, sd_rd_fail, sd_rd_dv;
        wire [31:0] sd_rd_sector;
        wire [7:0]  sd_rd_data;
        wire        t_busy, t_done, t_fail;

        reg sck_seen, miso_low_seen, miso_high_seen;
        reg idone_seen, ifail_seen, rdone_seen, rfail_seen;
        always @(posedge clk_sd or negedge por_rst_n) begin
            if (!por_rst_n) begin sck_seen <= 1'b0; miso_low_seen <= 1'b0; miso_high_seen <= 1'b0;
                                idone_seen <= 1'b0; ifail_seen <= 1'b0;
                                rdone_seen <= 1'b0; rfail_seen <= 1'b0; end
            else begin
                if (sdcard_sclk)  sck_seen      <= 1'b1;
                if (!sdcard_miso) miso_low_seen  <= 1'b1;
                if ( sdcard_miso) miso_high_seen <= 1'b1;
                if (sd_init_done) idone_seen <= 1'b1;
                if (sd_init_fail) ifail_seen <= 1'b1;
                if (t_done)       rdone_seen <= 1'b1;
                if (t_fail)       rfail_seen <= 1'b1;
            end
        end

        reg [15:0] miso_win;
        reg [15:0] miso_hi_acc;
        reg [7:0]  miso_lvl;
        always @(posedge clk_24m or negedge por_rst_n) begin
            if (!por_rst_n) begin
                miso_win    <= 16'd0;
                miso_hi_acc <= 16'd0;
                miso_lvl    <= 8'd0;
            end else if (miso_win >= 16'd24_000) begin
                miso_lvl    <= miso_hi_acc[15:8];
                miso_hi_acc <= 16'd0;
                miso_win    <= 16'd0;
            end else begin
                miso_win <= miso_win + 16'd1;
                if (sdcard_miso) miso_hi_acc <= miso_hi_acc + 16'd1;
            end
        end

        always @(posedge clk_24m or negedge por_rst_n) begin
            if (!por_rst_n) begin
                sck_win <= 16'd0; sck_acc <= 16'd0; sck_cnt <= 8'd0; sck_s1 <= 1'b0;
            end else begin
                sck_s1 <= sdcard_sclk;
                if (sck_win >= 16'd2400) begin
                    sck_cnt <= sck_acc[7:0];
                    sck_acc <= 16'd0;
                    sck_win <= 16'd0;
                end else begin
                    sck_win <= sck_win + 16'd1;
                    if (sdcard_sclk && !sck_s1) sck_acc <= sck_acc + 16'd1;
                end
            end
        end
        wire [31:0] t_bytes, t_cycles;
        wire [15:0] sd_rd_count;
        wire [4:0] sd_dbg_state;
        wire [7:0] sd_dbg_r1;
        wire [4:0] sd_dbg_fst;
        wire [31:0] sd_dbg_rxlog;
        wire [15:0] sd_dbg_try;
        wire [31:0] sd_dbg_r1log;
        wire [31:0] sd_dbg_cmdlog;
        wire        sd_dbg_fzv;
        wire [4:0]  sd_dbg_fzst;
        wire [7:0]  sd_dbg_fzr1;
        wire [9:0]  sd_dbg_fzcnt;
        wire [15:0] sd_dbg_fzsec;
        wire [31:0] sd_dbg_fzrx, sd_dbg_fzr1log, sd_dbg_fzcmdlog;

         sd_card_ctrl #(.DIV_INIT(SD_DIV_INIT), .DIV_FAST(SD_DIV_FAST), .TIMEOUT(24'd2_000_000),
                        .ACMD_MAX(16'd1_000),
            .ABORT_REINIT(0), .PWR_CMD12(0), .FORCE_CMD17(0), .RQUIET(24'd0)) u_sd (
             .clk (clk_sd), .rst_n (por_rst_n),
             .init_start (sd_init_start), .init_done (sd_init_done),
             .init_fail (sd_init_fail),
             .is_sdhc (sd_is_sdhc), .busy (sd_ctrl_busy),
             .rd_start (sd_rd_start), .rd_sector (sd_rd_sector), .rd_count (sd_rd_count),
             .rd_done (sd_rd_done), .rd_fail (sd_rd_fail),
             .rd_data (sd_rd_data), .rd_data_valid (sd_rd_dv),
             .spi_cs_n (sdcard_cs_n), .spi_sclk (sdcard_sclk),
             .spi_mosi (sdcard_mosi), .spi_miso (sdcard_miso),
             .dbg_state (sd_dbg_state), .dbg_r1 (sd_dbg_r1), .dbg_ok_cnt (),
            .dbg_fail_st_out (sd_dbg_fst), .dbg_rxlog (sd_dbg_rxlog), .dbg_try (sd_dbg_try),
            .dbg_r1log (sd_dbg_r1log), .dbg_cmdlog (sd_dbg_cmdlog),
            .dbg_fz_v (sd_dbg_fzv), .dbg_fz_st (sd_dbg_fzst), .dbg_fz_r1 (sd_dbg_fzr1),
            .dbg_fz_cnt (sd_dbg_fzcnt), .dbg_fz_sec (sd_dbg_fzsec),
            .dbg_fz_rx (sd_dbg_fzrx), .dbg_fz_r1log (sd_dbg_fzr1log), .dbg_fz_cmdlog (sd_dbg_fzcmdlog)
         );

        reg sd_go;
        always @(posedge clk_sd or negedge por_rst_n) begin
            if (!por_rst_n)   sd_go <= 1'b1;
            else if (t_done)  sd_go <= 1'b0;
        end

        wire [2:0] sd_speed_st3;

        reg sd_req_seen, sd_dn_seen, sd_fl_seen;
        always @(posedge clk_sd or negedge por_rst_n) begin
            if (!por_rst_n) begin
                sd_req_seen <= 1'b0;
                sd_dn_seen  <= 1'b0;
                sd_fl_seen  <= 1'b0;
            end else begin
                if (sd_rd_start) sd_req_seen <= 1'b1;
                if (sd_rd_done)  sd_dn_seen  <= 1'b1;
                if (sd_rd_fail)  sd_fl_seen  <= 1'b1;
            end
        end

        sd_speed_test #(.BASE_SECTOR(1000), .N_SECTORS(32), .INIT_WAIT(100), .RETRY_ON_FAIL(1)) u_speed (
            .clk (clk_sd), .rst_n (por_rst_n),
            .start (sd_go), .busy (t_busy), .done (t_done), .fail (t_fail),
            .bytes (t_bytes), .cycles (t_cycles),
            .sd_init_start (sd_init_start), .sd_init_done (sd_init_done),
            .sd_init_fail (sd_init_fail),
            .sd_rd_start (sd_rd_start), .sd_rd_sector (sd_rd_sector), .rd_count (sd_rd_count),
            .sd_rd_done (sd_rd_done), .sd_rd_fail (sd_rd_fail),
            .sd_rd_data (sd_rd_data), .sd_rd_data_valid (sd_rd_dv),
            .dbg_st (sd_speed_st3)
        );

        reg  [31:0] sdr_num;
        reg         sdr_start;
        reg  [3:0]  sdr_tens_r, sdr_ones_r;
        wire [31:0] sdr_num_w = (t_bytes << 10) + (t_bytes << 8) + (t_bytes << 6)
                              + (t_bytes << 2)  + (t_bytes << 1);
        wire [31:0] sdr_quot;
        wire        sdr_done, sdr_dbz;
        reg         t_done_d;

        always @(posedge clk_sd or negedge por_rst_n) begin
            if (!por_rst_n) begin
                t_done_d  <= 1'b0;
                sdr_start <= 1'b0;
                sdr_num   <= 32'd0;
                sdr_tens_r <= 4'd0;
                sdr_ones_r <= 4'd0;
            end else begin
                t_done_d  <= t_done;
                sdr_start <= 1'b0;
                if (t_done && !t_done_d && (t_cycles != 32'd0)) begin
                    sdr_num   <= sdr_num_w;
                    sdr_start <= 1'b1;
                end
                if (sdr_done && !sdr_dbz) begin

                    sdr_tens_r <= (sdr_quot >= 32'd40) ? 4'd4 :
                                  (sdr_quot >= 32'd30) ? 4'd3 :
                                  (sdr_quot >= 32'd20) ? 4'd2 :
                                  (sdr_quot >= 32'd10) ? 4'd1 : 4'd0;
                    sdr_ones_r <= (sdr_quot >= 32'd40) ? sdr_quot[3:0] - 4'd8 :
                                  (sdr_quot >= 32'd30) ? sdr_quot[3:0] - 4'd6 :
                                  (sdr_quot >= 32'd20) ? sdr_quot[3:0] - 4'd4 :
                                  (sdr_quot >= 32'd10) ? sdr_quot[3:0] - 4'd2 :
                                                         sdr_quot[3:0];
                end
            end
        end

        div_unsigned u_sd_div (
            .clk (clk_sd), .rst_n (por_rst_n),
            .start (sdr_start), .num (sdr_num), .den (t_cycles),
            .quot (sdr_quot), .busy (), .done (sdr_done), .dbz (sdr_dbz)
        );

        reg [3:0] sdr_tens_s1, sdr_tens_s2, sdr_ones_s1, sdr_ones_s2;
        always @(posedge clk_pixel or negedge por_rst_n) begin
            if (!por_rst_n) begin
                sdr_tens_s1 <= 4'd0; sdr_tens_s2 <= 4'd0;
                sdr_ones_s1 <= 4'd0; sdr_ones_s2 <= 4'd0;
            end else begin
                sdr_tens_s1 <= sdr_tens_r; sdr_tens_s2 <= sdr_tens_s1;
                sdr_ones_s1 <= sdr_ones_r; sdr_ones_s2 <= sdr_ones_s1;
            end
        end
        assign sd_rate_tens_ch = 8'd48 + {4'd0, sdr_tens_s2};
        assign sd_rate_ones_ch = 8'd48 + {4'd0, sdr_ones_s2};

        reg  [4:0]  rep_idx;
        reg         rep_send;
        reg  [7:0]  rep_data;
        wire        rep_busy;
        reg  [23:0] rep_gap;

        wire [7:0] rep_byte =
            (rep_idx == 4'd0) ? 8'hA5                                   :
            (rep_idx == 4'd1) ? 8'h5A                                   :
            (rep_idx == 4'd2) ? (rdone_seen ? 8'h55 : 8'h44)            :
            (rep_idx == 4'd3) ? {idone_seen, ifail_seen, miso_low_seen, miso_high_seen,
                                 sd_is_sdhc, sd_ctrl_busy, t_busy, sck_seen} :
            (rep_idx == 4'd4) ? t_bytes[7:0]                            :
            (rep_idx == 4'd5) ? t_bytes[15:8]                           :
            (rep_idx == 4'd6) ? t_bytes[23:16]                          :
            (rep_idx == 4'd7) ? t_bytes[31:24]                          :
            (rep_idx == 4'd8) ? t_cycles[7:0]                           :
            (rep_idx == 4'd9) ? t_cycles[15:8]                          :
            (rep_idx == 4'd10) ? t_cycles[23:16]                         :
            (rep_idx == 4'd11) ? {3'b0, sd_dbg_fzv ? sd_dbg_fzst : sd_dbg_state}  :
            (rep_idx == 4'd12) ? (sd_dbg_fzv ? sd_dbg_fzr1 : sd_dbg_r1)   :
            (rep_idx == 4'd14) ? {3'b0, sd_dbg_fst}                        :
            (rep_idx == 4'd15) ? sd_dbg_fzr1log[7:0]                      :
            (rep_idx == 5'd16) ? sd_dbg_fzr1log[15:8]                     :
            (rep_idx == 5'd17) ? sd_dbg_fzr1log[23:16]                    :
            (rep_idx == 5'd18) ? sd_dbg_fzr1log[31:24]                    :
            (rep_idx == 5'd19) ? sd_dbg_fzcmdlog[7:0]                     :
            (rep_idx == 5'd20) ? sd_dbg_fzcmdlog[15:8]                    :
            (rep_idx == 5'd21) ? sd_dbg_fzcmdlog[23:16]                   :
            (rep_idx == 5'd22) ? sd_dbg_fzcmdlog[31:24]                   :
            (rep_idx == 5'd23) ? {sd_dbg_fzv, 7'b0}                      :
            (rep_idx == 5'd24) ? sd_dbg_fzrx[7:0]                         :
            (rep_idx == 5'd25) ? sd_dbg_fzrx[15:8]                        :
            (rep_idx == 5'd26) ? sd_dbg_fzrx[23:16]                       :
            (rep_idx == 5'd27) ? sd_dbg_fzrx[31:24]                       :
            (rep_idx == 5'd28) ? sd_dbg_fzcnt[7:0]                        :
            (rep_idx == 5'd29) ? {6'b0, sd_dbg_fzcnt[9:8]}                :
            (rep_idx == 5'd30) ? sd_dbg_fzsec[7:0]                        :
            (rep_idx == 5'd31) ? sd_dbg_fzsec[15:8]                       :
                                 {sd_speed_st3, sd_req_seen, sd_dn_seen, sd_fl_seen, 2'b00};

        always @(posedge clk_sd or negedge por_rst_n) begin
            if (!por_rst_n) begin
                rep_idx <= 4'd0; rep_send <= 1'b0;
                rep_data <= 8'd0; rep_gap <= 24'd0;
            end else begin
                rep_send <= 1'b0;

                if (rep_gap != 24'd0) begin
                    rep_gap <= rep_gap - 24'd1;
                end else if (rep_idx != 5'd31) begin
                    rep_data <= rep_byte;
                    rep_send <= 1'b1;
                    rep_idx  <= rep_idx + 4'd1;
                    rep_gap  <= 24'd2250;
                end else begin
                    rep_data <= rep_byte;
                    rep_send <= 1'b1;
                    rep_idx <= 5'd0;

                    rep_gap <= 24'd13_500_000;
                end
            end
        end

        uart_tx #(.CLKS_PER_BIT(SD_TX_CLKS)) u_sd_tx (
            .clk (clk_sd), .rst_n (por_rst_n),
            .send (rep_send), .data (rep_data),
            .tx (sd_txd), .busy (rep_busy)
        );

    end else if (EN_SD_PINTEST != 0) begin : g_pintest
        assign mp_mem_we = 1'b0; assign mp_mem_addr = 21'd0;
        assign mp_mem_wdata = 32'd0; assign mp_disp_slot = 3'd1;
        assign mp_disp_valid = 1'b0; assign mp_ready = 1'b0;
        assign mp_media_w = 16'd0; assign mp_media_h = 16'd0;
        assign mp_media_n = 16'd0; assign mp_fps = 8'd0;
        assign mp_err_cnt = 16'd0; assign mp_underrun = 16'd0;

        reg [19:0] pc_cs, pc_sck, pc_mosi;
        reg        w_cs = 1'b1, w_sck = 1'b0, w_mosi = 1'b0;

        always @(posedge clk_24m or negedge por_rst_n) begin
            if (!por_rst_n) begin
                pc_cs <= 20'd0; pc_sck <= 20'd0; pc_mosi <= 20'd0;
                w_cs  <= 1'b1;  w_sck  <= 1'b0;  w_mosi  <= 1'b0;
            end else begin
                if (pc_cs == 20'd59_999)       begin pc_cs   <= 20'd0; w_cs   <= ~w_cs;   end
                else                                pc_cs   <= pc_cs   + 1'b1;
                if (pc_sck == 20'd119_999)     begin pc_sck  <= 20'd0; w_sck  <= ~w_sck;  end
                else                                pc_sck  <= pc_sck  + 1'b1;
                if (pc_mosi == 20'd239_999)    begin pc_mosi <= 20'd0; w_mosi <= ~w_mosi; end
                else                                pc_mosi <= pc_mosi + 1'b1;
            end
        end
        assign sdcard_cs_n = w_cs;
        assign sdcard_sclk = w_sck;
        assign sdcard_mosi = w_mosi;

        reg        m_s1 = 1'b0, m_s2 = 1'b0;
        reg [31:0] edge_cnt, cnt_lat;
        reg [24:0] win_cnt;

        always @(posedge clk_24m or negedge por_rst_n) begin
            if (!por_rst_n) begin
                m_s1 <= 1'b0; m_s2 <= 1'b0;
                edge_cnt <= 32'd0; cnt_lat <= 32'd0; win_cnt <= 25'd0;
            end else begin
                m_s1 <= sdcard_miso;
                m_s2 <= m_s1;
                if (m_s1 != m_s2) edge_cnt <= edge_cnt + 32'd1;
                if (win_cnt == 25'd23_999_999) begin
                    win_cnt  <= 25'd0;
                    cnt_lat  <= edge_cnt;
                    edge_cnt <= 32'd0;
                end else begin
                    win_cnt <= win_cnt + 1'b1;
                end
            end
        end

        reg [3:0]  rep_idx;  reg rep_send; reg [7:0] rep_data; reg [23:0] rep_gap;
        wire [7:0] rep_byte =
            (rep_idx == 4'd0) ? 8'hA5           :
            (rep_idx == 4'd1) ? 8'h5A           :
            (rep_idx == 4'd2) ? 8'h50           :
            (rep_idx == 4'd3) ? cnt_lat[31:24]  :
            (rep_idx == 4'd4) ? cnt_lat[23:16]  :
            (rep_idx == 4'd5) ? cnt_lat[15:8]   :
            (rep_idx == 4'd6) ? cnt_lat[7:0]    : 8'h00;

        always @(posedge clk_24m or negedge por_rst_n) begin
            if (!por_rst_n) begin
                rep_idx <= 4'd0; rep_send <= 1'b0; rep_data <= 8'd0; rep_gap <= 24'd0;
            end else begin
                rep_send <= 1'b0;
                if (rep_gap != 24'd0) begin
                    rep_gap <= rep_gap - 24'd1;
                end else if (rep_idx <= 4'd10) begin
                    rep_data <= rep_byte;
                    rep_send <= 1'b1;
                    rep_idx  <= rep_idx + 4'd1;
                    rep_gap  <= 24'd400;
                end else begin
                    rep_data <= rep_byte;
                    rep_send <= 1'b1;
                    rep_idx <= 5'd0;
                    rep_gap <= 24'd7_200_000;
                end
            end
        end

        uart_tx #(.CLKS_PER_BIT(CLKS_PER_BIT)) u_pin_tx (
            .clk (clk_24m), .rst_n (por_rst_n),
            .send (rep_send), .data (rep_data),
            .tx (sd_txd), .busy ()
        );

    end else if (EN_SD_DUMP != 0) begin : g_dump
        assign mp_mem_we = 1'b0; assign mp_mem_addr = 21'd0;
        assign mp_mem_wdata = 32'd0; assign mp_disp_slot = 3'd1;
        assign mp_disp_valid = 1'b0; assign mp_ready = 1'b0;
        assign mp_media_w = 16'd0; assign mp_media_h = 16'd0;
        assign mp_media_n = 16'd0; assign mp_fps = 8'd0;
        assign mp_err_cnt = 16'd0; assign mp_underrun = 16'd0;

        sd_dump #(.CLKS_PER_BIT(CLKS_PER_BIT)) u_dump (
            .clk        (clk_24m),
            .rst_n      (por_rst_n),
            .rx_data    (rx_data),
            .rx_valid   (rx_valid),
            .txd        (sd_txd),
            .spi_cs_n   (sdcard_cs_n),
            .spi_sclk   (sdcard_sclk),
            .spi_mosi   (sdcard_mosi),
            .spi_miso   (sdcard_miso),
            .dbg_state  (),
            .dbg_flags  ()
        );

    end else if (EN_VIDEO != 0) begin : g_video

        media_player #(
            .DIV_INIT   (16'd46),
            .DIV_FAST   (16'd1),

            .MEDIA_NAME ({"IMG     ","BIN"}),
            .FIFO_AW    (10),
            .RETRY_WAIT (24'd1_000_000),
            .FPS_WIN    (24_000_000)
        ) u_player (
            .clk          (clk_24m),
            .rst_n        (por_rst_n),
            .play_en      (1'b1),
            .vsync        (vga_vs),
            .sd_cs_n      (sdcard_cs_n),
            .sd_sclk      (sdcard_sclk),
            .sd_mosi      (sdcard_mosi),
            .sd_miso      (sdcard_miso),
            .mem_we       (mp_mem_we),
            .mem_addr     (mp_mem_addr),
            .mem_wdata    (mp_mem_wdata),
            .mem_ready    (w_ready),
            .disp_slot    (mp_disp_slot),
            .disp_valid   (mp_disp_valid),
            .frame_idx    (),
            .fps          (mp_fps),
            .err_cnt      (mp_err_cnt),
            .underrun_cnt (mp_underrun),
            .media_w      (mp_media_w),
            .media_h      (mp_media_h),
            .media_n      (mp_media_n),
            .media_ready  (mp_ready),
            .dbg_state    (),
            .dbg_err      ()
        );

    end else begin : g_nosd
        assign mp_mem_we = 1'b0; assign mp_mem_addr = 21'd0;
        assign mp_mem_wdata = 32'd0; assign mp_disp_slot = 3'd1;
        assign mp_disp_valid = 1'b0; assign mp_ready = 1'b0;
        assign mp_media_w = 16'd0; assign mp_media_h = 16'd0;
        assign mp_media_n = 16'd0; assign mp_fps = 8'd0;
        assign mp_err_cnt = 16'd0; assign mp_underrun = 16'd0;
        assign sd_rate_tens_ch = 8'd48;
        assign sd_rate_ones_ch = 8'd48;

  wire        wav_init_start;
  wire        wav_init_done, wav_init_fail, wav_is_sdhc, wav_busy;
  wire        wav_rd_start, wav_rd_done, wav_rd_fail, wav_rd_valid;
  wire [31:0] wav_rd_sector;
  wire [15:0] wav_rd_count;
  wire [7:0]  wav_rd_data;

  reg  [3:0]  wav_init_state;
  reg  [23:0] wav_init_wait;
  reg         wav_card_ready;

  always @(posedge clk_24m or negedge media_rst_n) begin
      if (!media_rst_n) begin
          wav_init_state <= 4'd0;
          wav_init_wait  <= 24'd0;
          wav_card_ready <= 1'b0;
      end else begin
          case (wav_init_state)
              4'd0: begin
                  wav_card_ready <= 1'b0;
                  if (wav_init_wait == 24'd480_000) begin
                      wav_init_wait  <= 24'd0;
                      wav_init_state <= 4'd1;
                  end else begin
                      wav_init_wait <= wav_init_wait + 24'd1;
                  end
              end
              4'd1: wav_init_state <= 4'd2;
              4'd2: begin
                  if (wav_init_done) begin
                      wav_card_ready <= 1'b1;
                      wav_init_state <= 4'd3;
                  end else if (wav_init_fail) begin
                      wav_init_state <= 4'd0;
                  end
              end
              default: wav_card_ready <= 1'b1;
          endcase
      end
  end

  assign wav_init_start = (wav_init_state == 4'd1);

  sd_card_ctrl #(.DIV_INIT(16'd46), .DIV_FAST(16'd2),
                 .ACMD_MAX(16'd600), .ABORT_REINIT(1), .PWR_CMD12(1),
                 .FORCE_CMD17(0)) u_wav_sd (
      .clk           (clk_24m),
      .rst_n         (media_rst_n),
      .init_start    (wav_init_start),
      .init_done     (wav_init_done),
      .init_fail     (wav_init_fail),
      .is_sdhc       (wav_is_sdhc),
      .busy          (wav_busy),
      .rd_start      (wav_rd_start),
      .rd_sector     (wav_rd_sector),
      .rd_count      (wav_rd_count),
      .rd_done       (wav_rd_done),
      .rd_fail       (wav_rd_fail),
      .rd_data       (wav_rd_data),
      .rd_data_valid (wav_rd_valid),
      .spi_cs_n      (sdcard_cs_n),
      .spi_sclk      (sdcard_sclk),
      .spi_mosi      (sdcard_mosi),
      .spi_miso      (sdcard_miso)
  );

  wire [31:0] wav_pcm;
  wire        wav_pcm_valid, wav_pcm_ready;

  wire wav_stream_flush, wav_stream_eof;
  wire [2:0] wav_active_track;
  wire wav_using_fallback;
  sd_media_source #(.NIMG(EN_TRACK_SYNC ? TRACK_COUNT : 8), .IMG_W(640), .IMG_H(480), .FIFO_AW(12),
                    .TRACK_BY_SLOT(EN_TRACK_SYNC)) u_wav (
      .clk         (clk_24m),
      .rst_n       (media_rst_n),
      .picture_mode(m_picture),.av_unavailable(av_unavailable),.av_lowres(av_lowres),
      .playback_drained(wav_track_finished),
      .card_ready  (wav_card_ready),
      .sd_start    (wav_rd_start),
      .sd_sector   (wav_rd_sector),
      .sd_count    (wav_rd_count),
      .sd_done     (wav_rd_done),
      .sd_fail     (wav_rd_fail),
      .sd_valid    (wav_rd_valid),
      .sd_data     (wav_rd_data),
      .pcm_data    (wav_pcm),
      .pcm_valid   (wav_pcm_valid),
      .pcm_ready   (wav_pcm_ready),
      .img_cmd       (img_cmd),
      .img_cmd_byte  (img_cmd_byte),
      .img_byte_valid(img_byte_valid),
      .img_byte_data (img_byte_data),
      .load_active   (ldr_active),
      .dbg_bytes     (ldr_bytes),
      .error       (wav_err),
      .debug_state (wav_dbg),
      .track_slot(fs_s2),
      .stream_flush(wav_stream_flush), .stream_eof(wav_stream_eof),
      .active_track(wav_active_track), .using_fallback(wav_using_fallback),.loaded_images(loaded_images),

      .av_on        (av_media_on),
      .av_spf       (av_spf),
      .av_frame_done(av_frame_done)
  );

  assign av_pcm_pair_we = wav_pcm_valid && wav_pcm_ready;

  av_sync #(.SLOT_BASE(4), .RING(3)) u_av_sync (
      .clk24    (clk_24m),
      .rst24_n  (por_rst_n),
      .on       (av_media_on),
      .spf      (av_spf),
      .pair_we  (av_pcm_pair_we),
      .frame_done(av_frame_done),
      .clk_px   (clk_pixel),
      .rst_px_n (sys_rst_n),
      .vs_fall  (vs_fall),
      .disp_slot(av_disp_slot),
      .shown_cnt(av_shown_cnt),
      .underrun (av_underrun)
  );

  wire [31:0] wav_pcm_px;
  wire        wav_pcm_px_valid;
  wire        wav_px_full;
  wire [11:0] wav_level;
  wire wav_async_empty;
  reg wav_flush_s1, wav_flush_s2, wav_eof_s1, wav_eof_s2;
  reg [2:0] wav_track_s1, wav_track_s2;
  reg wav_base_s1, wav_base_s2;
  always @(posedge clk_pixel or negedge sys_rst_n) begin
      if(!sys_rst_n)begin
          wav_flush_s1<=1;wav_flush_s2<=1;wav_eof_s1<=0;wav_eof_s2<=0;
          wav_track_s1<=0;wav_track_s2<=0;wav_base_s1<=0;wav_base_s2<=0;
      end else begin
          wav_flush_s1<=wav_stream_flush;wav_flush_s2<=wav_flush_s1;
          wav_eof_s1<=wav_stream_eof;wav_eof_s2<=wav_eof_s1;
          wav_track_s1<=wav_active_track;wav_track_s2<=wav_track_s1;
          wav_base_s1<=wav_using_fallback;wav_base_s2<=wav_base_s1;
      end
  end
  assign wav_stream_flush_px = EN_TRACK_SYNC && wav_flush_s2;
  assign wav_active_track_px = wav_track_s2;
  assign wav_using_fallback_px = wav_base_s2;
  wire wav_fifo_rst_n = por_rst_n && !(EN_TRACK_SYNC && wav_stream_flush);
  wire wav_pixel_rst_n = sys_rst_n && !wav_stream_flush_px;

  pcm_async_fifo #(.AW(11)) u_wav_fifo (
      .wr_clk      (clk_24m),
      .rd_clk      (clk_pixel),
      .rst_n       (wav_fifo_rst_n),
      .in_data     (wav_pcm),
      .in_valid    (wav_pcm_valid),
      .in_ready    (wav_pcm_ready),
      .out_data    (wav_pcm_px),
      .out_valid   (wav_pcm_px_valid),
      .out_ready   (!wav_px_full),
      .write_level (wav_level),
      .read_empty  (wav_async_empty)
  );

  wire [31:0] wav_px_q;
  wire        wav_px_empty;
  wire [6:0]  wav_px_level;
  reg wav_play_ready;
  always @(posedge clk_pixel or negedge wav_pixel_rst_n) begin
      if (!wav_pixel_rst_n) wav_play_ready <= 1'b0;
      else if (wav_px_level >= 7'd32 || (EN_TRACK_SYNC && wav_eof_s2 && !wav_px_empty))
          wav_play_ready <= 1'b1;
  end
  wire        wav_px_pop = aud_smp_tick && wav_play_ready && !wav_px_empty;

  reg [3:0] wav_drain_ticks;
  always @(posedge clk_pixel or negedge wav_pixel_rst_n) begin
      if(!wav_pixel_rst_n) wav_drain_ticks<=0;
      else if(!wav_eof_s2 || !wav_async_empty || !wav_px_empty) wav_drain_ticks<=0;
      else if(aud_smp_tick && wav_drain_ticks<8) wav_drain_ticks<=wav_drain_ticks+1'b1;
  end
  assign wav_track_finished = EN_TRACK_SYNC && (wav_drain_ticks==8);
  track_fade_lead u_track_fade_lead(.clk(clk_pixel),.rst_n(wav_pixel_rst_n),
      .pop(wav_px_pop),.speed(speed_sel),.near_end(wav_near_end));

  wav_px_fifo #(.AW(6), .DW(32)) u_wav_px_fifo (
      .clk     (clk_pixel),
      .rst_n   (wav_pixel_rst_n),
      .wr_en   (wav_pcm_px_valid && !wav_px_full),
      .wr_data (wav_pcm_px),
      .rd_en   (wav_px_pop),
      .rd_data (wav_px_q),
      .empty   (wav_px_empty),
      .full    (wav_px_full),
      .level   (wav_px_level)
  );

  reg wav_started;
  always @(posedge clk_pixel or negedge sys_rst_n) begin
      if (!sys_rst_n)             wav_started <= 1'b0;
      else if (wav_pcm_px_valid)  wav_started <= 1'b1;
  end

  assign wav_ext_en  = (m_tone_s2 == 3'd0);
  assign wav_ext_smp = (wav_px_empty || !wav_play_ready) ? 16'd0 : wav_px_q[31:16];
  assign wav_ext_smp_r = (wav_px_empty || !wav_play_ready) ? 16'd0 : wav_px_q[15:0];
  reg wav_underflow_seen;
  always @(posedge clk_pixel or negedge sys_rst_n) begin
      if (!sys_rst_n) wav_underflow_seen <= 1'b0;
      else if (aud_smp_tick && wav_play_ready && wav_px_empty && wav_ext_en &&
               !(EN_TRACK_SYNC && wav_eof_s2 && wav_async_empty))
          wav_underflow_seen <= 1'b1;
  end
  assign wav_underflows = {15'd0,wav_underflow_seen};
  wire [1:0] wav_source_check_raw;
  reg [1:0] wav_source_check_s1, wav_source_check_s2;
  always @(posedge clk_pixel or negedge sys_rst_n) begin
      if (!sys_rst_n) begin wav_source_check_s1 <= 0; wav_source_check_s2 <= 0; end
      else begin wav_source_check_s1 <= wav_source_check_raw; wav_source_check_s2 <= wav_source_check_s1; end
  end
  assign wav_source_check = wav_source_check_s2;
  if(!EN_TRACK_SYNC) begin : g_legacy_fingerprints
  audio_pcm_fingerprint u_source_check (
      .clk(clk_24m), .rst_n(por_rst_n), .valid(wav_pcm_valid && wav_pcm_ready),
      .data(wav_pcm), .result(wav_source_check_raw));
  audio_pcm_fingerprint u_pixel_check (
      .clk(clk_pixel), .rst_n(sys_rst_n), .valid(wav_px_pop),
      .data(wav_px_q), .result(wav_pixel_check));
  end else begin : g_no_fixed_song_fingerprints
      assign wav_source_check_raw=0;
      assign wav_pixel_check=0;
  end

  assign dbg_ldr = {wav_dbg[3:0], wav_err[3:0]};
  assign sd_txd      = 1'b1;

    end
    endgenerate

endmodule

`timescale 1ns / 1ps

module spi_master
(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        start,
    input  wire        stream,
    input  wire [7:0]  tx_data,
    output reg  [7:0]  rx_data,
    output reg         done,
    output reg         rx_valid,

    input  wire [15:0] div,

    output wire        busy,
    output reg         sclk,
    output reg         mosi,
    input  wire        miso
);

    localparam [1:0] S_IDLE = 2'd0,
                     S_LOW  = 2'd1,
                     S_HIGH = 2'd2,
                     S_END  = 2'd3;

    reg [1:0]  state;
    reg [15:0] cnt;
    reg [2:0]  bit_idx;
    reg [7:0]  tx_shift;
    reg [7:0]  rx_shift;
    reg [15:0] div_lat;

    assign busy = (state != S_IDLE);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state    <= S_IDLE;
            cnt      <= 16'd0;
            bit_idx  <= 3'd7;
            tx_shift <= 8'hFF;
            rx_shift <= 8'hFF;
            rx_data  <= 8'hFF;
            done     <= 1'b0;
            rx_valid <= 1'b0;
            sclk     <= 1'b0;
            mosi     <= 1'b1;
            div_lat  <= 16'd1;
        end else begin
            done <= 1'b0;
            rx_valid <= 1'b0;

            case (state)

                S_IDLE: begin
                    sclk <= 1'b0;
                    if (start) begin
                        tx_shift <= tx_data;
                        mosi     <= tx_data[7];
                        bit_idx  <= 3'd7;
                        cnt      <= 16'd0;
                        div_lat  <= (div == 16'd0) ? 16'd1 : div;
                        state    <= S_LOW;
                    end
                end

                S_LOW: begin
                    if (cnt >= div_lat - 16'd1) begin
                        cnt   <= 16'd0;
                        sclk  <= 1'b1;
                        state <= S_HIGH;
                    end else begin
                        cnt <= cnt + 16'd1;
                    end
                end

                S_HIGH: begin
                    if (cnt >= div_lat - 16'd1) begin
                        cnt      <= 16'd0;
                        sclk     <= 1'b0;
                        rx_shift <= {rx_shift[6:0], miso};

                        if (bit_idx == 3'd0) begin
                            state <= S_END;
                        end else begin
                            bit_idx  <= bit_idx - 3'd1;

                            mosi     <= tx_shift[bit_idx - 3'd1];
                            state    <= S_LOW;
                        end
                    end else begin
                        cnt <= cnt + 16'd1;
                    end
                end

                S_END: begin
                    rx_data  <= rx_shift;
                    done     <= 1'b1;
                    rx_valid <= 1'b1;
                    if (stream) begin

                        tx_shift <= tx_data;
                        mosi     <= tx_data[7];
                        bit_idx  <= 3'd7;
                        cnt      <= 16'd0;
                        div_lat  <= (div == 16'd0) ? 16'd1 : div;
                        state    <= S_LOW;
                    end else begin
                        mosi  <= 1'b1;
                        state <= S_IDLE;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule

`timescale 1ns / 1ps

module sd_card_ctrl
#(
    parameter integer DIV_INIT = 16'd46,
    parameter integer DIV_FAST = 16'd2,
    parameter integer TIMEOUT  = 24'd2_000_000,
    parameter integer TOUT_MAX = 24'd600,
    parameter integer TOK_MAX  = 24'd3_400_000,
    parameter integer CMD0_DLY = 24'd400_000,
    parameter integer ACMD_GAP = 24'd70_000,
    parameter integer PWR_DLY  = 24'd5_000_000,
    parameter integer ACMD_MAX = 16'd300,
    parameter integer ABORT_REINIT = 1,
    parameter integer FORCE_CMD17 = 0,
    parameter integer PWR_CMD12 = 1,
    parameter integer RQUIET   = 24'd4_000
)
(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        init_start,
    output reg         init_done,
    output reg         init_fail,
    output reg         is_sdhc,
    output reg         busy,

    input  wire        rd_start,
    input  wire [31:0] rd_sector,
    input  wire [15:0] rd_count,
    output reg         rd_done,
    output reg         rd_fail,
    output reg  [7:0]  rd_data,
    output reg         rd_data_valid,

    output reg         spi_cs_n,
    output wire        spi_sclk,
    output wire        spi_mosi,
    input  wire        spi_miso,
    output wire [4:0]  dbg_state,
    output wire [7:0]  dbg_r1,
    output wire [15:0] dbg_ok_cnt,
    output wire [4:0]  dbg_fail_st_out,
    output wire [31:0] dbg_rxlog,
    output wire [15:0] dbg_try,
    output wire [31:0] dbg_r1log,
    output wire [31:0] dbg_cmdlog,
    output wire        dbg_fz_v,
    output wire [4:0]  dbg_fz_st,
    output wire [7:0]  dbg_fz_r1,
    output wire [9:0]  dbg_fz_cnt,
    output wire [15:0] dbg_fz_sec,
    output wire [31:0] dbg_fz_rx,
    output wire [31:0] dbg_fz_r1log,
    output wire [31:0] dbg_fz_cmdlog
);

    reg         spi_start;
    reg  [7:0]  spi_tx;
    wire [7:0]  spi_rx;
    wire        spi_done;
    reg         spi_stream;
    wire        spi_rx_valid;
    reg  [15:0] spi_div;
    wire        spi_busy;

    spi_master u_spi (
        .clk     (clk),
        .rst_n   (rst_n),
        .start   (spi_start),
        .stream  (spi_stream),
        .rx_valid(spi_rx_valid),
        .tx_data (spi_tx),
        .rx_data (spi_rx),
        .done    (spi_done),
        .busy    (spi_busy),
        .div     (spi_div),
        .sclk    (spi_sclk),
        .mosi    (spi_mosi),
        .miso    (spi_miso)
    );

    localparam [4:0] S_IDLE        = 5'd0,
                     S_PWRUP       = 5'd1,
                     S_SEND        = 5'd2,
                     S_RESP        = 5'd3,
                     S_READY       = 5'd4,
                     S_RD_TOKEN    = 5'd5,
                     S_RD_DATA     = 5'd6,
                     S_RD_CRC      = 5'd7,
                     S_RD_FIN      = 5'd8,
                     S_FAIL        = 5'd9,
                     S_CMD0_DONE   = 5'd10,
                     S_CMD8_DONE   = 5'd11,
                     S_ACMD55_DONE = 5'd12,
                     S_ACMD41_DONE = 5'd13,
                     S_CMD58_DONE  = 5'd14,
                     S_CMD16_DONE  = 5'd15,
                     S_CS_WAIT     = 5'd16,
                     S_GAP         = 5'd17,
                     S_RD_MTOK     = 5'd18,
                     S_ABORT_DONE  = 5'd19,
                     S_RD_QUIET    = 5'd20;

    reg [4:0] state;
    reg       multi;
    reg [15:0] resp_ok_cnt;

    reg [7:0]  cmd_buf [0:5];
    reg [5:0]  cmd_len;
    reg [3:0]  tx_i;

    reg [3:0]  resp_len;
    reg [3:0]  resp_cnt;
    reg        resp_r1_got;
    reg        send_first;
    reg        keep_cs;

    reg [4:0]  next_state;
    reg [23:0] tout;
    reg [9:0]  data_cnt;
    reg [15:0] sec_left;
    reg [4:0]  pwr_cnt;
    reg [23:0] pwr_delay;
    reg [7:0]  rx_log0, rx_log1, rx_log2, rx_log3;
    reg [7:0]  r1_log0, r1_log1, r1_log2, r1_log3;
    reg [7:0]  cmd_log0, cmd_log1, cmd_log2, cmd_log3;
    reg [23:0] acmd_gap;
    reg [23:0] cmd0_wait;
    reg [23:0] quiet_cnt;
    localparam [23:0] PWR_DELAY_CYC = PWR_DLY[23:0];

    reg [1:0]  gap_cnt;
    reg [31:0] cur_lba;
    reg        rd_err_flag;

    reg        ccs_bit;
    reg [7:0]  last_r1;
    reg        abort_to_init;
    assign dbg_state  = state;
    assign dbg_r1     = last_r1;
    assign dbg_ok_cnt = resp_ok_cnt;

    reg [15:0] acmd_try;

    integer i;

    reg [4:0] st_d;
    reg [4:0] dbg_fail_st;

    reg rd_start_d;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) rd_start_d <= 1'b0;
        else        rd_start_d <= rd_start;
    end
    wire rd_req = rd_start & ~rd_start_d;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) st_d <= S_IDLE;
        else        st_d <= state;
    end

    reg rd_pending;
    wire rd_take = rd_req | rd_pending;

    wire [31:0] lba_0   = rd_take ? rd_sector : cur_lba;
    wire [31:0] addr_0  = is_sdhc ? lba_0 : {lba_0[22:0], 9'd0};
    wire [31:0] lba_n   = cur_lba + 32'd1;
    wire [31:0] addr_n  = is_sdhc ? lba_n : {lba_n[22:0], 9'd0};

    task t_start_cmd;
    input [4:0] ns;
    input [3:0] nresp;
    input       kcs;
        begin
            tx_i        <= 4'd0;
            resp_len    <= nresp;
            resp_cnt    <= 4'd0;
            resp_r1_got <= 1'b0;
            next_state  <= ns;
            tout        <= 24'd0;
            keep_cs     <= kcs;
            spi_cs_n    <= 1'b1;
            spi_start   <= 1'b0;
            state       <= S_GAP;
            send_first  <= 1'b1;
        end
    endtask

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= S_IDLE;
            tx_i        <= 4'd0;
            cmd_len     <= 6'd6;
            resp_len    <= 4'd1;
            resp_cnt    <= 4'd0;
            resp_r1_got <= 1'b0;
            send_first  <= 1'b0;
            keep_cs     <= 1'b0;
            next_state  <= S_IDLE;
            tout        <= 24'd0;
            data_cnt    <= 10'd0;
            pwr_cnt     <= 5'd0;
            pwr_delay   <= 24'd0;
        cmd0_wait   <= 24'd0;
        acmd_gap    <= 24'd0;
            gap_cnt     <= 2'd0;
            sec_left    <= 16'd1;
            cur_lba     <= 32'd0;
            rd_pending  <= 1'b0;
            rd_err_flag <= 1'b0;
            ccs_bit     <= 1'b0;
            last_r1     <= 8'hFF;
            r1_log0 <= 8'h0; r1_log1 <= 8'h0; r1_log2 <= 8'h0; r1_log3 <= 8'h0;
            cmd_log0 <= 8'h0; cmd_log1 <= 8'h0; cmd_log2 <= 8'h0; cmd_log3 <= 8'h0;
            resp_ok_cnt <= 16'd0;
            acmd_try    <= 16'd0;
            spi_start   <= 1'b0;
            spi_tx      <= 8'hFF;
            spi_div     <= DIV_INIT;
            spi_stream  <= 1'b0;
            spi_cs_n    <= 1'b1;
            init_done   <= 1'b0;
            init_fail   <= 1'b0;
            is_sdhc     <= 1'b0;
            busy        <= 1'b0;
            rd_done     <= 1'b0;
            rd_fail     <= 1'b0;
            rd_data     <= 8'h00;
            rd_data_valid <= 1'b0;
            for (i = 0; i < 6; i = i + 1) cmd_buf[i] <= 8'hFF;
        end else begin
            rd_done       <= 1'b0;
            rd_fail       <= 1'b0;
            rd_data_valid <= 1'b0;

            spi_start     <= 1'b0;

            if (rd_req)
                rd_pending <= 1'b1;

            case (state)

                S_IDLE: begin
                    spi_cs_n   <= 1'b1;
                    spi_div    <= DIV_INIT;
                    busy       <= 1'b0;
                    spi_stream <= 1'b0;

                    if (!spi_busy && !spi_start) begin
                        spi_tx    <= 8'hFF;
                        spi_start <= 1'b1;
                    end
                    if (init_start) begin
                        busy       <= 1'b1;
                        init_done  <= 1'b0;
                        init_fail  <= 1'b0;
                        pwr_cnt    <= 5'd0;
                        pwr_delay  <= 24'd0;
                        cmd0_wait  <= 24'd0;
                        acmd_gap   <= 24'd0;
                        acmd_try   <= 16'd0;
                        spi_tx     <= 8'hFF;
                        spi_start  <= 1'b1;
                        state      <= S_PWRUP;
                    end
                end

                S_PWRUP: begin
                    spi_cs_n <= 1'b1;
                    if (pwr_delay < PWR_DELAY_CYC) begin
                        pwr_delay <= pwr_delay + 24'd1;
                    end else if (spi_done) begin
                        if (pwr_cnt == 5'd15) begin
                            if (PWR_CMD12 == 0) begin

                                cmd_buf[0] <= 8'h40;
                                cmd_buf[1] <= 8'h00;
                                cmd_buf[2] <= 8'h00;
                                cmd_buf[3] <= 8'h00;
                                cmd_buf[4] <= 8'h00;
                                cmd_buf[5] <= 8'h95;
                                cmd_len    <= 6'd6;
                                abort_to_init <= 1'b0;
                                t_start_cmd(S_CMD0_DONE, 4'd1, 1'b0);
                            end else begin

                            cmd_buf[0] <= 8'h4C;
                            cmd_buf[1] <= 8'h00;
                            cmd_buf[2] <= 8'h00;
                            cmd_buf[3] <= 8'h00;
                            cmd_buf[4] <= 8'h00;
                            cmd_buf[5] <= 8'hFF;
                            cmd_len    <= 6'd6;
                            abort_to_init <= 1'b1;
                            t_start_cmd(S_ABORT_DONE, 4'd2, 1'b0);
                            end
                        end else begin
                            pwr_cnt   <= pwr_cnt + 5'd1;
                            spi_tx    <= 8'hFF;
                            spi_start <= 1'b1;
                        end
                    end else if (!spi_busy && !spi_start) begin
                        spi_tx    <= 8'hFF;
                        spi_start <= 1'b1;
                    end
                end

                S_GAP: begin
                    spi_cs_n <= 1'b1;
                    if (gap_cnt == 2'd2) begin
                        gap_cnt <= 2'd0;
                        state   <= S_CS_WAIT;
                    end else if (spi_done) begin
                        gap_cnt   <= gap_cnt + 2'd1;
                        spi_tx    <= 8'hFF;
                        spi_start <= 1'b1;
                    end else if (!spi_busy && !spi_start) begin
                        spi_tx    <= 8'hFF;
                        spi_start <= 1'b1;
                    end
                end

                S_CS_WAIT: begin
                    if (!spi_busy && !spi_start) begin
                        spi_cs_n <= 1'b0;
                        state    <= S_SEND;
                    end
                end

                S_SEND: begin
                    if (send_first) begin
                        send_first <= 1'b0;
                        tx_i       <= 4'd0;
                        spi_tx     <= 8'hFF;
                        spi_start  <= 1'b1;
                    end else if (spi_done) begin
                        if (tx_i >= cmd_len[3:0]) begin
                            resp_cnt    <= 4'd0;
                            resp_r1_got <= 1'b0;
                            tout        <= 24'd0;
                            spi_tx      <= 8'hFF;
                            spi_start   <= 1'b1;
                            state       <= S_RESP;
                        end else begin
                            tx_i      <= tx_i + 4'd1;
                            spi_tx    <= cmd_buf[tx_i];
                            spi_start <= 1'b1;
                        end
                    end
                end

                S_RESP: begin
                    if (spi_done) begin
                        if (!resp_r1_got) begin
                            if (spi_rx[7] == 1'b0) begin
                                last_r1     <= spi_rx;
                                r1_log0 <= r1_log1; r1_log1 <= r1_log2; r1_log2 <= r1_log3; r1_log3 <= spi_rx;
                                cmd_log0 <= cmd_log1; cmd_log1 <= cmd_log2; cmd_log2 <= cmd_log3; cmd_log3 <= cmd_buf[0];
                                resp_r1_got <= 1'b1;
                                resp_cnt    <= 4'd1;
                                if (spi_rx == 8'h00)
                                    resp_ok_cnt <= resp_ok_cnt + 16'd1;
                                spi_tx    <= 8'hFF;
                                spi_start <= 1'b1;
                                if (resp_len == 4'd1) begin
                                    if (!keep_cs) begin
                                        spi_cs_n <= 1'b1;
                                        state    <= next_state;
                                    end else begin

                                        spi_start <= 1'b0;
                                        quiet_cnt <= 24'd0;
                                        state     <= S_RD_QUIET;
                                    end
                                end
                            end else if (tout >= TOUT_MAX) begin
                                spi_cs_n <= 1'b1;

                                state    <= (next_state == S_ABORT_DONE) ? S_ABORT_DONE : S_FAIL;
                            end else begin
                                tout      <= tout + 24'd1;
                                spi_tx    <= 8'hFF;
                                spi_start <= 1'b1;
                            end
                        end else begin
                            if (resp_cnt == resp_len - 4'd1) begin
                                if (!keep_cs) spi_cs_n <= 1'b1;
                                state <= next_state;
                            end else begin
                                if (resp_cnt == 4'd1) ccs_bit <= spi_rx[6];
                                resp_cnt  <= resp_cnt + 4'd1;
                                spi_tx    <= 8'hFF;
                                spi_start <= 1'b1;
                            end
                        end
                    end
                end

                S_CMD0_DONE: begin
                    if (last_r1 != 8'h01) begin
                        state <= S_FAIL;
                    end else if (cmd0_wait < CMD0_DLY) begin

                        cmd0_wait <= cmd0_wait + 24'd1;
                    end else begin
                        cmd_buf[0] <= 8'h48;
                        cmd_buf[1] <= 8'h00;
                        cmd_buf[2] <= 8'h00;
                        cmd_buf[3] <= 8'h01;
                        cmd_buf[4] <= 8'hAA;
                        cmd_buf[5] <= 8'h87;
                        cmd_len    <= 6'd6;
                        t_start_cmd(S_CMD8_DONE, 4'd5, 1'b0);
                    end
                end

                S_CMD8_DONE: begin
                    cmd_buf[0] <= 8'h77;
                    cmd_buf[1] <= 8'h00;
                    cmd_buf[2] <= 8'h00;
                    cmd_buf[3] <= 8'h00;
                    cmd_buf[4] <= 8'h00;
                    cmd_buf[5] <= 8'hFF;
                    cmd_len    <= 6'd6;
                    t_start_cmd(S_ACMD55_DONE, 4'd1, 1'b0);
                end

                S_ACMD55_DONE: begin
                    cmd_buf[0] <= 8'h69;
                    cmd_buf[1] <= 8'h40;
                    cmd_buf[2] <= 8'h00;
                    cmd_buf[3] <= 8'h00;
                    cmd_buf[4] <= 8'h00;
                    cmd_buf[5] <= 8'hFF;
                    cmd_len    <= 6'd6;
                    t_start_cmd(S_ACMD41_DONE, 4'd1, 1'b0);
                end

                S_ACMD41_DONE: begin
                    if (last_r1 == 8'h00) begin
                        cmd_buf[0] <= 8'h7A;
                        cmd_buf[1] <= 8'h00;
                        cmd_buf[2] <= 8'h00;
                        cmd_buf[3] <= 8'h00;
                        cmd_buf[4] <= 8'h00;
                        cmd_buf[5] <= 8'hFF;
                        cmd_len    <= 6'd6;
                        t_start_cmd(S_CMD58_DONE, 4'd5, 1'b0);
                    end else if (acmd_try >= ACMD_MAX) begin
                        state <= S_FAIL;
                    end else if (acmd_gap < ACMD_GAP) begin

                        acmd_gap <= acmd_gap + 24'd1;
                    end else begin
                        acmd_gap   <= 24'd0;
                        acmd_try   <= acmd_try + 16'd1;
                        cmd_buf[0] <= 8'h77;
                        cmd_buf[1] <= 8'h00;
                        cmd_buf[2] <= 8'h00;
                        cmd_buf[3] <= 8'h00;
                        cmd_buf[4] <= 8'h00;
                        cmd_buf[5] <= 8'hFF;
                        cmd_len    <= 6'd6;
                        t_start_cmd(S_ACMD55_DONE, 4'd1, 1'b0);
                    end
                end

                S_CMD58_DONE: begin
                    is_sdhc <= ccs_bit;
                    if (ccs_bit) begin
                        init_done <= 1'b1;
                        busy      <= 1'b0;
                        spi_div   <= DIV_FAST;
                        state     <= S_READY;
                    end else begin
                        cmd_buf[0] <= 8'h50;
                        cmd_buf[1] <= 8'h00;
                        cmd_buf[2] <= 8'h00;
                        cmd_buf[3] <= 8'h02;
                        cmd_buf[4] <= 8'h00;
                        cmd_buf[5] <= 8'hFF;
                        cmd_len    <= 6'd6;
                        t_start_cmd(S_CMD16_DONE, 4'd1, 1'b0);
                    end
                end

                S_CMD16_DONE: begin
                    init_done <= 1'b1;
                    busy      <= 1'b0;
                    spi_div   <= DIV_FAST;
                    state     <= S_READY;
                end

                S_READY: begin
                    busy     <= 1'b0;
                    spi_cs_n <= 1'b1;
                    if (rd_take) begin
                        rd_pending <= 1'b0;
                        busy       <= 1'b1;
                        sec_left   <= (rd_count == 16'd0) ? 16'd1 : rd_count;
                        cur_lba    <= rd_sector;
                        rd_err_flag<= 1'b0;
                        rd_done    <= 1'b0;
                        rd_fail    <= 1'b0;

                        multi      <= (rd_count > 16'd1) && (FORCE_CMD17 == 0);
                        cmd_buf[0] <= ((rd_count > 16'd1) && (FORCE_CMD17 == 0)) ? 8'h52 : 8'h51;
                        cmd_buf[1] <= addr_0[31:24];
                        cmd_buf[2] <= addr_0[23:16];
                        cmd_buf[3] <= addr_0[15:8];
                        cmd_buf[4] <= addr_0[7:0];
                        cmd_buf[5] <= 8'hFF;
                        cmd_len    <= 6'd6;
                        t_start_cmd(S_RD_TOKEN, 4'd1, 1'b1);
                    end
                end

                S_RD_QUIET: begin
                    if (quiet_cnt >= RQUIET) begin
                        tout      <= 24'd0;
                        spi_tx    <= 8'hFF;
                        spi_start <= 1'b1;
                        state     <= S_RD_TOKEN;
                    end else begin
                        quiet_cnt <= quiet_cnt + 24'd1;
                    end
                end

                S_RD_TOKEN: begin
                    if (spi_done) begin
                        if (spi_rx == 8'hFE) begin
                            data_cnt   <= 10'd0;
                            spi_stream <= 1'b1;
                            spi_tx     <= 8'hFF;
                            spi_start  <= 1'b1;
                            state      <= S_RD_DATA;
                        end else if (tout >= TOK_MAX) begin
                            spi_cs_n    <= 1'b1;
                            spi_stream  <= 1'b0;
                            rd_err_flag <= 1'b1;
                            state       <= S_RD_FIN;
                        end else begin
                            tout      <= tout + 24'd1;
                            spi_tx    <= 8'hFF;
                            spi_start <= 1'b1;
                        end
                    end
                end

                S_RD_DATA: begin
                    spi_tx <= 8'hFF;
                    if (spi_rx_valid) begin
                        if (data_cnt <= 10'd511) begin
                            rd_data       <= spi_rx;
                            rd_data_valid <= 1'b1;
                        end
                        if (data_cnt == 10'd513) begin
                            data_cnt <= 10'd0;
                            if (multi && (sec_left > 16'd1)) begin

                                tout  <= 24'd0;
                                state <= S_RD_MTOK;
                            end else begin
                                spi_stream <= 1'b0;
                                state      <= S_RD_CRC;
                            end
                        end else begin
                            data_cnt <= data_cnt + 10'd1;
                        end
                    end
                end

                S_RD_MTOK: begin
                    spi_tx <= 8'hFF;
                    if (spi_rx_valid) begin
                        if (spi_rx == 8'hFE) begin
                            sec_left <= sec_left - 16'd1;
                            cur_lba  <= lba_n;
                            data_cnt <= 10'd0;
                            state    <= S_RD_DATA;
                        end
                    end else if (tout >= TOK_MAX) begin
                        spi_cs_n    <= 1'b1;
                        spi_stream  <= 1'b0;
                        rd_err_flag <= 1'b1;
                        state       <= S_RD_FIN;
                    end else begin
                        tout <= tout + 24'd1;
                    end
                end

                S_RD_CRC: begin
                    if (multi) begin

                        spi_cs_n <= 1'b1;
                        state    <= S_RD_FIN;
                    end else if (sec_left <= 16'd1) begin
                        spi_cs_n <= 1'b1;
                        state    <= S_RD_FIN;
                    end else begin

                        sec_left   <= sec_left - 16'd1;
                        cur_lba    <= lba_n;
                        cmd_buf[0] <= 8'h51;
                        cmd_buf[1] <= addr_n[31:24];
                        cmd_buf[2] <= addr_n[23:16];
                        cmd_buf[3] <= addr_n[15:8];
                        cmd_buf[4] <= addr_n[7:0];
                        cmd_buf[5] <= 8'hFF;
                        cmd_len    <= 6'd6;
                        t_start_cmd(S_RD_TOKEN, 4'd1, 1'b1);
                    end
                end

                S_RD_FIN: begin
                    spi_cs_n   <= 1'b1;
                    spi_stream <= 1'b0;
                    busy       <= 1'b0;
                    rd_done    <= 1'b1;
                    rd_fail    <= rd_err_flag;
                    if (rd_err_flag) begin

                        cmd_buf[0]    <= 8'h4C;
                        cmd_buf[1]    <= 8'h00;
                        cmd_buf[2]    <= 8'h00;
                        cmd_buf[3]    <= 8'h00;
                        cmd_buf[4]    <= 8'h00;
                        cmd_buf[5]    <= 8'hFF;
                        cmd_len       <= 6'd6;

                        abort_to_init <= (ABORT_REINIT != 0);
                        if (ABORT_REINIT != 0)
                            t_start_cmd(S_ABORT_DONE, 4'd2, 1'b0);
                        else
                            state <= S_FAIL;
                    end else begin
                        state <= S_READY;
                    end
                end

                S_FAIL: begin
                    spi_cs_n    <= 1'b1;
                    spi_stream  <= 1'b0;
                    busy        <= 1'b0;
                    init_fail   <= 1'b1;
                    dbg_fail_st <= st_d;
                    init_done  <= 1'b0;
                    state      <= S_IDLE;
                end

                S_ABORT_DONE: begin
                    if (abort_to_init) begin
                        cmd_buf[0] <= 8'h40;
                        cmd_buf[1] <= 8'h00;
                        cmd_buf[2] <= 8'h00;
                        cmd_buf[3] <= 8'h00;
                        cmd_buf[4] <= 8'h00;
                        cmd_buf[5] <= 8'h95;
                        cmd_len    <= 6'd6;
                        t_start_cmd(S_CMD0_DONE, 4'd1, 1'b0);
                    end else begin
                        state <= S_READY;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

    assign dbg_fail_st_out = dbg_fail_st;
    assign dbg_rxlog = {rx_log3, rx_log2, rx_log1, rx_log0};
    assign dbg_try   = acmd_try;
    assign dbg_r1log  = {r1_log0, r1_log1, r1_log2, r1_log3};
    assign dbg_cmdlog = {cmd_log0, cmd_log1, cmd_log2, cmd_log3};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_log0 <= 8'h00; rx_log1 <= 8'h00; rx_log2 <= 8'h00; rx_log3 <= 8'h00;
        end else if (spi_rx_valid) begin
            rx_log0 <= spi_rx; rx_log1 <= rx_log0; rx_log2 <= rx_log1; rx_log3 <= rx_log2;
        end
    end

    reg        fz_v;
    reg [4:0]  fz_st;
    reg [7:0]  fz_r1;
    reg [9:0]  fz_cnt;
    reg [15:0] fz_sec;
    reg [31:0] fz_rx;
    reg [31:0] fz_r1log;
    reg [31:0] fz_cmdlog;
    reg        rd_err_d;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd_err_d <= 1'b0; fz_v <= 1'b0; fz_st <= 5'd0; fz_r1 <= 8'h00;
            fz_cnt <= 10'd0; fz_sec <= 16'd0; fz_rx <= 32'h0;
            fz_r1log <= 32'h0; fz_cmdlog <= 32'h0;
        end else begin
            rd_err_d <= rd_err_flag;
            if ((rd_err_flag && !rd_err_d) || ((state == S_FAIL) && !fz_v)) begin
                fz_v      <= 1'b1;
                fz_st     <= state;
                fz_r1     <= last_r1;
                fz_cnt    <= data_cnt;
                fz_sec    <= sec_left;
                fz_rx     <= {rx_log3, rx_log2, rx_log1, rx_log0};
                fz_r1log  <= {r1_log0, r1_log1, r1_log2, r1_log3};
                fz_cmdlog <= {cmd_log0, cmd_log1, cmd_log2, cmd_log3};
            end
        end
    end

    assign dbg_fz_v      = fz_v;
    assign dbg_fz_st     = fz_st;
    assign dbg_fz_r1     = fz_r1;
    assign dbg_fz_cnt    = fz_cnt;
    assign dbg_fz_sec    = fz_sec;
    assign dbg_fz_rx     = fz_rx;
    assign dbg_fz_r1log  = fz_r1log;
    assign dbg_fz_cmdlog = fz_cmdlog;

endmodule

`timescale 1ns / 1ps

module sd_speed_test
#(
    parameter integer BASE_SECTOR = 1000,
    parameter integer N_SECTORS   = 512,
    parameter integer INIT_WAIT   = 100,

    parameter integer RETRY_ON_FAIL = 0
)
(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        start,
    output reg         busy,
    output reg         done,
    output reg         fail,

    output reg  [31:0] bytes,
    output reg  [31:0] cycles,
    output wire [15:0] rd_count,

    output reg         sd_init_start,
    input  wire        sd_init_done,
    input  wire        sd_init_fail,

    output reg         sd_rd_start,
    output reg  [31:0] sd_rd_sector,
    input  wire        sd_rd_done,
    input  wire        sd_rd_fail,
    input  wire [7:0]  sd_rd_data,
    input  wire        sd_rd_data_valid,
    output wire [2:0]  dbg_st
);

    localparam [2:0] S_IDLE = 3'd0,
                     S_WAITI= 3'd1,
                     S_INIT = 3'd2,
                     S_ARM  = 3'd7,
                     S_READ = 3'd3,
                     S_WAIT = 3'd4,
                     S_DONE = 3'd5,
                     S_FAIL = 3'd6;

    reg [2:0]  state;
    assign dbg_st = state;
    reg [15:0] wait_cnt;
    reg [31:0] sec_idx;
    reg [31:0] cyc_acc;
    reg [31:0] byte_acc;
    reg [31:0] cyc_total;
    reg        timing;

    wire [31:0] sec_addr = BASE_SECTOR + sec_idx;
    assign rd_count = N_SECTORS;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state         <= S_IDLE;
            wait_cnt      <= 16'd0;
            sec_idx       <= 32'd0;
            cyc_acc       <= 32'd0;
            byte_acc      <= 32'd0;
            cyc_total     <= 32'd0;
            timing        <= 1'b0;
            busy          <= 1'b0;
            done          <= 1'b0;
            fail          <= 1'b0;
            bytes         <= 32'd0;
            cycles        <= 32'd0;
            sd_init_start <= 1'b0;
            sd_rd_start   <= 1'b0;
            sd_rd_sector  <= 32'd0;
        end else begin
            done        <= 1'b0;
            fail        <= 1'b0;
            sd_init_start <= 1'b0;
            sd_rd_start   <= 1'b0;

            if (timing)
                cyc_acc <= cyc_acc + 32'd1;

            if (sd_rd_data_valid)
                byte_acc <= byte_acc + 32'd1;

            case (state)

                S_IDLE: begin
                    busy <= 1'b0;
                    if (start) begin
                        busy      <= 1'b1;
                        sec_idx   <= 32'd0;
                        cyc_acc   <= 32'd0;
                        byte_acc  <= 32'd0;
                        cyc_total <= 32'd0;
                        timing    <= 1'b0;
                        wait_cnt  <= 16'd0;
                        state     <= S_WAITI;
                    end
                end

                S_WAITI: begin
                    if (wait_cnt >= INIT_WAIT) begin
                        sd_init_start <= 1'b1;
                        state         <= S_INIT;
                    end else begin
                        wait_cnt <= wait_cnt + 16'd1;
                    end
                end

                S_INIT: begin

                    sd_init_start <= 1'b1;
                    if (sd_init_done) begin
                        sd_rd_sector <= sec_addr;
                        timing       <= 1'b0;
                        wait_cnt     <= 16'd0;
                        state        <= S_ARM;
                    end else if (sd_init_fail && RETRY_ON_FAIL == 0) begin
                        state <= S_FAIL;
                    end
                end

                S_ARM: begin
                    if (wait_cnt >= 16'd4) begin
                        sd_rd_sector <= sec_addr;
                        sd_rd_start  <= 1'b1;
                        cyc_acc     <= 32'd0;
                        timing      <= 1'b1;
                        wait_cnt     <= 16'd0;
                        state        <= S_WAIT;
                    end else begin
                        wait_cnt <= wait_cnt + 16'd1;
                    end
                end

                S_WAIT: begin
                    sd_rd_start <= 1'b0;
                    if (sd_rd_fail && RETRY_ON_FAIL != 0) begin

                        state    <= S_INIT;
                        wait_cnt <= 16'd0;
                    end else if (sd_rd_fail) begin
                        state <= S_FAIL;
                    end else if (sd_rd_done) begin
                        timing    <= 1'b0;
                        cyc_total <= cyc_total + cyc_acc;
                        state     <= S_DONE;
                    end
                end

                S_DONE: begin
                    busy   <= 1'b0;
                    done   <= 1'b1;
                    bytes  <= byte_acc;
                    cycles <= cyc_total;
                    state  <= S_IDLE;
                end

                S_FAIL: begin
                    busy   <= 1'b0;
                    fail   <= 1'b1;
                    timing <= 1'b0;
                    bytes  <= byte_acc;
                    cycles <= cyc_total;
                    state  <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule

module font_rom_menu (
    input wire [6:0] char_code,
    input wire [3:0] row,
    output reg [7:0] bits
);
    reg [127:0] glyph;
    always @(*) begin
        glyph = 128'd0;
        case (char_code)
            7'd48: glyph = 128'h00383844444c4c545464644444383800;
            7'd49: glyph = 128'h00101030301010101010101010383800;
            7'd50: glyph = 128'h003838444404040808101020207c7c00;
            7'd51: glyph = 128'h00787804040404383804040404787800;
            7'd52: glyph = 128'h0008081818282848487c7c0808080800;
            7'd53: glyph = 128'h007c7c40404040787804040404787800;
            7'd54: glyph = 128'h00383840404040787844444444383800;
            7'd55: glyph = 128'h007c7c04040808101020202020202000;
            7'd56: glyph = 128'h00383844444444383844444444383800;
            7'd57: glyph = 128'h003838444444443c3c04040404383800;
            7'd65: glyph = 128'h003838444444447c7c44444444444400;
            7'd66: glyph = 128'h00787844444444787844444444787800;
            7'd67: glyph = 128'h003c3c404040404040404040403c3c00;
            7'd68: glyph = 128'h00787844444444444444444444787800;
            7'd69: glyph = 128'h007c7c404040407878404040407c7c00;
            7'd70: glyph = 128'h007c7c40404040787840404040404000;
            7'd71: glyph = 128'h003c3c404040405c5c444444443c3c00;
            7'd72: glyph = 128'h004444444444447c7c44444444444400;
            7'd73: glyph = 128'h00383810101010101010101010383800;
            7'd74: glyph = 128'h001c1c08080808080848484848303000;
            7'd75: glyph = 128'h00444448485050606050504848444400;
            7'd76: glyph = 128'h004040404040404040404040407c7c00;
            7'd77: glyph = 128'h0044446c6c5454545444444444444400;
            7'd78: glyph = 128'h004444646454544c4c44444444444400;
            7'd79: glyph = 128'h00383844444444444444444444383800;
            7'd80: glyph = 128'h00787844444444787840404040404000;
            7'd81: glyph = 128'h00383844444444444454544848343400;
            7'd82: glyph = 128'h00787844444444787850504848444400;
            7'd83: glyph = 128'h003c3c40404040383804040404787800;
            7'd84: glyph = 128'h007c7c10101010101010101010101000;
            7'd85: glyph = 128'h00444444444444444444444444383800;
            7'd86: glyph = 128'h00444444444444444444442828101000;
            7'd87: glyph = 128'h00444444444444545454545454282800;
            7'd88: glyph = 128'h00444444442828101028284444444400;
            7'd89: glyph = 128'h00444444442828101010101010101000;
            7'd90: glyph = 128'h007c7c040408081010202040407c7c00;
            7'd32: glyph = 128'h00000000000000000000000000000000;
            7'd47: glyph = 128'h00040408080808101020202020404000;
            7'd58: glyph = 128'h00000010101010000010101010000000;
            7'd46: glyph = 128'h00000000000000000000001010101000;
            7'd45: glyph = 128'h000000000000007c7c00000000000000;
            7'd120: glyph = 128'h00000000004444282810102828444400;
            default: glyph = 128'd0;
        endcase
        bits = glyph[127 - 8*row -: 8];
    end
endmodule

module osd_menu #(
    parameter integer X0 = 40,
    parameter integer Y0 = 48,
    parameter integer LINES = 4,
    parameter integer COLS  = 16,
    parameter integer CELL  = 32,
    parameter integer CELLY = 32
) (
    input  wire        clk_pixel,
    input  wire        rst_n,
    input  wire        en,
    input  wire [9:0]  hpos,
    input  wire [8:0]  line_cnt,
    input  wire [23:0] px_in,
    input  wire        px_de,
    input  wire [LINES*COLS*8-1:0] text_flat,
    input  wire [3:0]  sel_line,
    output wire [23:0] px_out,
    output wire        px_de_out,

    output wire [7:0]  font_code,
    output wire [4:0]  font_row,
    input  wire [31:0] font_bits
);

    localparam integer BOX_W = COLS * CELL + 8;
    localparam integer BOX_H = LINES * CELLY + 8;
    localparam integer GLY  = 32;
    localparam integer YOFF = (CELLY - GLY) / 2;
    localparam integer XOFF = (CELL - GLY) / 2;

    wire in_box = (hpos    >= X0[9:0]) && (hpos    <  (X0 + BOX_W)) &&
                  (line_cnt >= Y0[8:0]) && (line_cnt <  (Y0 + BOX_H));

    reg  [5:0] fx_r;
    reg  [3:0] cx_r;
    reg  [5:0] yc_r;
    reg  [3:0] ln_r;

    wire box_x0    = (hpos     == X0[9:0]);
    wire box_y0    = (line_cnt == Y0[8:0]);

    reg  [8:0] line_cnt_d;
    always @(posedge clk_pixel or negedge rst_n) begin
        if (!rst_n) line_cnt_d <= 9'd0;
        else        line_cnt_d <= line_cnt;
    end
    wire line_tick = (line_cnt != line_cnt_d);

    always @(posedge clk_pixel or negedge rst_n) begin
        if (!rst_n) begin
            fx_r <= 6'd0; cx_r <= 4'd0; yc_r <= 6'd0; ln_r <= 4'd0;
        end else begin

            if (box_x0) begin
                fx_r <= 6'd0; cx_r <= 4'd0;
            end else if (fx_r == (CELL-1)) begin
                fx_r <= 6'd0;
                cx_r <= (cx_r == (COLS-1)) ? cx_r : cx_r + 4'd1;
            end else begin
                fx_r <= fx_r + 6'd1;
            end

            if (box_y0) begin
                yc_r <= 6'd0; ln_r <= 4'd0;
            end else if (line_tick) begin
                if (yc_r == (CELLY-1)) begin
                    yc_r <= 6'd0;
                    ln_r <= (ln_r == LINES) ? ln_r : ln_r + 4'd1;
                end else begin
                    yc_r <= yc_r + 6'd1;
                end
            end
        end
    end

    wire [5:0] fx = box_x0 ? 6'd0 : fx_r;
    wire [3:0] cx = box_x0 ? 4'd0 : cx_r;
    wire [5:0] yc = box_y0 ? 6'd0 : yc_r;
    wire [3:0] ln = box_y0 ? 4'd0 : ln_r;

    wire [9:0] y_gl = (yc < YOFF) ? 10'h3FF : {4'd0, yc} - YOFF;
    wire [9:0] x_gl = (fx < XOFF) ? 10'h3FF : {4'd0, fx} - XOFF;

    wire [COLS*8-1:0] cur_text = (ln >= LINES) ? {(COLS*8){1'b0}}
                                               : text_flat[ln*COLS*8 +: COLS*8];
    wire [7:0]        ch       = cur_text[(COLS-1-cx)*8 +: 8];

    assign font_code = ch;
    assign font_row  = (y_gl > 9'd31) ? 5'd0 : y_gl[4:0];
    wire [31:0] rom_bits = font_bits;

    wire is_sel = (sel_line < LINES) && (ln == sel_line);

    wire in_glyph = (x_gl <= 9'd31);
    reg  [33:0] sr;
    always @(posedge clk_pixel or negedge rst_n) begin
        if (!rst_n)          sr <= 34'd0;
        else if (fx == XOFF) sr <= {1'b0, rom_bits, 1'b0};
        else if (in_glyph)   sr <= {sr[32:0], 1'b0};
        else                 sr <= 34'd0;
    end
    wire dot  = in_glyph && sr[32];

    wire dotL = sr[33];
    wire dotR = sr[31];

    wire halo = in_glyph && !dot && (dotL || dotR);

    wire [23:0] panel = 24'h0A1420;
    wire [23:0] row_bg = is_sel ? 24'hC8F0D0 : panel;
    wire [23:0] row_fg = is_sel ? 24'h08200E : 24'hE8F0F8;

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

    wire [5:0]  cx = bx[8:3];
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

module font_cn (
    input  wire [7:0]  code,
    input  wire [4:0]  row,
    output reg  [31:0] bits
);

    reg [31:0] g0,g1,g2,g3,g4,g5,g6,g7,g8,g9,g10,g11,g12,g13,g14,g15;
    reg [31:0] h0,h1,h2,h3,h4,h5,h6,h7,h8,h9,h10,h11,h12,h13,h14,h15;

    always @(*) begin
        g0=32'd0;h0=32'd0; g1=32'd0;h1=32'd0; g2=32'd0;h2=32'd0; g3=32'd0;h3=32'd0;
        g4=32'd0;h4=32'd0; g5=32'd0;h5=32'd0; g6=32'd0;h6=32'd0; g7=32'd0;h7=32'd0;
        g8=32'd0;h8=32'd0; g9=32'd0;h9=32'd0; g10=32'd0;h10=32'd0; g11=32'd0;h11=32'd0;
        g12=32'd0;h12=32'd0; g13=32'd0;h13=32'd0; g14=32'd0;h14=32'd0; g15=32'd0;h15=32'd0;
        case (code)
            8'd32: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00000000;
                g3 = 32'h00000000;
                g4 = 32'h00000000;
                g5 = 32'h00000000;
                g6 = 32'h00000000;
                g7 = 32'h00000000;
                g8 = 32'h00000000;
                g9 = 32'h00000000;
                g10 = 32'h00000000;
                g11 = 32'h00000000;
                g12 = 32'h00000000;
                g13 = 32'h00000000;
                g14 = 32'h00000000;
                g15 = 32'h00000000;
                h0 = 32'h00000000;
                h1 = 32'h00000000;
                h2 = 32'h00000000;
                h3 = 32'h00000000;
                h4 = 32'h00000000;
                h5 = 32'h00000000;
                h6 = 32'h00000000;
                h7 = 32'h00000000;
                h8 = 32'h00000000;
                h9 = 32'h00000000;
                h10 = 32'h00000000;
                h11 = 32'h00000000;
                h12 = 32'h00000000;
                h13 = 32'h00000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd37: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00000000;
                g3 = 32'h07F003C0;
                g4 = 32'h07F003C0;
                g5 = 32'h0FF80380;
                g6 = 32'h0C3C0700;
                g7 = 32'h380C0F00;
                g8 = 32'h380C0F00;
                g9 = 32'h380C0C00;
                g10 = 32'h380C3800;
                g11 = 32'h380C3800;
                g12 = 32'h380C3800;
                g13 = 32'h0C3C7000;
                g14 = 32'h0FF8F000;
                g15 = 32'h07F0C000;
                h0 = 32'h07F0C000;
                h1 = 32'h000387F0;
                h2 = 32'h00078FF8;
                h3 = 32'h00073C3C;
                h4 = 32'h00073C3C;
                h5 = 32'h000C380C;
                h6 = 32'h000C380C;
                h7 = 32'h0038380C;
                h8 = 32'h0038380C;
                h9 = 32'h0078380C;
                h10 = 32'h00703C3C;
                h11 = 32'h00C00FF8;
                h12 = 32'h00C00FF8;
                h13 = 32'h00000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd45: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00000000;
                g3 = 32'h00000000;
                g4 = 32'h00000000;
                g5 = 32'h00000000;
                g6 = 32'h00000000;
                g7 = 32'h00000000;
                g8 = 32'h00000000;
                g9 = 32'h00000000;
                g10 = 32'h00000000;
                g11 = 32'h00000000;
                g12 = 32'h3FFFFFFC;
                g13 = 32'h3FFFFFFC;
                g14 = 32'h3FFFFFFC;
                g15 = 32'h3FFFFFFC;
                h0 = 32'h3FFFFFFC;
                h1 = 32'h3FFFFFFC;
                h2 = 32'h3FFFFFFC;
                h3 = 32'h00000000;
                h4 = 32'h00000000;
                h5 = 32'h00000000;
                h6 = 32'h00000000;
                h7 = 32'h00000000;
                h8 = 32'h00000000;
                h9 = 32'h00000000;
                h10 = 32'h00000000;
                h11 = 32'h00000000;
                h12 = 32'h00000000;
                h13 = 32'h00000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd46: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00000000;
                g3 = 32'h00000000;
                g4 = 32'h00000000;
                g5 = 32'h007FFE00;
                g6 = 32'h007FFE00;
                g7 = 32'h007FFE00;
                g8 = 32'h007FFE00;
                g9 = 32'h007FFE00;
                g10 = 32'h007FFE00;
                g11 = 32'h007FFE00;
                g12 = 32'h3FFFFFFC;
                g13 = 32'h3FFFFFFC;
                g14 = 32'h3FFFFFFC;
                g15 = 32'h3FFFFFFC;
                h0 = 32'h3FFFFFFC;
                h1 = 32'h3FFFFFFC;
                h2 = 32'h3FFFFFFC;
                h3 = 32'h007FFE00;
                h4 = 32'h007FFE00;
                h5 = 32'h007FFE00;
                h6 = 32'h007FFE00;
                h7 = 32'h007FFE00;
                h8 = 32'h007FFE00;
                h9 = 32'h007FFE00;
                h10 = 32'h00000000;
                h11 = 32'h00000000;
                h12 = 32'h00000000;
                h13 = 32'h00000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd47: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00000C00;
                g3 = 32'h00000C00;
                g4 = 32'h00001C00;
                g5 = 32'h00001C00;
                g6 = 32'h00003C00;
                g7 = 32'h00003C00;
                g8 = 32'h00003C00;
                g9 = 32'h00003000;
                g10 = 32'h00007000;
                g11 = 32'h00006000;
                g12 = 32'h0000E000;
                g13 = 32'h0000E000;
                g14 = 32'h0000E000;
                g15 = 32'h0000C000;
                h0 = 32'h0003C000;
                h1 = 32'h00038000;
                h2 = 32'h00078000;
                h3 = 32'h00078000;
                h4 = 32'h00078000;
                h5 = 32'h00070000;
                h6 = 32'h000F0000;
                h7 = 32'h000C0000;
                h8 = 32'h001C0000;
                h9 = 32'h001C0000;
                h10 = 32'h001C0000;
                h11 = 32'h00180000;
                h12 = 32'h00780000;
                h13 = 32'h00700000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd48: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h0007F000;
                g3 = 32'h0007F000;
                g4 = 32'h000FFE00;
                g5 = 32'h003C1F00;
                g6 = 32'h003C1F00;
                g7 = 32'h00780F00;
                g8 = 32'h00780700;
                g9 = 32'h00700780;
                g10 = 32'h00700780;
                g11 = 32'h01F00780;
                g12 = 32'h01F00780;
                g13 = 32'h01F00780;
                g14 = 32'h01F00780;
                g15 = 32'h01F00780;
                h0 = 32'h01F00780;
                h1 = 32'h01F00780;
                h2 = 32'h01F00780;
                h3 = 32'h01F00780;
                h4 = 32'h01F00780;
                h5 = 32'h01F00780;
                h6 = 32'h00700780;
                h7 = 32'h00700700;
                h8 = 32'h00700700;
                h9 = 32'h00780F00;
                h10 = 32'h003C1E00;
                h11 = 32'h003C1E00;
                h12 = 32'h000FF800;
                h13 = 32'h0007F000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd49: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00000000;
                g3 = 32'h00000000;
                g4 = 32'h00000000;
                g5 = 32'h00000000;
                g6 = 32'h00006000;
                g7 = 32'h0001E000;
                g8 = 32'h0007E000;
                g9 = 32'h000EE000;
                g10 = 32'h0008E000;
                g11 = 32'h0000E000;
                g12 = 32'h0000E000;
                g13 = 32'h0000E000;
                g14 = 32'h0000E000;
                g15 = 32'h0000E000;
                h0 = 32'h0000E000;
                h1 = 32'h0000E000;
                h2 = 32'h0000E000;
                h3 = 32'h0000E000;
                h4 = 32'h0000E000;
                h5 = 32'h0000E000;
                h6 = 32'h0000E000;
                h7 = 32'h0000E000;
                h8 = 32'h0000E000;
                h9 = 32'h0000E000;
                h10 = 32'h00000000;
                h11 = 32'h00000000;
                h12 = 32'h00000000;
                h13 = 32'h00000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd50: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h0007F000;
                g3 = 32'h0007F000;
                g4 = 32'h003FFE00;
                g5 = 32'h00781F00;
                g6 = 32'h00781F00;
                g7 = 32'h00400F00;
                g8 = 32'h00000700;
                g9 = 32'h00000700;
                g10 = 32'h00000700;
                g11 = 32'h00000700;
                g12 = 32'h00000F00;
                g13 = 32'h00000F00;
                g14 = 32'h00000F00;
                g15 = 32'h00001E00;
                h0 = 32'h00007800;
                h1 = 32'h00007800;
                h2 = 32'h0003F000;
                h3 = 32'h0007E000;
                h4 = 32'h0007E000;
                h5 = 32'h000F0000;
                h6 = 32'h003C0000;
                h7 = 32'h00780000;
                h8 = 32'h00780000;
                h9 = 32'h00700000;
                h10 = 32'h00700000;
                h11 = 32'h00700000;
                h12 = 32'h01FFFF80;
                h13 = 32'h01FFFF80;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd51: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h001FF000;
                g3 = 32'h001FF000;
                g4 = 32'h003FF800;
                g5 = 32'h00E03C00;
                g6 = 32'h00E03C00;
                g7 = 32'h00000C00;
                g8 = 32'h00000E00;
                g9 = 32'h00000E00;
                g10 = 32'h00000E00;
                g11 = 32'h00000C00;
                g12 = 32'h00003C00;
                g13 = 32'h00003C00;
                g14 = 32'h00007800;
                g15 = 32'h001FF000;
                h0 = 32'h001FF800;
                h1 = 32'h001FF800;
                h2 = 32'h00003C00;
                h3 = 32'h00000E00;
                h4 = 32'h00000E00;
                h5 = 32'h00000600;
                h6 = 32'h00000600;
                h7 = 32'h00000600;
                h8 = 32'h00000600;
                h9 = 32'h00C00E00;
                h10 = 32'h00E03C00;
                h11 = 32'h00E03C00;
                h12 = 32'h00FFF800;
                h13 = 32'h001FF000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd52: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00003C00;
                g3 = 32'h00003C00;
                g4 = 32'h00007C00;
                g5 = 32'h00007C00;
                g6 = 32'h00007C00;
                g7 = 32'h0001FC00;
                g8 = 32'h0001FC00;
                g9 = 32'h0003BC00;
                g10 = 32'h0003BC00;
                g11 = 32'h000FBC00;
                g12 = 32'h000E3C00;
                g13 = 32'h000E3C00;
                g14 = 32'h001C3C00;
                g15 = 32'h003C3C00;
                h0 = 32'h00F03C00;
                h1 = 32'h00F03C00;
                h2 = 32'h00E03C00;
                h3 = 32'h01C03C00;
                h4 = 32'h01C03C00;
                h5 = 32'h07FFFFC0;
                h6 = 32'h07FFFFC0;
                h7 = 32'h00003C00;
                h8 = 32'h00003C00;
                h9 = 32'h00003C00;
                h10 = 32'h00003C00;
                h11 = 32'h00003C00;
                h12 = 32'h00003C00;
                h13 = 32'h00003C00;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd53: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h003FFE00;
                g3 = 32'h003FFE00;
                g4 = 32'h003FFE00;
                g5 = 32'h00380000;
                g6 = 32'h00380000;
                g7 = 32'h00380000;
                g8 = 32'h00380000;
                g9 = 32'h00380000;
                g10 = 32'h00380000;
                g11 = 32'h00380000;
                g12 = 32'h00380000;
                g13 = 32'h00380000;
                g14 = 32'h003FF000;
                g15 = 32'h00FFFC00;
                h0 = 32'h00003E00;
                h1 = 32'h00003E00;
                h2 = 32'h00000E00;
                h3 = 32'h00000600;
                h4 = 32'h00000600;
                h5 = 32'h00000600;
                h6 = 32'h00000600;
                h7 = 32'h00000600;
                h8 = 32'h00000600;
                h9 = 32'h00000E00;
                h10 = 32'h00E03C00;
                h11 = 32'h00E03C00;
                h12 = 32'h00FFF800;
                h13 = 32'h00FFC000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd54: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h0000FE00;
                g3 = 32'h0000FE00;
                g4 = 32'h0007FF00;
                g5 = 32'h000F8100;
                g6 = 32'h000F8100;
                g7 = 32'h003C0000;
                g8 = 32'h003C0000;
                g9 = 32'h00780000;
                g10 = 32'h00780000;
                g11 = 32'h00780000;
                g12 = 32'h00700000;
                g13 = 32'h00700000;
                g14 = 32'h0073F800;
                g15 = 32'h01F7FF00;
                h0 = 32'h01FC0F00;
                h1 = 32'h01FC0F00;
                h2 = 32'h01F80780;
                h3 = 32'h01F00780;
                h4 = 32'h01F00780;
                h5 = 32'h00700780;
                h6 = 32'h00700780;
                h7 = 32'h00780780;
                h8 = 32'h00780780;
                h9 = 32'h00780780;
                h10 = 32'h003C0F00;
                h11 = 32'h003C0F00;
                h12 = 32'h000FFE00;
                h13 = 32'h0007F800;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd55: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h01FFFF80;
                g3 = 32'h01FFFF80;
                g4 = 32'h01FFFF80;
                g5 = 32'h00000700;
                g6 = 32'h00000700;
                g7 = 32'h00000F00;
                g8 = 32'h00000E00;
                g9 = 32'h00001E00;
                g10 = 32'h00001E00;
                g11 = 32'h00001800;
                g12 = 32'h00007800;
                g13 = 32'h00007800;
                g14 = 32'h00007000;
                g15 = 32'h0000F000;
                h0 = 32'h0000E000;
                h1 = 32'h0000E000;
                h2 = 32'h0003E000;
                h3 = 32'h0003E000;
                h4 = 32'h0003E000;
                h5 = 32'h00038000;
                h6 = 32'h00078000;
                h7 = 32'h00078000;
                h8 = 32'h00078000;
                h9 = 32'h00070000;
                h10 = 32'h000F0000;
                h11 = 32'h000F0000;
                h12 = 32'h000F0000;
                h13 = 32'h000F0000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd56: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h0007F000;
                g3 = 32'h0007F000;
                g4 = 32'h000FFE00;
                g5 = 32'h003C1F00;
                g6 = 32'h003C1F00;
                g7 = 32'h00780F00;
                g8 = 32'h00780700;
                g9 = 32'h00780700;
                g10 = 32'h00780700;
                g11 = 32'h00780F00;
                g12 = 32'h003C1E00;
                g13 = 32'h003C1E00;
                g14 = 32'h000FF800;
                g15 = 32'h000FF800;
                h0 = 32'h003C0E00;
                h1 = 32'h003C0E00;
                h2 = 32'h00780700;
                h3 = 32'h00700780;
                h4 = 32'h00700780;
                h5 = 32'h01F00780;
                h6 = 32'h01F00780;
                h7 = 32'h01F00780;
                h8 = 32'h01F00780;
                h9 = 32'h00780780;
                h10 = 32'h007C0F00;
                h11 = 32'h007C0F00;
                h12 = 32'h003FFE00;
                h13 = 32'h0007F800;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd57: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h0007F000;
                g3 = 32'h0007F000;
                g4 = 32'h003FFE00;
                g5 = 32'h007C1E00;
                g6 = 32'h007C1E00;
                g7 = 32'h00780F00;
                g8 = 32'h01F00700;
                g9 = 32'h01F00780;
                g10 = 32'h01F00780;
                g11 = 32'h01F00780;
                g12 = 32'h01F00780;
                g13 = 32'h01F00780;
                g14 = 32'h00700780;
                g15 = 32'h007C1F80;
                h0 = 32'h003FFF80;
                h1 = 32'h003FFF80;
                h2 = 32'h000FF780;
                h3 = 32'h00000780;
                h4 = 32'h00000780;
                h5 = 32'h00000700;
                h6 = 32'h00000700;
                h7 = 32'h00000F00;
                h8 = 32'h00000F00;
                h9 = 32'h00001E00;
                h10 = 32'h00707800;
                h11 = 32'h00707800;
                h12 = 32'h007FF000;
                h13 = 32'h003FE000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd58: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h0003C000;
                g3 = 32'h0003C000;
                g4 = 32'h000FF000;
                g5 = 32'h000FF000;
                g6 = 32'h0003C000;
                g7 = 32'h0003C000;
                g8 = 32'h00000000;
                g9 = 32'h00000000;
                g10 = 32'h00000000;
                g11 = 32'h00000000;
                g12 = 32'h00000000;
                g13 = 32'h00000000;
                g14 = 32'h00000000;
                g15 = 32'h00000000;
                h0 = 32'h00000000;
                h1 = 32'h00000000;
                h2 = 32'h00000000;
                h3 = 32'h00000000;
                h4 = 32'h00000000;
                h5 = 32'h00000000;
                h6 = 32'h00000000;
                h7 = 32'h00000000;
                h8 = 32'h0003C000;
                h9 = 32'h0003C000;
                h10 = 32'h000FF000;
                h11 = 32'h000FF000;
                h12 = 32'h0003C000;
                h13 = 32'h0003C000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd65: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h0001E000;
                g3 = 32'h0001E000;
                g4 = 32'h0007E000;
                g5 = 32'h0007F000;
                g6 = 32'h0007F000;
                g7 = 32'h000FF000;
                g8 = 32'h000F7000;
                g9 = 32'h000E7C00;
                g10 = 32'h000E7C00;
                g11 = 32'h003E7C00;
                g12 = 32'h00381C00;
                g13 = 32'h00381C00;
                g14 = 32'h00381E00;
                g15 = 32'h00780E00;
                h0 = 32'h00700E00;
                h1 = 32'h00700E00;
                h2 = 32'h00F00F00;
                h3 = 32'h00FFFF00;
                h4 = 32'h00FFFF00;
                h5 = 32'h00FFFFC0;
                h6 = 32'h03C003C0;
                h7 = 32'h03C001C0;
                h8 = 32'h03C001C0;
                h9 = 32'h038001E0;
                h10 = 32'h078001E0;
                h11 = 32'h078001E0;
                h12 = 32'h078000E0;
                h13 = 32'h1F0000F0;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd66: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h01FFF000;
                g3 = 32'h01FFF000;
                g4 = 32'h01FFFE00;
                g5 = 32'h01F01E00;
                g6 = 32'h01F01E00;
                g7 = 32'h01F00F00;
                g8 = 32'h01F00F00;
                g9 = 32'h01F00F00;
                g10 = 32'h01F00F00;
                g11 = 32'h01F00F00;
                g12 = 32'h01F00E00;
                g13 = 32'h01F00E00;
                g14 = 32'h01F07E00;
                g15 = 32'h01FFF000;
                h0 = 32'h01FFFE00;
                h1 = 32'h01FFFE00;
                h2 = 32'h01F01F00;
                h3 = 32'h01F00780;
                h4 = 32'h01F00780;
                h5 = 32'h01F00780;
                h6 = 32'h01F00780;
                h7 = 32'h01F00780;
                h8 = 32'h01F00780;
                h9 = 32'h01F00780;
                h10 = 32'h01F01F00;
                h11 = 32'h01F01F00;
                h12 = 32'h01FFFE00;
                h13 = 32'h01FFF000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd68: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h0FFFC000;
                g3 = 32'h0FFFC000;
                g4 = 32'h0FFFF800;
                g5 = 32'h0F807E00;
                g6 = 32'h0F807E00;
                g7 = 32'h0F800F00;
                g8 = 32'h0F800780;
                g9 = 32'h0F8001E0;
                g10 = 32'h0F8001E0;
                g11 = 32'h0F8001E0;
                g12 = 32'h0F8000E0;
                g13 = 32'h0F8000E0;
                g14 = 32'h0F8000E0;
                g15 = 32'h0F8000E0;
                h0 = 32'h0F8000E0;
                h1 = 32'h0F8000E0;
                h2 = 32'h0F8000E0;
                h3 = 32'h0F8000E0;
                h4 = 32'h0F8000E0;
                h5 = 32'h0F8001E0;
                h6 = 32'h0F8001E0;
                h7 = 32'h0F800780;
                h8 = 32'h0F800780;
                h9 = 32'h0F800F00;
                h10 = 32'h0F807E00;
                h11 = 32'h0F807E00;
                h12 = 32'h0FFFF800;
                h13 = 32'h0FFFC000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd69: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00FFFE00;
                g3 = 32'h00FFFE00;
                g4 = 32'h00FFFE00;
                g5 = 32'h00F80000;
                g6 = 32'h00F80000;
                g7 = 32'h00F80000;
                g8 = 32'h00F80000;
                g9 = 32'h00F80000;
                g10 = 32'h00F80000;
                g11 = 32'h00F80000;
                g12 = 32'h00F80000;
                g13 = 32'h00F80000;
                g14 = 32'h00F80000;
                g15 = 32'h00FFFC00;
                h0 = 32'h00FFFC00;
                h1 = 32'h00FFFC00;
                h2 = 32'h00F80000;
                h3 = 32'h00F80000;
                h4 = 32'h00F80000;
                h5 = 32'h00F80000;
                h6 = 32'h00F80000;
                h7 = 32'h00F80000;
                h8 = 32'h00F80000;
                h9 = 32'h00F80000;
                h10 = 32'h00F80000;
                h11 = 32'h00F80000;
                h12 = 32'h00FFFE00;
                h13 = 32'h00FFFE00;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd70: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00FFFE00;
                g3 = 32'h00FFFE00;
                g4 = 32'h00FFFE00;
                g5 = 32'h00F80000;
                g6 = 32'h00F80000;
                g7 = 32'h00F80000;
                g8 = 32'h00F80000;
                g9 = 32'h00F80000;
                g10 = 32'h00F80000;
                g11 = 32'h00F80000;
                g12 = 32'h00F80000;
                g13 = 32'h00F80000;
                g14 = 32'h00F80000;
                g15 = 32'h00FFFC00;
                h0 = 32'h00FFFC00;
                h1 = 32'h00FFFC00;
                h2 = 32'h00F80000;
                h3 = 32'h00F80000;
                h4 = 32'h00F80000;
                h5 = 32'h00F80000;
                h6 = 32'h00F80000;
                h7 = 32'h00F80000;
                h8 = 32'h00F80000;
                h9 = 32'h00F80000;
                h10 = 32'h00F80000;
                h11 = 32'h00F80000;
                h12 = 32'h00F80000;
                h13 = 32'h00F80000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd75: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00000000;
                g3 = 32'h00000000;
                g4 = 32'h00000000;
                g5 = 32'h00000000;
                g6 = 32'h00701E00;
                g7 = 32'h00701C00;
                g8 = 32'h00703800;
                g9 = 32'h00707000;
                g10 = 32'h0070E000;
                g11 = 32'h0071C000;
                g12 = 32'h00738000;
                g13 = 32'h00738000;
                g14 = 32'h00770000;
                g15 = 32'h007E0000;
                h0 = 32'h007E0000;
                h1 = 32'h00770000;
                h2 = 32'h00738000;
                h3 = 32'h0071C000;
                h4 = 32'h0070E000;
                h5 = 32'h0070F000;
                h6 = 32'h00707800;
                h7 = 32'h00703800;
                h8 = 32'h00701C00;
                h9 = 32'h00700E00;
                h10 = 32'h00000000;
                h11 = 32'h00000000;
                h12 = 32'h00000000;
                h13 = 32'h00000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd77: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00000000;
                g3 = 32'h3F00007C;
                g4 = 32'h3F00007C;
                g5 = 32'h3F80007C;
                g6 = 32'h3F8000FC;
                g7 = 32'h3FC000FC;
                g8 = 32'h3FC000FC;
                g9 = 32'h3CC000FC;
                g10 = 32'h3CC003BC;
                g11 = 32'h3CF003BC;
                g12 = 32'h3CF003BC;
                g13 = 32'h3C7007BC;
                g14 = 32'h3C78073C;
                g15 = 32'h3C380F3C;
                h0 = 32'h3C380F3C;
                h1 = 32'h3C3C0C3C;
                h2 = 32'h3C3C0C3C;
                h3 = 32'h3C0C3C3C;
                h4 = 32'h3C0C3C3C;
                h5 = 32'h3C0F383C;
                h6 = 32'h3C07783C;
                h7 = 32'h3C07F03C;
                h8 = 32'h3C07F03C;
                h9 = 32'h3C03F03C;
                h10 = 32'h3C03C03C;
                h11 = 32'h3C03C03C;
                h12 = 32'h3C03C03C;
                h13 = 32'h00000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd78: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h0FC000E0;
                g3 = 32'h0FC000E0;
                g4 = 32'h0FE000E0;
                g5 = 32'h0FE000E0;
                g6 = 32'h0FE000E0;
                g7 = 32'h0FF800E0;
                g8 = 32'h0FBC00E0;
                g9 = 32'h0FBC00E0;
                g10 = 32'h0FBC00E0;
                g11 = 32'h0F9F00E0;
                g12 = 32'h0F8700E0;
                g13 = 32'h0F8700E0;
                g14 = 32'h0F8780E0;
                g15 = 32'h0F83C0E0;
                h0 = 32'h0F80C0E0;
                h1 = 32'h0F80C0E0;
                h2 = 32'h0F80F0E0;
                h3 = 32'h0F8070E0;
                h4 = 32'h0F8070E0;
                h5 = 32'h0F8078E0;
                h6 = 32'h0F803EE0;
                h7 = 32'h0F800EE0;
                h8 = 32'h0F800EE0;
                h9 = 32'h0F800FE0;
                h10 = 32'h0F8007E0;
                h11 = 32'h0F8007E0;
                h12 = 32'h0F8001E0;
                h13 = 32'h0F8001E0;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd79: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h000FFC00;
                g3 = 32'h000FFC00;
                g4 = 32'h007FFF00;
                g5 = 32'h00F80FC0;
                g6 = 32'h00F80FC0;
                g7 = 32'h03F001E0;
                g8 = 32'h03C000F8;
                g9 = 32'h078000F8;
                g10 = 32'h078000F8;
                g11 = 32'h07800038;
                g12 = 32'h1F000038;
                g13 = 32'h1F000038;
                g14 = 32'h1F000038;
                g15 = 32'h1F000038;
                h0 = 32'h1F000038;
                h1 = 32'h1F000038;
                h2 = 32'h1F000038;
                h3 = 32'h1F000038;
                h4 = 32'h1F000038;
                h5 = 32'h07000038;
                h6 = 32'h078000F8;
                h7 = 32'h07C000F8;
                h8 = 32'h07C000F8;
                h9 = 32'h03C001E0;
                h10 = 32'h00F80FC0;
                h11 = 32'h00F80FC0;
                h12 = 32'h007FFF00;
                h13 = 32'h000FFC00;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd80: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h01FFF000;
                g3 = 32'h01FFF000;
                g4 = 32'h01FFFE00;
                g5 = 32'h01F01F00;
                g6 = 32'h01F01F00;
                g7 = 32'h01F00780;
                g8 = 32'h01F00780;
                g9 = 32'h01F00780;
                g10 = 32'h01F00780;
                g11 = 32'h01F00780;
                g12 = 32'h01F00780;
                g13 = 32'h01F00780;
                g14 = 32'h01F00F00;
                g15 = 32'h01F01F00;
                h0 = 32'h01FFFE00;
                h1 = 32'h01FFFE00;
                h2 = 32'h01FFF000;
                h3 = 32'h01F00000;
                h4 = 32'h01F00000;
                h5 = 32'h01F00000;
                h6 = 32'h01F00000;
                h7 = 32'h01F00000;
                h8 = 32'h01F00000;
                h9 = 32'h01F00000;
                h10 = 32'h01F00000;
                h11 = 32'h01F00000;
                h12 = 32'h01F00000;
                h13 = 32'h01F00000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd83: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h0007FE00;
                g3 = 32'h0007FE00;
                g4 = 32'h003FFF00;
                g5 = 32'h007C0700;
                g6 = 32'h007C0700;
                g7 = 32'h00780000;
                g8 = 32'h00700000;
                g9 = 32'h00700000;
                g10 = 32'h00700000;
                g11 = 32'h00780000;
                g12 = 32'h007C0000;
                g13 = 32'h007C0000;
                g14 = 32'h003F8000;
                g15 = 32'h000FF000;
                h0 = 32'h0003F800;
                h1 = 32'h0003F800;
                h2 = 32'h00007E00;
                h3 = 32'h00000F00;
                h4 = 32'h00000F00;
                h5 = 32'h00000780;
                h6 = 32'h00000780;
                h7 = 32'h00000780;
                h8 = 32'h00000780;
                h9 = 32'h01C00700;
                h10 = 32'h00701F00;
                h11 = 32'h00701F00;
                h12 = 32'h007FFE00;
                h13 = 32'h000FF000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd84: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h07FFFFC0;
                g3 = 32'h07FFFFC0;
                g4 = 32'h07FFFFC0;
                g5 = 32'h0003C000;
                g6 = 32'h0003C000;
                g7 = 32'h0003C000;
                g8 = 32'h0003C000;
                g9 = 32'h0003C000;
                g10 = 32'h0003C000;
                g11 = 32'h0003C000;
                g12 = 32'h0003C000;
                g13 = 32'h0003C000;
                g14 = 32'h0003C000;
                g15 = 32'h0003C000;
                h0 = 32'h0003C000;
                h1 = 32'h0003C000;
                h2 = 32'h0003C000;
                h3 = 32'h0003C000;
                h4 = 32'h0003C000;
                h5 = 32'h0003C000;
                h6 = 32'h0003C000;
                h7 = 32'h0003C000;
                h8 = 32'h0003C000;
                h9 = 32'h0003C000;
                h10 = 32'h0003C000;
                h11 = 32'h0003C000;
                h12 = 32'h0003C000;
                h13 = 32'h0003C000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd85: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h07C003C0;
                g3 = 32'h07C003C0;
                g4 = 32'h07C003C0;
                g5 = 32'h07C003C0;
                g6 = 32'h07C003C0;
                g7 = 32'h07C003C0;
                g8 = 32'h07C003C0;
                g9 = 32'h07C003C0;
                g10 = 32'h07C003C0;
                g11 = 32'h07C003C0;
                g12 = 32'h07C003C0;
                g13 = 32'h07C003C0;
                g14 = 32'h07C003C0;
                g15 = 32'h07C003C0;
                h0 = 32'h07C003C0;
                h1 = 32'h07C003C0;
                h2 = 32'h07C003C0;
                h3 = 32'h07C003C0;
                h4 = 32'h07C003C0;
                h5 = 32'h07C003C0;
                h6 = 32'h07C003C0;
                h7 = 32'h01E003C0;
                h8 = 32'h01E003C0;
                h9 = 32'h01E00780;
                h10 = 32'h00F01F80;
                h11 = 32'h00F01F80;
                h12 = 32'h003FFF00;
                h13 = 32'h001FF800;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd87: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00000000;
                g3 = 32'h00000000;
                g4 = 32'h00000000;
                g5 = 32'h3C01E01C;
                g6 = 32'h3C01E01C;
                g7 = 32'h0E01E01C;
                g8 = 32'h0E01E018;
                g9 = 32'h0E03F038;
                g10 = 32'h0603F038;
                g11 = 32'h07033038;
                g12 = 32'h07073830;
                g13 = 32'h07063870;
                g14 = 32'h03061870;
                g15 = 32'h03861870;
                h0 = 32'h038E1C60;
                h1 = 32'h018C1CE0;
                h2 = 32'h01CC0CE0;
                h3 = 32'h01DC0CC0;
                h4 = 32'h01DC0CC0;
                h5 = 32'h01DC0EC0;
                h6 = 32'h00F80FC0;
                h7 = 32'h00F807C0;
                h8 = 32'h00F80780;
                h9 = 32'h00700780;
                h10 = 32'h00000000;
                h11 = 32'h00000000;
                h12 = 32'h00000000;
                h13 = 32'h00000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd88: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h07C003C0;
                g3 = 32'h07C003C0;
                g4 = 32'h01E00780;
                g5 = 32'h01E00780;
                g6 = 32'h01E00780;
                g7 = 32'h00F01F00;
                g8 = 32'h003C1F00;
                g9 = 32'h003C3C00;
                g10 = 32'h003C3C00;
                g11 = 32'h001E7800;
                g12 = 32'h001E7800;
                g13 = 32'h001E7800;
                g14 = 32'h000FE000;
                g15 = 32'h0003C000;
                h0 = 32'h000FE000;
                h1 = 32'h000FE000;
                h2 = 32'h000FE000;
                h3 = 32'h001E7800;
                h4 = 32'h001E7800;
                h5 = 32'h001C7800;
                h6 = 32'h003C3C00;
                h7 = 32'h00F01F00;
                h8 = 32'h00F01F00;
                h9 = 32'h00F01F00;
                h10 = 32'h01E00780;
                h11 = 32'h01E00780;
                h12 = 32'h07C00780;
                h13 = 32'h07C003C0;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd107: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00F00000;
                g3 = 32'h00F00000;
                g4 = 32'h00F00000;
                g5 = 32'h00F00000;
                g6 = 32'h00F00000;
                g7 = 32'h00F00000;
                g8 = 32'h00F00000;
                g9 = 32'h00F00000;
                g10 = 32'h00F00000;
                g11 = 32'h00F00000;
                g12 = 32'h00F01E00;
                g13 = 32'h00F03C00;
                g14 = 32'h00F0F000;
                g15 = 32'h00F0F000;
                h0 = 32'h00F1E000;
                h1 = 32'h00F3C000;
                h2 = 32'h00F3C000;
                h3 = 32'h00F3C000;
                h4 = 32'h00FF0000;
                h5 = 32'h00FF0000;
                h6 = 32'h00F3C000;
                h7 = 32'h00F3C000;
                h8 = 32'h00F1E000;
                h9 = 32'h00F0F000;
                h10 = 32'h00F03C00;
                h11 = 32'h00F03C00;
                h12 = 32'h00F03E00;
                h13 = 32'h00F01F00;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd128: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00000000;
                g3 = 32'h02000000;
                g4 = 32'h0701FFC0;
                g5 = 32'h0381FFC0;
                g6 = 32'h038100C0;
                g7 = 32'h01C100C0;
                g8 = 32'h00E100C0;
                g9 = 32'h000100C0;
                g10 = 32'h000300C0;
                g11 = 32'h000700FC;
                g12 = 32'h3F8F007C;
                g13 = 32'h3F9E0000;
                g14 = 32'h03880000;
                g15 = 32'h03800000;
                h0 = 32'h038FFFF0;
                h1 = 32'h038300E0;
                h2 = 32'h038300E0;
                h3 = 32'h038101C0;
                h4 = 32'h03818180;
                h5 = 32'h0380C380;
                h6 = 32'h0380EF00;
                h7 = 32'h03B87E00;
                h8 = 32'h03F87C00;
                h9 = 32'h03E0FE00;
                h10 = 32'h0383C7C0;
                h11 = 32'h031F83F8;
                h12 = 32'h003E007C;
                h13 = 32'h00000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd129: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00000000;
                g3 = 32'h07FFFFF0;
                g4 = 32'h07FFFFF0;
                g5 = 32'h060C1830;
                g6 = 32'h060C1830;
                g7 = 32'h07FFFFF0;
                g8 = 32'h07FFFFF0;
                g9 = 32'h06008030;
                g10 = 32'h00008000;
                g11 = 32'h1FFFFFFC;
                g12 = 32'h1FFFFFFC;
                g13 = 32'h00008000;
                g14 = 32'h00008000;
                g15 = 32'h01FFFFE0;
                h0 = 32'h01FFFFE0;
                h1 = 32'h01FFFFE0;
                h2 = 32'h01FFFFE0;
                h3 = 32'h018000E0;
                h4 = 32'h01FFFFE0;
                h5 = 32'h01FFFFE0;
                h6 = 32'h018000E0;
                h7 = 32'h01FFFFE0;
                h8 = 32'h01FFFFE0;
                h9 = 32'h018000E0;
                h10 = 32'h018000E0;
                h11 = 32'h3FFFFFFC;
                h12 = 32'h00000000;
                h13 = 32'h00000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd130: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h04000C00;
                g3 = 32'h0E000C00;
                g4 = 32'h07000C00;
                g5 = 32'h071FFFFC;
                g6 = 32'h039FFFFC;
                g7 = 32'h01800C00;
                g8 = 32'h01000C00;
                g9 = 32'h00000C00;
                g10 = 32'h000FFFFC;
                g11 = 32'h000FFFFC;
                g12 = 32'h3F0E0C1C;
                g13 = 32'h3F0E0C1C;
                g14 = 32'h030E0C1C;
                g15 = 32'h030E0C1C;
                h0 = 32'h030FFFFC;
                h1 = 32'h030FFFFC;
                h2 = 32'h030E1C1C;
                h3 = 32'h03007F00;
                h4 = 32'h0300EFC0;
                h5 = 32'h0301CDF0;
                h6 = 32'h03078C7C;
                h7 = 32'h031E0C1C;
                h8 = 32'h033C0C04;
                h9 = 32'h07980C00;
                h10 = 32'h0FC00C00;
                h11 = 32'h1CF00000;
                h12 = 32'h187FFFFC;
                h13 = 32'h00000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd131: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h0000C000;
                g3 = 32'h0000C000;
                g4 = 32'h0000E000;
                g5 = 32'h00006000;
                g6 = 32'h07FFFFF8;
                g7 = 32'h07FFFFF8;
                g8 = 32'h07000000;
                g9 = 32'h07060380;
                g10 = 32'h07060380;
                g11 = 32'h07FFFFF8;
                g12 = 32'h07FFFFF8;
                g13 = 32'h07060380;
                g14 = 32'h07060380;
                g15 = 32'h07060380;
                h0 = 32'h0707FF80;
                h1 = 32'h07060380;
                h2 = 32'h07000000;
                h3 = 32'h077FFFE0;
                h4 = 32'h067FFFE0;
                h5 = 32'h060C01C0;
                h6 = 32'h06060380;
                h7 = 32'h06030F00;
                h8 = 32'h0E019E00;
                h9 = 32'h0C00F800;
                h10 = 32'h0C00F800;
                h11 = 32'h1C07FE00;
                h12 = 32'h183F0FE0;
                h13 = 32'h39FC01F8;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd132: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00018000;
                g3 = 32'h00018000;
                g4 = 32'h00018000;
                g5 = 32'h00018000;
                g6 = 32'h00018000;
                g7 = 32'h00018000;
                g8 = 32'h1FFFFFF0;
                g9 = 32'h1FFFFFF0;
                g10 = 32'h1C018030;
                g11 = 32'h1C018030;
                g12 = 32'h1C018030;
                g13 = 32'h1C018030;
                g14 = 32'h1C018030;
                g15 = 32'h1C018030;
                h0 = 32'h1C018030;
                h1 = 32'h1C018030;
                h2 = 32'h1FFFFFF0;
                h3 = 32'h1FFFFFF0;
                h4 = 32'h1C018030;
                h5 = 32'h1C018030;
                h6 = 32'h00018000;
                h7 = 32'h00018000;
                h8 = 32'h00018000;
                h9 = 32'h00018000;
                h10 = 32'h00018000;
                h11 = 32'h00018000;
                h12 = 32'h00018000;
                h13 = 32'h00018000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd133: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h01801800;
                g3 = 32'h01801C00;
                g4 = 32'h03800C00;
                g5 = 32'h030FFFF8;
                g6 = 32'h070FFFF8;
                g7 = 32'h060C0018;
                g8 = 32'h0C6C0018;
                g9 = 32'h0C6D0018;
                g10 = 32'h18E10000;
                g11 = 32'h18C37FF8;
                g12 = 32'h3FC37FF8;
                g13 = 32'h1F830300;
                g14 = 32'h03870700;
                g15 = 32'h03070600;
                h0 = 32'h060F7FF8;
                h1 = 32'h0C1F7038;
                h2 = 32'h1FDF7038;
                h3 = 32'h1FD77038;
                h4 = 32'h1C077038;
                h5 = 32'h00077FF8;
                h6 = 32'h00077FF8;
                h7 = 32'h00077038;
                h8 = 32'h00677038;
                h9 = 32'h0FE77038;
                h10 = 32'h3F077038;
                h11 = 32'h18077FF8;
                h12 = 32'h00077FF8;
                h13 = 32'h00077038;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd134: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00400E00;
                g3 = 32'h00C00E00;
                g4 = 32'h00E00C00;
                g5 = 32'h00700C00;
                g6 = 32'h00301C00;
                g7 = 32'h00001800;
                g8 = 32'h1FFF9FFC;
                g9 = 32'h1FFFBFFC;
                g10 = 32'h03803818;
                g11 = 32'h03807838;
                g12 = 32'h0300F838;
                g13 = 32'h0300F838;
                g14 = 32'h03FFD830;
                g15 = 32'h03FE9830;
                h0 = 32'h03061C30;
                h1 = 32'h03060C70;
                h2 = 32'h03060C60;
                h3 = 32'h03060EE0;
                h4 = 32'h030607C0;
                h5 = 32'h030607C0;
                h6 = 32'h070E0380;
                h7 = 32'h060E0780;
                h8 = 32'h060E0FC0;
                h9 = 32'h060E1EE0;
                h10 = 32'h0C0E3878;
                h11 = 32'h0C0CF03C;
                h12 = 32'h1CFDE01C;
                h13 = 32'h38F88004;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd135: begin
                g0 = 32'h00000000;
                g1 = 32'h00018000;
                g2 = 32'h00018000;
                g3 = 32'h00018000;
                g4 = 32'h00018000;
                g5 = 32'h00038000;
                g6 = 32'h00038000;
                g7 = 32'h00038000;
                g8 = 32'h00038000;
                g9 = 32'h3FFFFFFC;
                g10 = 32'h3FFFFFFC;
                g11 = 32'h00038000;
                g12 = 32'h00038000;
                g13 = 32'h0003C000;
                g14 = 32'h0003C000;
                g15 = 32'h0003C000;
                h0 = 32'h0007E000;
                h1 = 32'h00066000;
                h2 = 32'h000E7000;
                h3 = 32'h000E3000;
                h4 = 32'h001C3800;
                h5 = 32'h00381C00;
                h6 = 32'h00380E00;
                h7 = 32'h00700F00;
                h8 = 32'h01E00780;
                h9 = 32'h03C001E0;
                h10 = 32'h078000F8;
                h11 = 32'h1E00007C;
                h12 = 32'h3C000018;
                h13 = 32'h10000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd136: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00000000;
                g3 = 32'h0001C000;
                g4 = 32'h0001C000;
                g5 = 32'h0001C000;
                g6 = 32'h0001C000;
                g7 = 32'h0001C000;
                g8 = 32'h0001C000;
                g9 = 32'h0081C300;
                g10 = 32'h01C1C700;
                g11 = 32'h01C1C380;
                g12 = 32'h0381C1C0;
                g13 = 32'h0381C1C0;
                g14 = 32'h0701C0E0;
                g15 = 32'h0701C0E0;
                h0 = 32'h0E01C070;
                h1 = 32'h0E01C070;
                h2 = 32'h1C01C038;
                h3 = 32'h1C01C038;
                h4 = 32'h3801C01C;
                h5 = 32'h3801C01C;
                h6 = 32'h1001C008;
                h7 = 32'h0001C000;
                h8 = 32'h0001C000;
                h9 = 32'h0001C000;
                h10 = 32'h0001C000;
                h11 = 32'h007F8000;
                h12 = 32'h007F0000;
                h13 = 32'h00000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd137: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h3FFFFFFC;
                g3 = 32'h3FFFFFFC;
                g4 = 32'h00000000;
                g5 = 32'h00000000;
                g6 = 32'h00000000;
                g7 = 32'h1C7FFE38;
                g8 = 32'h1C7FFE38;
                g9 = 32'h1C618638;
                g10 = 32'h1C618638;
                g11 = 32'h1C618638;
                g12 = 32'h1C618638;
                g13 = 32'h1C7FFE38;
                g14 = 32'h1C7FFE38;
                g15 = 32'h1C618638;
                h0 = 32'h1C618638;
                h1 = 32'h1C618638;
                h2 = 32'h1C618638;
                h3 = 32'h1C7FFE38;
                h4 = 32'h1C7FFE38;
                h5 = 32'h1C600638;
                h6 = 32'h1C600638;
                h7 = 32'h1C000038;
                h8 = 32'h1C000038;
                h9 = 32'h1FFFFFF8;
                h10 = 32'h1FFFFFF8;
                h11 = 32'h00000038;
                h12 = 32'h00000038;
                h13 = 32'h00000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd138: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h3FFFFFFC;
                g3 = 32'h3FFFFFFC;
                g4 = 32'h00038000;
                g5 = 32'h00030000;
                g6 = 32'h00070000;
                g7 = 32'h00060000;
                g8 = 32'h1FFFFFF8;
                g9 = 32'h1FFFFFF8;
                g10 = 32'h1C381C38;
                g11 = 32'h1C381C38;
                g12 = 32'h1C381C38;
                g13 = 32'h1C381C38;
                g14 = 32'h1C3FFC38;
                g15 = 32'h1C3FFC38;
                h0 = 32'h1C381C38;
                h1 = 32'h1C381C38;
                h2 = 32'h1C381C38;
                h3 = 32'h1C3FFC38;
                h4 = 32'h1C3FFC38;
                h5 = 32'h1C381C38;
                h6 = 32'h1C381C38;
                h7 = 32'h1C381C38;
                h8 = 32'h1C381C38;
                h9 = 32'h1FFFFFF8;
                h10 = 32'h1FFFFFF8;
                h11 = 32'h1C000038;
                h12 = 32'h1C000038;
                h13 = 32'h00000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd139: begin
                g0 = 32'h00000000;
                g1 = 32'h00001C00;
                g2 = 32'h00001C00;
                g3 = 32'h18081810;
                g4 = 32'h1C1C1838;
                g5 = 32'h0F0E1870;
                g6 = 32'h078718E0;
                g7 = 32'h03023880;
                g8 = 32'h00003800;
                g9 = 32'h00007E00;
                g10 = 32'h3000EF00;
                g11 = 32'h3801C3C0;
                g12 = 32'h1E0781E0;
                g13 = 32'h0F1F0078;
                g14 = 32'h023C183C;
                g15 = 32'h00101808;
                h0 = 32'h00001800;
                h1 = 32'h00081810;
                h2 = 32'h021C1838;
                h3 = 32'h070E38F0;
                h4 = 32'h060739C0;
                h5 = 32'h06023C80;
                h6 = 32'h0E007E00;
                h7 = 32'h0E006600;
                h8 = 32'h0C00E700;
                h9 = 32'h1C01C380;
                h10 = 32'h1C0781C0;
                h11 = 32'h181E00F0;
                h12 = 32'h387C003C;
                h13 = 32'h18300018;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd140: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00010000;
                g3 = 32'h00038000;
                g4 = 32'h0001C000;
                g5 = 32'h0001C000;
                g6 = 32'h3FFFFFFC;
                g7 = 32'h3FFFFFFC;
                g8 = 32'h001C3800;
                g9 = 32'h001C3800;
                g10 = 32'h011C3980;
                g11 = 32'h039C39C0;
                g12 = 32'h071C38E0;
                g13 = 32'h0E1C3870;
                g14 = 32'h1C1C3838;
                g15 = 32'h381C381C;
                h0 = 32'h10000008;
                h1 = 32'h07FFFF80;
                h2 = 32'h07FFFF80;
                h3 = 32'h00E00700;
                h4 = 32'h00700E00;
                h5 = 32'h00381C00;
                h6 = 32'h001C3800;
                h7 = 32'h000EF000;
                h8 = 32'h0007E000;
                h9 = 32'h000FE000;
                h10 = 32'h007EFC00;
                h11 = 32'h07F01FE0;
                h12 = 32'h3F8003FC;
                h13 = 32'h1C000038;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd141: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h04000000;
                g3 = 32'h0E07FFF0;
                g4 = 32'h0707FFF0;
                g5 = 32'h03070030;
                g6 = 32'h03870030;
                g7 = 32'h01C70030;
                g8 = 32'h0087FFF0;
                g9 = 32'h0007FFF0;
                g10 = 32'h00070030;
                g11 = 32'h00070030;
                g12 = 32'h3F070030;
                g13 = 32'h3F070030;
                g14 = 32'h0307FFF0;
                g15 = 32'h0307FFF0;
                h0 = 32'h0307203C;
                h1 = 32'h0307383C;
                h2 = 32'h03071CF8;
                h3 = 32'h03070FE0;
                h4 = 32'h030707C0;
                h5 = 32'h030709E0;
                h6 = 32'h030738F0;
                h7 = 32'h0307F038;
                h8 = 32'h0307C01C;
                h9 = 32'h03870008;
                h10 = 32'h07C20000;
                h11 = 32'h0CF00000;
                h12 = 32'h1C7FFFFC;
                h13 = 32'h181FFFFC;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd142: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h0000C000;
                g3 = 32'h0000C000;
                g4 = 32'h0000C000;
                g5 = 32'h0F00C030;
                g6 = 32'h0F00C030;
                g7 = 32'h0F00C030;
                g8 = 32'h0F00C030;
                g9 = 32'h0F00C030;
                g10 = 32'h0F00C030;
                g11 = 32'h0F00C030;
                g12 = 32'h0F00C030;
                g13 = 32'h0F00C030;
                g14 = 32'h0FFFFFF0;
                g15 = 32'h0FFFFFF0;
                h0 = 32'h0000C030;
                h1 = 32'h0000C000;
                h2 = 32'h0000C000;
                h3 = 32'h0E00C010;
                h4 = 32'h0E00C010;
                h5 = 32'h0E00C010;
                h6 = 32'h0E00C010;
                h7 = 32'h0E00C010;
                h8 = 32'h0E00C010;
                h9 = 32'h0E00C010;
                h10 = 32'h0E00C010;
                h11 = 32'h0FFFFFF0;
                h12 = 32'h0FFFFFF0;
                h13 = 32'h00000010;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd143: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h000100C0;
                g3 = 32'h070380E0;
                g4 = 32'h0701C1C0;
                g5 = 32'h0700C380;
                g6 = 32'h071FFFF8;
                g7 = 32'h071FFFF8;
                g8 = 32'h071C1818;
                g9 = 32'h3FFD1898;
                g10 = 32'h3FFD99D8;
                g11 = 32'h071CD998;
                g12 = 32'h071CD918;
                g13 = 32'h071C1818;
                g14 = 32'h071FFFF8;
                g15 = 32'h071FFFF8;
                h0 = 32'h071C0018;
                h1 = 32'h07000000;
                h2 = 32'h070FFFF0;
                h3 = 32'h070FFFF0;
                h4 = 32'h070E0030;
                h5 = 32'h072E0030;
                h6 = 32'h07EFFFF0;
                h7 = 32'h07CFFFF0;
                h8 = 32'h1F0E0030;
                h9 = 32'h380E0030;
                h10 = 32'h200E0030;
                h11 = 32'h000FFFF0;
                h12 = 32'h000FFFF0;
                h13 = 32'h000E0030;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd144: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00000000;
                g3 = 32'h00400100;
                g4 = 32'h00E00380;
                g5 = 32'h00780700;
                g6 = 32'h003C0E00;
                g7 = 32'h00081C00;
                g8 = 32'h1FFFFFFC;
                g9 = 32'h1FFFFFFC;
                g10 = 32'h00000000;
                g11 = 32'h00081800;
                g12 = 32'h001C1E00;
                g13 = 32'h007C1F80;
                g14 = 32'h01F007E0;
                g15 = 32'h07C001F0;
                h0 = 32'h0F80007C;
                h1 = 32'h08000008;
                h2 = 32'h01FFFFE0;
                h3 = 32'h01FFFFE0;
                h4 = 32'h018630E0;
                h5 = 32'h018630E0;
                h6 = 32'h018630E0;
                h7 = 32'h018630E0;
                h8 = 32'h018630E0;
                h9 = 32'h018630E0;
                h10 = 32'h018630E0;
                h11 = 32'h3FFFFFFC;
                h12 = 32'h00000000;
                h13 = 32'h00000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd145: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00030000;
                g3 = 32'h00038000;
                g4 = 32'h00018000;
                g5 = 32'h3FFFFFFC;
                g6 = 32'h3FFFFFFC;
                g7 = 32'h00000000;
                g8 = 32'h00000000;
                g9 = 32'h01FFFF80;
                g10 = 32'h01FFFF80;
                g11 = 32'h01800180;
                g12 = 32'h01800180;
                g13 = 32'h01FFFF80;
                g14 = 32'h01FFFF80;
                g15 = 32'h01800180;
                h0 = 32'h00000000;
                h1 = 32'h1FFFFFF8;
                h2 = 32'h1FFFFFF8;
                h3 = 32'h18000018;
                h4 = 32'h18000018;
                h5 = 32'h007FFC00;
                h6 = 32'h007FFC00;
                h7 = 32'h00700C0C;
                h8 = 32'h00700C0C;
                h9 = 32'h00600C0C;
                h10 = 32'h01E00C0C;
                h11 = 32'h07C00C1C;
                h12 = 32'h3F000FFC;
                h13 = 32'h00000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd146: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00003000;
                g3 = 32'h00183000;
                g4 = 32'h001C3800;
                g5 = 32'h00381800;
                g6 = 32'h00701C00;
                g7 = 32'h00600E00;
                g8 = 32'h00E00E00;
                g9 = 32'h01C00700;
                g10 = 32'h03800380;
                g11 = 32'h070001E0;
                g12 = 32'h0E0000F0;
                g13 = 32'h3C00007C;
                g14 = 32'h3800001C;
                g15 = 32'h17FFFF88;
                h0 = 32'h07FFFF80;
                h1 = 32'h00180380;
                h2 = 32'h00180380;
                h3 = 32'h00180380;
                h4 = 32'h00380380;
                h5 = 32'h00380380;
                h6 = 32'h00700300;
                h7 = 32'h00700300;
                h8 = 32'h00E00300;
                h9 = 32'h01C00700;
                h10 = 32'h03C00700;
                h11 = 32'h0F03FE00;
                h12 = 32'h3E03FC00;
                h13 = 32'h18000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd147: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h01000100;
                g3 = 32'h0380C180;
                g4 = 32'h0180C1C0;
                g5 = 32'h0180C0C0;
                g6 = 32'h1FF8DFFC;
                g7 = 32'h1FF8DFFC;
                g8 = 32'h0000C000;
                g9 = 32'h0830C810;
                g10 = 32'h0C32CC18;
                g11 = 32'h0C73CE38;
                g12 = 32'h0663C630;
                g13 = 32'h0466C270;
                g14 = 32'h00C6C060;
                g15 = 32'h3FFEFFFC;
                h0 = 32'h0186C1C0;
                h1 = 32'h0186C1C0;
                h2 = 32'h0186C1C0;
                h3 = 32'h0180C1C0;
                h4 = 32'h1FF8DFFC;
                h5 = 32'h1FF89FFC;
                h6 = 32'h018081C0;
                h7 = 32'h038081C0;
                h8 = 32'h030101C0;
                h9 = 32'h070301C0;
                h10 = 32'h070301C0;
                h11 = 32'h0E0701C0;
                h12 = 32'h1C0E01C0;
                h13 = 32'h1C1C01C0;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd148: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00018000;
                g3 = 32'h00038000;
                g4 = 32'h0001C000;
                g5 = 32'h3FFFFFFC;
                g6 = 32'h3FFFFFFC;
                g7 = 32'h00038000;
                g8 = 32'h00070010;
                g9 = 32'h18061038;
                g10 = 32'h0C1C3870;
                g11 = 32'h063870E0;
                g12 = 32'h037FE1C0;
                g13 = 32'h023FC080;
                g14 = 32'h00018000;
                g15 = 32'h00871180;
                h0 = 32'h03CC19C0;
                h1 = 32'h07B81CF0;
                h2 = 32'h1E7FFE3C;
                h3 = 32'h3C7FFE1C;
                h4 = 32'h1001C608;
                h5 = 32'h0001C000;
                h6 = 32'h0001C000;
                h7 = 32'h3FFFFFFC;
                h8 = 32'h3FFFFFFC;
                h9 = 32'h0001C000;
                h10 = 32'h0001C000;
                h11 = 32'h0001C000;
                h12 = 32'h0001C000;
                h13 = 32'h0001C000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd149: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h0001C000;
                g3 = 32'h3801C000;
                g4 = 32'h3801C000;
                g5 = 32'h3801C000;
                g6 = 32'h3801C000;
                g7 = 32'h3801C010;
                g8 = 32'h3801C038;
                g9 = 32'h3801C070;
                g10 = 32'h3801C0E0;
                g11 = 32'h3801C3C0;
                g12 = 32'h3FF9C700;
                g13 = 32'h3FF9CE00;
                g14 = 32'h3801DC00;
                g15 = 32'h3801F000;
                h0 = 32'h3801E000;
                h1 = 32'h3801C000;
                h2 = 32'h3801C000;
                h3 = 32'h3801C000;
                h4 = 32'h3801C010;
                h5 = 32'h3801C01C;
                h6 = 32'h3809C018;
                h7 = 32'h3839C018;
                h8 = 32'h38F1C038;
                h9 = 32'h3FC1C038;
                h10 = 32'h3F01C038;
                h11 = 32'h3C00FFF0;
                h12 = 32'h1000FFE0;
                h13 = 32'h00000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd150: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00C00008;
                g3 = 32'h00C00008;
                g4 = 32'h01DFFC08;
                g5 = 32'h019FFC08;
                g6 = 32'h01838008;
                g7 = 32'h01830188;
                g8 = 32'h03030188;
                g9 = 32'h03030188;
                g10 = 32'h07070188;
                g11 = 32'h0707F988;
                g12 = 32'h0707F988;
                g13 = 32'h0F0E1988;
                g14 = 32'h0F0C1988;
                g15 = 32'h1F1C3988;
                h0 = 32'h1B1C3188;
                h1 = 32'h133A3188;
                h2 = 32'h13373188;
                h3 = 32'h0373F188;
                h4 = 32'h0321E188;
                h5 = 32'h0300E188;
                h6 = 32'h0300C188;
                h7 = 32'h0301C188;
                h8 = 32'h03038008;
                h9 = 32'h03038008;
                h10 = 32'h03070008;
                h11 = 32'h030E0008;
                h12 = 32'h031C01F8;
                h13 = 32'h033801F8;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd151: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00700000;
                g3 = 32'h00700000;
                g4 = 32'h0070FFFC;
                g5 = 32'h0E70FFFC;
                g6 = 32'h0E700600;
                g7 = 32'h0E7F0600;
                g8 = 32'h0E7F0E00;
                g9 = 32'h0E700C00;
                g10 = 32'h0E70FFF8;
                g11 = 32'h0E70FFF8;
                g12 = 32'h0E70C018;
                g13 = 32'h3FFFC018;
                g14 = 32'h3FFFC718;
                g15 = 32'h0000C718;
                h0 = 32'h0070C718;
                h1 = 32'h0670C718;
                h2 = 32'h0E72C718;
                h3 = 32'h0C73C718;
                h4 = 32'h1C77C618;
                h5 = 32'h187EC618;
                h6 = 32'h387CCE18;
                h7 = 32'h1038CF18;
                h8 = 32'h00701FC0;
                h9 = 32'h01E039E0;
                h10 = 32'h03C0F070;
                h11 = 32'h0F81E03C;
                h12 = 32'h1E03C01C;
                h13 = 32'h00000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd152: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00010080;
                g3 = 32'h0C0301C0;
                g4 = 32'h0E018180;
                g5 = 32'h07008300;
                g6 = 32'h039FFFFC;
                g7 = 32'h019FFFFC;
                g8 = 32'h0000C600;
                g9 = 32'h000CC610;
                g10 = 32'h000EC638;
                g11 = 32'h0006C670;
                g12 = 32'h3F06C660;
                g13 = 32'h3F00C600;
                g14 = 32'h037FFFFC;
                g15 = 32'h037FFFFC;
                h0 = 32'h03000000;
                h1 = 32'h0307FFE0;
                h2 = 32'h0307FFE0;
                h3 = 32'h03060060;
                h4 = 32'h03060060;
                h5 = 32'h03060060;
                h6 = 32'h0327FFE0;
                h7 = 32'h0367FFE0;
                h8 = 32'h03E60060;
                h9 = 32'h03C60060;
                h10 = 32'h07860060;
                h11 = 32'h0707FFE0;
                h12 = 32'h0207FFE0;
                h13 = 32'h00000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd153: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00008000;
                g3 = 32'h00018000;
                g4 = 32'h0000C000;
                g5 = 32'h0000C000;
                g6 = 32'h0FFFFFF8;
                g7 = 32'h0FFFFFF8;
                g8 = 32'h00200600;
                g9 = 32'h00300600;
                g10 = 32'h00380E00;
                g11 = 32'h00181C00;
                g12 = 32'h3FFFFFF8;
                g13 = 32'h3FFFFFF8;
                g14 = 32'h00000000;
                g15 = 32'h00000000;
                h0 = 32'h03FFFFE0;
                h1 = 32'h03FFFFE0;
                h2 = 32'h038000E0;
                h3 = 32'h038000E0;
                h4 = 32'h038000E0;
                h5 = 32'h03FFFFE0;
                h6 = 32'h03FFFFE0;
                h7 = 32'h038000E0;
                h8 = 32'h038000E0;
                h9 = 32'h038000E0;
                h10 = 32'h038000E0;
                h11 = 32'h03FFFFE0;
                h12 = 32'h03FFFFE0;
                h13 = 32'h038000E0;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd154: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h04000000;
                g3 = 32'h060FFFFC;
                g4 = 32'h070FFFFC;
                g5 = 32'h038C000C;
                g6 = 32'h01CC0C0C;
                g7 = 32'h008C0C0C;
                g8 = 32'h000CFFCC;
                g9 = 32'h000CFFCC;
                g10 = 32'h3F0C0C0C;
                g11 = 32'h3F0C0C0C;
                g12 = 32'h030C0C0C;
                g13 = 32'h030DFFEC;
                g14 = 32'h030DFFEC;
                g15 = 32'h030C000C;
                h0 = 32'h030C000C;
                h1 = 32'h030CFFCC;
                h2 = 32'h030CFFCC;
                h3 = 32'h032CE1CC;
                h4 = 32'h037CE1CC;
                h5 = 32'h03FCE1CC;
                h6 = 32'h0798E1CC;
                h7 = 32'h0718FFCC;
                h8 = 32'h0238FFCC;
                h9 = 32'h0030E00C;
                h10 = 32'h0070000C;
                h11 = 32'h00E003FC;
                h12 = 32'h004003F8;
                h13 = 32'h00000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd155: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00000000;
                g3 = 32'h01FFFFC0;
                g4 = 32'h01FFFFC0;
                g5 = 32'h018000C0;
                g6 = 32'h01FFFFC0;
                g7 = 32'h01FFFFC0;
                g8 = 32'h018000C0;
                g9 = 32'h01FFFFC0;
                g10 = 32'h01FFFFC0;
                g11 = 32'h00000000;
                g12 = 32'h1FFFFFFC;
                g13 = 32'h1FFFFFFC;
                g14 = 32'h00000000;
                g15 = 32'h01FFFFC0;
                h0 = 32'h01FFFFC0;
                h1 = 32'h01FFFFC0;
                h2 = 32'h01FFFFC0;
                h3 = 32'h018080C0;
                h4 = 32'h01FFFFC0;
                h5 = 32'h01FFFFC0;
                h6 = 32'h018080C0;
                h7 = 32'h00008000;
                h8 = 32'h0FFFFFF8;
                h9 = 32'h0FFFFFF8;
                h10 = 32'h00008000;
                h11 = 32'h3FFFFFFC;
                h12 = 32'h00000000;
                h13 = 32'h00000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd156: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00000000;
                g3 = 32'h01800000;
                g4 = 32'h019FFFF0;
                g5 = 32'h019FFFF0;
                g6 = 32'h039C0030;
                g7 = 32'h031C0030;
                g8 = 32'h031C0030;
                g9 = 32'h071C0030;
                g10 = 32'h061C0030;
                g11 = 32'h0E1C0030;
                g12 = 32'h0E1FFFF0;
                g13 = 32'h1E1FFFF0;
                g14 = 32'h1E1C1830;
                g15 = 32'h3E001800;
                h0 = 32'h36001800;
                h1 = 32'h26001800;
                h2 = 32'h267FFFFC;
                h3 = 32'h067FFFFC;
                h4 = 32'h06007E00;
                h5 = 32'h0600DA00;
                h6 = 32'h06019B00;
                h7 = 32'h06039980;
                h8 = 32'h060718C0;
                h9 = 32'h060E1870;
                h10 = 32'h061C1838;
                h11 = 32'h0678181C;
                h12 = 32'h0670180C;
                h13 = 32'h00000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd157: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00180000;
                g3 = 32'h00180000;
                g4 = 32'h00380000;
                g5 = 32'h3FFFFFFC;
                g6 = 32'h3FFFFFFC;
                g7 = 32'h00700000;
                g8 = 32'h00E00000;
                g9 = 32'h00E00000;
                g10 = 32'h01DFFFF8;
                g11 = 32'h01DFFFF8;
                g12 = 32'h03800070;
                g13 = 32'h030001E0;
                g14 = 32'h070003C0;
                g15 = 32'h0F000F00;
                h0 = 32'h0F000E00;
                h1 = 32'h1F000C00;
                h2 = 32'h3B7FFFFC;
                h3 = 32'h337FFFFC;
                h4 = 32'h23000C00;
                h5 = 32'h03000C00;
                h6 = 32'h03000C00;
                h7 = 32'h03000C00;
                h8 = 32'h03000C00;
                h9 = 32'h03000C00;
                h10 = 32'h03000C00;
                h11 = 32'h03001C00;
                h12 = 32'h0303FC00;
                h13 = 32'h00000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd158: begin
                g0 = 32'h00000000;
                g1 = 32'h07018000;
                g2 = 32'h07018000;
                g3 = 32'h07018000;
                g4 = 32'h07038000;
                g5 = 32'h073FFFFC;
                g6 = 32'h073FFFFC;
                g7 = 32'h07830000;
                g8 = 32'h1FC30000;
                g9 = 32'h3FE30600;
                g10 = 32'h37730600;
                g11 = 32'h37270600;
                g12 = 32'h37060E00;
                g13 = 32'h37078E08;
                g14 = 32'h370F8E1C;
                g15 = 32'h370DCE38;
                h0 = 32'h071CCE30;
                h1 = 32'h07186E60;
                h2 = 32'h07384F40;
                h3 = 32'h07300F00;
                h4 = 32'h07701B00;
                h5 = 32'h07E01980;
                h6 = 32'h07C03180;
                h7 = 32'h074070C0;
                h8 = 32'h0700E0E0;
                h9 = 32'h0701C060;
                h10 = 32'h07038070;
                h11 = 32'h0707003C;
                h12 = 32'h070E001C;
                h13 = 32'h07040008;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd159: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00C00000;
                g3 = 32'h01C00000;
                g4 = 32'h01FFFFFC;
                g5 = 32'h03FFFFFC;
                g6 = 32'h07000000;
                g7 = 32'h0E000000;
                g8 = 32'h1FFFFFE0;
                g9 = 32'h3BFFFFE0;
                g10 = 32'h33000060;
                g11 = 32'h23000060;
                g12 = 32'h03FFFFE0;
                g13 = 32'h03FFFFE0;
                g14 = 32'h03000060;
                g15 = 32'h03000060;
                h0 = 32'h03FFFFE0;
                h1 = 32'h03FFFFE0;
                h2 = 32'h03000060;
                h3 = 32'h00700000;
                h4 = 32'h00FFFFE0;
                h5 = 32'h01FFFFE0;
                h6 = 32'h07E001E0;
                h7 = 32'h1F380780;
                h8 = 32'h3C0F3E00;
                h9 = 32'h3007F800;
                h10 = 32'h007FFFC0;
                h11 = 32'h0FFC0FFC;
                h12 = 32'h0F00007C;
                h13 = 32'h00000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd160: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00030000;
                g3 = 32'h00038000;
                g4 = 32'h00070000;
                g5 = 32'h00070000;
                g6 = 32'h07FFFFE0;
                g7 = 32'h07FFFFE0;
                g8 = 32'h07000020;
                g9 = 32'h07000020;
                g10 = 32'h07000020;
                g11 = 32'h07000020;
                g12 = 32'h07000020;
                g13 = 32'h07FFFFE0;
                g14 = 32'h07FFFFE0;
                g15 = 32'h07000020;
                h0 = 32'h07000020;
                h1 = 32'h07000020;
                h2 = 32'h07000020;
                h3 = 32'h07000020;
                h4 = 32'h07FFFFE0;
                h5 = 32'h07FFFFE0;
                h6 = 32'h07000020;
                h7 = 32'h07000020;
                h8 = 32'h07000020;
                h9 = 32'h07000020;
                h10 = 32'h07000020;
                h11 = 32'h07FFFFE0;
                h12 = 32'h07FFFFE0;
                h13 = 32'h07000020;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd161: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00001C00;
                g3 = 32'h00001C00;
                g4 = 32'h1FFE1C00;
                g5 = 32'h1FFE1C00;
                g6 = 32'h00001C00;
                g7 = 32'h00001C00;
                g8 = 32'h0001FFFC;
                g9 = 32'h0001FFFC;
                g10 = 32'h00001C1C;
                g11 = 32'h00001C1C;
                g12 = 32'h3FFF1C1C;
                g13 = 32'h3FFF1C1C;
                g14 = 32'h01801C1C;
                g15 = 32'h03801C1C;
                h0 = 32'h0300181C;
                h1 = 32'h0310181C;
                h2 = 32'h0638181C;
                h3 = 32'h0618381C;
                h4 = 32'h0E1C3818;
                h5 = 32'h0C0C3018;
                h6 = 32'h1C0E7018;
                h7 = 32'h38FE6018;
                h8 = 32'h3FFEE018;
                h9 = 32'h1F87C018;
                h10 = 32'h0001C038;
                h11 = 32'h000387F0;
                h12 = 32'h000707E0;
                h13 = 32'h00020000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd162: begin
                g0 = 32'h00000000;
                g1 = 32'h00000000;
                g2 = 32'h00000000;
                g3 = 32'h0FFFFFF8;
                g4 = 32'h0FFFFFF8;
                g5 = 32'h00380600;
                g6 = 32'h00380600;
                g7 = 32'h00380600;
                g8 = 32'h00380600;
                g9 = 32'h00380600;
                g10 = 32'h00380600;
                g11 = 32'h00380600;
                g12 = 32'h00380600;
                g13 = 32'h00380600;
                g14 = 32'h3FFFFFFC;
                g15 = 32'h3FFFFFFC;
                h0 = 32'h00380600;
                h1 = 32'h00380600;
                h2 = 32'h00380600;
                h3 = 32'h00300600;
                h4 = 32'h00300600;
                h5 = 32'h00700600;
                h6 = 32'h00600600;
                h7 = 32'h00E00600;
                h8 = 32'h01C00600;
                h9 = 32'h03800600;
                h10 = 32'h0F000600;
                h11 = 32'h1E000600;
                h12 = 32'h00000000;
                h13 = 32'h00000000;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            8'd163: begin
                g0 = 32'h00000000;
                g1 = 32'h00800200;
                g2 = 32'h01C00700;
                g3 = 32'h00E00700;
                g4 = 32'h00700E00;
                g5 = 32'h00381C00;
                g6 = 32'h00103800;
                g7 = 32'h0FFFFFF0;
                g8 = 32'h0FFFFFF0;
                g9 = 32'h00018000;
                g10 = 32'h00018000;
                g11 = 32'h00018000;
                g12 = 32'h00018000;
                g13 = 32'h00018000;
                g14 = 32'h00018000;
                g15 = 32'h3FFFFFFC;
                h0 = 32'h3FFFFFFC;
                h1 = 32'h0003C000;
                h2 = 32'h0003C000;
                h3 = 32'h0007E000;
                h4 = 32'h00066000;
                h5 = 32'h000E3000;
                h6 = 32'h001C3800;
                h7 = 32'h00381C00;
                h8 = 32'h00700E00;
                h9 = 32'h01E00780;
                h10 = 32'h07C003C0;
                h11 = 32'h1F0001F0;
                h12 = 32'h3E00007C;
                h13 = 32'h18000018;
                h14 = 32'h00000000;
                h15 = 32'h00000000;
            end
            default: begin end
        endcase
    end

    always @(*) begin
        case (row[3:0])
            4'd0:  bits = row[4] ? h0  : g0;
            4'd1:  bits = row[4] ? h1  : g1;
            4'd2:  bits = row[4] ? h2  : g2;
            4'd3:  bits = row[4] ? h3  : g3;
            4'd4:  bits = row[4] ? h4  : g4;
            4'd5:  bits = row[4] ? h5  : g5;
            4'd6:  bits = row[4] ? h6  : g6;
            4'd7:  bits = row[4] ? h7  : g7;
            4'd8:  bits = row[4] ? h8  : g8;
            4'd9:  bits = row[4] ? h9  : g9;
            4'd10: bits = row[4] ? h10 : g10;
            4'd11: bits = row[4] ? h11 : g11;
            4'd12: bits = row[4] ? h12 : g12;
            4'd13: bits = row[4] ? h13 : g13;
            4'd14: bits = row[4] ? h14 : g14;
            4'd15: bits = row[4] ? h15 : g15;
            default: bits = 32'd0;
        endcase
    end

endmodule

`timescale 1ns / 1ps

module sd_dump
#(
    parameter integer CLKS_PER_BIT = 26,
    parameter integer DIV_INIT     = 16'd120,
    parameter integer DIV_FAST     = 16'd46,
    parameter integer TIMEOUT      = 24'd2_000_000,
    parameter integer ACMD_MAX     = 16'd1_000
)
(
    input  wire        clk,
    input  wire        rst_n,

    input  wire [7:0]  rx_data,
    input  wire        rx_valid,

    output wire        txd,

    output wire        spi_cs_n,
    output wire        spi_sclk,
    output wire        spi_mosi,
    input  wire        spi_miso,

    output wire [3:0]  dbg_state,
    output wire [7:0]  dbg_flags
);

    function [15:0] crc16_byte;
        input [15:0] crc_in;
        input [7:0]  din;
        integer i;
        reg [15:0] c;
        begin
            c = crc_in ^ {din, 8'h00};
            for (i = 0; i < 8; i = i + 1) begin
                if (c[15]) c = (c << 1) ^ 16'h1021;
                else       c = (c << 1);
            end
            crc16_byte = c;
        end
    endfunction

    wire        sd_init_done, sd_init_fail, sd_is_sdhc, sd_ctrl_busy;
    reg         sd_init_start;
    reg         sd_rd_start;
    reg  [31:0] sd_rd_sector;
    reg  [15:0] sd_rd_count;
    wire        sd_rd_done, sd_rd_fail;
    wire [7:0]  sd_rd_data;
    wire        sd_rd_dv;
    wire [4:0]  sd_dbg_state;
    wire [7:0]  sd_dbg_r1;
    wire [15:0] sd_dbg_ok;

    sd_card_ctrl #(.DIV_INIT(DIV_INIT), .DIV_FAST(DIV_FAST), .TIMEOUT(TIMEOUT),
                   .ACMD_MAX(ACMD_MAX)) u_sd (
        .clk           (clk),
        .rst_n         (rst_n),
        .init_start    (sd_init_start),
        .init_done     (sd_init_done),
        .init_fail     (sd_init_fail),
        .is_sdhc       (sd_is_sdhc),
        .busy          (sd_ctrl_busy),
        .rd_start      (sd_rd_start),
        .rd_sector     (sd_rd_sector),
        .rd_count      (sd_rd_count),
        .rd_done       (sd_rd_done),
        .rd_fail       (sd_rd_fail),
        .rd_data       (sd_rd_data),
        .rd_data_valid (sd_rd_dv),
        .spi_cs_n      (spi_cs_n),
        .spi_sclk      (spi_sclk),
        .spi_mosi      (spi_mosi),
        .spi_miso      (spi_miso),
        .dbg_state     (sd_dbg_state),
        .dbg_r1        (sd_dbg_r1),
        .dbg_ok_cnt    (sd_dbg_ok)
    );

    reg  [7:0] fifo_mem [0:15];
    reg  [4:0] fifo_wp, fifo_rp;
    wire [4:0] fifo_cnt = fifo_wp - fifo_rp;

    reg        tx_send;
    reg        tx_busy_d;
    reg        tx_inflight;
    reg  [7:0] tx_byte;
    wire       tx_busy;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_send     <= 1'b0;
            tx_inflight <= 1'b0;
            fifo_rp     <= 5'd0;
        end else begin
            tx_send <= 1'b0;

            if (tx_inflight && tx_busy) begin
                tx_inflight <= 1'b0;
                fifo_rp     <= fifo_rp + 5'd1;
            end

            if (!tx_send && !tx_inflight && !tx_busy && (fifo_cnt != 5'd0)) begin
                tx_byte     <= fifo_mem[fifo_rp[3:0]];
                tx_send     <= 1'b1;
                tx_inflight <= 1'b1;
            end
        end
    end

    uart_tx #(.CLKS_PER_BIT(CLKS_PER_BIT)) u_tx (
        .clk   (clk),
        .rst_n (rst_n),
        .send  (tx_send),
        .data  (tx_byte),
        .tx    (txd),
        .busy  (tx_busy)
    );

    reg        push;
    reg  [7:0] push_byte;
    reg        push_raw;

    reg  [15:0] crc_acc;
    reg         fifo_ovf;
    reg         crc_rst;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fifo_wp  <= 5'd0;
            crc_acc  <= 16'hFFFF;
            fifo_ovf <= 1'b0;
        end else begin
            if (crc_rst) begin
                crc_acc <= 16'hFFFF;
            end else if (push) begin
                if (fifo_cnt[4] || (fifo_cnt > 5'd14)) begin
                    fifo_ovf <= 1'b1;
                end else begin
                    fifo_mem[fifo_wp[3:0]] <= push_byte;
                    fifo_wp <= fifo_wp + 5'd1;
                end
                if (!push_raw) crc_acc <= crc16_byte(crc_acc, push_byte);
            end
        end
    end

    reg  [3:0]  rx_idx;
    reg  [7:0]  rx_xor;
    reg  [7:0]  rx_b2, rx_b3, rx_b4, rx_b5, rx_b6, rx_b7, rx_b8;
    reg         frame_ok;

    wire [7:0] rx_valid_xor = rx_xor ^ rx_data;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_idx   <= 4'd0;
            rx_xor   <= 8'h00;
            frame_ok <= 1'b0;
            rx_b2 <= 8'h00; rx_b3 <= 8'h00; rx_b4 <= 8'h00;
            rx_b5 <= 8'h00; rx_b6 <= 8'h00; rx_b7 <= 8'h00; rx_b8 <= 8'h00;
        end else begin
            frame_ok <= 1'b0;
            if (rx_valid) begin
                case (rx_idx)
                    4'd0: begin
                        if (rx_data == 8'hA7) begin
                            rx_xor <= rx_data;
                            rx_idx <= 4'd1;
                        end
                    end
                    4'd1: begin
                        if (rx_data == 8'h5A) begin
                            rx_xor <= rx_xor ^ rx_data;
                            rx_idx <= 4'd2;
                        end else if (rx_data == 8'hA7) begin
                            rx_xor <= 8'hA7;
                            rx_idx <= 4'd1;
                        end else begin
                            rx_idx <= 4'd0;
                        end
                    end
                    default: begin
                        if (rx_idx == 4'd9) begin

                            if (rx_valid_xor == 8'h00) begin
                                frame_ok <= 1'b1;
                            end
                            rx_idx <= 4'd0;
                        end else begin
                            rx_xor <= rx_valid_xor;
                            case (rx_idx)
                                4'd2: rx_b2 <= rx_data;
                                4'd3: rx_b3 <= rx_data;
                                4'd4: rx_b4 <= rx_data;
                                4'd5: rx_b5 <= rx_data;
                                4'd6: rx_b6 <= rx_data;
                                4'd7: rx_b7 <= rx_data;
                                4'd8: rx_b8 <= rx_data;
                                default: ;
                            endcase
                            rx_idx <= rx_idx + 4'd1;
                        end
                    end
                endcase
            end
        end
    end

    localparam [3:0] ST_IDLE   = 4'd0,
                     ST_TXHDR  = 4'd1,
                     ST_INIT   = 4'd2,
                     ST_REQ    = 4'd3,
                     ST_REQH   = 4'd4,
                     ST_RECV   = 4'd5,
                     ST_WAITD  = 4'd6,
                     ST_SEND   = 4'd7;

    localparam [1:0] ACT_NONE = 2'd0,
                     ACT_READ = 2'd1;

    reg  [3:0]  state;
    reg  [1:0]  act;
    reg  [3:0]  hdr_idx;
    reg  [3:0]  hdr_len;
    reg  [7:0]  hdr_buf [0:9];
    reg  [3:0]  crc_idx;

    reg  [31:0] cur_lba;
    reg  [15:0] cur_cnt;
    reg  [16:0] data_cnt;
    reg  [23:0] wdog;
    reg         inited;
    reg         init_fail_seen;
    reg         rd_fail_seen;
    reg  [7:0]  status_byte;

    wire [7:0] cmd_b  = rx_b2;
    wire [7:0] lba_b3 = rx_b3;
    wire [7:0] lba_b4 = rx_b4;
    wire [7:0] lba_b5 = rx_b5;
    wire [7:0] lba_b6 = rx_b6;

    assign dbg_state = state;
    assign dbg_flags = {inited, init_fail_seen, sd_is_sdhc, sd_ctrl_busy,
                        fifo_ovf, rd_fail_seen, sd_rd_fail, sd_init_fail};

    task t_build_hdr;
        input [7:0] st;
        input [31:0] lba;
        input [15:0] cnt;
        begin
            hdr_buf[0] <= 8'h5A;
            hdr_buf[1] <= 8'hA5;
            hdr_buf[2] <= st;
            hdr_buf[3] <= lba[31:24];
            hdr_buf[4] <= lba[23:16];
            hdr_buf[5] <= lba[15:8];
            hdr_buf[6] <= lba[7:0];
            hdr_buf[7] <= cnt[15:8];
            hdr_buf[8] <= cnt[7:0];
            hdr_len    <= 4'd9;
        end
    endtask

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= ST_IDLE;
            act            <= ACT_NONE;
            hdr_idx        <= 4'd0;
            hdr_len        <= 4'd0;
            crc_idx        <= 4'd0;
            cur_lba        <= 32'd0;
            cur_cnt        <= 16'd0;
            data_cnt       <= 17'd0;
            wdog           <= 24'd0;
            inited         <= 1'b0;
            init_fail_seen <= 1'b0;
            rd_fail_seen   <= 1'b0;
            status_byte    <= 8'h00;
            sd_init_start  <= 1'b0;
            sd_rd_start    <= 1'b0;
            sd_rd_sector   <= 32'd0;
            sd_rd_count    <= 16'd1;
            push           <= 1'b0;
            push_byte      <= 8'h00;
            push_raw       <= 1'b0;
            crc_rst        <= 1'b0;
        end else begin
            push <= 1'b0;
            crc_rst <= 1'b0;

            if (sd_rd_fail) rd_fail_seen   <= 1'b1;
            if (sd_init_fail) init_fail_seen <= 1'b1;
            if (sd_init_done) inited       <= 1'b1;

            case (state)

            ST_IDLE: begin
                sd_init_start <= 1'b0;
                sd_rd_start   <= 1'b0;
                hdr_idx       <= 4'd0;
                crc_idx       <= 4'd0;
                if (frame_ok) begin
                    crc_rst <= 1'b1;
                    if (cmd_b == 8'h02) begin

                        hdr_buf[0] <= 8'h5A;
                        hdr_buf[1] <= 8'hA5;
                        hdr_buf[2] <= 8'h53;
                        hdr_buf[3] <= {7'b0, inited};
                        hdr_buf[4] <= {7'b0, sd_is_sdhc};
                        hdr_buf[5] <= {7'b0, sd_ctrl_busy};
                        hdr_buf[6] <= {7'b0, rd_fail_seen};
                        hdr_buf[7] <= {6'b0, fifo_ovf, sd_rd_fail};
                        hdr_buf[8] <= sd_dbg_r1;
                        hdr_len    <= 4'd9;
                        act        <= ACT_NONE;
                        state      <= ST_TXHDR;
                    end else if (cmd_b == 8'h01) begin

                        cur_lba <= {lba_b3, lba_b4, lba_b5, lba_b6};
                        cur_cnt <= 16'd1;
                        t_build_hdr(8'h00, {lba_b3, lba_b4, lba_b5, lba_b6}, 16'd1);
                        act     <= ACT_READ;
                        state   <= ST_TXHDR;
                        data_cnt <= 17'd0;
                        wdog     <= 24'd0;
                    end else begin

                        t_build_hdr(8'h03, 32'd0, 16'd0);
                        act   <= ACT_NONE;
                        state <= ST_TXHDR;
                    end
                end
            end

            ST_TXHDR: begin
                if (hdr_idx >= hdr_len) begin
                    state <= (act == ACT_READ) ? (inited ? ST_REQ : ST_INIT) : ST_SEND;
                end else if (fifo_cnt <= 5'd12) begin
                    push      <= 1'b1;
                    push_byte <= hdr_buf[hdr_idx];
                    push_raw  <= 1'b0;
                    hdr_idx   <= hdr_idx + 4'd1;
                end
            end

            ST_INIT: begin
                sd_init_start <= 1'b1;
                if (sd_init_done) begin
                    sd_init_start <= 1'b0;
                    inited        <= 1'b1;
                    state         <= ST_REQ;
                end else if (sd_init_fail) begin
                    sd_init_start <= 1'b0;
                    init_fail_seen <= 1'b1;
                    status_byte   <= 8'h01;

                    hdr_buf[0] <= 8'h5A;
                    hdr_buf[1] <= 8'hA5;
                    hdr_buf[2] <= 8'h01;
                    hdr_buf[3] <= cur_lba[31:24];
                    hdr_buf[4] <= cur_lba[23:16];
                    hdr_buf[5] <= cur_lba[15:8];
                    hdr_buf[6] <= cur_lba[7:0];
                    hdr_buf[7] <= 8'h00;
                    hdr_buf[8] <= 8'h01;
                    hdr_len    <= 4'd9;
                    hdr_idx    <= 4'd0;
                    act        <= ACT_NONE;
                    state      <= ST_TXHDR;
                end
            end

            ST_REQ: begin
                if (!sd_ctrl_busy) begin
                    sd_rd_sector <= cur_lba;
                    sd_rd_count  <= 16'd1;
                    sd_rd_start  <= 1'b1;
                    state        <= ST_REQH;
                    wdog         <= 24'd0;
                end
            end

            ST_REQH: begin
                if (sd_ctrl_busy) begin
                    sd_rd_start <= 1'b0;
                    data_cnt    <= 17'd0;
                    state       <= ST_RECV;
                end else begin
                    wdog <= wdog + 24'd1;
                    if (wdog > 24'd200_000) begin
                        sd_rd_start <= 1'b0;
                        state       <= ST_SEND;
                    end
                end
            end

            ST_RECV: begin
                if (sd_rd_dv) begin
                    push      <= 1'b1;
                    push_byte <= sd_rd_data;
                    push_raw  <= 1'b0;
                    data_cnt  <= data_cnt + 17'd1;
                    wdog      <= 24'd0;
                end else begin
                    wdog <= wdog + 24'd1;
                end

                if (data_cnt >= 17'd512) begin
                    state <= ST_WAITD;
                end else if (sd_rd_fail) begin
                    rd_fail_seen <= 1'b1;
                    state        <= ST_SEND;
                end else if (wdog > 24'd3_000_000) begin
                    state <= ST_SEND;
                end
            end

            ST_WAITD: begin
                if (sd_rd_done || sd_rd_fail) state <= ST_SEND;
            end

            ST_SEND: begin

                if (crc_idx == 4'd0) begin
                    push      <= 1'b1;
                    push_byte <= crc_acc[15:8];
                    push_raw  <= 1'b1;
                    crc_idx   <= 4'd1;
                end else begin
                    push      <= 1'b1;
                    push_byte <= crc_acc[7:0];
                    push_raw  <= 1'b1;
                    crc_idx   <= 4'd0;
                    state     <= ST_IDLE;
                end
            end

            default: state <= ST_IDLE;
            endcase
        end
    end

endmodule

module div_unsigned (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start,
    input  wire [31:0] num,
    input  wire [31:0] den,
    output reg  [31:0] quot,
    output reg         busy,
    output reg         done,
    output reg         dbz
);

    reg  [63:0] sr;
    reg  [31:0] den_r;
    reg  [5:0]  cnt;

    wire [63:0] sh      = sr << 1;
    wire [32:0] df      = {1'b0, sh[63:32]} - {1'b0, den_r};

    wire [63:0] sr_next = df[32] ? sh : {df[31:0], sh[31:1], 1'b1};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sr    <= 64'd0;
            den_r <= 32'd0;
            cnt   <= 6'd0;
            quot  <= 32'd0;
            busy  <= 1'b0;
            done  <= 1'b0;
            dbz   <= 1'b0;
        end else begin
            done <= 1'b0;
            if (start && !busy) begin
                sr    <= {32'd0, num};
                den_r <= den;
                cnt   <= 6'd0;
                busy  <= 1'b1;
                dbz   <= (den == 32'd0);
            end else if (busy) begin
                sr <= sr_next;
                if (cnt == 6'd31) begin
                    busy <= 1'b0;
                    done <= 1'b1;
                    quot <= (den_r == 32'd0) ? 32'd0 : sr_next[31:0];
                end else begin
                    cnt <= cnt + 6'd1;
                end
            end
        end
    end

endmodule
