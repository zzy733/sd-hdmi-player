`timescale 1ns/1ps

module media_player #(
    parameter integer DIV_INIT   = 16'd46,
    parameter integer DIV_FAST   = 16'd2,
    parameter [87:0]  MEDIA_NAME = {"IMG     ","BIN"},
    parameter integer FIFO_AW    = 10,
    parameter integer RETRY_WAIT = 24'd1_000_000,
    parameter integer FPS_WIN    = 24_000_000,
    parameter integer MAX_PROG   = 6
)(
    input  wire        clk,
    input  wire        rst_n,
    input  wire        play_en,
    input  wire        pause,
    input  wire        seek_next,
    input  wire        seek_prev,
    output wire        paused,
    input  wire        vsync,

    output wire        sd_cs_n,
    output wire        sd_sclk,
    output wire        sd_mosi,
    input  wire        sd_miso,

    output wire        mem_we,
    output wire [20:0] mem_addr,
    output wire [31:0] mem_wdata,

    input  wire        mem_ready,

    output wire [2:0]  disp_slot,
    output wire        disp_valid,
    output wire [15:0] frame_idx,
    output wire [7:0]  fps,
    output wire [15:0] err_cnt,
    output wire [15:0] underrun_cnt,
    output wire [15:0] media_w,
    output wire [15:0] media_h,
    output wire [15:0] media_n,
    output wire        media_ready,

    output wire [15:0] cur_idx,
    output wire [15:0] media_total,
    output wire [7:0]  dbg_state,
    output wire [3:0]  dbg_err,
    output wire [15:0] dbg_x,
    output wire [15:0] dbg_y,
    output wire [15:0] dbg_z,
    output wire [31:0] dbg_w,
    output wire [15:0] dbg_w3,
    output wire [7:0]  dbg_w4,
    output wire [3:0]  dbg_w5,
    output wire [111:0] dbg_dump,
    output wire [9:0]  dbg_w6,
    output wire [7:0]  dbg_w7,
    output wire [31:0] dbg_acc_cnt,
    output wire [31:0] dbg_acc_sum,
    output wire [39:0] dbg_gsum,
    output wire [7:0]  dbg_drop,
    output wire [7:0]  dbg_pst8,
    output wire [127:0] dbg_snap,
    output wire [7:0]   dbg_tag
);

    localparam [23:0] WD_MAX = 24'd6_000_000;

    localparam [3:0]
        S_BOOT  = 4'd0,
        S_INIT  = 4'd1,
        S_INITW = 4'd2,
        S_FIND  = 4'd3,
        S_FINDW = 4'd4,
        S_READY = 4'd5,
        S_TBL   = 4'd6,
        S_TBLW  = 4'd7,
        S_START = 4'd8,
        S_DEC   = 4'd9,
        S_DRAIN = 4'd10,
        S_WAIT  = 4'd11,
        S_SETTLE = 4'd12,
        S_SK    = 4'd13,
        S_SKW   = 4'd14;

    reg [3:0] state;
    reg [3:0] state_q;

    reg         card_init_start;
    wire        card_init_done, card_init_fail;
    wire [31:0] card_dbg_rxlog;
    wire [4:0]  card_state;
    wire [7:0]  card_r1;

    reg         fat_find_start;
    wire        fat_find_done, fat_find_ok;

    reg         fat_tbl_start;
    reg  [15:0] fat_tbl_idx;
    wire        fat_tbl_done, fat_tbl_ok;
    wire [31:0] fat_tbl_bytes;

    reg         fat_rd_start;
    reg  [31:0] fat_rd_off;
    reg  [31:0] fat_rd_len;
    wire        fat_rd_byte_rdy;
    wire        fat_rd_busy, fat_rd_done, fat_rd_fail;
    wire [3:0]  fat_rd_err;

    wire [3:0]  lite_rst, lite_fst;
    wire [95:0] lite_geo16;
    reg  [7:0]  dbg_hdr0, dbg_hdr1;
    reg  [111:0] dbg_dump_r;
    reg  [1:0]  dbg_hdr_cnt;
    reg  [3:0]  dbg_dump_cnt;
    reg  [3:0]  abort_err;
    reg  [3:0]  fail_rst_l;
    reg  [31:0] acc_cnt;
    wire [1:0]  lite_cst;
    wire [15:0] lite_clus;
    wire [7:0]  lite_walk;
    wire [3:0]  lite_err;
    wire [9:0]  lite_geo;
    wire [7:0]  fat_rd_byte;
    wire        fat_rd_byte_en;

    wire        fat_hdr_valid;
    wire [3:0]  fat_hdr_err;
    wire [7:0]  fat_media_ver, fat_media_codec;
    wire [15:0] fat_media_w, fat_media_h, fat_media_n;
    wire [31:0] fat_hdr_bytes, fat_payload_off;
    wire [31:0] fat_file_size;

    wire        sd_rd_start;
    wire [31:0] sd_rd_sector;
    wire [15:0] sd_rd_count;
    wire        card_rd_done, card_rd_fail;
    wire [7:0]  card_rd_data;
    wire        card_rd_data_valid;

    sd_card_ctrl #(
        .DIV_INIT   (DIV_INIT),
        .DIV_FAST   (DIV_FAST),
        .TIMEOUT    (24'd2_000_000),
        .TOUT_MAX   (24'd600),
        .TOK_MAX    (24'd3_400_000),
        .CMD0_DLY   (24'd400_000),
        .ACMD_GAP   (24'd70_000),
        .PWR_DLY    (24'd5_000_000),
        .ACMD_MAX   (16'd300),
        .ABORT_REINIT(1),

        .FORCE_CMD17(1),
        .PWR_CMD12  (1),
        .RQUIET     (24'd4_000)
    ) u_card (
        .clk            (clk),
        .rst_n          (rst_n),
        .init_start     (card_init_start),
        .init_done      (card_init_done),
        .init_fail      (card_init_fail),
        .is_sdhc        (),
        .busy           (),
        .rd_start       (sd_rd_start),
        .rd_sector      (sd_rd_sector),
        .rd_count       (sd_rd_count),
        .rd_done        (card_rd_done),
        .rd_fail        (card_rd_fail),
        .rd_data        (card_rd_data),
        .rd_data_valid  (card_rd_data_valid),
        .spi_cs_n       (sd_cs_n),
        .spi_sclk       (sd_sclk),
        .spi_mosi       (sd_mosi),
        .spi_miso       (sd_miso),
        .dbg_state      (card_state),
        .dbg_r1         (card_r1),
        .dbg_ok_cnt     (),
        .dbg_fail_st_out(),
        .dbg_rxlog      (card_dbg_rxlog),
        .dbg_try        (),
        .dbg_r1log      (),
        .dbg_cmdlog     (),
        .dbg_fz_v       (),
        .dbg_fz_st      (),
        .dbg_fz_r1      (),
        .dbg_fz_cnt     (),
        .dbg_fz_sec     (),
        .dbg_fz_rx      (),
        .dbg_fz_r1log   (),
        .dbg_fz_cmdlog  ()
    );

    localparam [7:0] PROG_MAX8 = MAX_PROG;

    function [87:0] prog_name;
        input [7:0] idx;
        begin
            prog_name = { 8'h49, 8'h4D, 8'h47,
                          (8'h30 + idx),
                          8'h20, 8'h20, 8'h20, 8'h20,
                          8'h42, 8'h49, 8'h4E };
        end
    endfunction

    reg  [7:0] want_idx;
    reg  [7:0] prog_idx;
    reg  [7:0] prog_total;
    reg  [7:0] sw_try;
    reg        scanning;
    reg        switching;
    reg        legacy;

    wire [87:0] find_name_w = legacy ? 88'd0 : prog_name(want_idx);
    wire [7:0]  next_prog   = ((prog_idx + 8'd1) >= prog_total) ? 8'd0
                                                                : (prog_idx + 8'd1);

    wire [FIFO_AW:0] fifo_level;
    wire [15:0]      fifo_free;
    assign fifo_free = (16'd1 << FIFO_AW) - {1'b0, fifo_level};

    sd_file_lite #(
        .START_LBA    (32'd0),
        .DEFAULT_NAME (MEDIA_NAME),
        .MAX_MULTI    (64),
        .FIFO_AW      (FIFO_AW),

        .BURST_MAX    (1)
    ) u_fat (
        .clk            (clk),
        .rst_n          (rst_n),
        .find_start     (fat_find_start),
        .find_name      (find_name_w),
        .find_busy      (),
        .find_done      (fat_find_done),
        .find_ok        (fat_find_ok),
        .find_err       (),
        .file_size      (fat_file_size),
        .hdr_valid      (fat_hdr_valid),
        .hdr_err        (fat_hdr_err),
        .media_ver      (fat_media_ver),
        .media_codec    (fat_media_codec),
        .media_w        (fat_media_w),
        .media_h        (fat_media_h),
        .media_nframes  (fat_media_n),
        .hdr_bytes      (fat_hdr_bytes),
        .payload_off    (fat_payload_off),
        .tbl_start      (fat_tbl_start),
        .tbl_idx        (fat_tbl_idx),
        .tbl_busy       (),
        .tbl_done       (fat_tbl_done),
        .tbl_ok         (fat_tbl_ok),
        .tbl_bytes      (fat_tbl_bytes),
        .rd_start       (fat_rd_start),
        .rd_off         (fat_rd_off),
        .rd_len         (fat_rd_len),
        .rd_byte_rdy    (fat_rd_byte_rdy),
        .fifo_free      (fifo_free),
        .rd_busy        (fat_rd_busy),
        .rd_done        (fat_rd_done),
        .rd_fail        (fat_rd_fail),
        .rd_err         (fat_rd_err),
        .dbg_rst      (lite_rst),
        .dbg_fst      (lite_fst),
        .dbg_cst      (lite_cst),
        .dbg_clus     (lite_clus),
        .dbg_walk     (lite_walk),
        .dbg_er       (lite_err),
        .dbg_geo      (lite_geo),
        .dbg_geo16    (lite_geo16),
        .rd_byte        (fat_rd_byte),
        .rd_byte_en     (fat_rd_byte_en),
        .sd_rd_start    (sd_rd_start),
        .sd_rd_sector   (sd_rd_sector),
        .sd_rd_count    (sd_rd_count),
        .sd_rd_done     (card_rd_done),
        .sd_rd_fail     (card_rd_fail),
        .sd_rd_data     (card_rd_data),
        .sd_rd_valid    (card_rd_data_valid)
    );

    reg         fifo_flush;
    wire        fifo_in_ready;
    wire [7:0]  fifo_out_byte;
    wire        fifo_out_valid;
    wire        fifo_out_ready;
    wire        fifo_near_full;

    reg  drain;

    wire fifo_push = fat_rd_byte_en && !drain && fifo_in_ready;

    byte_fifo #(.AW(FIFO_AW)) u_buf (
        .clk        (clk),
        .rst_n      (rst_n),
        .flush      (fifo_flush),
        .in_byte    (fat_rd_byte),
        .in_valid   (fifo_push),
        .in_ready   (fifo_in_ready),
        .out_byte   (fifo_out_byte),
        .out_valid  (fifo_out_valid),
        .out_ready  (fifo_out_ready),
        .level      (fifo_level),
        .near_full  (fifo_near_full)
    );

    reg         dec_start;
    reg  [2:0]  cur_slot;
    wire        dec_busy, dec_done;
    wire [3:0]  dec_err;

    reg         dec_kill;
    reg  [23:0] wd_cnt;
    wire        dec_rst_n = rst_n & ~dec_kill;
    wire [4:0]  dec_dbg_pst;
    wire [15:0] dec_cin_cnt;
    wire [15:0] dec_cin_sum;
    wire [4:0]  dec_dbg_est;

    dec_mjpeg u_dec (
        .clk        (clk),
        .rst_n      (dec_rst_n),
        .start      (dec_start),
        .img_w      (fat_media_w[9:0]),
        .img_h      (fat_media_h[9:0]),
        .slot       (cur_slot),
        .in_byte    (fifo_out_byte),
        .in_valid   (fifo_out_valid),
        .in_ready   (fifo_out_ready),
        .mem_addr   (mem_addr),
        .mem_wdata  (mem_wdata),
        .mem_we     (mem_we),
        .mem_ready  (mem_ready),
        .busy       (dec_busy),
        .done       (dec_done),
        .err        (dec_err),
        .dbg_pst    (dec_dbg_pst),
        .dbg_est    (dec_dbg_est),
        .dbg_in_cnt (dec_cin_cnt),
        .dbg_in_sum (dec_cin_sum)
    );

    reg  [31:0] acc_off;
    reg  [15:0] cur_bytes;
    reg  [15:0] cur_frame;

    wire [16:0] cur_next   = {1'b0, cur_frame} + 17'd1;
    wire        cur_last   = ({1'b0, fat_media_n} != 17'd0) &&
                             (cur_next >= {1'b0, fat_media_n});
    wire [15:0] nf_idx     = cur_last ? 16'd0 : cur_next[15:0];
    wire [31:0] nf_off     = cur_last ? 32'd0 : (acc_off + {16'd0, cur_bytes});
    reg         load_busy_r, load_done_r, load_ok_r;
    reg         dec_done_l, rd_done_l, rd_fail_l;
    reg         media_ready_r;

    reg  [15:0] sk_idx;
    reg  [31:0] sk_sum;
    reg  [15:0] sk_tgt;
    wire [16:0] sk_n17   = {1'b0, fat_media_n};
    wire [16:0] sk_c17   = {1'b0, cur_frame};
    wire [16:0] sk_next17 = sk_c17 + 17'd10;
    wire [16:0] sk_next_w = (sk_next17 >= sk_n17) ? (sk_next17 - sk_n17) : sk_next17;
    wire [16:0] sk_prev17 = (sk_c17 >= 17'd10) ? (sk_c17 - 17'd10)
                                               : (sk_c17 + sk_n17 - 17'd10);

    assign paused = pause && media_ready_r;

    reg  seek_n_req, seek_p_req;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            seek_n_req <= 1'b0;
            seek_p_req <= 1'b0;
        end else begin
            if (seek_next) seek_n_req <= 1'b1;
            if (seek_prev) seek_p_req <= 1'b1;
            if (state == S_READY && (seek_n_req || seek_p_req) && media_ready_r) begin
                seek_n_req <= 1'b0;
                seek_p_req <= 1'b0;
            end
        end
    end

    reg  [23:0] wait_cnt;
    reg  [15:0] err_cnt_r;
    reg  [3:0]  last_err;

    wire        ip_load_start;
    wire [15:0] ip_load_frame;
    wire [2:0]  ip_load_slot;
    wire [7:0]  ip_dbg;
    wire [2:0]  ip_disp_slot;
    wire        ip_disp_valid;
    wire [15:0] ip_underrun, ip_err_cnt;

    wire [3:0] ip_dec_err = load_ok_r ? 4'd0 :
                            rd_fail_l ? 4'd7 :
                            (dec_err != 4'd0) ? dec_err : 4'd1;
    wire [7:0]  ip_fps;

    assign fat_rd_byte_rdy = drain ? 1'b1
                                   : (fifo_level <= (((1 << FIFO_AW) - 512)));

    img_play #(

        .VS_PER_FRAME (1),
        .SRC_DEC      (1),
        .FPS_WIN      (FPS_WIN)
    ) u_play (
        .clk            (clk),
        .rst_n          (rst_n),
        .vsync          (vsync),
        .play_en        (play_en && media_ready_r),
        .pause          (pause),
        .frame_bytes    (32'd1),
        .n_frames       (fat_media_n),
        .src_w          (fat_media_w[10:0]),
        .src_h          (fat_media_h[10:0]),
        .load_start     (ip_load_start),
        .load_frame     (ip_load_frame),
        .load_off       (),
        .load_len       (),
        .load_slot      (ip_load_slot),
        .load_busy      (load_busy_r),
        .load_done      (load_done_r),
        .load_ok        (load_ok_r),
        .dec_busy       (dec_busy || load_busy_r),
        .dec_done       (load_done_r),
        .dec_err        (ip_dec_err),
        .disp_slot      (ip_disp_slot),
        .frame_idx      (),
        .underrun_cnt   (ip_underrun),
        .disp_valid     (ip_disp_valid),
        .err_cnt        (ip_err_cnt),
        .fps            (ip_fps),
        .dbg_ip         (ip_dbg),
        .last_err       ()
    );

    assign disp_slot    = ip_disp_slot;
    assign disp_valid   = ip_disp_valid;
    assign fps          = ip_fps;
    assign err_cnt      = ip_err_cnt + err_cnt_r;
    assign underrun_cnt = ip_underrun;
    assign media_w      = fat_media_w;
    assign media_h      = fat_media_h;
    assign media_n      = fat_media_n;
    assign media_ready  = media_ready_r;
    assign frame_idx    = cur_frame;

    assign cur_idx      = {8'd0, prog_idx};
    assign media_total  = {8'd0, prog_total};
    assign dbg_dump = 112'd0;
    assign dbg_z = fat_tbl_bytes[15:0];

    assign dbg_state    = {4'd0, state};
    assign dbg_err      = last_err;

    assign dbg_w3 = fat_rd_off[15:0];
    assign dbg_w4 = { abort_err, dec_err };
    assign dbg_w5 = lite_err;
    assign dbg_w6 = lite_geo;
    assign dbg_w7 = { fail_rst_l, lite_fst };
    assign dbg_acc_cnt = acc_cnt;
    assign dbg_acc_sum = 32'd0;
    assign dbg_gsum    = 40'd0;
    assign dbg_drop = 8'd0;
    assign dbg_pst8 = {3'd0, dec_dbg_pst};

    assign dbg_w = { cur_frame[7:0], cur_bytes, lite_rst, lite_fst };
    assign dbg_x = dec_cin_cnt;
    assign dbg_y = dec_cin_sum;

    always @(posedge clk) begin
        if (!rst_n) begin
            state_q        <= S_BOOT;
            state          <= S_BOOT;
            card_init_start<= 1'b0;
            fat_find_start <= 1'b0;
            fat_tbl_start  <= 1'b0;
            fat_tbl_idx    <= 16'd0;
            fat_rd_start   <= 1'b0;
            fat_rd_off     <= 32'd0;
            fat_rd_len     <= 32'd0;
            dec_start      <= 1'b0;
            cur_slot       <= 3'd1;
            cur_bytes      <= 16'd0;
            cur_frame      <= 16'd0;
            acc_off        <= 32'd0;
            drain          <= 1'b0;
            fifo_flush     <= 1'b0;
            load_busy_r    <= 1'b0;
            load_done_r    <= 1'b0;
            load_ok_r      <= 1'b0;
            dec_done_l     <= 1'b0;
            rd_done_l      <= 1'b0;
            rd_fail_l      <= 1'b0;
            media_ready_r  <= 1'b0;
            want_idx       <= 8'd0;
            prog_idx       <= 8'd0;
            prog_total     <= 8'd0;
            sw_try         <= 8'd0;
            scanning       <= 1'b1;
            switching      <= 1'b0;
            legacy         <= 1'b0;
            wait_cnt       <= 24'd0;
            err_cnt_r      <= 16'd0;
            last_err       <= 4'd0;
            dec_kill       <= 1'b0;
            wd_cnt         <= 24'd0;
        end else begin
            card_init_start <= 1'b0;
            fat_find_start  <= 1'b0;
            fat_tbl_start   <= 1'b0;
            fat_rd_start    <= 1'b0;
            dec_start       <= 1'b0;
            fifo_flush      <= 1'b0;
            dec_kill        <= 1'b0;
            load_done_r     <= 1'b0;

`ifdef MP_DBG
            if (state != state_q) begin
                state_q <= state;
                $display("[mp] state %0d -> %0d t=%0t frame=%0d bytes=%0d acc=%0d dec_err=%0d rd_err=%0d",
                         state_q, state, $time, cur_frame, cur_bytes, acc_off,
                         dec_err, fat_rd_err);
            end
`endif
            case (state)

            S_BOOT: begin
                if (wait_cnt == 24'd200_000) begin
                    wait_cnt <= 24'd0;
                    state    <= S_INIT;
                end else begin
                    wait_cnt <= wait_cnt + 24'd1;
                end
            end

            S_INIT: begin
                card_init_start <= 1'b1;

                want_idx   <= 8'd0;
                prog_total <= 8'd0;
                sw_try     <= 8'd0;
                scanning   <= 1'b1;
                switching  <= 1'b0;
                legacy     <= 1'b0;
                load_busy_r     <= 1'b0;
                state           <= S_INITW;
            end
            S_INITW: begin
                if (card_init_done) begin
                    state <= S_FIND;
                end else if (card_init_fail) begin
                    last_err <= 4'd1;
                    err_cnt_r<= err_cnt_r + 16'd1;
                    state    <= S_WAIT;
                end
            end

            S_FIND: begin
                fat_find_start <= 1'b1;
                state          <= S_FINDW;
            end
            S_FINDW: begin
                if (fat_find_done) begin
                    if (fat_find_ok && fat_hdr_valid &&
                        (fat_media_codec == 8'd2) && (fat_media_w != 16'd0) &&
                        (fat_media_n != 16'd0)) begin

                        if (scanning) begin
                            prog_total <= prog_total + 8'd1;
                            if ((want_idx + 8'd1) < PROG_MAX8) begin
                                want_idx <= want_idx + 8'd1;
                                state    <= S_FIND;
                            end else begin
                                scanning <= 1'b0;
                                want_idx <= 8'd0;
                                state    <= S_FIND;
                            end
                        end else begin

                            scanning      <= 1'b0;
                            switching     <= 1'b0;
                            sw_try        <= 8'd0;
                            prog_idx      <= want_idx;
                            if (legacy && (prog_total == 8'd0)) begin
                                prog_total <= 8'd1;
                            end
                            media_ready_r <= 1'b1;
                            acc_off       <= 32'd0;
                            cur_frame     <= 16'd0;
                            state         <= S_READY;
                        end
                    end else begin

                        if (scanning) begin
                            if ((prog_total == 8'd0) && !legacy) begin

                                legacy   <= 1'b1;
                                scanning <= 1'b0;
                                want_idx <= 8'd0;
                                state    <= S_FIND;
                            end else if ((want_idx + 8'd1) < PROG_MAX8) begin
                                want_idx <= want_idx + 8'd1;
                                state    <= S_FIND;
                            end else begin
                                scanning <= 1'b0;
                                want_idx <= 8'd0;
                                state    <= S_FIND;
                            end
                        end else if (prog_total <= 8'd1 || !switching) begin

                            last_err <= fat_find_ok ? 4'd2 : 4'd3;
                            err_cnt_r<= err_cnt_r + 16'd1;
                            state    <= S_WAIT;
                        end else if ((sw_try + 8'd1) >= prog_total) begin

                            switching <= 1'b0;
                            sw_try    <= 8'd0;
                            last_err  <= 4'd3;
                            state     <= S_READY;
                        end else begin
                            sw_try   <= sw_try + 8'd1;
                            want_idx <= ((want_idx + 8'd1) >= prog_total) ? 8'd0
                                                                         : (want_idx + 8'd1);
                            state    <= S_FIND;
                        end
                    end
                end
            end

            S_READY: begin
                load_busy_r <= 1'b0;
                if ((seek_n_req || seek_p_req) && media_ready_r) begin

                    sk_idx     <= 16'd0;
                    sk_sum     <= 32'd0;
                    sk_tgt     <= seek_n_req ? sk_next_w[15:0] : sk_prev17[15:0];
                    fifo_flush <= 1'b1;
                    wd_cnt     <= 24'd0;
                    state      <= S_SK;
                end else if (!play_en) begin
                    state <= S_READY;
                end else if (ip_load_start) begin

                    cur_slot    <= ip_load_slot;
                    load_busy_r <= 1'b1;
                    state       <= S_SETTLE;
                end
            end

            S_SETTLE: begin
                if (wd_cnt != WD_MAX) wd_cnt <= wd_cnt + 24'd1;
                if (!fat_rd_busy) begin
                    fifo_flush <= 1'b1;
                    wd_cnt     <= 24'd0;
                    state      <= S_TBL;
                end else if (wd_cnt == WD_MAX) begin
                    fifo_flush  <= 1'b1;
                    last_err    <= 4'd7;
                    err_cnt_r   <= err_cnt_r + 16'd1;
                    load_done_r <= 1'b1;
                    load_ok_r   <= 1'b0;

                    wd_cnt      <= 24'd0;
                    state       <= S_READY;
                end
            end

            S_TBL: begin
                fat_tbl_idx   <= cur_frame;
                fat_tbl_start <= 1'b1;
                state         <= S_TBLW;
            end
            S_TBLW: begin
                if (wd_cnt != WD_MAX) wd_cnt <= wd_cnt + 24'd1;
                if (fat_tbl_done) begin
                    if (fat_tbl_ok && (fat_tbl_bytes != 32'd0) &&
                        (fat_tbl_bytes <= 16'hFFFF)) begin
                        cur_bytes  <= fat_tbl_bytes[15:0];
                        fifo_flush <= 1'b1;
                        state      <= S_START;
                    end else begin
                        last_err  <= 4'd4;
                        err_cnt_r <= err_cnt_r + 16'd1;
                        load_done_r <= 1'b1;
                        load_ok_r   <= 1'b0;
                        fifo_flush  <= 1'b1;
                        state       <= S_READY;
                    end
                end else if (wd_cnt == WD_MAX) begin

                    fifo_flush  <= 1'b1;
                    last_err    <= 4'd4;
                    err_cnt_r   <= err_cnt_r + 16'd1;
                    load_done_r <= 1'b1;
                    load_ok_r   <= 1'b0;
                    state       <= S_READY;
                end
            end

            S_START: begin
                dec_start   <= 1'b1;
                fat_rd_off  <= fat_payload_off + acc_off;
                fat_rd_len  <= cur_bytes;
                fat_rd_start<= 1'b1;
                drain       <= 1'b0;
                dec_done_l  <= 1'b0;
                rd_done_l   <= 1'b0;
                rd_fail_l   <= 1'b0;
                dbg_hdr_cnt  <= 2'd0;
                dbg_dump_cnt <= 4'd0;
                dbg_hdr0     <= 8'd0;
                dbg_hdr1     <= 8'd0;
                dbg_dump_r   <= 112'd0;
                fail_rst_l   <= 4'd0;
                acc_cnt      <= 32'd0;
                state       <= S_DEC;
            end

            S_DEC: begin
                if (wd_cnt != WD_MAX) wd_cnt <= wd_cnt + 24'd1;
                if (fifo_push) begin
                    acc_cnt <= acc_cnt + 32'd1;

                end
                if (dec_done)    dec_done_l <= 1'b1;
                if (fat_rd_done) rd_done_l  <= 1'b1;
                if (fat_rd_fail) rd_fail_l  <= 1'b1;
                if (dec_done_l || rd_fail_l || (dec_err != 4'd0)) begin
                    abort_err  <= (dec_err != 4'd0) ? dec_err :
                                  (rd_fail_l ? {1'b0, fat_rd_err[2:0]} : 4'd8);
                    fail_rst_l <= lite_rst;
                    dec_kill   <= 1'b1;
                    drain      <= 1'b1;
                    fifo_flush <= 1'b1;
                    wd_cnt     <= 24'd0;
                    state      <= S_DRAIN;
                end else if (wd_cnt == WD_MAX) begin

                    dec_kill    <= 1'b1;
                    abort_err   <= 4'd6;
                    drain       <= 1'b1;
                    fifo_flush  <= 1'b1;
                    wd_cnt      <= 24'd0;
                    state       <= S_DRAIN;
                end
            end

            S_DRAIN: begin
                if (wd_cnt != WD_MAX) wd_cnt <= wd_cnt + 24'd1;
                if (fat_rd_done) rd_done_l <= 1'b1;
                if (fat_rd_fail) rd_fail_l <= 1'b1;
                if ((rd_done_l || rd_fail_l) && !fat_rd_busy) begin
                    dec_kill    <= 1'b1;
                    drain       <= 1'b0;
                    fifo_flush  <= 1'b1;
                    load_done_r <= 1'b1;
                    load_ok_r   <= dec_done_l && !rd_fail_l && (dec_err == 4'd0);

                    cur_frame <= nf_idx;
                    acc_off   <= nf_off;
                    if (rd_fail_l) begin
                        last_err  <= {1'b0, fat_rd_err[2:0]};
                        if (err_cnt_r != 16'hFFFF)
                            err_cnt_r <= err_cnt_r + 16'd1;
                    end else if (dec_err != 4'd0) begin
                        last_err  <= dec_err;
                        if (err_cnt_r != 16'hFFFF)
                            err_cnt_r <= err_cnt_r + 16'd1;
                    end else if (!dec_done_l && (dec_err == 4'd0)) begin
                        last_err  <= abort_err;
                        if (err_cnt_r != 16'hFFFF)
                            err_cnt_r <= err_cnt_r + 16'd1;
                    end
                    wd_cnt      <= 24'd0;
                    if (cur_last && (prog_total > 8'd1)) begin

                        want_idx    <= next_prog;
                        switching   <= 1'b1;
                        sw_try      <= 8'd0;
                        load_busy_r <= 1'b1;
                        scanning    <= 1'b0;
                        state       <= S_FIND;
                    end else begin
                        state       <= S_READY;
                    end
                end else if (wd_cnt == WD_MAX) begin
                    drain       <= 1'b0;
                    last_err    <= 4'd6;
                    err_cnt_r   <= err_cnt_r + 16'd1;
                    load_done_r <= 1'b1;
                    load_ok_r   <= 1'b0;

                    cur_frame   <= nf_idx;
                    acc_off     <= nf_off;
                    wd_cnt      <= 24'd0;
                    if (cur_last && (prog_total > 8'd1)) begin
                        want_idx    <= next_prog;
                        switching   <= 1'b1;
                        sw_try      <= 8'd0;
                        load_busy_r <= 1'b1;
                        scanning    <= 1'b0;
                        state       <= S_FIND;
                    end else begin
                        state       <= S_READY;
                    end
                end
            end

            S_SK: begin
                if (fat_rd_busy) begin
                    state <= S_SK;
                end else if (sk_idx == sk_tgt) begin
                    cur_frame   <= sk_tgt;
                    acc_off     <= sk_sum;
                    load_done_r <= 1'b1;
                    load_ok_r   <= 1'b0;
                    wd_cnt      <= 24'd0;
                    state       <= S_READY;
                end else begin
                    fat_tbl_idx   <= sk_idx;
                    fat_tbl_start <= 1'b1;
                    wd_cnt        <= 24'd0;
                    state         <= S_SKW;
                end
            end

            S_SKW: begin
                if (wd_cnt != WD_MAX) wd_cnt <= wd_cnt + 24'd1;
                if (fat_tbl_done) begin
                    if (fat_tbl_ok && (fat_tbl_bytes != 32'd0)) begin
                        sk_sum <= sk_sum + fat_tbl_bytes;
                        sk_idx <= sk_idx + 16'd1;
                        state  <= S_SK;
                    end else begin
                        last_err  <= 4'd4;
                        err_cnt_r <= err_cnt_r + 16'd1;
                        state     <= S_READY;
                    end
                end else if (wd_cnt == WD_MAX) begin
                    last_err    <= 4'd4;
                    err_cnt_r   <= err_cnt_r + 16'd1;
                    load_done_r <= 1'b1;
                    load_ok_r   <= 1'b0;
                    wd_cnt      <= 24'd0;
                    state       <= S_READY;
                end
            end

            S_WAIT: begin
                load_busy_r <= 1'b0;
                if (wait_cnt == RETRY_WAIT) begin
                    wait_cnt      <= 24'd0;
                    media_ready_r <= 1'b0;
                    state         <= S_INIT;
                end else begin
                    wait_cnt <= wait_cnt + 24'd1;
                end
            end

            default: state <= S_BOOT;
            endcase
        end
    end

    wire [15:0] st1h   = 16'd1 << state;
    wire [15:0] lrst1h = 16'd1 << lite_rst;
    wire [15:0] cst1h  = 16'd1 << lite_cst;

    wire [127:0] live_rec = {
        st1h,
        lrst1h,
        cst1h[3:0],
        ip_dbg,
        acc_cnt[15:0],
        cur_bytes,
        cur_frame[7:0],
        last_err,
        lite_err,
        err_cnt_r[15:0],
        card_state,
        card_r1,
        3'd0, dec_err
    };

    assign dbg_tag  = 8'd0;
    assign dbg_snap = live_rec;

endmodule
