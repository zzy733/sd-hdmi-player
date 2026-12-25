`timescale 1ns/1ps

module sd_media_source #(
    parameter integer NIMG    = 4,
    parameter integer IMG_W   = 640,
    parameter integer IMG_H   = 480,
    parameter integer FIFO_AW = 10,
    parameter integer AUDIO_WATCHDOG = 24_000_000,
    parameter integer RETRY_DELAY = 2_400_000,
    parameter integer TRACK_BY_SLOT = 0,
    parameter integer EN_AV   = 1
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        card_ready,
    input  wire        picture_mode,
    input  wire        playback_drained,
    output reg         av_unavailable,
    output wire        av_lowres,

    output wire        sd_start,
    output wire [31:0] sd_sector,
    output wire [15:0] sd_count,
    input  wire        sd_done,
    input  wire        sd_fail,
    input  wire        sd_valid,
    input  wire [7:0]  sd_data,

    output reg         img_cmd,
    output reg  [7:0]  img_cmd_byte,
    output reg         img_byte_valid,
    output reg  [7:0]  img_byte_data,

    output wire [31:0] pcm_data,
    output wire        pcm_valid,
    input  wire        pcm_ready,

    output reg         load_active,
    output wire [15:0] dbg_bytes,
    output reg  [3:0]  error,
    output reg  [3:0]  debug_state,
    input wire [2:0] track_slot,
    output reg stream_flush,
    output reg stream_eof,
    output wire [2:0] active_track,
    output wire using_fallback,
    output reg [7:0] loaded_images,

    output wire        av_on,
    output wire [15:0] av_spf,
    output wire        av_frame_done
);

    reg in_img_phase;

    reg         find_start;
    reg  [87:0] find_name;
    wire        find_done, find_ok, hdr_valid;
    wire [31:0] file_size;
    reg         rd_start;
    reg  [31:0] rd_off, rd_len;
    wire        rd_busy, rd_done, rd_fail;
    wire [7:0]  rd_byte;
    wire        rd_byte_en;
    wire [15:0] fifo_free;

    sd_file_lite #(.RAW_STREAM(1), .BURST_MAX(1), .FIFO_AW(FIFO_AW)) files (
        .clk          (clk),
        .rst_n        (rst_n),
        .find_start   (find_start),
        .find_name    (find_name),
        .find_done    (find_done),
        .find_ok      (find_ok),
        .file_size    (file_size),
        .hdr_valid    (hdr_valid),
        .tbl_start    (1'b0),
        .tbl_idx      (16'd0),
        .rd_start     (rd_start),
        .rd_off       (rd_off),
        .rd_len       (rd_len),
        .rd_byte_rdy  (in_img_phase | (fifo_free >= 16'd512)),
        .fifo_free    (fifo_free),
        .rd_busy      (rd_busy),
        .rd_done      (rd_done),
        .rd_fail      (rd_fail),
        .rd_byte      (rd_byte),
        .rd_byte_en   (rd_byte_en),
        .sd_rd_start  (sd_start),
        .sd_rd_sector (sd_sector),
        .sd_rd_count  (sd_count),
        .sd_rd_done   (sd_done),
        .sd_rd_fail   (sd_fail),
        .sd_rd_valid  (sd_valid),
        .sd_rd_data   (sd_data)
    );

    reg [4:0] state;
    reg playback_drained_meta,playback_drained_sync;
    always @(posedge clk or negedge rst_n)begin
        if(!rst_n)begin playback_drained_meta<=0;playback_drained_sync<=0;end
        else begin playback_drained_meta<=playback_drained;playback_drained_sync<=playback_drained_meta;end
    end
    wire av_engine_rst_n=rst_n && state!=5'd22;
    reg        av_mode;
    reg        av_start;
    reg [23:0] av_timer;
    reg        av_a_drop;

    wire       av_hdr_done, av_hdr_bad;
    wire [15:0] av_w, av_h, av_frames, av_vslice, av_aslice, av_apairs, av_slices;
    wire [31:0] av_soff, av_slen;
    wire        av_pal_we;
    wire [7:0]  av_pal_addr;
    wire [15:0] av_pal_data;
    wire [7:0]  av_v_byte;
    wire        av_v_vld, av_v_fsop, av_v_flast;
    wire [15:0] av_v_fidx;
    wire [7:0]  av_a_byte;
    wire        av_a_vld;
    wire        av_eof;
    wire [3:0]  av_err;

    wire        av_img_cmd, av_img_bvalid;
    wire [7:0]  av_img_cmd_byte, av_img_byte;
    wire [15:0] av_frames_done;
    wire [2:0]  av_wr_slot;
    wire        av_v_ovf;

    assign av_on = av_mode;
    assign av_lowres = av_w==16'd160 && av_h==16'd120;

    av_demux u_av_demux (
        .clk          (clk),
        .rst_n        (av_engine_rst_n),
        .start        (av_start),
        .b_valid      (rd_byte_en),
        .b_byte       (rd_byte),
        .hdr_done     (av_hdr_done),
        .hdr_bad      (av_hdr_bad),
        .h_w          (av_w),
        .h_h          (av_h),
        .h_spf        (av_spf),
        .h_frames     (av_frames),
        .h_stream_off (av_soff),
        .h_stream_len (av_slen),
        .h_vslice     (av_vslice),
        .h_aslice     (av_aslice),
        .h_apairs     (av_apairs),
        .h_slices     (av_slices),
        .pal_we       (av_pal_we),
        .pal_addr     (av_pal_addr),
        .pal_data     (av_pal_data),
        .v_byte       (av_v_byte),
        .v_vld        (av_v_vld),
        .v_fsop       (av_v_fsop),
        .v_flast      (av_v_flast),
        .v_fidx       (av_v_fidx),
        .a_byte       (av_a_byte),
        .a_vld        (av_a_vld),
        .stream_end   (av_eof),
        .err          (av_err)
    );

    av_vid_out #(.SLOT_BASE(4), .RING(3)) u_av_vid (
        .clk         (clk),
        .rst_n       (av_engine_rst_n),
        .en          (av_mode),
        .v_vld       (av_v_vld),
        .v_byte      (av_v_byte),
        .v_fsop      (av_v_fsop),
        .v_flast     (av_v_flast),
        .h_w         (av_w),
        .h_h         (av_h),
        .pal_we      (av_pal_we),
        .pal_addr    (av_pal_addr),
        .pal_data    (av_pal_data),
        .img_cmd     (av_img_cmd),
        .img_cmd_byte(av_img_cmd_byte),
        .img_bvalid  (av_img_bvalid),
        .img_byte    (av_img_byte),
        .frame_done  (av_frame_done),
        .frames_done (av_frames_done),
        .wr_slot     (av_wr_slot),
        .ovf         (av_v_ovf)
    );

    reg  [7:0] pic_name_hi;
    wire [87:0] pic_name = {"PIC", pic_name_hi, "    ", "BIN"};
    wire [87:0] wav_name = {"AUDIO   ", "WAV"};
    wire [87:0] av_name  = {"MOVIE   ", "AVM"};
    reg [2:0] selected_track;
    reg fallback_used, audio_phase_started, find_pending;
    wire [7:0] track_digit = 8'd48 + {5'd0,selected_track};
    wire [87:0] track_name = {"AUDIO",track_digit,"  WAV"};
    assign active_track = selected_track;
    assign using_fallback = fallback_used;

    reg audio_mode;

    localparam [4:0] S_IDLE  = 5'd0,
                     S_IFIND = 5'd1,
                     S_IWAIT = 5'd2,
                     S_IBEG  = 5'd3,
                     S_IREAD = 5'd4,
                     S_AFIND = 5'd5,
                     S_AREAD = 5'd6,
                     S_IGAP  = 5'd7,
                     S_APREP = 5'd8, S_AREQ = 5'd9, S_AWAIT = 5'd10,
                     S_ACOMMIT = 5'd11, S_ADRAIN = 5'd12,
                     S_RETRY = 5'd13, S_RECOVER = 5'd14, S_APOP = 5'd15,

                     S_AVFIND = 5'd16, S_AVCHK = 5'd17, S_AVGO = 5'd18,
                     S_AVREAD = 5'd19, S_AVRST = 5'd20,
                     S_AVDRAIN = 5'd21, S_AVRESET = 5'd22;

    localparam [31:0] IMG_BYTES = IMG_W * IMG_H * 2;

    wire        fifo_valid;
    wire [7:0]  fifo_byte;
    wire        fifo_ready;
    wire [FIFO_AW:0] level;
    reg         flush, parser_start, parser_reset;
    reg [31:0] audio_timer;
    reg [9:0] stage_count, commit_idx, chunk_len;
    (* ram_style="block", syn_ramstyle="block_ram" *) reg [7:0] stage_mem [0:511];
    reg [7:0] stage_q;
    wire stage_push = state == S_ACOMMIT;

    wire        av_fifo_push = av_mode && av_a_vld;
    wire        fifo_push    = stage_push | av_fifo_push;
    wire [7:0]  fifo_in_byte = av_fifo_push ? av_a_byte : stage_q;
    wire fifo_in_ready;
    always @(posedge clk) begin
        if (state == S_AWAIT && rd_byte_en && stage_count < 512)
            stage_mem[stage_count[8:0]] <= rd_byte;
        stage_q <= stage_mem[commit_idx[8:0]];
    end
    wire        parser_busy, parser_done;
    wire [3:0]  parser_error;
    wire signed [15:0] left, right;

    assign pcm_data = {left, right};

    byte_fifo #(.AW(FIFO_AW)) bytes (
        .clk       (clk),
        .rst_n     (rst_n),
        .flush     (flush),
        .in_byte   (fifo_in_byte),
        .in_valid  (fifo_push),
        .in_ready  (fifo_in_ready),
        .out_byte  (fifo_byte),
        .out_valid (fifo_valid),
        .out_ready (fifo_ready),
        .level     (level),
        .near_full ()
    );

    assign fifo_free = (audio_mode || av_mode) ? ((16'd1 << FIFO_AW) - {2'b00, level})
                                               : 16'd1024;

    wav_pcm_parser parser (
        .clk          (clk),
        .rst_n        (rst_n && !parser_reset),
        .start        (parser_start),
        .byte_data    (fifo_byte),
        .byte_valid   (fifo_valid && audio_mode),
        .byte_ready   (fifo_ready),
        .stream_end   (state == S_ADRAIN && level == 0 && !fifo_valid),
        .sample_valid (pcm_valid),
        .sample_ready (pcm_ready),
        .left         (left),
        .right        (right),
        .mono         (),
        .sample_count (),
        .busy         (parser_busy),
        .done         (parser_done),
        .error        (parser_error)
    );

    reg [3:0]  img_idx;
    reg [3:0]  beg_ph;
    reg [31:0] img_off;
    reg [31:0] wav_off;
    reg [31:0] wav_end;
        reg [31:0] byte_total;
    reg [1:0]  retry;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= S_IDLE;
            selected_track <= 0;
            fallback_used <= 0;
            audio_phase_started <= 0;
            find_pending <= 0;
            stream_flush <= 1;
            stream_eof <= 0;
            audio_timer <= 0; stage_count <= 0; commit_idx <= 0; chunk_len <= 0;
            img_idx        <= 4'd0;
            loaded_images <= 0;
            beg_ph         <= 4'd0;
            img_off        <= 32'd0;
            wav_off        <= 32'd0;
            wav_end        <= 32'd0;
            retry          <= 2'd0;
            byte_total     <= 32'd0;
            find_start     <= 1'b0;
            find_name      <= 88'd0;
            pic_name_hi    <= "0";
            rd_start       <= 1'b0;
            rd_off         <= 32'd0;
            rd_len         <= 32'd0;
            flush          <= 1'b0;
            parser_start   <= 1'b0;
            parser_reset <= 1'b0;
            audio_mode     <= 1'b0;
            img_cmd        <= 1'b0;
            img_cmd_byte   <= 8'd0;
            img_byte_valid <= 1'b0;
            img_byte_data  <= 8'd0;
            error          <= 4'd0;
            debug_state    <= 4'd0;
            in_img_phase   <= 1'b0;
            load_active    <= 1'b0;
            av_mode        <= 1'b0;
            av_unavailable <= 1'b0;
            av_start       <= 1'b0;
            av_timer       <= 24'd0;
            av_a_drop      <= 1'b0;
        end else begin
            find_start     <= 1'b0;
            rd_start       <= 1'b0;
            flush          <= 1'b0;
            parser_start   <= 1'b0;
            img_cmd        <= 1'b0;
            img_byte_valid <= 1'b0;
            av_start       <= 1'b0;
            debug_state    <= state[3:0];
            if(find_done) find_pending <= 0;

            if (rd_byte_en) byte_total <= byte_total + 32'd1;

            case (state)
                S_IDLE: if (card_ready) begin
                    img_idx   <= 4'd0;
                    img_off   <= 32'd0;

                    state     <= (EN_AV != 0 && picture_mode !== 1'b1) ? S_AVFIND : S_IFIND;
                end

                S_IFIND: begin
                    in_img_phase <= 1'b1;
                    if (img_idx < NIMG) begin
                        find_name  <= pic_name;
                        find_start <= 1'b1;
                        state      <= S_IWAIT;
                    end else begin
                        audio_phase_started <= 1;
                        if(TRACK_BY_SLOT) selected_track <= track_slot;
                        state <= S_AFIND;
                    end
                end

                S_IWAIT: begin
                    if (find_done) begin
                        if (find_ok && hdr_valid && file_size >= IMG_BYTES) begin
                            img_off  <= 32'd0;
                            beg_ph   <= 4'd0;
                            state    <= S_IBEG;
                        end else begin
                            img_idx     <= img_idx + 4'd1;
                            pic_name_hi <= pic_name_hi + 8'd1;
                            state       <= S_IFIND;
                        end
                    end
                end

                S_IBEG: begin
                    load_active <= 1'b1;
                    case (beg_ph)
                        4'd0: begin img_cmd <= 1'b1; img_cmd_byte <= 8'h30; beg_ph <= 4'd1; end
                        4'd1: beg_ph <= 4'd2;
                        4'd2: begin img_byte_valid <= 1'b1; img_byte_data <= {4'd0, img_idx};   beg_ph <= 4'd3; end
                        4'd3: begin img_byte_valid <= 1'b1; img_byte_data <= IMG_W[7:0];       beg_ph <= 4'd4; end
                        4'd4: begin img_byte_valid <= 1'b1; img_byte_data <= {5'd0, IMG_W[10:8]}; beg_ph <= 4'd5; end
                        4'd5: begin img_byte_valid <= 1'b1; img_byte_data <= IMG_H[7:0];       beg_ph <= 4'd6; end
                        4'd6: begin img_byte_valid <= 1'b1; img_byte_data <= {5'd0, IMG_H[10:8]}; beg_ph <= 4'd7; end
                        4'd7: begin img_cmd <= 1'b1; img_cmd_byte <= 8'h31; beg_ph <= 4'd8; end
                        4'd8: beg_ph <= 4'd9;
                        4'd9: begin
                            rd_off   <= 32'd0;
                            rd_len   <= 32'd512;
                            rd_start <= 1'b1;
                            state    <= S_IREAD;
                        end
                        default: beg_ph <= 4'd9;
                    endcase
                end

                S_IREAD: begin
                    load_active <= 1'b1;
                    if (rd_byte_en) begin
                        img_byte_valid <= 1'b1;

                        img_byte_data  <= rd_byte;
                    end
                    if (rd_done) begin
                        if (rd_fail) begin
                            error <= 4'd2;

                            if (retry < 2) begin
                                retry <= retry + 1'b1;
                                img_off <= 0;
                                beg_ph <= 0;
                                state <= S_IBEG;
                            end else begin
                                retry <= 0;
                                img_idx <= img_idx + 1'b1;
                                pic_name_hi <= pic_name_hi + 1'b1;
                                state <= S_IFIND;
                            end
                        end else if (img_off + 32'd512 >= IMG_BYTES) begin
                            loaded_images[img_idx[2:0]] <= 1;
                            retry <= 2'd0;

                            img_idx     <= img_idx + 4'd1;
                            pic_name_hi <= pic_name_hi + 8'd1;
                            img_off     <= 32'd0;
                            state       <= S_IFIND;
                        end else begin
                            img_off  <= img_off + 32'd512;
                            rd_off   <= img_off + 32'd512;
                            rd_len   <= 32'd512;
                            rd_start <= 1'b1;
                        end
                    end
                end

                S_AFIND: begin
                    stream_flush <= 1;
                    stream_eof <= 0;
                    load_active <= 1'b0;
                    in_img_phase <= 1'b0;
                    audio_mode <= 1'b0;
                    parser_reset <= 1'b1;
                    flush <= 1'b1;
                    audio_timer <= 0;
                    retry <= 0;
                    if (!rd_busy && !find_pending) begin
                        find_name <= (TRACK_BY_SLOT && !fallback_used) ? track_name : wav_name;
                        find_start <= 1'b1;
                        find_pending <= 1;
                        state <= S_AREAD;
                    end
                end
                S_AREAD: if (find_done) begin
                    if (find_ok && hdr_valid && file_size >= 44) begin
                        wav_end <= file_size;
                        wav_off <= 0;
                        state <= S_APREP;
                    end else if(TRACK_BY_SLOT && !fallback_used) begin
                        fallback_used <= 1;
                        state <= S_AFIND;
                    end else begin
                        error <= 3;
                        audio_timer <= 0;
                        state <= S_RETRY;
                    end
                end
                S_APREP: begin
                    stream_flush <= 0;

                    parser_reset <= 0;
                    parser_start <= 1;
                    audio_mode <= 1;
                    error <= 0;
                    audio_timer <= 0;
                    state <= S_AREQ;
                end
                S_AREQ: if (!rd_busy) begin
                    rd_off <= wav_off;
                    rd_len <= (wav_end - wav_off >= 512) ? 512 : wav_end - wav_off;
                    chunk_len <= (wav_end - wav_off >= 512) ? 512 : wav_end - wav_off;
                    stage_count <= 0;
                    rd_start <= 1;
                    state <= S_AWAIT;
                end
                S_AWAIT: begin
                    if (rd_byte_en) stage_count <= stage_count + 1'b1;
                    if (rd_done) begin
                        if (rd_fail || stage_count != chunk_len) begin

                            if (retry < 2) begin retry <= retry + 1'b1; state <= S_AREQ; end
                            else begin error <= 2; state <= S_RECOVER; end
                        end else begin
                            retry <= 0;
                            commit_idx <= 0;
                            state <= S_APOP;
                        end
                    end
                end
                S_APOP: state <= S_ACOMMIT;
                S_ACOMMIT: if (fifo_in_ready) begin
                    if (commit_idx + 1'b1 == chunk_len) begin
                        wav_off <= wav_off + chunk_len;
                        if (wav_off + chunk_len >= wav_end) state <= S_ADRAIN;
                        else state <= S_AREQ;
                    end else begin
                        commit_idx <= commit_idx + 1'b1;
                        state <= S_APOP;
                    end
                end
                S_ADRAIN: if (parser_done) begin
                    if (parser_error != 0) begin error <= 4; state <= S_RECOVER; end
                    else if(TRACK_BY_SLOT) stream_eof <= 1;
                    else state <= S_RECOVER;
                end
                S_RECOVER: begin
                    stream_flush <= 1;
                    stream_eof <= 0;

                    audio_mode <= 0;
                    parser_reset <= 1;
                    flush <= 1;
                    audio_timer <= 0;
                    if (!rd_busy && !find_pending) state <= S_AFIND;
                end
                S_RETRY: begin
                    if (audio_timer >= RETRY_DELAY) begin audio_timer <= 0; state <= S_AFIND; end
                    else audio_timer <= audio_timer + 1'b1;
                end

                S_AVFIND: begin
                    load_active  <= 1'b0;
                    in_img_phase <= 1'b0;
                    audio_mode   <= 1'b0;
                    av_mode      <= 1'b0;
                    parser_reset <= 1'b1;
                    flush        <= 1'b1;
                    stream_flush <= 1'b1;
                    stream_eof   <= 0;
                    if (!rd_busy && !find_pending) begin
                        find_name    <= av_name;
                        find_start   <= 1'b1;
                        find_pending <= 1;
                        state        <= S_AVCHK;
                    end
                end

                S_AVCHK: if (find_done) begin
                    if (find_ok && hdr_valid && file_size >= 32'd2048) begin
                        error <= 4'd0;
                        state <= S_AVGO;
                    end else begin

                        av_unavailable <= 1'b1;
                        img_idx       <= 4'd0;
                        img_off       <= 32'd0;
                        pic_name_hi   <= "0";
                        loaded_images <= 8'd0;
                        state         <= S_IFIND;
                    end
                end

                S_AVGO: begin
                    stream_flush <= 1'b0;
                    parser_reset <= 1'b0;
                    parser_start <= 1'b1;
                    audio_mode   <= 1'b1;
                    av_mode      <= 1'b1;
                    av_start     <= 1'b1;
                    rd_off       <= 32'd0;
                    rd_len       <= file_size;
                    rd_start     <= 1'b1;
                    state        <= S_AVREAD;
                end

                S_AVREAD: begin
                    if (av_a_vld && !fifo_in_ready) av_a_drop <= 1'b1;

                    if (av_hdr_done && av_hdr_bad) begin
                        error         <= 4'd7;
                        av_mode       <= 1'b0;
                        audio_mode    <= 1'b0;
                        stream_flush  <= 1'b1;
                        parser_reset  <= 1'b1;
                        img_idx       <= 4'd0;
                        img_off       <= 32'd0;
                        pic_name_hi   <= "0";
                        loaded_images <= 8'd0;
                        state         <= S_IFIND;
                    end else if (rd_done) begin
                        if (rd_fail) begin
                            error    <= 4'd6;
                            av_mode  <= 1'b0;
                            av_timer <= 24'd0;
                            state    <= S_AVRST;
                        end else begin
                            state <= S_AVDRAIN;
                        end
                    end
                end

                S_AVDRAIN: begin
                    if(!parser_busy)begin
                        stream_eof<=1;
                        if(playback_drained_sync===1'b1)begin
                            stream_flush<=1;stream_eof<=0;audio_mode<=0;
                            parser_reset<=1;flush<=1;av_mode<=0;av_timer<=0;
                            state<=S_AVRESET;
                        end
                    end
                end
                S_AVRESET: begin
                    stream_flush<=1;stream_eof<=0;audio_mode<=0;
                    parser_reset<=1;flush<=1;av_mode<=0;
                    if(av_timer==63)begin av_timer<=0;state<=S_AVGO;end
                    else av_timer<=av_timer+1'b1;
                end
                S_AVRST: begin
                    av_mode <= 1'b0;
                    if (av_timer >= RETRY_DELAY) begin
                        av_timer <= 24'd0;
                        state    <= S_AVFIND;
                    end else begin
                        av_timer <= av_timer + 1'b1;
                    end
                end

                default: state <= S_IDLE;
            endcase

            if (!stream_eof && (state == S_AREQ || state == S_AWAIT || state == S_APOP ||
                state == S_ACOMMIT || state == S_ADRAIN)) begin
                if ((pcm_valid && pcm_ready) || !pcm_ready) audio_timer <= 0;
                else if (audio_timer >= AUDIO_WATCHDOG) begin
                    error <= 5; state <= S_RECOVER; audio_timer <= 0;
                end else audio_timer <= audio_timer + 1'b1;
                if (parser_done && state != S_ADRAIN) begin
                    if (parser_error != 0) begin error <= 4; state <= S_RECOVER; end

                    else if(TRACK_BY_SLOT) begin stream_eof <= 1; state <= S_ADRAIN; end
                    else state <= S_RECOVER;
                end
            end

            if(TRACK_BY_SLOT && audio_phase_started && track_slot!=selected_track) begin
                selected_track <= track_slot;
                fallback_used <= 0;
                stream_flush <= 1;
                stream_eof <= 0;
                audio_mode <= 0;
                parser_reset <= 1;
                flush <= 1;
                audio_timer <= 0;
                state <= S_RECOVER;
            end

            if (av_mode) begin
                img_cmd        <= av_img_cmd;
                img_cmd_byte   <= av_img_cmd_byte;
                img_byte_valid <= av_img_bvalid;
                img_byte_data  <= av_img_byte;
                if (av_hdr_bad || (av_err != 4'd0)) begin error <= 4'd7;av_unavailable<=1;end
                else if (av_v_ovf)                  error <= 4'd8;
            end
        end
    end

    assign dbg_bytes = byte_total[25:10];

endmodule
