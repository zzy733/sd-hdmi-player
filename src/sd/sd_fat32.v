`timescale 1ns / 1ps

module sd_fat32 #(
    parameter [31:0] START_LBA    = 32'd0,
    parameter [87:0] DEFAULT_NAME = {"IMG     ", "BIN"},
    parameter integer MAX_MULTI   = 64,
    parameter integer FIFO_AW     = 13
)(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        find_start,
    input  wire [87:0] find_name,
    output reg         find_busy,
    output reg         find_done,
    output reg         find_ok,
    output reg  [3:0]  find_err,
    output reg  [31:0] file_size,
    output reg  [31:0] file_lba,
    output reg  [31:0] file_cluster,
    output reg         file_contig,

    output reg         hdr_valid,
    output reg  [3:0]  hdr_err,
    output reg  [7:0]  media_ver,
    output reg  [7:0]  media_codec,
    output reg  [15:0] media_w,
    output reg  [15:0] media_h,
    output reg  [15:0] media_nframes,
    output reg  [31:0] hdr_bytes,
    output reg  [31:0] payload_off,

    input  wire        tbl_start,
    input  wire [15:0] tbl_idx,
    output reg         tbl_busy,
    output reg         tbl_done,
    output reg         tbl_ok,
    output reg  [31:0] tbl_bytes,

    input  wire        rd_start,
    input  wire [31:0] rd_off,
    input  wire [31:0] rd_len,
    input  wire        rd_byte_rdy,
    output reg         rd_busy,
    output reg         rd_done,
    output reg         rd_fail,
    output reg  [3:0]  rd_err,
    output wire [7:0]  rd_byte,
    output wire        rd_byte_en,

    output reg         sd_rd_start,
    output reg  [31:0] sd_rd_sector,
    output reg  [15:0] sd_rd_count,
    input  wire        sd_rd_done,
    input  wire        sd_rd_fail,
    input  wire [7:0]  sd_rd_data,
    input  wire        sd_rd_valid
);

    localparam [2:0]
        SINK_NONE = 3'd0,
        SINK_HEAD = 3'd1,
        SINK_DIR  = 3'd2,
        SINK_FAT  = 3'd3,
        SINK_OUT  = 3'd4,
        SINK_TBL  = 3'd5;

    localparam [4:0]
        S_IDLE       = 5'd0,

        S_F_SEC0     = 5'd1,
        S_F_SEC0_W   = 5'd2,
        S_F_BPB      = 5'd3,
        S_F_ROOT     = 5'd4,
        S_F_ROOT_W   = 5'd5,
        S_F_ROOT_N   = 5'd6,
        S_F_CC_SETUP = 5'd7,
        S_F_CC_W     = 5'd8,
        S_F_HDR      = 5'd9,
        S_F_HDR_W    = 5'd10,
        S_F_FIN      = 5'd11,

        S_FAT_LOOK   = 5'd12,
        S_FAT_W      = 5'd13,
        S_FAT_GOT    = 5'd14,

        S_D_SETUP    = 5'd16,
        S_D_SKIP     = 5'd17,
        S_D_SKIP_N   = 5'd18,
        S_D_SEC      = 5'd19,
        S_D_W        = 5'd20,
        S_D_ADV      = 5'd21,
        S_D_CLUS     = 5'd22,
        S_D_CLUS_N   = 5'd23,
        S_D_FIN      = 5'd24,
        S_T_SETUP    = 5'd25;

    reg         req_go;
    reg  [31:0] rq_lba;
    reg  [15:0] rq_cnt;
    reg  [2:0]  rq_sink;
    reg  [8:0]  rq_skip;
    reg  [31:0] rq_keep;

    reg         req_busy;
    reg         req_done;
    reg         req_fail;

    reg  [8:0]  rx_cnt;
    reg  [8:0]  skip_cnt;
    reg  [31:0] keep_cnt;

    reg  [511:0] head_win;
    reg  [15:0]  sig;
    reg  [31:0]  mbr_lba;
    reg  [255:0] dir_win;

    reg          dir_end;
    reg          dir_found;
    reg  [31:0]  dir_clus;
    reg  [31:0]  dir_size;

    reg  [31:0]  fat_buf [0:127];
    reg  [31:0]  fat_word;
    reg  [31:0]  fat_sec_lba;
    reg          fat_sec_ok;
    reg  [31:0]  tbl_sh;

    reg  [7:0]   fifo [0:(1<<FIFO_AW)-1];

    localparam integer FIFO_BURST_SEC  = ((1 << FIFO_AW) - 576) >> 9;
    localparam integer FIFO_SPACE_LIMIT = (1 << FIFO_AW) - 576;
    reg  [23:0]  fifo_wait;
    reg  [FIFO_AW:0] wptr, rptr;
    wire [FIFO_AW:0] fifo_level = wptr - rptr;
    reg          fifo_ovf;

    assign rd_byte    = fifo[rptr[FIFO_AW-1:0]];
    assign rd_byte_en = (wptr != rptr);

    reg  [31:0] vol_lba;
    reg  [31:0] fat_lba;
    reg  [31:0] data_start;
    reg  [31:0] spc;
    reg  [3:0]  clus_shift;
    reg  [31:0] rootclus;
    reg  [31:0] clus_bytes;

    reg  [87:0] nm_r;
    reg         mbr_tried;
    reg  [31:0] cur_clus, dir_sec, cc_clus;
    reg         cc_contig;

    reg  [31:0] rd_off_l, rd_len_l;
    reg  [31:0] rd_rem;
    reg  [31:0] rd_lba;
    reg  [31:0] rd_sec_left;
    reg  [8:0]  rd_intra;
    reg  [31:0] rd_clus;
    reg  [31:0] rd_skip;
    reg  [31:0] rd_dv;
    reg         op_tbl;

    reg  [31:0] fq_clus, fq_next;
    reg         fq_eoc, fq_done, fq_err;
    reg  [4:0]  fq_ret;

    reg  [4:0]  st;

`define HB(i) head_win[(511-8*(i)) : (504-8*(i))]
`define DW(i) dir_win[(255-8*(i)) : (248-8*(i))]

    wire [7:0] bp_bps_l  = `HB(11);
    wire [7:0] bp_bps_h  = `HB(12);
    wire [7:0] bp_spc    = `HB(13);
    wire [7:0] bp_rsvd_l = `HB(14);
    wire [7:0] bp_rsvd_h = `HB(15);
    wire [7:0] bp_nfats  = `HB(16);
    wire [7:0] bp_rootec_l = `HB(17);
    wire [7:0] bp_rootec_h = `HB(18);
    wire [7:0] bp_fsz0   = `HB(36);
    wire [7:0] bp_fsz1   = `HB(37);
    wire [7:0] bp_fsz2   = `HB(38);
    wire [7:0] bp_fsz3   = `HB(39);
    wire [7:0] bp_rc0    = `HB(44);
    wire [7:0] bp_rc1    = `HB(45);
    wire [7:0] bp_rc2    = `HB(46);
    wire [7:0] bp_rc3    = `HB(47);
    wire [7:0] bp_jmp0   = `HB(0);

    wire [7:0] hd_m0 = `HB(0), hd_m1 = `HB(1), hd_m2 = `HB(2), hd_m3 = `HB(3);
    wire [7:0] hd_ver = `HB(4), hd_codec = `HB(5);
    wire [7:0] hd_wl = `HB(6),  hd_wh = `HB(7);
    wire [7:0] hd_hl = `HB(8),  hd_hh = `HB(9);
    wire [7:0] hd_nl = `HB(10), hd_nh = `HB(11);

    wire [31:0] bp_fatsz  = {bp_fsz3, bp_fsz2, bp_fsz1, bp_fsz0};
    wire [31:0] bp_rsvd   = {16'd0, bp_rsvd_h, bp_rsvd_l};
    wire [31:0] bp_rootc  = {bp_rc3, bp_rc2, bp_rc1, bp_rc0};

    wire [255:0] dir_nx     = {dir_win[247:0], sd_rd_data};
    wire [7:0]   nx_attr    = dir_nx[167:160];
    wire [7:0]   nx_c_hi_l  = dir_nx[95:88];
    wire [7:0]   nx_c_hi_h  = dir_nx[87:80];
    wire [7:0]   nx_c_lo_l  = dir_nx[47:40];
    wire [7:0]   nx_c_lo_h  = dir_nx[39:32];
    wire [7:0]   nx_s0      = dir_nx[31:24];
    wire [7:0]   nx_s1      = dir_nx[23:16];
    wire [7:0]   nx_s2      = dir_nx[15:8];
    wire [7:0]   nx_s3      = dir_nx[7:0];

    wire name_hit =
        ((dir_nx[255:248] & 8'hDF) == (nm_r[87:80] & 8'hDF)) &&
        ((dir_nx[247:240] & 8'hDF) == (nm_r[79:72] & 8'hDF)) &&
        ((dir_nx[239:232] & 8'hDF) == (nm_r[71:64] & 8'hDF)) &&
        ((dir_nx[231:224] & 8'hDF) == (nm_r[63:56] & 8'hDF)) &&
        ((dir_nx[223:216] & 8'hDF) == (nm_r[55:48] & 8'hDF)) &&
        ((dir_nx[215:208] & 8'hDF) == (nm_r[47:40] & 8'hDF)) &&
        ((dir_nx[207:200] & 8'hDF) == (nm_r[39:32] & 8'hDF)) &&
        ((dir_nx[199:192] & 8'hDF) == (nm_r[31:24] & 8'hDF)) &&
        ((dir_nx[191:184] & 8'hDF) == (nm_r[23:16] & 8'hDF)) &&
        ((dir_nx[183:176] & 8'hDF) == (nm_r[15:8] & 8'hDF)) &&
        ((dir_nx[175:168] & 8'hDF) == (nm_r[7:0] & 8'hDF));

    function [31:0] clus_lba;
        input [31:0] c;
        begin
            clus_lba = data_start + ((c - 32'd2) << clus_shift);
        end
    endfunction

    wire [31:0] d_need = ({23'd0, rd_intra} + rd_rem + 32'd511) >> 9;
    reg  [31:0] d_nsec;
    always @* begin
        d_nsec = d_need;
        if (d_nsec > rd_sec_left)      d_nsec = rd_sec_left;
        if (d_nsec > MAX_MULTI)        d_nsec = MAX_MULTI;

        if (d_nsec > FIFO_BURST_SEC)   d_nsec = FIFO_BURST_SEC;
        if (d_nsec == 32'd0)           d_nsec = 32'd1;
    end

    wire [31:0] d_can = ((d_nsec << 9) > {23'd0, rd_intra})
                        ? ((d_nsec << 9) - {23'd0, rd_intra}) : 32'd0;

    always @(posedge clk) begin
        if (!rst_n) begin
            sd_rd_start  <= 1'b0;
            sd_rd_sector <= 32'd0;
            sd_rd_count  <= 16'd1;
            req_busy     <= 1'b0;
            req_done     <= 1'b0;
            req_fail     <= 1'b0;
            rx_cnt       <= 9'd0;
            skip_cnt     <= 9'd0;
            keep_cnt     <= 32'd0;
            head_win     <= 512'd0;
            sig          <= 16'd0;
            mbr_lba      <= 32'd0;
            dir_win      <= 256'd0;
            dir_end      <= 1'b0;
            dir_found    <= 1'b0;
            dir_clus     <= 32'd0;
            dir_size     <= 32'd0;
            fat_word     <= 32'd0;
            fat_sec_lba  <= 32'd0;
            fat_sec_ok   <= 1'b0;
            tbl_sh       <= 32'd0;
            wptr         <= {(FIFO_AW+1){1'b0}};
            rptr         <= {(FIFO_AW+1){1'b0}};
            fifo_ovf     <= 1'b0;
        end else begin
            req_done <= 1'b0;

            if (req_go) begin
                sd_rd_start  <= 1'b1;
                sd_rd_sector <= rq_lba;
                sd_rd_count  <= (rq_cnt == 16'd0) ? 16'd1 : rq_cnt;
                req_busy     <= 1'b1;
                req_fail     <= 1'b0;
                rx_cnt       <= 9'd0;
                skip_cnt     <= rq_skip;
                keep_cnt     <= rq_keep;
                dir_win      <= 256'd0;
                head_win     <= 512'd0;
                sig          <= 16'd0;
                mbr_lba      <= 32'd0;
                if (rq_sink == SINK_DIR) begin
                    dir_end   <= 1'b0;
                    dir_found <= 1'b0;
                end
                if (rq_sink == SINK_TBL) tbl_sh <= 32'd0;
            end else begin
                sd_rd_start <= 1'b0;
            end

            if (req_busy && sd_rd_valid) begin
                rx_cnt <= (rx_cnt == 9'd511) ? 9'd0 : (rx_cnt + 9'd1);
                case (rq_sink)
                SINK_HEAD: begin
                    if (rx_cnt < 9'd64) head_win <= {head_win[503:0], sd_rd_data};
                    if (rx_cnt >= 9'd510) sig <= {sd_rd_data, sig[15:8]};
                    if (rx_cnt >= 9'd454 && rx_cnt <= 9'd457)
                        mbr_lba <= {sd_rd_data, mbr_lba[31:8]};
                end
                SINK_DIR: begin
                    dir_win <= dir_nx;
                    if (rx_cnt[4:0] == 5'd31) begin
                        if (dir_nx[255:248] == 8'h00) begin
                            dir_end <= 1'b1;
                        end else if (dir_nx[255:248] != 8'hE5) begin
                            if (nx_attr == 8'h0F) begin

                            end else if (nx_attr[3]) begin

                            end else if (!dir_found && name_hit) begin
                                dir_found <= 1'b1;
                                dir_clus  <= {nx_c_hi_h, nx_c_hi_l, nx_c_lo_h, nx_c_lo_l};
                                dir_size  <= {nx_s3, nx_s2, nx_s1, nx_s0};
                            end
                        end
                    end
                end
                SINK_FAT: begin
                    fat_word <= {sd_rd_data, fat_word[31:8]};

                    if (rx_cnt[1:0] == 2'd3)
                        fat_buf[rx_cnt[8:2]] <= {sd_rd_data, fat_word[31:8]};
                end
                SINK_OUT: begin
                    if (skip_cnt != 9'd0) begin
                        skip_cnt <= skip_cnt - 9'd1;
                    end else if (keep_cnt != 32'd0) begin
                        keep_cnt <= keep_cnt - 32'd1;
                        if ((wptr - rptr) != (1<<FIFO_AW)) begin
                            fifo[wptr[FIFO_AW-1:0]] <= sd_rd_data;
                            wptr <= wptr + 1'b1;
                        end else begin
                            if (!fifo_ovf)
                                $display("[ovf] t=%0t lvl=%0d keep=%0d nsec=%0d lba=%0d",
                                         $time, wptr - rptr, keep_cnt, rq_cnt, rq_lba);
                            fifo_ovf <= 1'b1;
                        end
                    end
                end
                SINK_TBL: begin
                    if (skip_cnt != 9'd0) begin
                        skip_cnt <= skip_cnt - 9'd1;
                    end else if (keep_cnt != 32'd0) begin
                        keep_cnt <= keep_cnt - 32'd1;
                        tbl_sh   <= {sd_rd_data, tbl_sh[31:8]};
                    end
                end
                default: ;
                endcase
            end

            if (req_busy && (sd_rd_done || sd_rd_fail)) begin
                req_busy <= 1'b0;
                req_done <= 1'b1;
                req_fail <= sd_rd_fail;
                if (rq_sink == SINK_FAT) begin
                    fat_sec_lba <= rq_lba;
                    fat_sec_ok  <= 1'b1;
                end
            end

            if (rd_byte_en && rd_byte_rdy) rptr <= rptr + 1'b1;
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            st            <= S_IDLE;
            req_go        <= 1'b0;
            rq_lba        <= 32'd0;
            rq_cnt        <= 16'd1;
            rq_sink       <= SINK_NONE;
            rq_skip       <= 9'd0;
            rq_keep       <= 32'd0;
            find_busy     <= 1'b0;
            find_done     <= 1'b0;
            find_ok       <= 1'b0;
            find_err      <= 4'd0;
            file_size     <= 32'd0;
            file_lba      <= 32'd0;
            file_cluster  <= 32'd0;
            file_contig   <= 1'b0;
            hdr_valid     <= 1'b0;
            hdr_err       <= 4'd0;
            media_ver     <= 8'd0;
            media_codec   <= 8'd0;
            media_w       <= 16'd0;
            media_h       <= 16'd0;
            media_nframes <= 16'd0;
            hdr_bytes     <= 32'd0;
            payload_off   <= 32'd0;
            tbl_busy      <= 1'b0;
            tbl_done      <= 1'b0;
            tbl_ok        <= 1'b0;
            tbl_bytes     <= 32'd0;
            rd_busy       <= 1'b0;
            rd_done       <= 1'b0;
            rd_fail       <= 1'b0;
            rd_err        <= 4'd0;
            vol_lba       <= 32'd0;
            fat_lba       <= 32'd0;
            data_start    <= 32'd0;
            spc           <= 32'd0;
            clus_shift    <= 4'd0;
            rootclus      <= 32'd0;
            clus_bytes    <= 32'd0;
            nm_r          <= 88'd0;
            mbr_tried     <= 1'b0;
            cur_clus      <= 32'd0;
            dir_sec       <= 32'd0;
            cc_clus       <= 32'd0;
            cc_contig     <= 1'b1;
            rd_off_l      <= 32'd0;
            rd_len_l      <= 32'd0;
            rd_rem        <= 32'd0;
            rd_lba        <= 32'd0;
            rd_sec_left   <= 32'd0;
            rd_intra      <= 9'd0;
            rd_clus       <= 32'd0;
            rd_skip       <= 32'd0;
            rd_dv         <= 32'd0;
            fifo_wait     <= 24'd16_000_000;
            op_tbl        <= 1'b0;
            fq_clus       <= 32'd0;
            fq_next       <= 32'd0;
            fq_eoc        <= 1'b0;
            fq_done       <= 1'b0;
            fq_err        <= 1'b0;
            fq_ret        <= S_IDLE;
        end else begin
            req_go    <= 1'b0;
            find_done <= 1'b0;
            tbl_done  <= 1'b0;
            rd_done   <= 1'b0;

            case (st)

            S_IDLE: begin
                if (find_start) begin
                    find_busy     <= 1'b1;
                    find_ok       <= 1'b0;
                    find_err      <= 4'd0;
                    hdr_valid     <= 1'b0;
                    hdr_err       <= 4'd0;
                    media_ver     <= 8'd0;
                    media_codec   <= 8'd0;
                    media_w       <= 16'd0;
                    media_h       <= 16'd0;
                    media_nframes <= 16'd0;
                    hdr_bytes     <= 32'd0;
                    payload_off   <= 32'd0;
                    nm_r          <= (find_name == 88'd0) ? DEFAULT_NAME : find_name;
                    vol_lba       <= START_LBA;
                    mbr_tried     <= 1'b0;
                    st            <= S_F_SEC0;
                end else if (tbl_start) begin
                    if (!hdr_valid) begin
                        tbl_done  <= 1'b1;
                        tbl_ok    <= 1'b0;
                        tbl_bytes <= 32'd0;
                    end else begin
                        tbl_busy <= 1'b1;
                        tbl_ok   <= 1'b0;
                        st       <= S_T_SETUP;
                    end
                end else if (rd_start) begin
                    rd_busy  <= 1'b1;
                    rd_fail  <= 1'b0;
                    rd_err   <= 4'd0;
                    rd_off_l <= rd_off;
                    rd_len_l <= rd_len;
                    op_tbl   <= 1'b0;
                    st       <= S_D_SETUP;
                end
            end

            S_F_SEC0: begin
                rq_lba  <= vol_lba;
                rq_cnt  <= 16'd1;
                rq_sink <= SINK_HEAD;
                rq_skip <= 9'd0;
                rq_keep <= 32'd0;
                req_go  <= 1'b1;
                st      <= S_F_SEC0_W;
            end

            S_F_SEC0_W: begin
                if (req_done) begin
                    if (req_fail) begin
                        find_err <= 4'd1;
                        st       <= S_F_FIN;
                    end else if ({bp_bps_h, bp_bps_l} == 16'd512 &&
                                 bp_spc != 8'd0 &&
                                 (bp_spc & (bp_spc - 8'd1)) == 8'd0 &&
                                 bp_rootec_l == 8'd0 && bp_rootec_h == 8'd0 &&
                                 bp_fatsz != 32'd0) begin

                        st <= S_F_BPB;
                    end else if (!mbr_tried && sig == 16'hAA55) begin

                        vol_lba   <= mbr_lba;
                        mbr_tried <= 1'b1;
                        st        <= S_F_SEC0;
                    end else begin
                        find_err <= 4'd2;
                        st       <= S_F_FIN;
                    end
                end
            end

            S_F_BPB: begin
                spc        <= {24'd0, bp_spc};
                clus_shift <= (bp_spc == 8'd1)  ? 4'd0 :
                              (bp_spc == 8'd2)  ? 4'd1 :
                              (bp_spc == 8'd4)  ? 4'd2 :
                              (bp_spc == 8'd8)  ? 4'd3 :
                              (bp_spc == 8'd16) ? 4'd4 :
                              (bp_spc == 8'd32) ? 4'd5 :
                              (bp_spc == 8'd64) ? 4'd6 : 4'd7;
                clus_bytes <= {23'd0, bp_spc} << 9;
                rootclus   <= bp_rootc;
                fat_lba    <= vol_lba + bp_rsvd;

                data_start <= vol_lba + bp_rsvd
                            + ((bp_nfats == 8'd1) ? bp_fatsz :
                               (bp_nfats == 8'd2) ? (bp_fatsz << 1) :
                               (bp_nfats == 8'd3) ? ((bp_fatsz << 1) + bp_fatsz) :
                                                    (bp_fatsz << 2));
                cur_clus   <= bp_rootc;
                dir_sec    <= 32'd0;
                st         <= S_F_ROOT;
            end

            S_F_ROOT: begin
                rq_lba  <= clus_lba(cur_clus) + dir_sec;
                rq_cnt  <= 16'd1;
                rq_sink <= SINK_DIR;
                rq_skip <= 9'd0;
                rq_keep <= 32'd0;
                req_go  <= 1'b1;
                st      <= S_F_ROOT_W;
            end

            S_F_ROOT_W: begin
                if (req_done) begin
                    if (req_fail) begin
                        find_err <= 4'd1;
                        st       <= S_F_FIN;
                    end else if (dir_found) begin
                        file_cluster <= dir_clus;
                        file_size    <= dir_size;
                        file_lba     <= clus_lba(dir_clus);
                        cc_clus      <= dir_clus;
                        cc_contig    <= 1'b1;
                        st           <= S_F_CC_SETUP;
                    end else if (dir_end) begin
                        find_err <= 4'd3;
                        st       <= S_F_FIN;
                    end else if ((dir_sec + 32'd1) >= spc) begin
                        fq_clus <= cur_clus;
                        fq_ret  <= S_F_ROOT_N;
                        st      <= S_FAT_LOOK;
                    end else begin
                        dir_sec <= dir_sec + 32'd1;
                        st      <= S_F_ROOT;
                    end
                end
            end

            S_F_ROOT_N: begin
                if (fq_err) begin
                    find_err <= 4'd4;
                    st       <= S_F_FIN;
                end else if (fq_eoc) begin
                    find_err <= 4'd3;
                    st       <= S_F_FIN;
                end else begin
                    cur_clus <= fq_next;
                    dir_sec  <= 32'd0;
                    st       <= S_F_ROOT;
                end
            end

            S_F_CC_SETUP: begin
                fq_clus <= cc_clus;
                fq_ret  <= S_F_CC_W;
                st      <= S_FAT_LOOK;
            end

            S_F_CC_W: begin
                if (fq_err) begin
                    file_contig <= 1'b0;
                    st          <= S_F_HDR;
                end else if (fq_eoc) begin
                    file_contig <= cc_contig;
                    st          <= S_F_HDR;
                end else if (fq_next != (cc_clus + 32'd1)) begin
                    file_contig <= 1'b0;
                    st          <= S_F_HDR;
                end else begin
                    cc_clus <= fq_next;
                    fq_clus <= fq_next;
                    fq_ret  <= S_F_CC_W;
                    st      <= S_FAT_LOOK;
                end
            end

            S_F_HDR: begin
                rq_lba  <= file_lba;
                rq_cnt  <= 16'd1;
                rq_sink <= SINK_HEAD;
                rq_skip <= 9'd0;
                rq_keep <= 32'd0;
                req_go  <= 1'b1;
                st      <= S_F_HDR_W;
            end

            S_F_HDR_W: begin
                if (req_done) begin
                    if (req_fail) begin
                        hdr_valid   <= 1'b0;
                        hdr_err     <= 4'd1;
                        payload_off <= 32'd0;
                    end else if (hd_m0 == "D" && hd_m1 == "1" && hd_m2 == "4" && hd_m3 == "M") begin
                        hdr_valid     <= 1'b1;
                        media_ver     <= hd_ver;
                        media_codec   <= hd_codec;
                        media_w       <= {hd_wh, hd_wl};
                        media_h       <= {hd_hh, hd_hl};
                        media_nframes <= {hd_nh, hd_nl};
                        hdr_bytes     <= 32'd18 + ({16'd0, hd_nh, hd_nl} << 2);
                        payload_off   <= 32'd18 + ({16'd0, hd_nh, hd_nl} << 2);
                        if ({hd_nh, hd_nl} == 16'd0) begin
                            hdr_err <= 4'd1;
                        end else if ({hd_wh, hd_wl} == 16'd0 ||
                                     {hd_hh, hd_hl} == 16'd0) begin
                            hdr_err <= 4'd2;
                        end else if ((32'd18 + ({16'd0, hd_nh, hd_nl} << 2)) > file_size) begin
                            hdr_err <= 4'd1;
                        end else begin
                            hdr_err <= 4'd0;
                        end
                    end else begin
                        hdr_valid   <= 1'b0;
                        hdr_err     <= 4'd0;
                        media_codec <= 8'd0;
                        payload_off <= 32'd0;
                    end
                    st <= S_F_FIN;
                end
            end

            S_F_FIN: begin
                find_busy <= 1'b0;
                find_done <= 1'b1;
                find_ok   <= (find_err == 4'd0);
                st        <= S_IDLE;
            end

            S_FAT_LOOK: begin
                fq_err <= 1'b0;
                if (fat_sec_ok && fat_sec_lba == (fat_lba + (fq_clus >> 7))) begin
                    st      <= S_FAT_GOT;
                end else begin
                    rq_lba  <= fat_lba + (fq_clus >> 7);
                    rq_cnt  <= 16'd1;
                    rq_sink <= SINK_FAT;
                    rq_skip <= 9'd0;
                    rq_keep <= 32'd0;
                    req_go  <= 1'b1;
                    st      <= S_FAT_W;
                end
            end

            S_FAT_W: begin
                if (req_done) begin
                    if (req_fail) begin
                        fq_err <= 1'b1;
                        st     <= fq_ret;
                    end else begin
                            st      <= S_FAT_GOT;
                    end
                end
            end

            S_FAT_GOT: begin
                fq_next <= fat_buf[fq_clus[6:0]];
                fq_eoc  <= ((fat_buf[fq_clus[6:0]] & 32'h0FFF_FFFF) >= 32'h0FFF_FFF7);
                fq_done <= 1'b1;
                st      <= fq_ret;
            end

            S_T_SETUP: begin
                rd_off_l <= 32'd14 + ({16'd0, tbl_idx} << 2);
                rd_len_l <= 32'd4;
                op_tbl   <= 1'b1;
                rd_fail  <= 1'b0;
                rd_err   <= 4'd0;
                st       <= S_D_SETUP;
            end

            S_D_SETUP: begin
                if (file_size == 32'd0 || rd_off_l >= file_size ||
                    (op_tbl && rd_off_l >= hdr_bytes)) begin
                    rd_fail <= 1'b1;
                    rd_err  <= 4'd2;
                    st      <= S_D_FIN;
                end else begin
                    rd_rem   <= ((rd_off_l + rd_len_l) > file_size) ? (file_size - rd_off_l)
                                                                    : rd_len_l;
                    rd_intra <= rd_off_l[8:0];
                    if (file_contig) begin
                        rd_lba      <= file_lba + (rd_off_l >> 9);

                        rd_sec_left <= (((file_size - rd_off_l) + {23'd0, rd_off_l[8:0]})
                                        + 32'd511) >> 9;
                        st          <= S_D_SEC;
                    end else begin
                        rd_clus <= file_cluster;
                        rd_skip <= rd_off_l;
                        st      <= S_D_SKIP;
                    end
                end
            end

            S_D_SKIP: begin
                if (rd_skip >= clus_bytes) begin
                    fq_clus <= rd_clus;
                    fq_ret  <= S_D_SKIP_N;
                    st      <= S_FAT_LOOK;
                end else begin
                    rd_intra    <= rd_skip[8:0];
                    rd_lba      <= clus_lba(rd_clus) + (rd_skip >> 9);
                    rd_sec_left <= spc - (rd_skip >> 9);
                    rd_rem      <= ((rd_off_l + rd_len_l) > file_size) ? (file_size - rd_off_l)
                                                                       : rd_len_l;
                    st          <= S_D_SEC;
                end
            end

            S_D_SKIP_N: begin
                if (fq_err || fq_eoc) begin
                    rd_fail <= 1'b1;
                    rd_err  <= 4'd2;
                    st      <= S_D_FIN;
                end else begin
                    rd_clus <= fq_next;
                    rd_skip <= rd_skip - clus_bytes;
                    st      <= S_D_SKIP;
                end
            end

            S_D_SEC: begin

                if (fifo_level > (((FIFO_SPACE_LIMIT > (d_nsec << 9))
                                    ? (FIFO_SPACE_LIMIT - (d_nsec << 9)) : 0))) begin
                    if (fifo_wait != 24'd0) begin
                        fifo_wait <= fifo_wait - 24'd1;
                    end else begin

                        rd_fail <= 1'b1;
                        rd_err  <= 4'd4;
                        st      <= S_D_FIN;
                    end
                end else begin
                    fifo_wait <= 24'd16_000_000;
                    rq_lba  <= rd_lba;
                    rq_cnt  <= d_nsec[15:0];
                    rq_sink <= (op_tbl ? SINK_TBL : SINK_OUT);
                    rq_skip <= rd_intra;
                    rq_keep <= (rd_rem < d_can) ? rd_rem : d_can;
                    rd_dv   <= (rd_rem < d_can) ? rd_rem : d_can;
                    req_go  <= 1'b1;
                    st      <= S_D_W;
                end
            end

            S_D_W: begin
                if (req_done) begin
                    if (req_fail) begin
                        rd_fail <= 1'b1;
                        rd_err  <= 4'd1;
                        st      <= S_D_FIN;
                    end else begin
                        st <= S_D_ADV;
                    end
                end
            end

            S_D_ADV: begin
                if (rd_rem <= rd_dv) begin
                    rd_rem <= 32'd0;
                    st     <= S_D_FIN;
                end else begin
                    rd_rem      <= rd_rem - rd_dv;
                    rd_lba      <= rd_lba + {19'd0, d_nsec[15:0]};
                    rd_sec_left <= rd_sec_left - d_nsec;
                    rd_intra    <= 9'd0;
                    if (d_nsec >= rd_sec_left) begin
                        if (file_contig) begin
                            rd_fail <= 1'b1;
                            rd_err  <= 4'd2;
                            st      <= S_D_FIN;
                        end else begin
                            st <= S_D_CLUS;
                        end
                    end else begin
                        st <= S_D_SEC;
                    end
                end
            end

            S_D_CLUS: begin
                fq_clus <= rd_clus;
                fq_ret  <= S_D_CLUS_N;
                st      <= S_FAT_LOOK;
            end

            S_D_CLUS_N: begin
                if (fq_err || fq_eoc) begin
                    rd_fail <= 1'b1;
                    rd_err  <= 4'd2;
                    st      <= S_D_FIN;
                end else begin
                    rd_clus     <= fq_next;
                    rd_lba      <= clus_lba(fq_next);
                    rd_sec_left <= spc;
                    st          <= S_D_SEC;
                end
            end

            S_D_FIN: begin
                if (op_tbl) begin
                    tbl_busy  <= 1'b0;
                    tbl_done  <= 1'b1;
                    tbl_ok    <= (rd_err == 4'd0 && !rd_fail);
                    tbl_bytes <= tbl_sh;
                    op_tbl    <= 1'b0;
                    rd_fail   <= 1'b0;
                    rd_err    <= 4'd0;
                    st        <= S_IDLE;
                end else if (rd_fail) begin
                    rd_busy <= 1'b0;
                    rd_done <= 1'b1;
                    st      <= S_IDLE;
                end else if (wptr == rptr) begin

                    rd_busy <= 1'b0;
                    rd_done <= 1'b1;
                    if (fifo_ovf) begin
                        rd_fail <= 1'b1;
                        rd_err  <= 4'd3;
                    end
                    st      <= S_IDLE;
                end
            end

            default: st <= S_IDLE;
            endcase
        end
    end

`undef HB
`undef DW

endmodule
