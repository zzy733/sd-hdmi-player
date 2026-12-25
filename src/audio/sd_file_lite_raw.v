`timescale 1ns / 1ps

module sd_file_lite #(
    parameter integer RAW_STREAM = 0,
    parameter integer RAW_JPEG = 0,
    parameter [31:0] START_LBA    = 32'd0,
    parameter [87:0] DEFAULT_NAME = {"IMG     ", "BIN"},
    parameter integer MAX_MULTI   = 64,
    parameter integer FIFO_AW     = 13,
    parameter integer BURST_MAX   = 16
) (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        find_start,
    input  wire [87:0] find_name,
    output reg         find_busy,
    output reg         find_done,
    output reg         find_ok,
    output reg  [3:0]  find_err,

    output reg  [31:0] file_size,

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
    input  wire [15:0] fifo_free,
    output reg         rd_busy,
    output reg         rd_done,
    output reg         rd_fail,
    output reg  [3:0]  rd_err,
    output wire [3:0]  dbg_rst,
    output wire [3:0]  dbg_fst,
    output wire [1:0]  dbg_cst,
    output wire [15:0] dbg_clus,
    output wire [7:0]  dbg_walk,
    output wire [3:0]  dbg_er,
    output wire [95:0] dbg_geo16,
    output wire [9:0]  dbg_geo,
    output reg  [7:0]  rd_byte,
    output reg         rd_byte_en,

    output wire        sd_rd_start,
    output reg  [31:0] sd_rd_sector,
    output reg  [15:0] sd_rd_count,
    input  wire        sd_rd_done,
    input  wire        sd_rd_fail,
    input  wire [7:0]  sd_rd_data,
    input  wire        sd_rd_valid
);

    localparam [1:0] C_IDLE = 2'd0, C_GO = 2'd1, C_RUN = 2'd2;

    reg  [1:0]  cst;
    reg         f_req, t_req, r_req;
    reg  [31:0] f_lba, t_lba, r_lba;
    reg  [15:0] f_nsec, t_nsec, r_nsec;
    reg         op_done;
    reg         op_fail;

    assign sd_rd_start = (cst == C_GO);

    wire        op_req  = f_req | t_req | r_req;
    wire [31:0] op_lba  = f_req ? f_lba  : t_req ? t_lba  : r_lba;
    wire [15:0] op_nsec = f_req ? f_nsec : t_req ? t_nsec : r_nsec;

    reg        pend;
    reg [31:0] p_lba;
    reg [15:0] p_nsec;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cst     <= C_IDLE;
            op_done <= 1'b0;
            op_fail <= 1'b0;
            pend    <= 1'b0;
            p_lba   <= 32'd0;
            p_nsec  <= 16'd0;
        end else begin
            op_done <= 1'b0;
            op_fail <= 1'b0;

            if (op_req && (cst != C_IDLE)) begin
                pend   <= 1'b1;
                p_lba  <= op_lba;
                p_nsec <= op_nsec;
            end
            case (cst)
            C_IDLE: if (op_req) begin
                sd_rd_sector <= op_lba;
                sd_rd_count  <= op_nsec;
                cst          <= C_GO;
            end else if (pend) begin
                sd_rd_sector <= p_lba;
                sd_rd_count  <= p_nsec;
                pend         <= 1'b0;
                cst          <= C_GO;
            end
            C_GO:    cst <= C_RUN;
            C_RUN: begin
                if (sd_rd_fail) begin
                    op_fail <= 1'b1;
                    cst     <= C_IDLE;
                end else if (sd_rd_done) begin
                    op_done <= 1'b1;
                    cst     <= C_IDLE;
                end
            end
            default: cst <= C_IDLE;
            endcase
        end
    end

    reg [8:0] rx;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx <= 9'd0;
        end else if (op_req) begin
            rx <= 9'd0;
        end else if (sd_rd_valid) begin
            rx <= (rx == 9'd511) ? 9'd0 : (rx + 9'd1);
        end
    end

    reg  [31:0] bpb_lba;
    reg  [31:0] fat_lba;
    reg  [31:0] data_lba;
    reg  [31:0] root_clus;
    reg  [31:0] first_clus;
    reg  [7:0]  spc;
    reg  [3:0]  spc_lg;

    reg  [31:0] bpb_bps;
    reg  [31:0] bpb_rsvd;
    reg  [31:0] bpb_fatsz;
    reg  [7:0]  bpb_nfat;
    reg  [15:0] s0_sig;
    reg  [31:0] s0_part_lba;

    function [31:0] clus_lba_f;
        input [31:0] c;
        input [3:0]  lg;
        input [31:0] d;
        begin
            clus_lba_f = d + ((c - 32'd2) << lg);
        end
    endfunction

    localparam [2:0]
        CAP_NONE = 3'd0,
        CAP_BPB  = 3'd1,
        CAP_DIR  = 3'd2,
        CAP_FAT  = 3'd3,
        CAP_HDR  = 3'd4,
        CAP_TBL  = 3'd5;

    reg  [2:0]   cap;
    reg  [9:0]   cap_idx;
    reg  [31:0]  cap_dw;
    reg  [255:0] dir_e;
    reg          dir_chk;
    reg  [127:0] hw;

    reg  [2:0]  f_cap_s, t_cap_s, r_cap_s;
    reg  [9:0]  f_cap_i, t_cap_i, r_cap_i;
    wire [2:0]  cap_sel   = f_req ? f_cap_s : t_req ? t_cap_s : r_req ? r_cap_s : CAP_NONE;
    wire [9:0]  cap_sel_i = f_req ? f_cap_i : t_req ? t_cap_i : r_cap_i;
    wire        cap_set   = f_req | t_req | r_req;

    wire [31:0] fat_next = {cap_dw[7:0], cap_dw[15:8], cap_dw[23:16], cap_dw[31:24]};

    (* ram_style = "block" *) (* syn_ramstyle = "block_ram" *)
    reg [31:0] fat_mem [0:127];
    reg [31:0] fat_tag;
    reg        fat_hit;
    reg [6:0]  fw_i;
    reg [1:0]  fw_b;
    reg [23:0] fw_acc;
    reg        lk_en;
    reg [6:0]  lk_idx;
    reg [31:0] fat_q;

    always @(posedge clk) begin
        if (lk_en) fat_q <= fat_mem[lk_idx];
    end
    wire [31:0] fat_swap = {fat_q[7:0], fat_q[15:8], fat_q[23:16], fat_q[31:24]};

    wire cap4 = ((cap == CAP_FAT) || (cap == CAP_TBL)) &&
                (rx >= cap_idx[8:0]) && (rx < (cap_idx[8:0] + 9'd4));

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) dir_chk <= 1'b0;
        else        dir_chk <= sd_rd_valid && (cap == CAP_DIR) && (rx[4:0] == 5'd31);

        if (!rst_n) begin
            cap    <= CAP_NONE;
            cap_idx<= 10'd0;
            cap_dw <= 32'd0;
            dir_e  <= 256'd0;
            hw     <= 128'd0;
            bpb_bps     <= 32'd0;
            bpb_rsvd    <= 32'd0;
            bpb_fatsz   <= 32'd0;
            bpb_nfat    <= 8'd0;
            spc         <= 8'd0;
            root_clus   <= 32'd0;
            s0_sig      <= 16'd0;
            s0_part_lba <= 32'd0;
            fw_i        <= 7'd0;
            fw_b        <= 2'd0;
            fw_acc      <= 24'd0;
        end else begin
            if (cap_set) begin
                cap     <= cap_sel;
                cap_idx <= cap_sel_i;
                if (cap_sel == CAP_DIR) dir_e  <= 256'd0;
                if (cap_sel == CAP_HDR) hw     <= 128'd0;
                if ((cap_sel == CAP_FAT) || (cap_sel == CAP_TBL)) cap_dw <= 32'd0;
                if (cap_sel == CAP_FAT) begin fw_i <= 7'd0; fw_b <= 2'd0; end
            end else if (op_done) begin
                cap     <= CAP_NONE;
            end
            if (sd_rd_valid) begin
            if (cap == CAP_BPB) begin
                case (rx)
                9'd11:  bpb_bps[7:0]      <= sd_rd_data;
                9'd12:  bpb_bps[15:8]     <= sd_rd_data;
                9'd13:  spc               <= sd_rd_data;
                9'd14:  bpb_rsvd[7:0]     <= sd_rd_data;
                9'd15:  bpb_rsvd[15:8]    <= sd_rd_data;
                9'd16:  bpb_nfat          <= sd_rd_data;
                9'd36:  bpb_fatsz[7:0]    <= sd_rd_data;
                9'd37:  bpb_fatsz[15:8]   <= sd_rd_data;
                9'd38:  bpb_fatsz[23:16]  <= sd_rd_data;
                9'd39:  bpb_fatsz[31:24]  <= sd_rd_data;
                9'd44:  root_clus[7:0]    <= sd_rd_data;
                9'd45:  root_clus[15:8]   <= sd_rd_data;
                9'd46:  root_clus[23:16]  <= sd_rd_data;
                9'd47:  root_clus[31:24]  <= sd_rd_data;
                9'd454: s0_part_lba[7:0]  <= sd_rd_data;
                9'd455: s0_part_lba[15:8] <= sd_rd_data;
                9'd456: s0_part_lba[23:16]<= sd_rd_data;
                9'd457: s0_part_lba[31:24]<= sd_rd_data;
                9'd510: s0_sig[7:0]       <= sd_rd_data;
                9'd511: s0_sig[15:8]      <= sd_rd_data;
                default: ;
                endcase
            end else if (cap == CAP_DIR) begin
                dir_e <= {dir_e[247:0], sd_rd_data};
            end else if (cap == CAP_HDR) begin
                if (rx < 9'd16) hw <= {hw[119:0], sd_rd_data};
            end
            if (cap4) cap_dw <= {cap_dw[23:0], sd_rd_data};
            if (cap == CAP_FAT) begin
                if (fw_b == 2'd3) begin
                    fat_mem[fw_i] <= {fw_acc, sd_rd_data};
                    fw_i <= fw_i + 7'd1;
                end
                fw_b   <= fw_b + 2'd1;
                fw_acc <= {fw_acc[15:0], sd_rd_data};
            end
            end
        end
    end

    localparam [3:0]
        F_IDLE = 4'd0,
        F_S0   = 4'd1,
        F_S1   = 4'd2,
        F_DIRN = 4'd3,
        F_DIR  = 4'd4,
        F_HDR  = 4'd5,
        F_DONE = 4'd6,
        F_FAIL = 4'd7,
        F_CHK  = 4'd8;

    reg  [3:0]  fst;
    assign dbg_cst = cst;
    assign dbg_fst = fst;
    reg  [87:0] want_name;
    reg  [5:0]  dir_sec;
    reg  [31:0] dir_lba;
    reg  [7:0]  ferr;
    reg         dir_hit;
    reg  [31:0] dir_hit_clus;
    reg  [31:0] dir_hit_size;

    wire [7:0]  de_attr  = dir_e[167:160];
    wire [7:0]  de_first = dir_e[255:248];
    wire        de_live  = (de_first != 8'h00) && (de_first != 8'hE5) && (de_attr != 8'h0F);
    wire        de_hit   = de_live && (dir_e[255:168] == want_name);
    wire [15:0] de_ch    = {dir_e[87:80], dir_e[95:88]};
    wire [15:0] de_cl    = {dir_e[39:32], dir_e[47:40]};
    wire [31:0] de_size  = {dir_e[7:0], dir_e[15:8], dir_e[23:16], dir_e[31:24]};

    wire        h_magic_ok = (hw[127:120] == 8'h44) && (hw[119:112] == 8'h31) &&
                             (hw[111:104] == 8'h34) && (hw[103:96] == 8'h4D);
    wire [7:0]  h_ver   = hw[95:88];
    wire [7:0]  h_codec = hw[87:80];
    wire [15:0] h_w     = {hw[71:64], hw[79:72]};
    wire [15:0] h_h     = {hw[55:48], hw[63:56]};
    wire [15:0] h_n     = {hw[39:32], hw[47:40]};

    wire [3:0] spc_lg_nxt = (spc[7]) ? 4'd7 : (spc[6]) ? 4'd6 : (spc[5]) ? 4'd5 :
                            (spc[4]) ? 4'd4 : (spc[3]) ? 4'd3 : (spc[2]) ? 4'd2 :
                            (spc[1]) ? 4'd1 : 4'd0;

    wire bpb_bad = (bpb_bps != 32'd512) || (spc == 8'd0) || (bpb_fatsz == 32'd0) ||
                   (root_clus < 32'd2);
    wire s0_has_part = (s0_sig == 16'hAA55) && (s0_part_lba != 32'd0) &&
                       (s0_part_lba != 32'hFFFF_FFFF) && (s0_part_lba < 32'h0100_0000);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fst       <= F_IDLE;
            find_busy <= 1'b0;
            find_done <= 1'b0;
            find_ok   <= 1'b0;
            find_err  <= 4'd0;
            file_size <= 32'd0;
            hdr_valid <= 1'b0;
            hdr_err   <= 4'd0;
            media_ver <= 8'd0;
            media_codec <= 8'd0;
            media_w   <= 16'd0;
            media_h   <= 16'd0;
            media_nframes <= 16'd0;
            hdr_bytes <= 32'd0;
            payload_off <= 32'd0;
            f_req    <= 1'b0;
            f_cap_s  <= CAP_NONE;
            f_cap_i  <= 10'd0;
            f_lba    <= 32'd0;
            f_nsec   <= 16'd0;
            want_name <= 88'd0;
            dir_sec   <= 6'd0;
            dir_lba   <= 32'd0;
            dir_hit   <= 1'b0;
            dir_hit_clus <= 32'd0;
            dir_hit_size <= 32'd0;
            ferr      <= 8'd0;
            bpb_lba   <= 32'd0;
            fat_lba   <= 32'd0;
            data_lba  <= 32'd0;
            spc_lg    <= 4'd0;
            first_clus<= 32'd0;
        end else begin
            f_req    <= 1'b0;
            find_done <= 1'b0;

            case (fst)
            F_IDLE: begin
                find_busy <= 1'b0;
                f_cap_s       <= CAP_NONE;
                if (find_start) begin

                    dir_hit <= 1'b0;
                    dir_hit_clus <= 32'd0;
                    dir_hit_size <= 32'd0;
                    find_busy <= 1'b1;
                    find_ok   <= 1'b0;
                    find_err  <= 4'd0;
                    hdr_valid <= 1'b0;
                    ferr      <= 8'd0;
                    want_name <= (find_name == 88'd0) ? DEFAULT_NAME : find_name;
                    f_cap_s       <= CAP_BPB;
                    f_lba    <= START_LBA;
                    f_nsec   <= 16'd1;
                    f_req    <= 1'b1;
                    fst       <= F_S0;
                end
            end
            F_S0: begin
                if (op_fail) begin ferr <= 8'd1; fst <= F_FAIL; end
                else if (op_done) begin
                    if (!bpb_bad) begin
                        bpb_lba <= START_LBA;
                        fst     <= F_CHK;
                    end else if (s0_has_part) begin
                        bpb_lba <= s0_part_lba;
                        f_cap_s     <= CAP_BPB;
                        f_lba  <= s0_part_lba;
                        f_nsec <= 16'd1;
                        f_req  <= 1'b1;
                        fst     <= F_S1;
                    end else begin
                        ferr <= 8'd2; fst <= F_FAIL;
                    end
                end
            end
            F_S1: begin
                if (op_fail) begin ferr <= 8'd1; fst <= F_FAIL; end
                else if (op_done) begin
                    if (bpb_bad) begin ferr <= 8'd2; fst <= F_FAIL; end
                    else fst <= F_CHK;
                end
            end
            F_CHK: begin
                f_cap_s      <= CAP_NONE;
                spc_lg   <= spc_lg_nxt;
                fat_lba  <= bpb_lba + bpb_rsvd;
                data_lba <= bpb_lba + bpb_rsvd + (bpb_fatsz * bpb_nfat);
                dir_sec  <= 6'd0;
                dir_lba  <= clus_lba_f(root_clus, spc_lg_nxt, bpb_lba + bpb_rsvd +
                                       (bpb_fatsz * bpb_nfat));
                fst      <= F_DIRN;
            end
            F_DIRN: begin
                if (dir_sec >= 6'd32) begin
                    ferr <= 8'd3; fst <= F_FAIL;
                end else begin
                    f_cap_s     <= CAP_DIR;

                    f_lba  <= dir_lba;
                    f_nsec <= 16'd1;
                    f_req  <= 1'b1;
                    fst     <= F_DIR;
                end
            end
            F_DIR: begin
                if (op_fail) begin ferr <= 8'd3; fst <= F_FAIL; end
                else begin
`ifdef LITE_DBG
                    if (dir_chk)
                        $display("[lite] dirent n=%c%c%c%c%c%c%c%c%c%c%c attr=%02x hit=%0b clus=%0d size=%0d",
                                 dir_e[255:248], dir_e[247:240], dir_e[239:232], dir_e[231:224],
                                 dir_e[223:216], dir_e[215:208], dir_e[207:200], dir_e[199:192],
                                 dir_e[191:184], dir_e[183:176], dir_e[175:168], dir_e[167:160],
                                 de_hit, {de_ch, de_cl}, de_size);
`endif
                    if (dir_chk && de_hit && !dir_hit) begin
                        dir_hit      <= 1'b1;
                        dir_hit_clus <= {de_ch, de_cl};
                        dir_hit_size <= de_size;
                    end
                    if (op_done) begin
                        f_cap_s <= CAP_NONE;
                        if (dir_hit || (dir_chk && de_hit)) begin
                            first_clus <= dir_hit ? dir_hit_clus : {de_ch, de_cl};
                            file_size  <= dir_hit ? dir_hit_size : de_size;
                            f_cap_s        <= CAP_HDR;

                            f_lba     <= clus_lba_f(dir_hit ? dir_hit_clus : {de_ch, de_cl},
                                                     spc_lg,
                                                     bpb_lba + bpb_rsvd +
                                                     (bpb_fatsz * bpb_nfat));
                            f_nsec    <= 16'd1;
                            f_req     <= 1'b1;
                            fst        <= F_HDR;
                        end else begin
                            dir_lba <= dir_lba + 32'd1;
                            dir_sec <= dir_sec + 6'd1;
                            fst     <= F_DIRN;
                        end
                    end
                end
            end
            F_HDR: begin
`ifdef LITE_DBG
                if (op_done)
                    $display("[lite] hdr first4=%c%c%c%c w=%0d h=%0d n=%0d codec=%0d b0=%02x b1=%02x b2=%02x b3=%02x",
                             hw[31:24], hw[23:16], hw[15:8], hw[7:0], h_w, h_h, h_n, h_codec,
                             hw[127:120], hw[119:112], hw[111:104], hw[103:96]);
`endif
                if (op_fail) begin ferr <= 8'd1; fst <= F_FAIL; end
                else if (op_done) begin
                    f_cap_s <= CAP_NONE;
                    if (RAW_STREAM != 0 || (RAW_JPEG != 0 && hw[127:112] == 16'hFFD8)) begin
                        media_ver <= 2; media_codec <= 2;
                        media_w <= 640; media_h <= 480; media_nframes <= 1;
                        hdr_bytes <= 0; payload_off <= 0;
                        hdr_valid <= 1; hdr_err <= 0; fst <= F_DONE;
                    end else if (!h_magic_ok || RAW_JPEG != 0) begin ferr <= 8'd4; fst <= F_FAIL; end
                    else if (h_ver != 8'd2)                begin ferr <= 8'd5; fst <= F_FAIL; end
                    else if (h_n == 16'd0)                 begin ferr <= 8'd5; fst <= F_FAIL; end
                    else if ((h_w == 16'd0) || (h_h == 16'd0)) begin ferr <= 8'd5; fst <= F_FAIL; end
                    else if (h_n > 16'd100)                begin ferr <= 8'd5; fst <= F_FAIL; end
                    else begin
                        media_ver     <= h_ver;
                        media_codec   <= h_codec;
                        media_w       <= h_w;
                        media_h       <= h_h;
                        media_nframes <= h_n;
                        hdr_bytes     <= 32'd18 + ({16'd0, h_n} << 2);
                        payload_off   <= 32'd18 + ({16'd0, h_n} << 2);
                        hdr_valid     <= 1'b1;
                        hdr_err       <= 4'd0;
                        fst           <= F_DONE;
                    end
                end
            end
            F_DONE: begin
`ifdef LITE_DBG
                $display("[lite] find ok: first=%0d size=%0d w=%0d h=%0d n=%0d codec=%0d",
                         first_clus, file_size, h_w, h_h, h_n, h_codec);
`endif
                find_busy <= 1'b0;
                find_done <= 1'b1;
                find_ok   <= 1'b1;
                fst       <= F_IDLE;
            end
            F_FAIL: begin
`ifdef LITE_DBG
                $display("[lite] find FAIL err=%0d spc=%0d bps=%0d fatsz=%0d root=%0d data=%0d dir_lba=%0d dir_sec=%0d",
                         ferr, spc, bpb_bps, bpb_fatsz, root_clus, data_lba, dir_lba, dir_sec);
`endif
                find_busy <= 1'b0;
                find_done <= 1'b1;
                find_ok   <= 1'b0;
                find_err  <= ferr[3:0];
                fst       <= F_IDLE;
            end
            default: fst <= F_IDLE;
            endcase
        end
    end

    localparam [2:0] T_IDLE = 3'd0, T_RUN = 3'd1, T_WAIT = 3'd2;

    reg [2:0]  tst;
    reg [31:0] tbl_off;
    reg [31:0] tbl_lba;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tst       <= T_IDLE;
            tbl_busy  <= 1'b0;
            tbl_done  <= 1'b0;
            tbl_ok    <= 1'b0;
            tbl_bytes <= 32'd0;
            tbl_off   <= 32'd0;
            tbl_lba   <= 32'd0;
            t_cap_s   <= CAP_NONE;
            t_cap_i   <= 10'd0;
        end else begin
            tbl_done <= 1'b0;
            t_req    <= 1'b0;
            case (tst)
            T_IDLE: if (tbl_start) begin
                tbl_busy  <= 1'b1;
                tbl_ok    <= 1'b0;
                tbl_bytes <= 32'd0;
                tbl_off   <= 32'd14 + ({16'd0, tbl_idx} << 2);
                tbl_lba   <= clus_lba_f(first_clus, spc_lg, data_lba) +
                             ((32'd14 + ({16'd0, tbl_idx} << 2)) >> 9);
                t_cap_s       <= CAP_TBL;
                t_cap_i   <= (32'd14 + ({16'd0, tbl_idx} << 2)) & 32'h1FF;
                tst       <= T_RUN;
            end
            T_RUN: begin
                t_lba  <= tbl_lba;
                t_nsec <= 16'd1;
                t_req  <= 1'b1;
                tst     <= T_WAIT;
            end
            T_WAIT: begin
`ifdef LITE_DBG
                if (op_done)
                    $display("[lite] tbl idx=%0d off=%0d lba=%0d cap=%0d cap_idx=%0d rx=%0d cap_dw=%08x bytes=%0d",
                             tbl_idx, tbl_off, tbl_lba, cap, cap_idx, rx, cap_dw,
                             {cap_dw[7:0], cap_dw[15:8], cap_dw[23:16], cap_dw[31:24]});
`endif
                if (op_fail) begin
                    tbl_busy <= 1'b0;
                    tbl_done <= 1'b1;
                    tbl_ok   <= 1'b0;
                    t_cap_s      <= CAP_NONE;
                    tst      <= T_IDLE;
                end else if (op_done) begin
                    tbl_bytes<= {cap_dw[7:0], cap_dw[15:8], cap_dw[23:16], cap_dw[31:24]};
                    tbl_busy <= 1'b0;
                    tbl_done <= 1'b1;
                    tbl_ok   <= ({cap_dw[7:0], cap_dw[15:8], cap_dw[23:16], cap_dw[31:24]} != 32'd0);
                    t_cap_s      <= CAP_NONE;
                    tst      <= T_IDLE;
                end
            end
            default: tst <= T_IDLE;
            endcase
        end
    end

    localparam [3:0]
        R_IDLE = 4'd0,
        R_SEEK = 4'd1,
        R_WALK = 4'd2,
        R_WCHK = 4'd3,
        R_ROOM = 4'd4,
        R_DATA = 4'd5,
        R_NEXT = 4'd6,
        R_NCHK = 4'd7,
        R_DONE = 4'd8,
        R_FAIL = 4'd9,
        R_WFLK = 4'd10,
        R_NFLK = 4'd11;

    reg [3:0]  rst_d;
    reg [31:0] rd_left;
    reg [31:0] pos_clus;
    reg [31:0] pos_lba;
    reg [15:0] sec_in;
    reg [8:0]  burst_skip;
    reg [31:0] pos_off;
    reg        pos_valid;
    reg [31:0] walk_n;
    reg [15:0] burst_n;
    reg [3:0]  flk;

    wire [31:0] fat_sec = fat_lba + (pos_clus >> 7);
    wire        fat_use = fat_hit && (fat_tag == fat_sec);

    wire        fifo_room  = (fifo_free >= 16'd512);
    assign dbg_rst = rst_d;
    assign dbg_clus = pos_clus[15:0];
    assign dbg_walk = walk_n[7:0];
    assign dbg_er  = rd_err;
    assign dbg_geo = {~bpb_bad, s0_has_part, spc[7:0]};
assign dbg_geo16 = { fat_lba[15:0], data_lba[15:0], pos_lba[15:0],
                     fat_next[15:0], pos_clus[15:0], first_clus[15:0] };

    reg [23:0] rd_wd;
    localparam [23:0] RD_WD_MAX = 24'd1_200_000;

    reg [7:0] gap;
    localparam [7:0] OP_GAP = 8'd48;

    wire [8:0] spc_mask  = spc - 8'd1;
    wire [6:0] spc_mask7 = spc_mask[6:0];

    reg pos_boundary;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rst_d      <= R_IDLE;
            rd_busy    <= 1'b0;
            rd_done    <= 1'b0;
            pos_boundary <= 0;
            rd_fail    <= 1'b0;
            rd_err     <= 4'd0;
            rd_byte    <= 8'd0;
            rd_byte_en <= 1'b0;
            rd_left    <= 32'd0;
            pos_clus   <= 32'd0;
            pos_lba    <= 32'd0;
            sec_in     <= 16'd0;
            burst_skip <= 9'd0;
            pos_off    <= 32'd0;
            pos_valid  <= 1'b0;
            walk_n     <= 32'd0;
            burst_n    <= 16'd1;
            flk        <= 4'd0;
            lk_en      <= 1'b0;
            lk_idx     <= 7'd0;
            fat_hit    <= 1'b0;
            fat_tag    <= 32'd0;
            r_cap_s    <= CAP_NONE;
            r_cap_i    <= 10'd0;
            gap        <= 8'd0;
        end else begin
            rd_done    <= 1'b0;
            r_req      <= 1'b0;
            rd_byte_en <= 1'b0;

            if ((rst_d == R_ROOM && rd_byte_rdy && fifo_room) || rst_d == R_DATA || rst_d == R_WCHK ||
                rst_d == R_WALK || rst_d == R_NEXT || rst_d == R_NCHK ||
                rst_d == R_SEEK) begin
                rd_wd <= (rd_wd == RD_WD_MAX) ? rd_wd : (rd_wd + 24'd1);
            end else begin
                rd_wd <= 24'd0;
            end

            case (rst_d)
            R_IDLE: begin
                rd_busy    <= 1'b0;
                rd_byte_en <= 1'b0;
                if (rd_start) begin
                    rd_busy <= 1'b1;
                    rd_left <= rd_len;
                    rd_fail <= 1'b0;
                    rd_err  <= 4'd0;
                    gap     <= OP_GAP;
                    if (rd_len == 32'd0) begin
                        rst_d <= R_DONE;
                    end else if (pos_valid && (pos_off == rd_off)) begin
                        rst_d <= pos_boundary ? R_NEXT : R_ROOM;
                    end else begin
                        pos_boundary <= 0;

                        pos_off    <= rd_off;
                        pos_clus   <= first_clus;
                        pos_lba    <= clus_lba_f(first_clus, spc_lg, data_lba) +
                                      (rd_off >> 9);
                        sec_in     <= {9'd0, (rd_off[15:9] & spc_mask7)};
                        burst_skip <= rd_off[8:0];
                        walk_n     <= rd_off >> (9 + spc_lg);
                        rst_d      <= R_SEEK;
                    end
                end
            end
            R_SEEK: begin
                if (walk_n == 32'd0) rst_d <= R_ROOM;
                else                 rst_d <= R_WALK;
            end
            R_WALK: begin
                if (gap != 8'd0) begin
                    gap <= gap - 8'd1;
                end else if (fat_use) begin
                    lk_idx <= pos_clus[6:0];
                    lk_en  <= 1'b1;
                    rst_d  <= R_WFLK;
                end else begin
                    r_cap_s     <= CAP_FAT;
                    r_cap_i <= {1'b0, pos_clus[6:0], 2'b00};
                    r_lba  <= fat_sec;
                    fat_tag<= fat_sec;
                    r_nsec <= 16'd1;
                    r_req  <= 1'b1;
                    rst_d   <= R_WCHK;
                end
            end
            R_WFLK: begin
                lk_en <= 1'b0;

                if (flk == 4'd0) begin
                    flk <= 4'd1;
                end else begin
                    flk <= 4'd0;
                    if ((fat_swap & 32'h0FFF_FFFF) >= 32'h0FFF_FFF7) begin
                        rd_fail <= 1'b1; rd_err <= 4'd2; rst_d <= R_FAIL;
                    end else if (walk_n <= 32'd1) begin
                        pos_clus <= fat_swap;
                        pos_lba  <= clus_lba_f(fat_swap, spc_lg, data_lba) +
                                    {23'd0, (rd_off[15:9] & spc_mask7)};
                        walk_n   <= 32'd0;
                        rst_d    <= R_ROOM;
                    end else begin
                        pos_clus <= fat_swap;
                        walk_n   <= walk_n - 32'd1;
                        rst_d    <= R_WALK;
                    end
                end
            end
            R_WCHK: begin
                if (rd_wd == RD_WD_MAX) begin
                    rd_fail <= 1'b1; rd_err <= 4'd5; rst_d <= R_FAIL;
                end else if (op_fail) begin
                    rd_fail <= 1'b1; rd_err <= 4'd1; rst_d <= R_FAIL;
                end else if (op_done) begin
                    r_cap_s <= CAP_NONE;
                    gap     <= OP_GAP;
                    rd_wd   <= 24'd0;
                    fat_hit <= 1'b1;
                    if ((fat_next & 32'h0FFF_FFFF) >= 32'h0FFF_FFF7) begin
                        rd_fail <= 1'b1; rd_err <= 4'd2; rst_d <= R_FAIL;
                    end else if (walk_n <= 32'd1) begin
                        pos_clus <= fat_next;
                        pos_lba  <= clus_lba_f(fat_next, spc_lg, data_lba) +
                                    {23'd0, (rd_off[15:9] & spc_mask7)};
                        walk_n   <= 32'd0;
                        rst_d    <= R_ROOM;
                    end else begin
                        pos_clus <= fat_next;
                        walk_n   <= walk_n - 32'd1;
                        rst_d    <= R_WALK;
                    end
                end
            end
            R_ROOM: begin
                if (gap != 8'd0) begin
                    gap <= gap - 8'd1;
                end else if (rd_wd == RD_WD_MAX) begin
                    rd_fail <= 1'b1; rd_err <= 4'd5; rst_d <= R_FAIL;
                end else if (rd_left == 32'd0) begin
                    rd_byte_en<= 1'b0;
                    rst_d     <= R_DONE;
                end else if (rd_byte_rdy && fifo_room) begin
                    r_lba   <= pos_lba;
                    r_nsec  <= 16'd1;
                    burst_n <= 16'd1;
                    r_req   <= 1'b1;
                    r_cap_s <= CAP_NONE;
                    rd_wd   <= 24'd0;
                    rst_d   <= R_DATA;
                end
            end
            R_DATA: begin
                if (rd_wd == RD_WD_MAX) begin
                    rd_fail <= 1'b1; rd_err <= 4'd5; rst_d <= R_FAIL;
                end else if (op_fail) begin
                    rd_byte_en <= 1'b0;
                    rd_fail <= 1'b1; rd_err <= 4'd3; rst_d <= R_FAIL;
                end else if (sd_rd_valid) begin
                    if (burst_skip != 9'd0) begin
                        burst_skip <= burst_skip - 9'd1;
                    end else if (rd_left != 32'd0) begin
                        rd_byte    <= sd_rd_data;
                        rd_byte_en <= 1'b1;
                        rd_left    <= rd_left - 32'd1;
                        pos_off    <= pos_off + 32'd1;
                    end
                end
                if (op_done) begin
                    rd_byte_en <= 1'b0;
                    rd_done    <= 1'b0;
                    rd_wd      <= 24'd0;
                    pos_valid  <= 1'b1;
                    pos_lba    <= pos_lba + 32'd1;
                    burst_skip <= 9'd0;
                    gap        <= OP_GAP;
                    if (rd_left == 0) begin

                        pos_valid <= (pos_off[8:0] == 0);
                        pos_boundary <= ((sec_in + 16'd1) >= {8'd0, spc});
                        sec_in <= ((sec_in + 16'd1) >= {8'd0, spc}) ? 0 : sec_in + 1'b1;
                        rst_d <= R_DONE;
                    end else if ((sec_in + 16'd1) >= {8'd0, spc}) begin
                        sec_in <= 16'd0;
                        rst_d  <= R_NEXT;
                    end else begin
                        sec_in <= sec_in + 16'd1;
                        rst_d  <= R_ROOM;
                    end
                end
            end
            R_NEXT: begin
                pos_boundary <= 0;
                if (gap != 8'd0) begin
                    gap <= gap - 8'd1;
                end else if (fat_use) begin
                    lk_idx <= pos_clus[6:0];
                    lk_en  <= 1'b1;
                    rst_d  <= R_NFLK;
                end else begin
                    r_cap_s     <= CAP_FAT;
                    r_cap_i <= {1'b0, pos_clus[6:0], 2'b00};
                    r_lba  <= fat_sec;
                    fat_tag<= fat_sec;
                    r_nsec <= 16'd1;
                    r_req  <= 1'b1;
                    rst_d   <= R_NCHK;
                end
            end
            R_NFLK: begin
                lk_en <= 1'b0;
                if (flk == 4'd0) begin
                    flk <= 4'd1;
                end else begin
                    flk <= 4'd0;
                    if ((fat_swap & 32'h0FFF_FFFF) >= 32'h0FFF_FFF7) begin
                        rd_fail <= 1'b1; rd_err <= 4'd2; rst_d <= R_FAIL;
                    end else begin
                        pos_clus <= fat_swap;
                        pos_lba  <= clus_lba_f(fat_swap, spc_lg, data_lba);
                        rst_d    <= R_ROOM;
                    end
                end
            end
            R_NCHK: begin
                if (rd_wd == RD_WD_MAX) begin
                    rd_fail <= 1'b1; rd_err <= 4'd5; rst_d <= R_FAIL;
                end else if (op_fail) begin
                    rd_fail <= 1'b1; rd_err <= 4'd1; rst_d <= R_FAIL;
                end else if (op_done) begin
                    r_cap_s <= CAP_NONE;
                    gap     <= OP_GAP;
                    rd_wd   <= 24'd0;
                    fat_hit <= 1'b1;
                    if ((fat_next & 32'h0FFF_FFFF) >= 32'h0FFF_FFF7) begin
                        rd_fail <= 1'b1; rd_err <= 4'd2; rst_d <= R_FAIL;
                    end else begin
                        pos_clus <= fat_next;
                        pos_lba  <= clus_lba_f(fat_next, spc_lg, data_lba);
                        rst_d    <= R_ROOM;
                    end
                end
            end
            R_DONE: begin
                rd_byte_en <= 1'b0;
                rd_busy    <= 1'b0;
                rd_done    <= 1'b1;
                rst_d      <= R_IDLE;
            end
            R_FAIL: begin

                pos_valid  <= 1'b0;
                rd_byte_en <= 1'b0;
                rd_busy    <= 1'b0;
                rd_fail    <= 1'b1;
                rd_done    <= 1'b1;
                rst_d      <= R_IDLE;
            end
            default: rst_d <= R_IDLE;
            endcase

            if(find_start) pos_valid <= 1'b0;
        end
    end

endmodule
