`timescale 1ns / 1ps

module dec_mjpeg (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        start,
    input  wire [9:0]  img_w,
    input  wire [9:0]  img_h,
    input  wire [2:0]  slot,

    input  wire [7:0]  in_byte,
    input  wire        in_valid,
    output wire        in_ready,

    output wire [20:0] mem_addr,
    output wire [31:0] mem_wdata,
    output wire        mem_we,

    input  wire        mem_ready,

    output reg         busy,
    output reg         done,
    output reg  [3:0]  err,

    output wire [4:0]  dbg_pst,
    output wire [4:0]  dbg_est,

    output wire [15:0] dbg_in_cnt,
    output wire [15:0] dbg_in_sum
);

    localparam [3:0] E_MARKER = 4'd1,
                     E_SIZE   = 4'd2,
                     E_SOF    = 4'd3,
                     E_HUFF   = 4'd4,
                     E_420    = 4'd5,
                     E_QT     = 4'd6,
                     E_UNSUP  = 4'd7;

    reg  [15:0] cin_cnt, cin_sum;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cin_cnt <= 16'd0;
            cin_sum <= 16'd0;
        end else if (start && !busy) begin
            cin_cnt <= 16'd0;
            cin_sum <= 16'd0;
        end else if (in_valid && in_ready) begin
            cin_cnt <= cin_cnt + 16'd1;
            cin_sum <= cin_sum + {8'd0, in_byte};
        end
    end
    assign dbg_in_cnt = cin_cnt;
    assign dbg_in_sum = cin_sum;

    reg        huff_mode;
    reg        f_ff;
    reg  [7:0] hb;
    reg        hb_v;
    reg        hb_eof;
    wire       huff_ready;

    assign in_ready = huff_mode ? (!hb_v) : (busy && !huff_mode);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            f_ff   <= 1'b0;
            hb     <= 8'd0;
            hb_v   <= 1'b0;
            hb_eof <= 1'b0;
        end else if (!huff_mode) begin
            f_ff   <= 1'b0;
            hb_v   <= 1'b0;
            hb_eof <= 1'b0;
        end else if (hb_v && huff_ready) begin
            hb_v <= 1'b0;
        end else if (!hb_v && in_valid && !hb_eof) begin
            if (!f_ff) begin
                if (in_byte == 8'hFF) f_ff <= 1'b1;
                else begin hb <= in_byte; hb_v <= 1'b1; end
            end else begin
                f_ff <= 1'b0;
                if (in_byte == 8'h00) begin hb <= 8'hFF; hb_v <= 1'b1; end
                else hb_eof <= 1'b1;
            end
        end
    end

    localparam [4:0] P_FF1 = 5'd0,  P_FF2 = 5'd1,  P_LEN_H = 5'd2, P_LEN_L = 5'd3,
                     P_SKIP= 5'd4,  P_DQT_H= 5'd5, P_DQT_V = 5'd6, P_SOF_P = 5'd7,
                     P_SOF_H1=5'd8, P_SOF_H2=5'd9, P_SOF_W1= 5'd10, P_SOF_W2=5'd11,
                     P_SOF_NC=5'd12,P_SOF_CID=5'd13,P_SOF_HV=5'd14,P_SOF_TQ=5'd15,
                     P_SOS_NS=5'd16,P_SOS_CID=5'd17,P_SOS_TD=5'd18,P_SOS_SS=5'd19,
                     P_SOS_SE=5'd20,P_SOS_AL=5'd21,P_END    = 5'd22;

    reg [4:0]  pst;
    reg [15:0] seg_rem;
    reg [15:0] len_acc;
    reg [2:0]  mark_kind;
    reg [7:0]  dqt_tq;
    reg [6:0]  dqt_cnt;

    reg [9:0]  sof_w, sof_h;
    reg [7:0]  sof_nc;
    reg [7:0]  comp_id [0:3];
    reg [7:0]  comp_hv [0:3];
    reg [7:0]  comp_tq [0:3];
    reg [1:0]  comp_idx;
    reg [7:0]  sos_ns;
    reg [7:0]  tr_tab [0:3];
    reg [7:0]  ta_tab [0:3];
    reg [7:0]  qt0 [0:63];
    reg [7:0]  qt1 [0:63];

    reg         h_cmd_valid;
    reg         h_cmd_kind;
    reg         h_cmd_tbl;
    reg         h_cmd_symkind;
    reg  [4:0]  h_cmd_n;
    wire        h_rsp_valid;
    wire [15:0] h_rsp;
    wire        h_busy;
    wire [7:0]  h_err;

    jpeg_huff u_huff (
        .clk (clk), .rst_n (rst_n),
        .in_byte (hb), .in_valid (hb_v), .in_ready (huff_ready), .in_eof (hb_eof),
        .cmd_valid (h_cmd_valid), .cmd_kind (h_cmd_kind), .cmd_tbl (h_cmd_tbl),
        .cmd_sym_kind (h_cmd_symkind), .cmd_n (h_cmd_n),
        .rsp_valid (h_rsp_valid), .rsp_data (h_rsp), .busy (h_busy), .err (h_err)
    );

    reg         idct_clr;
    reg         idct_we;
    reg  [5:0]  idct_idx;
    reg  signed [15:0] idct_data;
    reg         idct_start;
    wire        idct_busy, idct_done;
    wire        px_row_we;
    wire [2:0]  px_row_idx;
    reg [8:0]  wb_ybase0, wb_ybase1;
    reg [1:0]  wb_sel0,   wb_sel1;
    reg        dbank;
    reg        run_bank;
    reg        idct_bank;
    wire [63:0] px_row;

    jpeg_idct u_idct (
        .clk (clk), .rst_n (rst_n),
        .bank (idct_bank),
    .clr (idct_clr),
        .coef_we (idct_we), .coef_idx (idct_idx), .coef_data (idct_data),
        .start (idct_start), .busy (idct_busy), .done (idct_done),
        .px_row_we (px_row_we), .px_row_idx (px_row_idx), .px_row (px_row)
    );

    (* ram_style = "block" *) reg [63:0] ylo_mem [0:15];
    (* ram_style = "block" *) reg [63:0] yhi_mem [0:15];
    (* ram_style = "block" *) reg [63:0] cb_mem [0:7];
    (* ram_style = "block" *) reg [63:0] cr_mem [0:7];
    reg [63:0] ylo_q, yhi_q, cb_q, cr_q;
    reg [3:0]  rd_row;
    reg [2:0]  rd_crow;

    reg [9:0]  mx, my, mcu_xn, mcu_yn;
    reg [2:0]  blk;
    reg signed [15:0] pred0, pred1, pred2;
    reg [6:0]  zz;
    reg [4:0]  dc_s;
    reg [3:0]  ac_r, ac_s;
    reg [3:0]  oy;
    reg [2:0]  ocx;
    reg [20:0] addr_acc;

    wire [1:0] blk_c  = (blk < 3'd4) ? 2'd0 : ((blk == 3'd4) ? 2'd1 : 2'd2);
    wire [2:0] blk_bh = (blk < 3'd4) ? {2'b00, blk[0]} : 3'd0;
    wire [2:0] blk_bv = (blk < 3'd4) ? {2'b00, blk[1]} : 3'd0;

    wire signed [15:0] pred_cur = (blk_c == 2'd0) ? pred0 :
                                  (blk_c == 2'd1) ? pred1 : pred2;
    wire [7:0] qt_cur  = (comp_tq[blk_c] == 8'd0) ? ((zz[5:0] == 6'd0) ? qt0[0] : qt0[zz[5:0]])
                                                  : ((zz[5:0] == 6'd0) ? qt1[0] : qt1[zz[5:0]]);
    wire [7:0] qt_dc   = (comp_tq[blk_c] == 8'd0) ? qt0[0] : qt1[0];

    function signed [15:0] sext;
        input [15:0] v;
        input [4:0]  n;
        reg signed [15:0] r;
        begin
            r = v;
            if (n != 5'd0 && v < (16'd1 << (n - 5'd1)))
                r = v - (16'd1 << n) + 16'd1;
            sext = r;
        end
    endfunction

    function [5:0] ZZ;
        input [5:0] k;
        begin
            case (k)
            6'd0:ZZ=6'd0;  6'd1:ZZ=6'd1;  6'd2:ZZ=6'd8;  6'd3:ZZ=6'd16;
            6'd4:ZZ=6'd9;  6'd5:ZZ=6'd2;  6'd6:ZZ=6'd3;  6'd7:ZZ=6'd10;
            6'd8:ZZ=6'd17; 6'd9:ZZ=6'd24; 6'd10:ZZ=6'd32;6'd11:ZZ=6'd25;
            6'd12:ZZ=6'd18;6'd13:ZZ=6'd11;6'd14:ZZ=6'd4; 6'd15:ZZ=6'd5;
            6'd16:ZZ=6'd12;6'd17:ZZ=6'd19;6'd18:ZZ=6'd26;6'd19:ZZ=6'd33;
            6'd20:ZZ=6'd40;6'd21:ZZ=6'd48;6'd22:ZZ=6'd41;6'd23:ZZ=6'd34;
            6'd24:ZZ=6'd27;6'd25:ZZ=6'd20;6'd26:ZZ=6'd13;6'd27:ZZ=6'd6;
            6'd28:ZZ=6'd7; 6'd29:ZZ=6'd14;6'd30:ZZ=6'd21;6'd31:ZZ=6'd28;
            6'd32:ZZ=6'd35;6'd33:ZZ=6'd42;6'd34:ZZ=6'd49;6'd35:ZZ=6'd56;
            6'd36:ZZ=6'd57;6'd37:ZZ=6'd50;6'd38:ZZ=6'd43;6'd39:ZZ=6'd36;
            6'd40:ZZ=6'd29;6'd41:ZZ=6'd22;6'd42:ZZ=6'd15;6'd43:ZZ=6'd23;
            6'd44:ZZ=6'd30;6'd45:ZZ=6'd37;6'd46:ZZ=6'd44;6'd47:ZZ=6'd51;
            6'd48:ZZ=6'd58;6'd49:ZZ=6'd59;6'd50:ZZ=6'd52;6'd51:ZZ=6'd45;
            6'd52:ZZ=6'd38;6'd53:ZZ=6'd31;6'd54:ZZ=6'd39;6'd55:ZZ=6'd46;
            6'd56:ZZ=6'd53;6'd57:ZZ=6'd60;6'd58:ZZ=6'd61;6'd59:ZZ=6'd54;
            6'd60:ZZ=6'd47;6'd61:ZZ=6'd55;6'd62:ZZ=6'd62;6'd63:ZZ=6'd63;
            default: ZZ = 6'd0;
            endcase
        end
    endfunction

    localparam [4:0] E_CLR = 5'd0, E_DCSYM = 5'd1, E_DCBIT = 5'd2, E_ACSYM = 5'd3,
                     E_ACBIT = 5'd4, E_WAIT = 5'd5, E_OUT = 5'd6, E_NEXT = 5'd7,
                     E_EMIT = 5'd8, E_LOAD = 5'd9, E_LOAD2 = 5'd10;

    reg [4:0] est;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pst        <= P_FF1;
            seg_rem    <= 16'd0;
            len_acc    <= 16'd0;
            huff_mode  <= 1'b0;
            mark_kind  <= 3'd0;
            sof_w      <= 10'd0;
            sof_h      <= 10'd0;
            sof_nc     <= 8'd0;
            comp_idx   <= 2'd0;
            sos_ns     <= 8'd0;
            dqt_tq     <= 8'd0;
            dqt_cnt    <= 7'd0;
            err        <= 4'd0;
            busy       <= 1'b0;
            done       <= 1'b0;
            est        <= E_CLR;
            h_cmd_valid<= 1'b0;
            idct_clr   <= 1'b0;
            idct_we    <= 1'b0;
            idct_start <= 1'b0;
            idct_bank  <= 1'b0;
            dbank      <= 1'b0;
            run_bank   <= 1'b0;
            mx <= 10'd0; my <= 10'd0; mcu_xn <= 10'd0; mcu_yn <= 10'd0;
            blk <= 3'd0; zz <= 7'd0;
            pred0 <= 16'sd0; pred1 <= 16'sd0; pred2 <= 16'sd0;
            oy <= 4'd0; ocx <= 3'd0; addr_acc <= 21'd0;
            dc_s <= 5'd0; ac_r <= 4'd0; ac_s <= 4'd0;
        end else begin
            done <= 1'b0;

            if (start && !busy) begin
                busy       <= 1'b1;
                err        <= 4'd0;
                pst        <= P_FF1;
                huff_mode  <= 1'b0;
                est        <= E_CLR;
                mx <= 10'd0; my <= 10'd0;
                mcu_xn <= img_w >> 4;
                mcu_yn <= img_h >> 4;
                blk   <= 3'd0;
                pred0 <= 16'sd0; pred1 <= 16'sd0; pred2 <= 16'sd0;
                comp_idx <= 2'd0;
            end

            if (busy && !huff_mode && in_valid && seg_rem != 16'd0 &&
                pst != P_FF1 && pst != P_FF2 && pst != P_END)
                seg_rem <= seg_rem - 16'd1;

            if (busy && !huff_mode) begin
                case (pst)
                P_FF1: if (in_valid) begin
                    if (in_byte == 8'hFF) pst <= P_FF2;
                    else begin err <= E_MARKER; pst <= P_END; end
                end
                P_FF2: if (in_valid) begin
                    case (in_byte)
                    8'hFF: pst <= P_FF2;
                    8'hD8: pst <= P_FF1;
                    8'hD9: pst <= P_END;
                    8'hDB: begin mark_kind <= 3'd1; pst <= P_LEN_H; end
                    8'hC0, 8'hC1: begin mark_kind <= 3'd2; pst <= P_LEN_H; end
                    8'hC2, 8'hC3, 8'hC5, 8'hC6, 8'hC7, 8'hC9, 8'hCA, 8'hCB, 8'hCD,
                    8'hCE, 8'hCF: begin err <= E_SOF; pst <= P_END; end
                    8'hC4: begin mark_kind <= 3'd3; pst <= P_LEN_H; end
                    8'hDA: begin mark_kind <= 3'd4; pst <= P_LEN_H; end
                    8'hDD: begin err <= E_UNSUP; pst <= P_END; end
                    default: begin mark_kind <= 3'd0; pst <= P_LEN_H; end
                    endcase
                end
                P_LEN_H: if (in_valid) begin len_acc[15:8] <= in_byte; pst <= P_LEN_L; end
                P_LEN_L: if (in_valid) begin
                    seg_rem <= {len_acc[15:8], in_byte} - 16'd2;
                    case (mark_kind)
                    3'd1: pst <= P_DQT_H;
                    3'd2: pst <= P_SOF_P;
                    3'd4: pst <= P_SOS_NS;
                    default: pst <= P_SKIP;
                    endcase
                end
                P_SKIP: if (in_valid && seg_rem <= 16'd1) pst <= P_FF1;

                P_DQT_H: if (in_valid) begin
                    dqt_tq  <= in_byte[3:0];
                    dqt_cnt <= 7'd0;
                    if (in_byte[7:4] != 4'd0) begin err <= E_QT; pst <= P_END; end
                    else pst <= P_DQT_V;
                end
                P_DQT_V: if (in_valid) begin
                    if (dqt_tq[0] == 1'b0) qt0[dqt_cnt[5:0]] <= in_byte;
                    else                   qt1[dqt_cnt[5:0]] <= in_byte;
                    if (dqt_cnt == 7'd63)
                        pst <= (seg_rem <= 16'd1) ? P_FF1 : P_DQT_H;
                    else dqt_cnt <= dqt_cnt + 7'd1;
                end

                P_SOF_P:  if (in_valid) pst <= P_SOF_H1;
                P_SOF_H1: if (in_valid) begin sof_h[9:8] <= in_byte[1:0]; pst <= P_SOF_H2; end
                P_SOF_H2: if (in_valid) begin sof_h[7:0] <= in_byte;       pst <= P_SOF_W1; end
                P_SOF_W1: if (in_valid) begin sof_w[9:8] <= in_byte[1:0]; pst <= P_SOF_W2; end
                P_SOF_W2: if (in_valid) begin sof_w[7:0] <= in_byte;       pst <= P_SOF_NC; end
                P_SOF_NC: if (in_valid) begin sof_nc <= in_byte; comp_idx <= 2'd0; pst <= P_SOF_CID; end
                P_SOF_CID: if (in_valid) begin comp_id[comp_idx] <= in_byte; pst <= P_SOF_HV; end
                P_SOF_HV:  if (in_valid) begin comp_hv[comp_idx] <= in_byte; pst <= P_SOF_TQ; end
                P_SOF_TQ:  if (in_valid) begin
                    comp_tq[comp_idx] <= in_byte;
                    if (comp_idx == sof_nc[1:0] - 2'd1) pst <= P_FF1;
                    else begin comp_idx <= comp_idx + 2'd1; pst <= P_SOF_CID; end
                end

                P_SOS_NS: if (in_valid) begin sos_ns <= in_byte; comp_idx <= 2'd0; pst <= P_SOS_CID; end
                P_SOS_CID: if (in_valid) begin comp_id[comp_idx] <= in_byte; pst <= P_SOS_TD; end
                P_SOS_TD: if (in_valid) begin
                    tr_tab[comp_idx] <= in_byte[7:4];
                    ta_tab[comp_idx] <= in_byte[3:0];
                    if (comp_idx == sos_ns[1:0] - 2'd1) pst <= P_SOS_SS;
                    else begin comp_idx <= comp_idx + 2'd1; pst <= P_SOS_CID; end
                end
                P_SOS_SS: if (in_valid) pst <= P_SOS_SE;
                P_SOS_SE: if (in_valid) pst <= P_SOS_AL;
                P_SOS_AL: if (in_valid) begin
                    if (comp_hv[0] != 8'h22 || sof_nc != 8'd3) begin
                        err <= E_420;  pst <= P_END;
                    end else if (sof_w != img_w || sof_h != img_h) begin
                        err <= E_SIZE; pst <= P_END;
                    end else begin
                        huff_mode <= 1'b1;
                        est       <= E_CLR;
                    end
                end
                default: pst <= P_FF1;
                endcase
            end

            if (busy && huff_mode) begin
                if (h_err != 8'd0 && err == 4'd0) err <= E_HUFF;
                case (est)
                E_CLR: begin
                    idct_clr   <= 1'b1;
                    idct_start <= 1'b0;
                    idct_bank  <= dbank;
                    zz       <= 7'd1;
                    est      <= E_DCSYM;
                end

                E_DCSYM: begin
                    idct_clr <= 1'b0;
                    idct_we  <= 1'b0;
                    if (!h_cmd_valid) begin
                        h_cmd_valid   <= 1'b1;
                        h_cmd_kind    <= 1'b0;
                        h_cmd_tbl     <= tr_tab[blk_c][0];
                        h_cmd_symkind <= 1'b0;
                        h_cmd_n       <= 5'd0;
                    end else if (h_rsp_valid) begin
                        h_cmd_valid <= 1'b0;
                        dc_s        <= h_rsp[4:0];
                        if (h_rsp[4:0] == 5'd0) begin
                            idct_we   <= 1'b1;
                            idct_idx  <= 6'd0;
                            idct_data <= pred_cur * $signed({8'd0, qt_dc});
                            est       <= E_ACSYM;
                        end else est <= E_DCBIT;
                    end
                end
                E_DCBIT: begin
                    idct_we <= 1'b0;
                    if (!h_cmd_valid) begin
                        h_cmd_valid <= 1'b1;
                        h_cmd_kind  <= 1'b1;
                        h_cmd_n     <= dc_s;
                    end else if (h_rsp_valid) begin
                        h_cmd_valid <= 1'b0;
                        idct_we     <= 1'b1;
                        idct_idx    <= 6'd0;
                        idct_data   <= (pred_cur + sext(h_rsp, dc_s)) * $signed({8'd0, qt_dc});
                        if (blk_c == 2'd0) pred0 <= pred_cur + sext(h_rsp, dc_s);
                        else if (blk_c == 2'd1) pred1 <= pred_cur + sext(h_rsp, dc_s);
                        else pred2 <= pred_cur + sext(h_rsp, dc_s);
                        est         <= E_ACSYM;
                    end
                end

                E_ACSYM: begin
                    idct_we <= 1'b0;
                    if (zz >= 7'd64) est <= E_WAIT;
                    else if (!h_cmd_valid) begin
                        h_cmd_valid   <= 1'b1;
                        h_cmd_kind    <= 1'b0;
                        h_cmd_tbl     <= ta_tab[blk_c][0];
                        h_cmd_symkind <= 1'b1;
                        h_cmd_n       <= 5'd0;
                    end else if (h_rsp_valid) begin
                        h_cmd_valid <= 1'b0;
                        ac_r <= h_rsp[7:4];
                        ac_s <= h_rsp[3:0];
                        if (h_rsp[7:0] == 8'h00) begin
                            est <= E_WAIT;
                        end else if (h_rsp[3:0] == 4'd0) begin

                            if (zz + 7'd16 >= 7'd64) est <= E_WAIT;
                            else begin zz <= zz + 7'd16; est <= E_ACSYM; end
                        end else begin

                            if (zz + {3'd0, h_rsp[7:4]} >= 7'd64) est <= E_WAIT;
                            else begin
                                zz  <= zz + {3'd0, h_rsp[7:4]};
                                est <= E_ACBIT;
                            end
                        end
                    end
                end
                E_ACBIT: begin
                    if (!h_cmd_valid) begin
                        h_cmd_valid <= 1'b1;
                        h_cmd_kind  <= 1'b1;
                        h_cmd_n     <= ac_s;
                    end else if (h_rsp_valid) begin
                        h_cmd_valid <= 1'b0;
                        idct_we     <= 1'b1;
                        idct_idx    <= ZZ(zz);
                        idct_data   <= sext(h_rsp, ac_s) * $signed({8'd0, qt_cur});
                        zz          <= zz + 7'd1;
                        est         <= E_ACSYM;
                    end
                end

                E_WAIT: begin
                    idct_we <= 1'b0;

                    if (!idct_busy && !idct_done) begin
                        idct_start <= 1'b1;
                        idct_bank  <= dbank;
                        run_bank   <= dbank;
                        if (dbank == 1'b0) begin
                            wb_ybase0 <= (blk_bv[0] ? 9'd128 : 9'd0) + (blk_bh[0] ? 9'd8 : 9'd0);
                            wb_sel0   <= (blk < 3'd4) ? 2'd0 : ((blk == 3'd4) ? 2'd1 : 2'd2);
                        end else begin
                            wb_ybase1 <= (blk_bv[0] ? 9'd128 : 9'd0) + (blk_bh[0] ? 9'd8 : 9'd0);
                            wb_sel1   <= (blk < 3'd4) ? 2'd0 : ((blk == 3'd4) ? 2'd1 : 2'd2);
                        end
                        dbank <= ~dbank;
                        if (blk == 3'd5) est <= E_OUT;
                        else begin
                            blk <= blk + 3'd1;
                            est <= E_CLR;
                        end
                    end
                end
                E_OUT: begin
                    idct_start <= 1'b0;
                    if (idct_done) est <= E_NEXT;
                end

                E_NEXT: begin
                    if (1'b1) begin
                        blk     <= 3'd0;
                        oy      <= 4'd0;
                        ocx     <= 3'd0;
                        addr_acc<= {slot, 18'd0} + (({my, 4'd0}) * (img_w >> 1)) + {mx, 3'd0};
                        est     <= E_LOAD;
                    end
                end

                E_LOAD: begin
                    rd_row  <= 4'd0;
                    rd_crow <= 3'd0;
                    est     <= E_LOAD2;
                end
                E_LOAD2: begin
                    est     <= E_EMIT;
                end

                E_EMIT: begin
                    if (!mem_ready) begin

                        est <= E_EMIT;
                    end else if (ocx == 3'd7) begin
                        ocx <= 3'd0;
                        if (oy == 4'd15) begin
                            oy <= 4'd0;
                            if (mx + 10'd1 >= mcu_xn) begin
                                mx <= 10'd0;
                                if (my + 10'd1 >= mcu_yn) begin
                                    busy <= 1'b0;
                                    done <= 1'b1;
                                end else my <= my + 10'd1;
                            end else mx <= mx + 10'd1;
                            est <= E_CLR;
                        end else begin
                            oy      <= oy + 4'd1;
                            addr_acc<= addr_acc + (img_w >> 1) - 21'd7;
                            est     <= E_EMIT;
                        end
                    end else begin
                        ocx      <= ocx + 3'd1;

                        if (ocx == 3'd6 && oy != 4'd15) begin
                            rd_row  <= oy + 4'd1;
                            rd_crow <= (oy + 4'd1) >> 1;
                        end
                        addr_acc <= addr_acc + 21'd1;
                        est      <= E_EMIT;
                    end
                end
                default: est <= E_CLR;
                endcase
            end

            if (pst == P_END) begin
                busy <= 1'b0;
                done <= 1'b1;
            end
        end
    end

    assign dbg_pst = pst;
    assign dbg_est = est;

    wire [8:0] wb_ybase = run_bank ? wb_ybase1 : wb_ybase0;
    wire [1:0] wb_sel   = run_bank ? wb_sel1   : wb_sel0;
    wire [3:0] wb_yrow  = {wb_ybase[7], px_row_idx[2:0]};
    wire [2:0] wb_crow  = px_row_idx[2:0];

    always @(posedge clk) begin
        if (px_row_we) begin
            if (wb_sel == 2'd0) begin
                if (wb_ybase[3]) yhi_mem[wb_yrow] <= px_row;
                else             ylo_mem[wb_yrow] <= px_row;
            end else if (wb_sel == 2'd1) begin
                cb_mem[wb_crow] <= px_row;
            end else begin
                cr_mem[wb_crow] <= px_row;
            end
        end
    end

    always @(posedge clk) begin
        ylo_q <= ylo_mem[rd_row];
        yhi_q <= yhi_mem[rd_row];
        cb_q <= cb_mem[rd_crow];
        cr_q <= cr_mem[rd_crow];
    end

    wire [5:0]  ybyte = {ocx[1:0], 4'b0000};
    wire [63:0] ysrc  = ocx[2] ? yhi_q : ylo_q;
    wire [7:0]  cb_v = cb_q[{ocx, 3'b000} +: 8];
    wire [7:0]  cr_v = cr_q[{ocx, 3'b000} +: 8];
    wire [7:0]  y_v0 = ysrc[ybyte +: 8];
    wire [7:0]  y_v1 = ysrc[(ybyte + 6'd8) +: 8];

    wire signed [15:0] cb_s = $signed({1'b0, cb_v}) - 16'sd128;
    wire signed [15:0] cr_s = $signed({1'b0, cr_v}) - 16'sd128;
    wire signed [21:0] dr_x = 22'sd359 * cr_s;
    wire signed [21:0] db_x = 22'sd454 * cb_s;
    wire signed [21:0] dg_x = -(22'sd88 * cb_s) - (22'sd183 * cr_s);

    function [15:0] pack565;
        input [7:0] yv;
        input signed [21:0] d_r, d_g, d_b;
        reg signed [21:0] rr, gg, bb;
        begin
            rr = $signed({14'd0, yv}) + (d_r >>> 8);
            gg = $signed({14'd0, yv}) + (d_g >>> 8);
            bb = $signed({14'd0, yv}) + (d_b >>> 8);
            if (rr < 0) rr = 22'sd0; else if (rr > 22'sd255) rr = 22'sd255;
            if (gg < 0) gg = 22'sd0; else if (gg > 22'sd255) gg = 22'sd255;
            if (bb < 0) bb = 22'sd0; else if (bb > 22'sd255) bb = 22'sd255;
            pack565 = {rr[7:3], gg[7:2], bb[7:3]};
        end
    endfunction

    assign mem_we    = (est == E_EMIT) && busy;
    assign mem_wdata = {pack565(y_v1, dr_x, dg_x, db_x), pack565(y_v0, dr_x, dg_x, db_x)};
    assign mem_addr  = addr_acc;

endmodule
