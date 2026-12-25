`timescale 1ns / 1ps

module data_island
#(
    parameter H_ACTIVE = 640,
    parameter H_TOTAL  = 858,
    parameter V_TOTAL  = 525,

    parameter integer SKEW  = 0,
    parameter [19:0] ACR_N   = 20'd6144,
    parameter [19:0] ACR_CTS = 20'd27000,

    parameter SEND_AIF = 1'b1,

    parameter SEND_AVI = 1'b1,

    parameter integer ISLAND_LINES = 0
)
(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        hs,
    input  wire        vs,

    input  wire [2:0]  avail,
    input  wire [23:0] q0_l, q0_r,
    input  wire [23:0] q1_l, q1_r,
    input  wire [23:0] q2_l, q2_r,
    input  wire [23:0] q3_l, q3_r,
    input  wire [7:0]  fc_in,
    output reg  [2:0]  pull_cnt,
    output reg         pull,
    output wire        o_isl_active,

    output wire [9:0]  px_o,
    output wire [9:0]  py_o,

    output reg         di_en,
    output reg         grd_en,
    output reg  [3:0]  sym_b, sym_g, sym_r,
    output reg  [9:0]  grd_b, grd_g, grd_r,

    output wire        ctl1_c0,
    output wire        ctl2_c0
);

    localparam N_PKT = 2;

    localparam DI_PRE_S = H_ACTIVE + 4;
    localparam DI_PRE_E = DI_PRE_S + 8;
    localparam DI_GRD_S = DI_PRE_E;
    localparam DI_GRD_E = DI_GRD_S + 2;
    localparam DI_S     = DI_GRD_E;
    localparam DI_E     = DI_S + N_PKT * 32;
    localparam DI_TRL_S = DI_E;
    localparam DI_TRL_E = DI_TRL_S + 2;
    localparam VPRE_S   = H_TOTAL - 10;
    localparam VPRE_E   = VPRE_S + 8;
    localparam VGRD_S   = VPRE_E;
    localparam VGRD_E   = VGRD_S + 2;

    reg [9:0] px, py;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            px <= (SKEW < 0) ? H_TOTAL + SKEW : SKEW;
            py <= 10'd0;
        end else if (px == H_TOTAL - 1) begin
            px <= 10'd0;
            py <= (py == V_TOTAL - 1) ? 10'd0 : py + 10'd1;
        end else begin
            px <= px + 10'd1;
        end
    end

    assign px_o = px;
    assign py_o = py;

    wire isl_line = (ISLAND_LINES == 0) || (py == 10'd0);

    assign o_isl_active = isl_line;

    wire dpre_c   = isl_line && (px >= DI_PRE_S) && (px < DI_PRE_E);
    wire digrd_c  = isl_line && (((px >= DI_GRD_S) && (px < DI_GRD_E)) ||
                                 ((px >= DI_TRL_S) && (px < DI_TRL_E)));
    wire diper_c  = isl_line && (px >= DI_S) && (px < DI_E);
    wire vpre_c   = (px >= VPRE_S) && (px < VPRE_E);
    wire vgrd_c   = (px >= VGRD_S) && (px < VGRD_E);

    assign ctl1_c0 = vpre_c | dpre_c;
    assign ctl2_c0 = dpre_c;

    wire at_latch = isl_line && (px == DI_S - 1);

    wire aif_line = SEND_AIF && (py == 10'd0);
    wire avi_line     = SEND_AVI && (py == 10'd0);
    wire infofrm_line = aif_line | avi_line;

    wire pkt0_avi = SEND_AVI && (py == 10'd0);
    wire pkt1_aif = SEND_AIF && (py == 10'd0);

    wire [2:0] n_pull_raw = (avail > 3'd2) ? 3'd2 : avail;
    wire [2:0] n_pull = infofrm_line ? 3'd0 : n_pull_raw;
    reg [3:0]  s_type;
    reg        s_aif;
    reg        s_avi;
    reg [23:0] s_l0, s_l1, s_l2, s_l3;
    reg [23:0] s_r0, s_r1, s_r2, s_r3;
    reg [7:0]  s_fc0, s_fc1, s_fc2, s_fc3;

    function [7:0] fc_add;
        input [7:0]  base;
        input [1:0]  k;
        reg   [8:0]  t;
        begin
            t = {1'b0, base} + {7'd0, k};
            fc_add = (t >= 9'd192) ? t[7:0] - 8'd192 : t[7:0];
        end
    endfunction

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s_type <= 4'd0;
            s_aif  <= 1'b0;
            s_avi  <= 1'b0;
            s_l0 <= 24'd0; s_l1 <= 24'd0; s_l2 <= 24'd0; s_l3 <= 24'd0;
            s_r0 <= 24'd0; s_r1 <= 24'd0; s_r2 <= 24'd0; s_r3 <= 24'd0;
            s_fc0 <= 8'd0; s_fc1 <= 8'd0; s_fc2 <= 8'd0; s_fc3 <= 8'd0;
        end else if (at_latch) begin
            s_type <= { (n_pull > 3'd3), (n_pull > 3'd2),
                        (n_pull > 3'd1), (n_pull > 3'd0) };
            s_aif  <= aif_line;
            s_avi  <= avi_line;
            s_l0 <= q0_l; s_l1 <= q1_l; s_l2 <= q2_l; s_l3 <= q3_l;
            s_r0 <= q0_r; s_r1 <= q1_r; s_r2 <= q2_r; s_r3 <= q3_r;
            s_fc0 <= fc_add(fc_in, 2'd0);
            s_fc1 <= fc_add(fc_in, 2'd1);
            s_fc2 <= fc_add(fc_in, 2'd2);
            s_fc3 <= fc_add(fc_in, 2'd3);
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pull     <= 1'b0;
            pull_cnt <= 3'd0;
        end else begin
            pull     <= at_latch;
            pull_cnt <= at_latch ? n_pull : 3'd0;
        end
    end

    function [7:0] ecc56;
        input [55:0] d;
        integer m;
        reg [7:0] e;
        begin
            e = 8'h00;
            for (m = 0; m < 56; m = m + 1)
                e = (e >> 1) ^ ((e[0] ^ d[m]) ? 8'h83 : 8'h00);
            ecc56 = e;
        end
    endfunction

    function [7:0] ecc24;
        input [23:0] d;
        integer m;
        reg [7:0] e;
        begin
            e = 8'h00;
            for (m = 0; m < 24; m = m + 1)
                e = (e >> 1) ^ ((e[0] ^ d[m]) ? 8'h83 : 8'h00);
            ecc24 = e;
        end
    endfunction

    wire [55:0] acr_sub = { ACR_N[7:0],   ACR_N[15:8],   4'd0, ACR_N[19:16],
                            ACR_CTS[7:0], ACR_CTS[15:8], 4'd0, ACR_CTS[19:16],
                            8'd0 };

    localparam [23:0] AIF_HDR = 24'h0A0184;

    localparam [55:0] AIF_SUB = 56'h0000_0000_1B01_55;

    localparam [23:0] AVI_HDR = 24'h0D0282;
    localparam [55:0] AVI_SUB = 56'h0000_0080_0800_E7;

    wire [7:0]  fc_0 = s_fc0;

    wire        csl_0 = (fc_0 == 8'd20) || (fc_0 == 8'd25) || (fc_0 == 8'd32) || (fc_0 == 8'd33) || (fc_0 == 8'd35);
    wire csr_0 = (fc_0 == 8'd21) || (fc_0 == 8'd25) || (fc_0 == 8'd32) || (fc_0 == 8'd33) || (fc_0 == 8'd35);
    wire        pal_0 = ^{csl_0, s_l0};
    wire        par_0 = ^{csr_0, s_r0};

    wire [55:0] asp_0 = {par_0, csr_0, 1'b0, 1'b0, pal_0, csl_0, 1'b0, 1'b0,
                          s_r0, s_l0};
    wire [55:0] sub_0 = pkt0_avi ? AVI_SUB : (s_type[0] ? asp_0 : acr_sub);
    wire [23:0] hdr_0 = pkt0_avi ? AVI_HDR :
                        s_type[0] ? {3'b000, (fc_0 == 8'd0), 4'b0000, 8'h01, 8'h02}
                                  : 24'h000001;
    wire [63:0] blk0_0 = {ecc56(sub_0), sub_0};

    wire [7:0]  fc_1 = s_fc1;

    wire        csl_1 = (fc_1 == 8'd20) || (fc_1 == 8'd25) || (fc_1 == 8'd32) || (fc_1 == 8'd33) || (fc_1 == 8'd35);
    wire csr_1 = (fc_1 == 8'd21) || (fc_1 == 8'd25) || (fc_1 == 8'd32) || (fc_1 == 8'd33) || (fc_1 == 8'd35);
    wire        pal_1 = ^{csl_1, s_l1};
    wire        par_1 = ^{csr_1, s_r1};

    wire [55:0] asp_1 = {par_1, csr_1, 1'b0, 1'b0, pal_1, csl_1, 1'b0, 1'b0,
                          s_r1, s_l1};
    wire [55:0] sub_1 = pkt1_aif ? AIF_SUB : (s_type[1] ? asp_1 : acr_sub);
    wire [23:0] hdr_1 = pkt1_aif ? AIF_HDR :
                        s_type[1] ? {3'b000, (fc_1 == 8'd0), 4'b0000, 8'h01, 8'h02}
                                  : 24'h000001;
    wire [63:0] blk0_1 = {ecc56(sub_1), sub_1};

    wire [7:0]  fc_2 = s_fc2;

    wire        csl_2 = (fc_2 == 8'd20) || (fc_2 == 8'd25) || (fc_2 == 8'd32) || (fc_2 == 8'd33) || (fc_2 == 8'd35);
    wire csr_2 = (fc_2 == 8'd21) || (fc_2 == 8'd25) || (fc_2 == 8'd32) || (fc_2 == 8'd33) || (fc_2 == 8'd35);
    wire        pal_2 = ^{csl_2, s_l2};
    wire        par_2 = ^{csr_2, s_r2};

    wire [55:0] asp_2 = {par_2, csr_2, 1'b0, 1'b0, pal_2, csl_2, 1'b0, 1'b0,
                          s_r2, s_l2};
    wire [55:0] sub_2 = s_avi ? AVI_SUB : (s_type[2] ? asp_2 : acr_sub);
    wire [23:0] hdr_2 = s_avi ? AVI_HDR :
                        s_type[2] ? {3'b000, (fc_2 == 8'd0), 4'b0000, 8'h01, 8'h02}
                                  : 24'h000001;
    wire [63:0] blk0_2 = {ecc56(sub_2), sub_2};

    wire [7:0]  fc_3 = s_fc3;

    wire        csl_3 = (fc_3 == 8'd20) || (fc_3 == 8'd25) || (fc_3 == 8'd32) || (fc_3 == 8'd33) || (fc_3 == 8'd35);
    wire csr_3 = (fc_3 == 8'd21) || (fc_3 == 8'd25) || (fc_3 == 8'd32) || (fc_3 == 8'd33) || (fc_3 == 8'd35);
    wire        pal_3 = ^{csl_3, s_l3};
    wire        par_3 = ^{csr_3, s_r3};

    wire [55:0] asp_3 = {par_3, csr_3, 1'b0, 1'b0, pal_3, csl_3, 1'b0, 1'b0,
                          s_r3, s_l3};
    wire [55:0] sub_3 = s_aif ? AIF_SUB : (s_type[3] ? asp_3 : acr_sub);
    wire [23:0] hdr_3 = s_aif ? AIF_HDR :
                        s_type[3] ? {3'b000, (fc_3 == 8'd0), 4'b0000, 8'h01, 8'h02}
                                  : 24'h000001;
    wire [63:0] blk0_3 = {ecc56(sub_3), sub_3};

    wire [9:0] isl = px - DI_S[9:0];
    wire [1:0] pkt = isl[6:5];
    wire [4:0] cc  = isl[4:0];

    wire [63:0] blk0_p = (pkt == 2'd0) ? blk0_0 :
                         (pkt == 2'd1) ? blk0_1 :
                         (pkt == 2'd2) ? blk0_2 : blk0_3;

    wire [63:0] rest_0 = (s_type[0] || pkt0_avi) ? 64'd0 : blk0_0;
    wire [63:0] rest_1 = (s_type[1] || pkt1_aif) ? 64'd0 : blk0_1;
    wire [63:0] rest_2 = (s_type[2] || s_avi) ? 64'd0 : blk0_2;

    wire [63:0] rest_3 = (s_type[3] || s_aif) ? 64'd0 : blk0_3;

    wire [63:0] blk1_p = (pkt == 2'd0) ? rest_0 :
                         (pkt == 2'd1) ? rest_1 :
                         (pkt == 2'd2) ? rest_2 : rest_3;

    wire [63:0] blk2_p = blk1_p;
    wire [63:0] blk3_p = blk1_p;

    wire [23:0] hdr_p = (pkt == 2'd0) ? hdr_0 :
                        (pkt == 2'd1) ? hdr_1 :
                        (pkt == 2'd2) ? hdr_2 : hdr_3;

    wire [31:0] hdrblk = {ecc24(hdr_p), hdr_p};

    wire [5:0] bi = {cc, 1'b0};

    wire [3:0] symb_c = { 1'b1, hdrblk[cc], vs, hs };
    wire [3:0] symg_c = { blk3_p[bi], blk2_p[bi], blk1_p[bi], blk0_p[bi] };
    wire [3:0] symr_c = { blk3_p[bi+6'd1], blk2_p[bi+6'd1],
                          blk1_p[bi+6'd1], blk0_p[bi+6'd1] };

    reg [9:0] grdb_c;
    always @(*) begin
        if (digrd_c) begin
            case ({vs, hs})
                2'b00:   grdb_c = 10'b1010001110;
                2'b01:   grdb_c = 10'b1001110001;
                2'b10:   grdb_c = 10'b0101100011;
                default: grdb_c = 10'b1011000011;
            endcase
        end else begin
            grdb_c = 10'b1011001100;
        end
    end

    wire [9:0] grdr_c = digrd_c ? 10'b0100110011 : 10'b1011001100;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            di_en  <= 1'b0;
            grd_en <= 1'b0;
            sym_b  <= 4'd0;
            sym_g  <= 4'd0;
            sym_r  <= 4'd0;
            grd_b  <= 10'd0;
            grd_g  <= 10'd0;
            grd_r  <= 10'd0;
        end else begin
            di_en  <= diper_c;
            grd_en <= digrd_c | vgrd_c;
            sym_b  <= symb_c;
            sym_g  <= symg_c;
            sym_r  <= symr_c;
            grd_b  <= grdb_c;
            grd_g  <= 10'b0100110011;
            grd_r  <= grdr_c;
        end
    end

endmodule
