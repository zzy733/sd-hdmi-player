`timescale 1ns / 1ps

module jpeg_huff (
    input  wire        clk,
    input  wire        rst_n,

    input  wire [7:0]  in_byte,
    input  wire        in_valid,
    output wire        in_ready,
    input  wire        in_eof,

    input  wire        cmd_valid,
    input  wire        cmd_kind,
    input  wire        cmd_tbl,
    input  wire        cmd_sym_kind,
    input  wire [4:0]  cmd_n,

    output reg         rsp_valid,
    output reg  [15:0] rsp_data,
    output wire        busy,

    output reg  [7:0]  err
);

    `include "jpeg_tables.v"

    localparam integer ERR_BADCODE = 8'hE1;
    localparam integer ERR_EOF     = 8'hE2;

    localparam [1:0] S_IDLE = 2'd0,
                     S_WAIT = 2'd1,
                     S_GO   = 2'd2;

    reg [1:0]  state;
    reg [31:0] bb;
    reg [5:0]  bc;
    reg        kind_r, tbl_r, symkind_r;
    reg [4:0]  n_r;
    reg        cmd_v_d;
    reg [5:0]  consume_n;
    reg        fill_en;

    assign in_ready = (state != S_IDLE) && (bc <= 6'd24) && (bc != 6'd32);
    assign busy     = (state != S_IDLE);

    wire [4:0] want = kind_r ? n_r : 5'd16;
    wire       have = (bc >= {1'b0, want});
    wire       eof_ok = in_eof && (bc != 6'd0);

    wire [5:0]  sh16 = bc - 6'd16;
    wire [31:0] ps   = bb >> sh16;
    wire [15:0] p16  = ps[15:0];

    wire [15:0] c1  = {15'd0, p16[15]};
    wire [15:0] c2  = {14'd0, p16[15:14]};
    wire [15:0] c3  = {13'd0, p16[15:13]};
    wire [15:0] c4  = {12'd0, p16[15:12]};
    wire [15:0] c5  = {11'd0, p16[15:11]};
    wire [15:0] c6  = {10'd0, p16[15:10]};
    wire [15:0] c7  = { 9'd0, p16[15:9]};
    wire [15:0] c8  = { 8'd0, p16[15:8]};
    wire [15:0] c9  = { 7'd0, p16[15:7]};
    wire [15:0] c10 = { 6'd0, p16[15:6]};
    wire [15:0] c11 = { 5'd0, p16[15:5]};
    wire [15:0] c12 = { 4'd0, p16[15:4]};
    wire [15:0] c13 = { 3'd0, p16[15:3]};
    wire [15:0] c14 = { 2'd0, p16[15:2]};
    wire [15:0] c15 = { 1'd0, p16[15:1]};
    wire [15:0] c16 = p16;

    wire [31:0] mc1  = JT_MAXCODE(tbl_r, symkind_r, 5'd1);
    wire [31:0] mc2  = JT_MAXCODE(tbl_r, symkind_r, 5'd2);
    wire [31:0] mc3  = JT_MAXCODE(tbl_r, symkind_r, 5'd3);
    wire [31:0] mc4  = JT_MAXCODE(tbl_r, symkind_r, 5'd4);
    wire [31:0] mc5  = JT_MAXCODE(tbl_r, symkind_r, 5'd5);
    wire [31:0] mc6  = JT_MAXCODE(tbl_r, symkind_r, 5'd6);
    wire [31:0] mc7  = JT_MAXCODE(tbl_r, symkind_r, 5'd7);
    wire [31:0] mc8  = JT_MAXCODE(tbl_r, symkind_r, 5'd8);
    wire [31:0] mc9  = JT_MAXCODE(tbl_r, symkind_r, 5'd9);
    wire [31:0] mc10 = JT_MAXCODE(tbl_r, symkind_r, 5'd10);
    wire [31:0] mc11 = JT_MAXCODE(tbl_r, symkind_r, 5'd11);
    wire [31:0] mc12 = JT_MAXCODE(tbl_r, symkind_r, 5'd12);
    wire [31:0] mc13 = JT_MAXCODE(tbl_r, symkind_r, 5'd13);
    wire [31:0] mc14 = JT_MAXCODE(tbl_r, symkind_r, 5'd14);
    wire [31:0] mc15 = JT_MAXCODE(tbl_r, symkind_r, 5'd15);
    wire [31:0] mc16 = JT_MAXCODE(tbl_r, symkind_r, 5'd16);

    wire [31:0] mn1  = JT_MINCODE(tbl_r, symkind_r, 5'd1);
    wire [31:0] mn2  = JT_MINCODE(tbl_r, symkind_r, 5'd2);
    wire [31:0] mn3  = JT_MINCODE(tbl_r, symkind_r, 5'd3);
    wire [31:0] mn4  = JT_MINCODE(tbl_r, symkind_r, 5'd4);
    wire [31:0] mn5  = JT_MINCODE(tbl_r, symkind_r, 5'd5);
    wire [31:0] mn6  = JT_MINCODE(tbl_r, symkind_r, 5'd6);
    wire [31:0] mn7  = JT_MINCODE(tbl_r, symkind_r, 5'd7);
    wire [31:0] mn8  = JT_MINCODE(tbl_r, symkind_r, 5'd8);
    wire [31:0] mn9  = JT_MINCODE(tbl_r, symkind_r, 5'd9);
    wire [31:0] mn10 = JT_MINCODE(tbl_r, symkind_r, 5'd10);
    wire [31:0] mn11 = JT_MINCODE(tbl_r, symkind_r, 5'd11);
    wire [31:0] mn12 = JT_MINCODE(tbl_r, symkind_r, 5'd12);
    wire [31:0] mn13 = JT_MINCODE(tbl_r, symkind_r, 5'd13);
    wire [31:0] mn14 = JT_MINCODE(tbl_r, symkind_r, 5'd14);
    wire [31:0] mn15 = JT_MINCODE(tbl_r, symkind_r, 5'd15);
    wire [31:0] mn16 = JT_MINCODE(tbl_r, symkind_r, 5'd16);

    wire [31:0] vp1  = JT_VALPTR(tbl_r, symkind_r, 5'd1);
    wire [31:0] vp2  = JT_VALPTR(tbl_r, symkind_r, 5'd2);
    wire [31:0] vp3  = JT_VALPTR(tbl_r, symkind_r, 5'd3);
    wire [31:0] vp4  = JT_VALPTR(tbl_r, symkind_r, 5'd4);
    wire [31:0] vp5  = JT_VALPTR(tbl_r, symkind_r, 5'd5);
    wire [31:0] vp6  = JT_VALPTR(tbl_r, symkind_r, 5'd6);
    wire [31:0] vp7  = JT_VALPTR(tbl_r, symkind_r, 5'd7);
    wire [31:0] vp8  = JT_VALPTR(tbl_r, symkind_r, 5'd8);
    wire [31:0] vp9  = JT_VALPTR(tbl_r, symkind_r, 5'd9);
    wire [31:0] vp10 = JT_VALPTR(tbl_r, symkind_r, 5'd10);
    wire [31:0] vp11 = JT_VALPTR(tbl_r, symkind_r, 5'd11);
    wire [31:0] vp12 = JT_VALPTR(tbl_r, symkind_r, 5'd12);
    wire [31:0] vp13 = JT_VALPTR(tbl_r, symkind_r, 5'd13);
    wire [31:0] vp14 = JT_VALPTR(tbl_r, symkind_r, 5'd14);
    wire [31:0] vp15 = JT_VALPTR(tbl_r, symkind_r, 5'd15);
    wire [31:0] vp16 = JT_VALPTR(tbl_r, symkind_r, 5'd16);

    wire h1  = (mc1  != 32'hFFFFFFFF) && ({16'd0, c1 } >= mn1 ) && ({16'd0, c1 } <= mc1 );
    wire h2  = (mc2  != 32'hFFFFFFFF) && ({16'd0, c2 } >= mn2 ) && ({16'd0, c2 } <= mc2 );
    wire h3  = (mc3  != 32'hFFFFFFFF) && ({16'd0, c3 } >= mn3 ) && ({16'd0, c3 } <= mc3 );
    wire h4  = (mc4  != 32'hFFFFFFFF) && ({16'd0, c4 } >= mn4 ) && ({16'd0, c4 } <= mc4 );
    wire h5  = (mc5  != 32'hFFFFFFFF) && ({16'd0, c5 } >= mn5 ) && ({16'd0, c5 } <= mc5 );
    wire h6  = (mc6  != 32'hFFFFFFFF) && ({16'd0, c6 } >= mn6 ) && ({16'd0, c6 } <= mc6 );
    wire h7  = (mc7  != 32'hFFFFFFFF) && ({16'd0, c7 } >= mn7 ) && ({16'd0, c7 } <= mc7 );
    wire h8  = (mc8  != 32'hFFFFFFFF) && ({16'd0, c8 } >= mn8 ) && ({16'd0, c8 } <= mc8 );
    wire h9  = (mc9  != 32'hFFFFFFFF) && ({16'd0, c9 } >= mn9 ) && ({16'd0, c9 } <= mc9 );
    wire h10 = (mc10 != 32'hFFFFFFFF) && ({16'd0, c10} >= mn10) && ({16'd0, c10} <= mc10);
    wire h11 = (mc11 != 32'hFFFFFFFF) && ({16'd0, c11} >= mn11) && ({16'd0, c11} <= mc11);
    wire h12 = (mc12 != 32'hFFFFFFFF) && ({16'd0, c12} >= mn12) && ({16'd0, c12} <= mc12);
    wire h13 = (mc13 != 32'hFFFFFFFF) && ({16'd0, c13} >= mn13) && ({16'd0, c13} <= mc13);
    wire h14 = (mc14 != 32'hFFFFFFFF) && ({16'd0, c14} >= mn14) && ({16'd0, c14} <= mc14);
    wire h15 = (mc15 != 32'hFFFFFFFF) && ({16'd0, c15} >= mn15) && ({16'd0, c15} <= mc15);
    wire h16 = (mc16 != 32'hFFFFFFFF) && ({16'd0, c16} >= mn16) && ({16'd0, c16} <= mc16);

    wire [15:0] hit_v = {h16, h15, h14, h13, h12, h11, h10, h9, h8, h7, h6, h5, h4, h3, h2, h1};
    wire        any_hit = |hit_v;
    wire [4:0]  len_sel = h1  ? 5'd1  : h2  ? 5'd2  : h3  ? 5'd3  : h4  ? 5'd4  :
                          h5  ? 5'd5  : h6  ? 5'd6  : h7  ? 5'd7  : h8  ? 5'd8  :
                          h9  ? 5'd9  : h10 ? 5'd10 : h11 ? 5'd11 : h12 ? 5'd12 :
                          h13 ? 5'd13 : h14 ? 5'd14 : h15 ? 5'd15 : 5'd16;

    wire [31:0] idx_sel =
        h1  ? ({16'd0, c1 } - mn1 ) :
        h2  ? ({16'd0, c2 } - mn2 ) :
        h3  ? ({16'd0, c3 } - mn3 ) :
        h4  ? ({16'd0, c4 } - mn4 ) :
        h5  ? ({16'd0, c5 } - mn5 ) :
        h6  ? ({16'd0, c6 } - mn6 ) :
        h7  ? ({16'd0, c7 } - mn7 ) :
        h8  ? ({16'd0, c8 } - mn8 ) :
        h9  ? ({16'd0, c9 } - mn9 ) :
        h10 ? ({16'd0, c10} - mn10) :
        h11 ? ({16'd0, c11} - mn11) :
        h12 ? ({16'd0, c12} - mn12) :
        h13 ? ({16'd0, c13} - mn13) :
        h14 ? ({16'd0, c14} - mn14) :
        h15 ? ({16'd0, c15} - mn15) :
              ({16'd0, c16} - mn16);

    wire [31:0] idx_off = idx_sel;
    wire [31:0] vp_base =
        h1  ? vp1  : h2  ? vp2  : h3  ? vp3  : h4  ? vp4  :
        h5  ? vp5  : h6  ? vp6  : h7  ? vp7  : h8  ? vp8  :
        h9  ? vp9  : h10 ? vp10 : h11 ? vp11 : h12 ? vp12 :
        h13 ? vp13 : h14 ? vp14 : h15 ? vp15 : vp16;

    wire [7:0] sym_idx = vp_base[7:0] + idx_off[7:0];
    wire [7:0] sym_sel = JT_HUFFVAL(tbl_r, symkind_r, sym_idx);

    wire [5:0]  shn = bc - {1'b0, n_r};
    wire [31:0] prn = bb >> shn;
    wire [15:0] raw_bits = prn[15:0];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state     <= S_IDLE;
            cmd_v_d   <= 1'b0;
            bb        <= 32'd0;
            bc        <= 6'd0;
            kind_r    <= 1'b0;
            tbl_r     <= 1'b0;
            symkind_r <= 1'b0;
            n_r       <= 5'd0;
            rsp_valid <= 1'b0;
            rsp_data  <= 16'd0;
            err       <= 8'd0;
        end else begin
            rsp_valid <= 1'b0;

            cmd_v_d   <= cmd_valid;
            fill_en   = in_valid && in_ready;
            consume_n = 6'd0;

            case (state)
            S_IDLE: if (cmd_valid && !cmd_v_d) begin
                kind_r    <= cmd_kind;
                tbl_r     <= cmd_tbl;
                symkind_r <= cmd_sym_kind;
                n_r       <= cmd_n;
                state     <= S_WAIT;
            end

            S_WAIT: begin
                if (have || in_eof) state <= S_GO;
            end

            S_GO: begin
                if (kind_r) begin

                    if (bc >= {1'b0, n_r}) begin
                        rsp_data  <= raw_bits & ((16'd1 << n_r) - 16'd1);
                        consume_n =  {1'b0, n_r};
                        rsp_valid <= 1'b1;
                        state     <= S_IDLE;
                    end else begin
                        rsp_data  <= raw_bits & ((16'd1 << n_r) - 16'd1);
                        consume_n =  bc;
                        rsp_valid <= 1'b1;
                        err       <= ERR_EOF;
                        state     <= S_IDLE;
                    end
                end else if (bc >= 6'd16) begin
                    if (any_hit) begin
                        rsp_data  <= {8'd0, sym_sel};
                        consume_n =  {1'b0, len_sel};
                        rsp_valid <= 1'b1;
                        state     <= S_IDLE;
                    end else if (in_eof || bc >= 6'd32) begin

                        rsp_data  <= 16'd0;
                        consume_n =  bc;
                        rsp_valid <= 1'b1;
                        err       <= ERR_BADCODE;
                        state     <= S_IDLE;
                    end else begin
                        state <= S_WAIT;
                    end
                end else if (in_eof) begin

                    rsp_data  <= 16'd0;
                    consume_n =  bc;
                    rsp_valid <= 1'b1;
                    state     <= S_IDLE;
                end else begin
                    state <= S_WAIT;
                end
            end
            default: state <= S_IDLE;
            endcase

            if (fill_en) bb <= (bb << 8) | {24'd0, in_byte};
            bc <= bc + (fill_en ? 6'd8 : 6'd0) - consume_n;
        end
    end

endmodule
