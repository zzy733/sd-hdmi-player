`timescale 1ns / 1ps

module sdram_burst_reader
#(
    parameter integer CHUNK       = 512,
    parameter integer RD_LAT      = 5,
    parameter integer T_RCD       = 2,
    parameter integer T_RP        = 2,
    parameter integer T_RFC       = 3,
    parameter integer T_MRD       = 2,
    parameter integer INIT_WAIT   = 4800
)
(
    input  wire        clk,
    input  wire        rst_n,

    output reg         ready,

    input  wire        start,
    input  wire [20:0] base_word,
    input  wire [31:0] total_words,

    output reg  [31:0] data,
    output reg         data_valid,
    output reg         busy,
    output reg         done,

    output reg  [10:0] o_addr,
    output reg  [1:0]  o_ba,
    output reg         o_cs_n,
    output reg         o_ras_n,
    output reg         o_cas_n,
    output reg         o_we_n,
    output reg         o_cke,
    output reg  [3:0]  o_dm,
    input  wire [31:0] i_dq
);

    localparam [4:0] S_PWR       = 5'd0,
                     S_IPRE      = 5'd1,
                     S_IRP       = 5'd2,
                     S_IREF      = 5'd3,
                     S_IRFC      = 5'd4,
                     S_IMRS      = 5'd5,
                     S_IMRD      = 5'd6,
                     S_IDLE      = 5'd7,
                     S_ACTIVE    = 5'd8,
                     S_TRCD      = 5'd9,
                     S_READ      = 5'd10,
                     S_DRAIN     = 5'd11,
                     S_PRE       = 5'd12,
                     S_TRP       = 5'd13,
                     S_REFRESH   = 5'd14,
                     S_TRFC      = 5'd15,
                     S_END       = 5'd16;

    reg [4:0]  state;
    reg [14:0] wait_cnt;
    reg [3:0]  ref_cnt;
    reg [3:0]  sub_cnt;
    reg [20:0] wa;
    reg [31:0] remain;
    reg [10:0] chunk_cnt;
    reg [10:0] chunk_lim;
    reg [5:0]  rd_dly;

    reg [10:0] c_addr;
    reg [1:0]  c_ba;
    reg        c_cs_n;
    reg        c_ras_n;
    reg        c_cas_n;
    reg        c_we_n;
    reg        c_cke;
    reg [3:0]  c_dm;

    wire [1:0]  cur_bank = wa[1:0];
    wire [7:0]  cur_col  = wa[9:2];
    wire [10:0] cur_row  = wa[20:10];

    wire [31:0] room      = 32'd1024 - {21'd0, wa[9:0]};
    wire [31:0] lim_chunk = CHUNK;
    wire [31:0] lim_a     = (room   < lim_chunk) ? room   : lim_chunk;
    wire [31:0] lim_b     = (remain < lim_a    ) ? remain : lim_a;
    wire [10:0] lim_w     = lim_b[10:0];

    wire rd_hit = rd_dly[RD_LAT-1];

    always @(negedge clk or negedge rst_n) begin
        if (!rst_n) begin
            o_addr  <= 11'd0;
            o_ba    <= 2'd0;
            o_cs_n  <= 1'b1;
            o_ras_n <= 1'b1;
            o_cas_n <= 1'b1;
            o_we_n  <= 1'b1;
            o_cke   <= 1'b1;
            o_dm    <= 4'b0000;
        end else begin
            o_addr  <= c_addr;
            o_ba    <= c_ba;
            o_cs_n  <= c_cs_n;
            o_ras_n <= c_ras_n;
            o_cas_n <= c_cas_n;
            o_we_n  <= c_we_n;
            o_cke   <= c_cke;
            o_dm    <= c_dm;
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= S_PWR;
            wait_cnt   <= 15'd0;
            ref_cnt    <= 4'd0;
            sub_cnt    <= 4'd0;
            wa         <= 21'd0;
            remain     <= 32'd0;
            chunk_cnt  <= 11'd0;
            chunk_lim  <= 11'd0;
            rd_dly     <= 6'd0;
            data       <= 32'd0;
            data_valid <= 1'b0;
            busy       <= 1'b0;
            done       <= 1'b0;
            ready      <= 1'b0;
            c_addr     <= 11'd0;
            c_ba       <= 2'd0;
            c_cs_n     <= 1'b1;
            c_ras_n    <= 1'b1;
            c_cas_n    <= 1'b1;
            c_we_n     <= 1'b1;
            c_cke      <= 1'b1;
            c_dm       <= 4'b0000;
        end else begin
            data_valid <= 1'b0;
            done       <= 1'b0;
            rd_dly     <= {rd_dly[4:0], (state == S_READ)};

            if (rd_hit) begin
                data       <= i_dq;
                data_valid <= 1'b1;
            end

            case (state)

                S_PWR: begin
                    c_ras_n <= 1'b1; c_cas_n <= 1'b1; c_we_n <= 1'b1;
                    c_cs_n  <= 1'b0; c_cke   <= 1'b1;
                    if (wait_cnt == INIT_WAIT - 1) begin
                        wait_cnt <= 15'd0;
                        state    <= S_IPRE;
                    end else wait_cnt <= wait_cnt + 1'b1;
                end

                S_IPRE: begin
                    c_cs_n  <= 1'b0; c_ras_n <= 1'b0; c_cas_n <= 1'b1; c_we_n <= 1'b0;
                    c_addr  <= 11'b100_0000_0000;
                    c_ba    <= 2'd0;
                    sub_cnt <= 4'd0;
                    state   <= S_IRP;
                end
                S_IRP: begin
                    c_ras_n <= 1'b1; c_cas_n <= 1'b1; c_we_n <= 1'b1;
                    if (sub_cnt == T_RP - 1) begin
                        sub_cnt <= 4'd0; ref_cnt <= 4'd0; state <= S_IREF;
                    end else sub_cnt <= sub_cnt + 1'b1;
                end

                S_IREF: begin
                    c_cs_n  <= 1'b0; c_ras_n <= 1'b0; c_cas_n <= 1'b0; c_we_n <= 1'b1;
                    c_addr  <= 11'd0;
                    sub_cnt <= 4'd0;
                    state   <= S_IRFC;
                end
                S_IRFC: begin
                    c_ras_n <= 1'b1; c_cas_n <= 1'b1; c_we_n <= 1'b1;
                    if (sub_cnt == T_RFC - 1) begin
                        sub_cnt <= 4'd0;
                        if (ref_cnt == 4'd7) state <= S_IMRS;
                        else begin ref_cnt <= ref_cnt + 1'b1; state <= S_IREF; end
                    end else sub_cnt <= sub_cnt + 1'b1;
                end

                S_IMRS: begin
                    c_cs_n  <= 1'b0; c_ras_n <= 1'b0; c_cas_n <= 1'b0; c_we_n <= 1'b0;
                    c_addr  <= 11'h030;
                    c_ba    <= 2'd0;
                    sub_cnt <= 4'd0;
                    c_dm    <= 4'b0000;
                    state   <= S_IMRD;
                end
                S_IMRD: begin
                    c_ras_n <= 1'b1; c_cas_n <= 1'b1; c_we_n <= 1'b1;
                    if (sub_cnt == T_MRD - 1) begin
                        sub_cnt <= 4'd0;
                        ready   <= 1'b1;
                        state   <= S_IDLE;
                    end else sub_cnt <= sub_cnt + 1'b1;
                end

                S_IDLE: begin
                    busy    <= 1'b0;
                    c_ras_n <= 1'b1; c_cas_n <= 1'b1; c_we_n <= 1'b1;
                    if (start) begin
                        wa      <= base_word;
                        remain  <= total_words;
                        busy    <= 1'b1;
                        sub_cnt <= 4'd0;

                        state   <= (total_words == 32'd0) ? S_END : S_ACTIVE;
                    end
                end

                S_ACTIVE: begin
                    c_cs_n  <= 1'b0; c_ras_n <= 1'b0; c_cas_n <= 1'b1; c_we_n <= 1'b1;
                    c_addr  <= cur_row;
                    c_ba    <= sub_cnt[1:0];
                    c_dm    <= 4'b0000;
                    if (sub_cnt == 4'd3) begin
                        sub_cnt <= 4'd0; state <= S_TRCD;
                    end else sub_cnt <= sub_cnt + 1'b1;
                end

                S_TRCD: begin
                    c_ras_n <= 1'b1; c_cas_n <= 1'b1; c_we_n <= 1'b1;
                    if (sub_cnt == T_RCD - 1) begin
                        sub_cnt   <= 4'd0;
                        chunk_cnt <= 11'd0;
                        chunk_lim <= lim_w;
                        state     <= S_READ;
                    end else sub_cnt <= sub_cnt + 1'b1;
                end

                S_READ: begin
                    c_cs_n  <= 1'b0; c_ras_n <= 1'b1; c_cas_n <= 1'b0; c_we_n <= 1'b1;
                    c_addr  <= {3'd0, cur_col};
                    c_ba    <= cur_bank;
                    c_dm    <= 4'b0000;

                    wa        <= wa + 1'b1;
                    chunk_cnt <= chunk_cnt + 1'b1;
                    remain    <= remain - 1'b1;

                    if (chunk_cnt == chunk_lim - 1'b1) state <= S_DRAIN;
                end

                S_DRAIN: begin
                    c_ras_n <= 1'b1; c_cas_n <= 1'b1; c_we_n <= 1'b1;
                    if (sub_cnt == RD_LAT) begin
                        sub_cnt <= 4'd0; state <= S_PRE;
                    end else sub_cnt <= sub_cnt + 1'b1;
                end

                S_PRE: begin
                    c_cs_n  <= 1'b0; c_ras_n <= 1'b0; c_cas_n <= 1'b1; c_we_n <= 1'b0;
                    c_addr  <= 11'b100_0000_0000;
                    c_ba    <= 2'd0;
                    sub_cnt <= 4'd0;
                    state   <= S_TRP;
                end
                S_TRP: begin
                    c_ras_n <= 1'b1; c_cas_n <= 1'b1; c_we_n <= 1'b1;
                    if (sub_cnt == T_RP - 1) begin
                        sub_cnt <= 4'd0; state <= S_REFRESH;
                    end else sub_cnt <= sub_cnt + 1'b1;
                end
                S_REFRESH: begin
                    c_cs_n  <= 1'b0; c_ras_n <= 1'b0; c_cas_n <= 1'b0; c_we_n <= 1'b1;
                    c_addr  <= 11'd0;
                    sub_cnt <= 4'd0;
                    state   <= S_TRFC;
                end
                S_TRFC: begin
                    c_ras_n <= 1'b1; c_cas_n <= 1'b1; c_we_n <= 1'b1;
                    if (sub_cnt == T_RFC - 1) begin
                        sub_cnt <= 4'd0;
                        if (remain == 32'd0) state <= S_END;
                        else                 state <= S_ACTIVE;
                    end else sub_cnt <= sub_cnt + 1'b1;
                end

                S_END: begin
                    busy  <= 1'b0;
                    done  <= 1'b1;
                    state <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
