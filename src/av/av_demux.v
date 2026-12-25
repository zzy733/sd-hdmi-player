`timescale 1ns / 1ps

module av_demux (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        start,

    input  wire        b_valid,
    input  wire [7:0]  b_byte,

    output reg         hdr_done,
    output reg         hdr_bad,
    output reg  [15:0] h_w,
    output reg  [15:0] h_h,
    output reg  [15:0] h_spf,
    output reg  [15:0] h_frames,
    output reg  [31:0] h_stream_off,
    output reg  [31:0] h_stream_len,
    output reg  [15:0] h_vslice,
    output reg  [15:0] h_aslice,
    output reg  [15:0] h_apairs,
    output reg  [15:0] h_slices,

    output reg         pal_we,
    output reg  [7:0]  pal_addr,
    output reg  [15:0] pal_data,

    output reg  [7:0]  v_byte,
    output reg         v_vld,
    output reg         v_fsop,
    output reg         v_flast,
    output reg  [15:0] v_fidx,

    output reg  [7:0]  a_byte,
    output reg         a_vld,

    output reg         stream_end,
    output reg  [3:0]  err
);

    localparam [10:0] HDR_BYTES = 11'd1024;

    localparam [1:0] ST_HDR = 2'd0,
                     ST_CH  = 2'd1,
                     ST_PAY = 2'd2,
                     ST_END = 2'd3;

    localparam [7:0] KIND_VIDEO = 8'd0,
                     KIND_AUDIO = 8'd1,
                     KIND_END   = 8'd2;

    localparam [31:0] MAGIC = 32'h4431_3456;

    reg [1:0]  st;
    reg [9:0]  hcnt;
    reg [31:0] mag;
    reg [7:0]  h_ver, h_codec;
    reg [7:0]  pal_lo;

    reg [2:0]  cph;
    reg [15:0] c_len;
    reg [7:0]  c_kind, c_flags;
    reg [15:0] c_seq, c_aux;
    reg [15:0] pl_left;
    reg [15:0] pl_cnt;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st         <= ST_HDR;
            hcnt       <= 10'd0;
            mag        <= 32'd0;
            h_ver      <= 8'd0;
            h_codec    <= 8'd0;
            pal_lo     <= 8'd0;
            pal_we     <= 1'b0;
            pal_addr   <= 8'd0;
            pal_data   <= 16'd0;
            hdr_done   <= 1'b0;
            hdr_bad    <= 1'b0;
            h_w        <= 16'd0;
            h_h        <= 16'd0;
            h_spf      <= 16'd0;
            h_frames   <= 16'd0;
            h_stream_off <= 32'd0;
            h_stream_len <= 32'd0;
            h_vslice   <= 16'd0;
            h_aslice   <= 16'd0;
            h_apairs   <= 16'd0;
            h_slices   <= 16'd0;
            cph        <= 3'd0;
            c_len      <= 16'd0;
            c_kind     <= 8'd0;
            c_flags    <= 8'd0;
            c_seq      <= 16'd0;
            c_aux      <= 16'd0;
            pl_left    <= 16'd0;
            pl_cnt     <= 16'd0;
            v_byte     <= 8'd0;
            v_vld      <= 1'b0;
            v_fsop     <= 1'b0;
            v_flast    <= 1'b0;
            v_fidx     <= 16'd0;
            a_byte     <= 8'd0;
            a_vld      <= 1'b0;
            stream_end <= 1'b0;
            err        <= 4'd0;
        end else begin

            pal_we     <= 1'b0;
            v_vld      <= 1'b0;
            v_fsop     <= 1'b0;
            v_flast    <= 1'b0;
            a_vld      <= 1'b0;
            stream_end <= 1'b0;

            if (start) begin
                st       <= ST_HDR;
                hcnt     <= 10'd0;
                hdr_done <= 1'b0;
                hdr_bad  <= 1'b0;
                err      <= 4'd0;
                cph      <= 3'd0;
                pl_left  <= 16'd0;
            end else if (b_valid) begin
                case (st)

                    ST_HDR: begin
                        case (hcnt)
                            10'd0, 10'd1, 10'd2, 10'd3:
                                mag <= {mag[23:0], b_byte};

                            10'd4:  h_ver   <= b_byte;
                            10'd5:  h_codec <= b_byte;
                            10'd6:  h_w[7:0]   <= b_byte;
                            10'd7:  h_w[15:8]  <= b_byte;
                            10'd8:  h_h[7:0]   <= b_byte;
                            10'd9:  h_h[15:8]  <= b_byte;
                            10'd10: h_spf[7:0]   <= b_byte;
                            10'd11: h_spf[15:8]  <= b_byte;
                            10'd12: h_frames[7:0]  <= b_byte;
                            10'd13: h_frames[15:8] <= b_byte;

                            10'd14: h_stream_off    <= {24'd0, b_byte};
                            10'd15: h_stream_off    <= {8'd0, b_byte, h_stream_off[7:0]};
                            10'd16: h_stream_off    <= {b_byte, h_stream_off[15:0]};
                            10'd17: h_stream_off[31:24] <= b_byte;

                            10'd18: h_stream_len    <= {24'd0, b_byte};
                            10'd19: h_stream_len    <= {8'd0, b_byte, h_stream_len[7:0]};
                            10'd20: h_stream_len    <= {b_byte, h_stream_len[15:0]};
                            10'd21: h_stream_len[31:24] <= b_byte;

                            10'd28: h_vslice[7:0]  <= b_byte;
                            10'd29: h_vslice[15:8] <= b_byte;
                            10'd30: h_aslice[7:0]  <= b_byte;
                            10'd31: h_aslice[15:8] <= b_byte;
                            10'd32: h_apairs[7:0]  <= b_byte;
                            10'd33: h_apairs[15:8] <= b_byte;
                            10'd34: h_slices[7:0]  <= b_byte;
                            10'd35: h_slices[15:8] <= b_byte;

                            default: ;
                        endcase

                        if (hcnt[9]) begin
                            if (!hcnt[0]) begin
                                pal_lo <= b_byte;
                            end else begin
                                pal_we   <= 1'b1;
                                pal_addr <= hcnt[8:1];
                                pal_data <= {b_byte, pal_lo};
                            end
                        end

                        if (hcnt == HDR_BYTES[9:0] - 10'd1) begin
                            st       <= ST_CH;
                            cph      <= 3'd0;
                            hdr_done <= 1'b1;

                            if ((mag !== MAGIC) || (h_ver != 8'd1) ||
                                (h_vslice == 16'd0) || (h_slices == 16'd0))
                                hdr_bad <= 1'b1;
                        end else begin
                            hcnt <= hcnt + 10'd1;
                        end
                    end

                    ST_CH: begin
                        case (cph)
                            3'd0: c_len[7:0]   <= b_byte;
                            3'd1: c_len[15:8]  <= b_byte;
                            3'd2: c_kind       <= b_byte;
                            3'd3: c_flags      <= b_byte;
                            3'd4: c_seq[7:0]   <= b_byte;
                            3'd5: c_seq[15:8]  <= b_byte;
                            3'd6: c_aux[7:0]   <= b_byte;
                            default: c_aux[15:8] <= b_byte;
                        endcase

                        if (cph == 3'd7) begin
                            cph <= 3'd0;
                            if (c_kind == KIND_END) begin
                                st         <= ST_END;
                                stream_end <= 1'b1;
                            end else if (c_len == 16'd0) begin

                                st <= ST_CH;
                            end else if (c_kind > KIND_AUDIO) begin
                                err <= 4'd1;
                                st  <= ST_END;
                            end else begin
                                v_fidx  <= c_seq;
                                pl_left <= c_len;
                                pl_cnt  <= 16'd0;
                                st      <= ST_PAY;
                            end
                        end else begin
                            cph <= cph + 3'd1;
                        end
                    end

                    ST_PAY: begin
                        if (c_kind == KIND_VIDEO) begin
                            v_vld   <= 1'b1;
                            v_byte  <= b_byte;
                            v_flast <= (pl_left == 16'd1) && c_flags[1];
                            if ((pl_cnt == 16'd0) && c_flags[0]) begin
                                v_fsop <= 1'b1;
                                v_fidx <= c_seq;
                            end
                        end else begin
                            a_vld  <= 1'b1;
                            a_byte <= b_byte;
                        end

                        pl_cnt  <= pl_cnt + 16'd1;
                        pl_left <= pl_left - 16'd1;
                        if (pl_left == 16'd1)
                            st <= ST_CH;
                    end

                    ST_END: begin
                        st <= ST_END;
                    end

                    default: st <= ST_HDR;
                endcase
            end
        end
    end

endmodule
