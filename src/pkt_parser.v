`timescale 1ns / 1ps

module pkt_parser
#(
    parameter integer MAX_LEN = 1024
)
(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        rx_valid,
    input  wire [7:0]  rx_data,
    input  wire        rx_frame_err,

    output reg  [7:0]  o_cmd,
    output reg  [15:0] o_len,
    output reg  [7:0]  o_byte,
    output reg         o_byte_valid,
    output reg         frame_ok,
    output reg         frame_err,
    output reg         frame_active,
    output reg         o_cmd_valid
);

    localparam [2:0] S_AA    = 3'd0,
                     S_55    = 3'd1,
                     S_CMD   = 3'd2,
                     S_LENL  = 3'd3,
                     S_LENH  = 3'd4,
                     S_DATA  = 3'd5,
                     S_CRCL  = 3'd6,
                     S_CRCH  = 3'd7;

    reg [2:0]  state;
    reg [15:0] byte_cnt;
    reg [15:0] len_r;
    reg [7:0]  crc_low_r;

    reg        crc_init;
    wire [15:0] crc_calc;

    crc16 u_crc (
        .clk   (clk),
        .rst_n (rst_n),
        .init  (crc_init),
        .valid (rx_valid & ((state==S_CMD) | (state==S_LENL) |
                            (state==S_LENH) | (state==S_DATA))),
        .data  (rx_data),
        .crc   (crc_calc)
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state        <= S_AA;
            byte_cnt     <= 16'd0;
            len_r        <= 16'd0;
            crc_low_r    <= 8'd0;
            o_cmd        <= 8'd0;
            o_len        <= 16'd0;
            o_byte       <= 8'd0;
            o_byte_valid <= 1'b0;
            frame_ok     <= 1'b0;
            frame_err    <= 1'b0;
            frame_active <= 1'b0;
            crc_init     <= 1'b0;
            o_cmd_valid  <= 1'b0;
        end else begin

            frame_ok     <= 1'b0;
            frame_err    <= 1'b0;
            o_byte_valid <= 1'b0;
            crc_init     <= 1'b0;
            o_cmd_valid  <= 1'b0;

            if (rx_frame_err && (state != S_AA)) begin
                frame_err    <= 1'b1;
                frame_active <= 1'b0;
                state        <= S_AA;
            end else if (rx_valid) begin

                case (state)

                    S_AA: begin
                        frame_active <= 1'b0;
                        if (rx_data == 8'hAA) begin
                            state        <= S_55;
                            frame_active <= 1'b1;
                        end
                    end

                    S_55: begin
                        if (rx_data == 8'h55) begin

                            crc_init <= 1'b1;
                            state    <= S_CMD;
                        end else if (rx_data == 8'hAA) begin
                            state <= S_55;
                        end else begin
                            state        <= S_AA;
                            frame_active <= 1'b0;
                        end
                    end

                    S_CMD: begin
                        o_cmd       <= rx_data;
                        o_cmd_valid <= 1'b1;
                        state       <= S_LENL;
                    end

                    S_LENL: begin
                        len_r[7:0] <= rx_data;
                        state      <= S_LENH;
                    end

                    S_LENH: begin
                        len_r[15:8] <= rx_data;
                        o_len       <= {rx_data, len_r[7:0]};
                        byte_cnt    <= 16'd0;

                        if ({rx_data, len_r[7:0]} > MAX_LEN) begin
                            frame_err    <= 1'b1;
                            frame_active <= 1'b0;
                            state        <= S_AA;
                        end else if ({rx_data, len_r[7:0]} == 16'd0) begin
                            state <= S_CRCL;
                        end else begin
                            state <= S_DATA;
                        end
                    end

                    S_DATA: begin
                        o_byte       <= rx_data;
                        o_byte_valid <= 1'b1;
                        byte_cnt     <= byte_cnt + 1'b1;

                        if (byte_cnt + 1'b1 == len_r)
                            state <= S_CRCL;
                    end

                    S_CRCL: begin
                        crc_low_r <= rx_data;
                        state     <= S_CRCH;
                    end

                    S_CRCH: begin

                        if ({rx_data, crc_low_r} == crc_calc) begin
                            frame_ok <= 1'b1;
                        end else begin
                            frame_err <= 1'b1;
                        end
                        frame_active <= 1'b0;
                        state        <= S_AA;
                    end

                    default: state <= S_AA;
                endcase
            end
        end
    end

endmodule
