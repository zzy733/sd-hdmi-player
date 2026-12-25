`timescale 1ns / 1ps

module img_writer
#(
    parameter [20:0] SLOT_WORDS = 21'd262_144,
    parameter [3:0]  SLOT_MAX   = 4'd7
)
(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        cmd_valid,
    input  wire [7:0]  cmd,
    input  wire        byte_valid,
    input  wire [7:0]  byte_data,

    output reg         sdram_valid,
    input  wire        sdram_ready,
    output wire [31:0] sdram_addr,
    output reg  [31:0] sdram_wdata,
    output wire [3:0]  sdram_wstrb,

    input  wire        sdram_init_done,

    output reg  [1:0]  state,
    output reg  [3:0]  slot,
    output reg  [31:0] word_count,
    output reg  [31:0] xor_acc,
    output reg  [31:0] expect_words,
    output reg  [31:0] expect_xor,
    output reg  [3:0]  err_code,
    output reg         byte_overrun,

    output reg  [10:0] meta_w,
    output reg  [10:0] meta_h,
    output reg  [2:0]  meta_slot,
    output reg         meta_we
);

    localparam [7:0] CMD_BEGIN = 8'h30,
                     CMD_DATA  = 8'h31,
                     CMD_END   = 8'h32,
                     CMD_ABORT = 8'h33;

    localparam [1:0] ST_IDLE = 2'd0,
                     ST_RECV = 2'd1,
                     ST_DONE = 2'd2,
                     ST_ERR  = 2'd3;

    localparam [1:0] MODE_NONE = 2'd0,
                     MODE_BEGIN = 2'd1,
                     MODE_DATA  = 2'd2,
                     MODE_END   = 2'd3;

    reg [1:0]  mode;
    reg [2:0]  cmd_byte_idx;
    reg        end_ready;

    reg [1:0]  byte_idx;
    reg [31:0] word_buf;
    reg        word_full;
    reg        wr_busy;
    reg [20:0] word_addr;

    wire [31:0] slot_base = {8'd0, slot, 20'd0};
    assign sdram_addr  = slot_base + {9'd0, word_addr, 2'b00};
    assign sdram_wstrb = 4'b1111;

    wire slot_full = (word_addr >= SLOT_WORDS[20:0] - 21'd1);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state        <= ST_IDLE;
            slot         <= 4'd0;
            word_count   <= 32'd0;
            xor_acc      <= 32'd0;
            expect_words <= 32'd0;
            expect_xor   <= 32'd0;
            err_code     <= 4'd0;
            mode         <= MODE_NONE;
            cmd_byte_idx <= 3'd0;
            meta_we      <= 1'b0;
            meta_w       <= 11'd640;
            meta_h       <= 11'd480;
            end_ready    <= 1'b0;
            byte_idx     <= 2'd0;
            word_buf     <= 32'd0;
            word_full    <= 1'b0;
            wr_busy      <= 1'b0;
            word_addr    <= 21'd0;
            byte_overrun <= 1'b0;
            sdram_valid  <= 1'b0;
            sdram_wdata  <= 32'd0;
        end else begin

            if (cmd_valid) begin
                cmd_byte_idx <= 3'd0;
            meta_we      <= 1'b0;
            meta_w       <= 11'd640;
            meta_h       <= 11'd480;
                end_ready    <= 1'b0;
                case (cmd)
                    CMD_BEGIN: begin
                        mode <= MODE_BEGIN;

                        word_count   <= 32'd0;
                        xor_acc      <= 32'd0;
                        expect_words <= 32'd0;
                        expect_xor   <= 32'd0;
                        err_code     <= 4'd0;
                        byte_idx     <= 2'd0;
                        word_buf     <= 32'd0;
                        word_full    <= 1'b0;
                        word_addr    <= 21'd0;
                        byte_overrun <= 1'b0;
                    end
                    CMD_DATA: begin
                        mode <= MODE_DATA;
                    end
                    CMD_END: begin
                        mode <= MODE_END;
                    end
                    CMD_ABORT: begin
                        mode         <= MODE_NONE;
                        state        <= ST_IDLE;
                        word_full    <= 1'b0;
                    end
                    default: begin
                        mode <= MODE_NONE;
                    end
                endcase
            end

            if (byte_valid) begin
                case (mode)

                    MODE_BEGIN: begin

                        case (cmd_byte_idx[2:0])
                            3'd0: begin
                                if (byte_data[3:0] > SLOT_MAX) begin
                                    state    <= ST_ERR;
                                    err_code <= 4'd5;
                                end else begin
                                    slot      <= byte_data[3:0];
                                    meta_slot <= byte_data[2:0];
                                    state     <= ST_RECV;
                                    word_addr <= 21'd0;
                                end
                            end
                            3'd1: meta_w[7:0]  <= byte_data;
                            3'd2: meta_w[10:8] <= byte_data[2:0];
                            3'd3: meta_h[7:0]  <= byte_data;
                            3'd4: begin
                                meta_h[10:8] <= byte_data[2:0];
                                meta_we      <= 1'b1;
                            end
                            default: ;
                        endcase
                        cmd_byte_idx <= cmd_byte_idx + 1'b1;
                    end

                    MODE_DATA: begin
                        if (state == ST_RECV) begin

                            if (word_full || wr_busy) begin
                                if (byte_idx == 2'd3) byte_overrun <= 1'b1;
                            end

                            case (byte_idx)
                                2'd0: word_buf[7:0]   <= byte_data;
                                2'd1: word_buf[15:8]  <= byte_data;
                                2'd2: word_buf[23:16] <= byte_data;
                                2'd3: word_buf[31:24] <= byte_data;
                            endcase
                            byte_idx <= byte_idx + 1'b1;

                            if (byte_idx == 2'd3)
                                word_full <= 1'b1;
                        end
                    end

                    MODE_END: begin
                        case (cmd_byte_idx[2:0])
                            3'd0: expect_words[7:0]   <= byte_data;
                            3'd1: expect_words[15:8]  <= byte_data;
                            3'd2: expect_words[23:16] <= byte_data;
                            3'd3: expect_words[31:24] <= byte_data;
                            3'd4: expect_xor[7:0]     <= byte_data;
                            3'd5: expect_xor[15:8]    <= byte_data;
                            3'd6: expect_xor[23:16]   <= byte_data;
                            3'd7: begin
                                expect_xor[31:24] <= byte_data;

                                end_ready <= 1'b1;
                                mode      <= MODE_NONE;
                            end
                        endcase
                        cmd_byte_idx <= cmd_byte_idx + 1'b1;
                    end

                    default: ;
                endcase
            end

            if (word_full && !wr_busy && sdram_init_done && (state == ST_RECV)) begin
                if (slot_full) begin

                    state    <= ST_ERR;
                    err_code <= 4'd1;
                    word_full <= 1'b0;
                end else begin
                    sdram_valid <= 1'b1;
                    sdram_wdata <= word_buf;
                    wr_busy     <= 1'b1;
                    word_full   <= 1'b0;
                end
            end

            if (sdram_valid && sdram_ready) begin
                sdram_valid <= 1'b0;
                wr_busy     <= 1'b0;
                word_addr   <= word_addr + 1'b1;
                word_count  <= word_count + 1'b1;
                xor_acc     <= xor_acc ^ sdram_wdata;
            end

            if (end_ready) begin
                end_ready <= 1'b0;
                if (expect_words != word_count) begin
                    state    <= ST_ERR;
                    err_code <= 4'd2;
                end else if (expect_xor != xor_acc) begin
                    state    <= ST_ERR;
                    err_code <= 4'd3;
                end else begin
                    state    <= ST_DONE;
                end
            end
        end
    end

endmodule
