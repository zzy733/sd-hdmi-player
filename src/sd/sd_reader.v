`timescale 1ns / 1ps

module sd_reader
#(
    parameter integer FREQ_MHZ   = 24,
    parameter integer SECTORS    = 1200,
    parameter integer BASE_SECTOR= 1024,
    parameter integer SLOT_STRIDE= 3072
)
(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        start,
    input  wire [2:0]  slot,

    output reg         busy,
    output reg         done,
    output reg         fail,

    output reg  [7:0]  wr_byte,
    output reg         wr_valid,

    output reg         sd_rd_start,
    output reg  [31:0] sd_rd_sector,
    input  wire        sd_rd_done,
    input  wire        sd_rd_fail,
    input  wire [7:0]  sd_rd_data,
    input  wire        sd_rd_data_valid,

    output reg         sd_init_start,
    input  wire        sd_init_done,
    input  wire        sd_init_fail
);

    localparam [2:0] S_IDLE     = 3'd0,
                     S_INIT     = 3'd1,
                     S_RD_SECT  = 3'd2,
                     S_WAIT     = 3'd3,
                     S_DONE     = 3'd4,
                     S_FAIL     = 3'd5;

    reg [2:0]  state;
    reg [31:0] sector_cnt;
    reg [31:0] cur_sector;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state         <= S_IDLE;
            sector_cnt    <= 32'd0;
            cur_sector    <= 32'd0;
            busy          <= 1'b0;
            done          <= 1'b0;
            fail          <= 1'b0;
            wr_byte       <= 8'h00;
            wr_valid      <= 1'b0;
            sd_rd_start   <= 1'b0;
            sd_rd_sector  <= 32'd0;
            sd_init_start <= 1'b0;
        end else begin
            done     <= 1'b0;
            fail     <= 1'b0;
            wr_valid <= 1'b0;
            sd_rd_start <= 1'b0;

            case (state)
                S_IDLE: begin
                    busy <= 1'b0;
                    if (start) begin
                        busy          <= 1'b1;
                        sector_cnt    <= 32'd0;

                        sd_init_start <= 1'b1;
                        state         <= S_INIT;
                    end
                end

                S_INIT: begin
                    sd_init_start <= 1'b0;
                    if (sd_init_done) begin

                        sd_rd_sector <= cur_sector;
                        sd_rd_start  <= 1'b1;
                        state        <= S_WAIT;
                    end else if (sd_init_fail) begin
                        state <= S_FAIL;
                    end

                end

                S_WAIT: begin
                    if (sd_rd_fail) begin
                        state <= S_FAIL;
                    end else if (sd_rd_done) begin

                        if (sector_cnt == SECTORS - 1) begin
                            state <= S_DONE;
                        end else begin
                            sector_cnt   <= sector_cnt + 32'd1;
                            cur_sector   <= cur_sector + 32'd1;
                            sd_rd_sector <= cur_sector + 32'd1;
                            sd_rd_start  <= 1'b1;
                            state        <= S_WAIT;
                        end
                    end
                end

                S_DONE: begin
                    busy  <= 1'b0;
                    done  <= 1'b1;
                    state <= S_IDLE;
                end

                S_FAIL: begin
                    busy  <= 1'b0;
                    fail  <= 1'b1;
                    state <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase

            if (sd_rd_data_valid) begin
                wr_byte  <= sd_rd_data;
                wr_valid <= 1'b1;
            end
        end
    end

endmodule
