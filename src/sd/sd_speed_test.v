`timescale 1ns / 1ps

module sd_speed_test
#(
    parameter integer BASE_SECTOR = 1000,
    parameter integer N_SECTORS   = 512,
    parameter integer INIT_WAIT   = 100,

    parameter integer RETRY_ON_FAIL = 0
)
(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        start,
    output reg         busy,
    output reg         done,
    output reg         fail,

    output reg  [31:0] bytes,
    output reg  [31:0] cycles,
    output wire [15:0] rd_count,

    output reg         sd_init_start,
    input  wire        sd_init_done,
    input  wire        sd_init_fail,

    output reg         sd_rd_start,
    output reg  [31:0] sd_rd_sector,
    input  wire        sd_rd_done,
    input  wire        sd_rd_fail,
    input  wire [7:0]  sd_rd_data,
    input  wire        sd_rd_data_valid,
    output wire [2:0]  dbg_st
);

    localparam [2:0] S_IDLE = 3'd0,
                     S_WAITI= 3'd1,
                     S_INIT = 3'd2,
                     S_ARM  = 3'd7,
                     S_READ = 3'd3,
                     S_WAIT = 3'd4,
                     S_DONE = 3'd5,
                     S_FAIL = 3'd6;

    reg [2:0]  state;
    assign dbg_st = state;
    reg [15:0] wait_cnt;
    reg [31:0] sec_idx;
    reg [31:0] cyc_acc;
    reg [31:0] byte_acc;
    reg [31:0] cyc_total;
    reg        timing;

    wire [31:0] sec_addr = BASE_SECTOR + sec_idx;
    assign rd_count = N_SECTORS;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state         <= S_IDLE;
            wait_cnt      <= 16'd0;
            sec_idx       <= 32'd0;
            cyc_acc       <= 32'd0;
            byte_acc      <= 32'd0;
            cyc_total     <= 32'd0;
            timing        <= 1'b0;
            busy          <= 1'b0;
            done          <= 1'b0;
            fail          <= 1'b0;
            bytes         <= 32'd0;
            cycles        <= 32'd0;
            sd_init_start <= 1'b0;
            sd_rd_start   <= 1'b0;
            sd_rd_sector  <= 32'd0;
        end else begin
            done        <= 1'b0;
            fail        <= 1'b0;
            sd_init_start <= 1'b0;
            sd_rd_start   <= 1'b0;

            if (timing)
                cyc_acc <= cyc_acc + 32'd1;

            if (sd_rd_data_valid)
                byte_acc <= byte_acc + 32'd1;

            case (state)

                S_IDLE: begin
                    busy <= 1'b0;
                    if (start) begin
                        busy      <= 1'b1;
                        sec_idx   <= 32'd0;
                        cyc_acc   <= 32'd0;
                        byte_acc  <= 32'd0;
                        cyc_total <= 32'd0;
                        timing    <= 1'b0;
                        wait_cnt  <= 16'd0;
                        state     <= S_WAITI;
                    end
                end

                S_WAITI: begin
                    if (wait_cnt >= INIT_WAIT) begin
                        sd_init_start <= 1'b1;
                        state         <= S_INIT;
                    end else begin
                        wait_cnt <= wait_cnt + 16'd1;
                    end
                end

                S_INIT: begin

                    sd_init_start <= 1'b1;
                    if (sd_init_done) begin
                        sd_rd_sector <= sec_addr;
                        timing       <= 1'b0;
                        wait_cnt     <= 16'd0;
                        state        <= S_ARM;
                    end else if (sd_init_fail && RETRY_ON_FAIL == 0) begin
                        state <= S_FAIL;
                    end
                end

                S_ARM: begin
                    if (wait_cnt >= 16'd4) begin
                        sd_rd_sector <= sec_addr;
                        sd_rd_start  <= 1'b1;
                        cyc_acc     <= 32'd0;
                        timing      <= 1'b1;
                        wait_cnt     <= 16'd0;
                        state        <= S_WAIT;
                    end else begin
                        wait_cnt <= wait_cnt + 16'd1;
                    end
                end

                S_WAIT: begin
                    sd_rd_start <= 1'b0;
                    if (sd_rd_fail && RETRY_ON_FAIL != 0) begin

                        state    <= S_INIT;
                        wait_cnt <= 16'd0;
                    end else if (sd_rd_fail) begin
                        state <= S_FAIL;
                    end else if (sd_rd_done) begin
                        timing    <= 1'b0;
                        cyc_total <= cyc_total + cyc_acc;
                        state     <= S_DONE;
                    end
                end

                S_DONE: begin
                    busy   <= 1'b0;
                    done   <= 1'b1;
                    bytes  <= byte_acc;
                    cycles <= cyc_total;
                    state  <= S_IDLE;
                end

                S_FAIL: begin
                    busy   <= 1'b0;
                    fail   <= 1'b1;
                    timing <= 1'b0;
                    bytes  <= byte_acc;
                    cycles <= cyc_total;
                    state  <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
