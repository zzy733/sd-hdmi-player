`timescale 1ns / 1ps

module uart_rx
#(
    parameter integer CLKS_PER_BIT = 208
)
(
    input  wire       clk,
    input  wire       rst_n,
    input  wire       rx,

    output reg  [7:0] data,
    output reg        valid,
    output reg        frame_err
);

    localparam integer HALF = CLKS_PER_BIT / 2;

    reg rx_meta, rx_sync;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_meta <= 1'b1;
            rx_sync <= 1'b1;
        end else begin
            rx_meta <= rx;
            rx_sync <= rx_meta;
        end
    end

    localparam [1:0] IDLE  = 2'd0,
                     START = 2'd1,
                     DATA  = 2'd2,
                     STOP  = 2'd3;

    reg [1:0]  state;
    reg [15:0] cnt;
    reg [2:0]  bit_idx;
    reg [7:0]  shift;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state     <= IDLE;
            cnt       <= 16'd0;
            bit_idx   <= 3'd0;
            shift     <= 8'd0;
            data      <= 8'd0;
            valid     <= 1'b0;
            frame_err <= 1'b0;
        end else begin

            valid     <= 1'b0;
            frame_err <= 1'b0;

            case (state)

                IDLE: begin
                    cnt <= 16'd0;
                    if (rx_sync == 1'b0)
                        state <= START;
                end

                START: begin

                    if (cnt == HALF - 1) begin
                        cnt <= 16'd0;
                        if (rx_sync == 1'b0) begin
                            state   <= DATA;
                            bit_idx <= 3'd0;
                        end else begin
                            state <= IDLE;
                        end
                    end else begin
                        cnt <= cnt + 1'b1;
                    end
                end

                DATA: begin

                    if (cnt == CLKS_PER_BIT - 1) begin
                        cnt     <= 16'd0;
                        shift   <= {rx_sync, shift[7:1]};
                        if (bit_idx == 3'd7)
                            state <= STOP;
                        else
                            bit_idx <= bit_idx + 1'b1;
                    end else begin
                        cnt <= cnt + 1'b1;
                    end
                end

                STOP: begin

                    if (cnt == CLKS_PER_BIT - 1) begin
                        cnt <= 16'd0;
                        if (rx_sync == 1'b1) begin
                            data  <= shift;
                            valid <= 1'b1;
                        end else begin
                            frame_err <= 1'b1;
                        end
                        state <= IDLE;
                    end else begin
                        cnt <= cnt + 1'b1;
                    end
                end

                default: state <= IDLE;
            endcase
        end
    end

endmodule
