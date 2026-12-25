`timescale 1ns / 1ps

module spi_master
(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        start,
    input  wire        stream,
    input  wire [7:0]  tx_data,
    output reg  [7:0]  rx_data,
    output reg         done,
    output reg         rx_valid,

    input  wire [15:0] div,

    output wire        busy,
    output reg         sclk,
    output reg         mosi,
    input  wire        miso
);

    localparam [1:0] S_IDLE = 2'd0,
                     S_LOW  = 2'd1,
                     S_HIGH = 2'd2,
                     S_END  = 2'd3;

    reg [1:0]  state;
    reg [15:0] cnt;
    reg [2:0]  bit_idx;
    reg [7:0]  tx_shift;
    reg [7:0]  rx_shift;
    reg [15:0] div_lat;

    assign busy = (state != S_IDLE);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state    <= S_IDLE;
            cnt      <= 16'd0;
            bit_idx  <= 3'd7;
            tx_shift <= 8'hFF;
            rx_shift <= 8'hFF;
            rx_data  <= 8'hFF;
            done     <= 1'b0;
            rx_valid <= 1'b0;
            sclk     <= 1'b0;
            mosi     <= 1'b1;
            div_lat  <= 16'd1;
        end else begin
            done <= 1'b0;
            rx_valid <= 1'b0;

            case (state)

                S_IDLE: begin
                    sclk <= 1'b0;
                    if (start) begin
                        tx_shift <= tx_data;
                        mosi     <= tx_data[7];
                        bit_idx  <= 3'd7;
                        cnt      <= 16'd0;
                        div_lat  <= (div == 16'd0) ? 16'd1 : div;
                        state    <= S_LOW;
                    end
                end

                S_LOW: begin
                    if (cnt >= div_lat - 16'd1) begin
                        cnt   <= 16'd0;
                        sclk  <= 1'b1;
                        state <= S_HIGH;
                    end else begin
                        cnt <= cnt + 16'd1;
                    end
                end

                S_HIGH: begin
                    if (cnt >= div_lat - 16'd1) begin
                        cnt      <= 16'd0;
                        sclk     <= 1'b0;
                        rx_shift <= {rx_shift[6:0], miso};

                        if (bit_idx == 3'd0) begin
                            state <= S_END;
                        end else begin
                            bit_idx  <= bit_idx - 3'd1;

                            mosi     <= tx_shift[bit_idx - 3'd1];
                            state    <= S_LOW;
                        end
                    end else begin
                        cnt <= cnt + 16'd1;
                    end
                end

                S_END: begin
                    rx_data  <= rx_shift;
                    done     <= 1'b1;
                    rx_valid <= 1'b1;
                    if (stream) begin

                        tx_shift <= tx_data;
                        mosi     <= tx_data[7];
                        bit_idx  <= 3'd7;
                        cnt      <= 16'd0;
                        div_lat  <= (div == 16'd0) ? 16'd1 : div;
                        state    <= S_LOW;
                    end else begin
                        mosi  <= 1'b1;
                        state <= S_IDLE;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
