`timescale 1ns / 1ps

module key_debounce
#(
    parameter [23:0] CNT_MAX = 24'd480_000
)
(
    input  wire clk,
    input  wire rst_n,
    input  wire key_n,

    output reg  key_level,
    output reg  key_press,
    output reg  key_release
);

    reg key_r0, key_r1;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            key_r0 <= 1'b1;
            key_r1 <= 1'b1;
        end else begin
            key_r0 <= key_n;
            key_r1 <= key_r0;
        end
    end

    reg [23:0] cnt;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            cnt <= 24'd0;
        else if (key_r1 != key_level) begin
            if (cnt != CNT_MAX)
                cnt <= cnt + 1'b1;
            else
                cnt <= 24'd0;
        end else begin
            cnt <= 24'd0;
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            key_level   <= 1'b1;
            key_press   <= 1'b0;
            key_release <= 1'b0;
        end else begin
            key_press   <= 1'b0;
            key_release <= 1'b0;

            if ((key_r1 != key_level) && (cnt == CNT_MAX)) begin
                key_level <= key_r1;
                if (key_r1 == 1'b0)
                    key_press   <= 1'b1;
                else
                    key_release <= 1'b1;
            end
        end
    end

endmodule
