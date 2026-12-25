`timescale 1ns / 1ps

module crc16
(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        init,
    input  wire        valid,
    input  wire [7:0]  data,

    output reg  [15:0] crc
);

    function [15:0] crc16_byte;
        input [15:0] c_in;
        input [7:0]  d;
        reg   [15:0] c;
        integer      i;
        begin
            c = c_in ^ {d, 8'h00};
            for (i = 0; i < 8; i = i + 1) begin
                if (c[15])
                    c = (c << 1) ^ 16'h1021;
                else
                    c = (c << 1);
            end
            crc16_byte = c;
        end
    endfunction

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            crc <= 16'hFFFF;
        else if (init)
            crc <= 16'hFFFF;
        else if (valid)
            crc <= crc16_byte(crc, data);
    end

endmodule
