`timescale 1ns / 1ps

module audio_rom #(
    parameter integer AW = 15
) (

    input  wire            clk_w,
    input  wire            we,
    input  wire [AW-1:0]   waddr,
    input  wire [15:0]     wdata,

    input  wire            clk_r,
    input  wire            tick,
    input  wire [AW-1:0]   len,
    output reg  [15:0]     smp
);

    reg [15:0] mem [0:(1 << AW)-1];

    always @(posedge clk_w) begin
        if (we) mem[waddr] <= wdata;
    end

    reg [AW-1:0] raddr;
    always @(posedge clk_r) begin
        if (tick) begin
            smp <= mem[raddr];
            if (raddr + 1'b1 >= len)
                raddr <= {AW{1'b0}};
            else
                raddr <= raddr + 1'b1;
        end
    end

endmodule
