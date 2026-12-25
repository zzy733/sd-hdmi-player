`timescale 1ns / 1ps

module play_ctrl (
    input  wire clk,
    input  wire rst_n,
    input  wire k0_press,
    input  wire k1_short,
    input  wire k1_long,
    input  wire k0_long,
    output reg  paused,
    output reg  seek_next,
    output reg  seek_prev,
    output reg  [2:0] vol
);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            paused    <= 1'b0;
            seek_next <= 1'b0;
            seek_prev <= 1'b0;
            vol       <= 3'd0;
        end else begin
            seek_next <= k1_short;
            seek_prev <= k0_press;
            if (k1_long) paused <= ~paused;
            if (k0_long) vol    <= (vol == 3'd7) ? 3'd0 : (vol + 3'd1);
        end
    end

endmodule
