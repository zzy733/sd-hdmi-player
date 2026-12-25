`timescale 1ns / 1ps

module video_gen
(
    input  wire        clk,
    input  wire        rst_n,
    input  wire [1:0]  mode,

    output reg         hs,
    output reg         vs,
    output reg         de,
    output reg  [23:0] rgb
);

    localparam H_ACTIVE = 640;
    localparam H_FP     = 92;
    localparam H_SYNC   = 96;
    localparam H_BP     = 30;
    localparam H_TOTAL  = 858;

    localparam V_ACTIVE = 480;
    localparam V_FP     = 10;
    localparam V_SYNC   = 2;
    localparam V_BP     = 33;
    localparam V_TOTAL  = 525;

    localparam COLOR_HOLD = 30;

    reg [9:0] hcnt;
    reg [9:0] vcnt;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            hcnt <= 10'd0;
            vcnt <= 10'd0;
        end else if (hcnt == H_TOTAL - 1) begin
            hcnt <= 10'd0;
            vcnt <= (vcnt == V_TOTAL - 1) ? 10'd0 : vcnt + 1'b1;
        end else begin
            hcnt <= hcnt + 1'b1;
        end
    end

    wire active = (hcnt < H_ACTIVE) && (vcnt < V_ACTIVE);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            hs <= 1'b1;
            vs <= 1'b1;
            de <= 1'b0;
        end else begin
            hs <= ~((hcnt >= H_ACTIVE + H_FP) && (hcnt < H_ACTIVE + H_FP + H_SYNC));
            vs <= ~((vcnt >= V_ACTIVE + V_FP) && (vcnt < V_ACTIVE + V_FP + V_SYNC));
            de <= active;
        end
    end

    reg [4:0] frame_cnt;
    reg [1:0] color_sel;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            frame_cnt <= 5'd0;
            color_sel <= 2'd0;
        end else if ((hcnt == H_TOTAL - 1) && (vcnt == V_TOTAL - 1)) begin
            if (frame_cnt == COLOR_HOLD - 1) begin
                frame_cnt <= 5'd0;
                color_sel <= color_sel + 1'b1;
            end else begin
                frame_cnt <= frame_cnt + 1'b1;
            end
        end
    end

    reg [23:0] pat_color;
    always @(*) begin
        case (color_sel)
            2'd0:    pat_color = 24'hFF0000;
            2'd1:    pat_color = 24'h00FF00;
            2'd2:    pat_color = 24'h0000FF;
            default: pat_color = 24'hFFFFFF;
        endcase
    end

    wire checker_white = (hcnt[6] ^ vcnt[6]);
    wire [23:0] pat_checker = checker_white ? 24'hFFFFFF : 24'h000000;

    wire in_border = (hcnt < 50) || (hcnt >= H_ACTIVE - 50) ||
                     (vcnt < 50) || (vcnt >= V_ACTIVE - 50);
    wire [23:0] pat_border = in_border ? 24'hFFFFFF : 24'h000000;

    wire in_square = (hcnt >= 220) && (hcnt < 420) &&
                     (vcnt >= 140) && (vcnt < 340);
    wire [23:0] pat_square = in_square ? 24'hFF0000 : 24'h000000;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rgb <= 24'd0;
        end else if (active) begin
            case (mode)
                2'd0:    rgb <= pat_color;
                2'd1:    rgb <= pat_checker;
                2'd2:    rgb <= pat_border;
                default: rgb <= pat_square;
            endcase
        end else begin
            rgb <= 24'd0;
        end
    end

endmodule
