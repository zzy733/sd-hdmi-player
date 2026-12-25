`timescale 1ns / 1ps

module line_buffer
#(
    parameter integer PIXELS = 640,
    parameter integer LINES  = 2
)
(

    input  wire        wr_clk,
    input  wire        wr_en,
    input  wire        wr_line,
    input  wire [8:0]  wr_word_idx,
    input  wire [31:0] wr_data,

    input  wire        rd_clk,
    input  wire        rd_line,
    input  wire [9:0]  rd_pixel_x,
    output reg  [15:0] rd_pixel
);

    localparam integer WPL   = PIXELS / 2;
    localparam integer DEPTH = WPL * LINES;
    localparam integer AW    = 10;

    wire [AW-1:0] wr_addr = wr_line * WPL + wr_word_idx;

    wire [9:0] px_safe = (rd_pixel_x < PIXELS) ? rd_pixel_x : 10'd0;
    wire [AW-1:0] rd_addr = rd_line * WPL + px_safe[9:1];

    wire [31:0] rd_word;

    EG_LOGIC_BRAM #(
        .DATA_WIDTH_A   (32),
        .DATA_WIDTH_B   (32),
        .ADDR_WIDTH_A   (AW),
        .ADDR_WIDTH_B   (AW),
        .DATA_DEPTH_A   (2 ** AW),
        .DATA_DEPTH_B   (2 ** AW),
        .BYTE_ENABLE    (0),
        .MODE           ("DP"),
        .REGMODE_A      ("NOREG"),
        .REGMODE_B      ("NOREG"),
        .WRITEMODE_A    ("NORMAL"),
        .WRITEMODE_B    ("NORMAL"),
        .RESETMODE      ("ASYNC"),
        .DEBUGGABLE     ("NO"),
        .PACKABLE       ("NO"),
        .FORCE_KEEP     ("OFF"),
        .INIT_FILE      ("NONE"),
        .FILL_ALL       ("NONE"),
        .IMPLEMENT      ("9K")
    ) u_mem (
        .dia    (wr_data),
        .addra  (wr_addr),
        .cea    (1'b1),
        .ocea   (1'b1),
        .clka   (wr_clk),
        .wea    (wr_en),
        .rsta   (1'b0),
        .bea    (1'b1),

        .dib    (32'd0),
        .addrb  (rd_addr),
        .ceb    (1'b1),
        .oceb   (1'b1),
        .clkb   (rd_clk),
        .web    (1'b0),
        .rstb   (1'b0),
        .beb    (1'b1),

        .doa    (),
        .dob    (rd_word)
    );

    reg sel_d;

    always @(posedge rd_clk) begin
        sel_d <= px_safe[0];
    end

    always @(posedge rd_clk) begin
        rd_pixel <= sel_d ? rd_word[31:16] : rd_word[15:0];
    end

endmodule
