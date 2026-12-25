`timescale 1ns / 1ps

module sdram_arb #(
    parameter integer RD_MIN = 5,
    parameter integer WR_MAX = 2
) (
    input  wire clk,
    input  wire rst_n,
    input  wire rd_pend,
    input  wire wr_pend,
    output wire rd_gnt,
    output wire wr_gnt,
    output wire sel_w
);

    localparam integer WMAX = (WR_MAX < 1) ? 1 : WR_MAX;
    localparam [7:0]   WMAX8 = WMAX;

    reg [7:0] rd_run;
    reg       in_win;
    reg [7:0] wcnt;

    wire rd_quota = (rd_run >= RD_MIN);

    wire wr_go = wr_pend && (in_win || !rd_pend || rd_quota);

    assign wr_gnt = wr_go;
    assign rd_gnt = rd_pend && !wr_go;
    assign sel_w  = wr_go;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd_run <= 8'd0;
            in_win <= 1'b0;
            wcnt   <= 8'd0;
        end else if (wr_gnt) begin
            rd_run <= 8'd0;
            if (!rd_pend) begin

                in_win <= 1'b0;
                wcnt   <= 8'd0;
            end else if (!in_win) begin

                in_win <= 1'b1;
                wcnt   <= 8'd1;
            end else if ((wcnt + 8'd1) >= WMAX8) begin

                in_win <= 1'b0;
                wcnt   <= 8'd0;
            end else begin
                wcnt <= wcnt + 8'd1;
            end
        end else if (rd_gnt) begin
            rd_run <= rd_run + 8'd1;
            if (!wr_pend) begin
                in_win <= 1'b0;
                wcnt   <= 8'd0;
            end
        end else begin
            rd_run <= 8'd0;
            in_win <= 1'b0;
            wcnt   <= 8'd0;
        end
    end

endmodule
