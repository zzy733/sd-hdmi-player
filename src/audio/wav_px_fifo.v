`timescale 1ns/1ps

module wav_px_fifo #(
    parameter integer AW = 6,
    parameter integer DW = 32
) (
    input  wire           clk,
    input  wire           rst_n,

    input  wire           wr_en,
    input  wire [DW-1:0]  wr_data,

    input  wire           rd_en,
    output wire [DW-1:0]  rd_data,
    output wire           empty,
    output wire           full,
    output wire [AW:0]    level
);

    reg [DW-1:0] mem [0:(1<<AW)-1];
    reg [AW:0]   wptr, rptr;

    assign empty = (wptr == rptr);
    assign full  = ((wptr[AW] != rptr[AW]) && (wptr[AW-1:0] == rptr[AW-1:0]));
    assign level = wptr - rptr;
    assign rd_data = mem[rptr[AW-1:0]];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wptr <= {(AW+1){1'b0}};
            rptr <= {(AW+1){1'b0}};
        end else begin
            if (wr_en && !full) begin
                mem[wptr[AW-1:0]] <= wr_data;
                wptr <= wptr + 1'b1;
            end
            if (rd_en && !empty) begin
                rptr <= rptr + 1'b1;
            end
        end
    end

endmodule
