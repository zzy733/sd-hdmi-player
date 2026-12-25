`timescale 1ns / 1ps

module byte_fifo #(
    parameter integer AW = 9
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        flush,

    input  wire [7:0]  in_byte,
    input  wire        in_valid,
    output wire        in_ready,

    output reg  [7:0]  out_byte,
    output reg         out_valid,
    input  wire        out_ready,

    output wire [AW:0] level,
    output wire        near_full
);

    localparam integer DEPTH = (1 << AW);

    (* ram_style = "block" *)
    (* syn_ramstyle = "block_ram" *)
    reg [7:0]  mem [0:DEPTH-1];
    reg [AW:0] wptr, rptr;
    wire [AW:0] cnt   = wptr - rptr;
    wire        full  = (cnt == DEPTH[AW:0]);
    wire        empty = (wptr == rptr);
    wire        empty_after_pop = (wptr == (rptr + 1'b1));

    reg [7:0]  mem_q;
    reg [AW:0] rptr_d;
    reg        empty_d;

    wire       mem_q_ok = !empty_d && (rptr_d == rptr);
    wire       pop_now  = (!out_valid || out_ready) && !empty && mem_q_ok;

    always @(posedge clk) mem_q <= mem[rptr[AW-1:0]];
    always @(posedge clk) begin
        rptr_d  <= rptr;
        empty_d <= empty;
    end

    assign in_ready  = ~full;
    assign level     = cnt;
    assign near_full = (cnt > (DEPTH - 32));

    always @(posedge clk) begin
        if (in_valid && in_ready) mem[wptr[AW-1:0]] <= in_byte;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wptr      <= {(AW+1){1'b0}};
            rptr      <= {(AW+1){1'b0}};
            out_valid <= 1'b0;
            out_byte  <= 8'h00;
        end else if (flush) begin
            wptr      <= {(AW+1){1'b0}};
            rptr      <= {(AW+1){1'b0}};
            out_valid <= 1'b0;
            out_byte  <= 8'h00;
        end else begin
            if (in_valid && in_ready) wptr <= wptr + 1'b1;

            if (pop_now) begin
                out_byte  <= mem_q;
                rptr      <= rptr + 1'b1;
                out_valid <= 1'b1;
            end else if (out_valid && out_ready) begin
                out_valid <= 1'b0;
            end
        end
    end

endmodule
