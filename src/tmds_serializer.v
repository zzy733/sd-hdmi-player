`timescale 1ns / 1ps

module tmds_serializer
(
    input  wire       clk5x,
    input  wire       rst_n,
    input  wire       load,
    input  wire [9:0] code,
    output wire       serial
);

    reg [9:0] sr;

    always @(posedge clk5x or negedge rst_n) begin
        if (!rst_n)
            sr <= 10'd0;
        else if (load)
            sr <= code;
        else
            sr <= {2'b00, sr[9:2]};
    end

    EG_LOGIC_ODDR u_oddr (
        .q   (serial),
        .clk (clk5x),
        .d0  (sr[0]),
        .d1  (sr[1]),
        .rst (1'b0)
    );

endmodule
