`timescale 1ns / 1ps

module tmds_decode
(
    input  wire       clk,
    input  wire       rst_n,

    input  wire [9:0] code,
    input  wire       de,

    output reg  [7:0] pix,
    output reg        c0,
    output reg        c1,
    output reg        err
);

    always @(*) begin
        c0  = 1'b0;
        c1  = 1'b0;
        err = 1'b0;
        if (!de) begin
            case (code)
                10'b1101010100: begin c1 = 1'b0; c0 = 1'b0; end
                10'b0010101011: begin c1 = 1'b0; c0 = 1'b1; end
                10'b0101010100: begin c1 = 1'b1; c0 = 1'b0; end
                10'b1010101011: begin c1 = 1'b1; c0 = 1'b1; end
                default: err = 1'b1;
            endcase
        end
    end

    wire        inv_flag = code[9];
    wire        use_xor  = code[8];
    wire [7:0]  q_inv    = inv_flag ? ~code[7:0] : code[7:0];

    reg [7:0]  din_r;
    integer    k;
    always @(*) begin
        din_r[0] = q_inv[0];
        for (k = 1; k < 8; k = k + 1) begin
            if (use_xor)
                din_r[k] = q_inv[k] ^ q_inv[k-1];
            else
                din_r[k] = ~(q_inv[k] ^ q_inv[k-1]);
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            pix <= 8'h00;
        else if (de)
            pix <= din_r;
    end

endmodule
