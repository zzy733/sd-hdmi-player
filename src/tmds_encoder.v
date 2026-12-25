`timescale 1ns / 1ps

module tmds_encoder
(
    input  wire       clk,
    input  wire       rst_n,
    input  wire       de,
    input  wire [7:0] din,
    input  wire       c0,
    input  wire       c1,
    output reg  [9:0] dout
);

    function [3:0] count_ones;
        input [7:0] d;
        reg [1:0] a,b,c,e;
        reg [2:0] lo,hi;
        begin
            a={1'b0,d[0]}+{1'b0,d[1]};
            b={1'b0,d[2]}+{1'b0,d[3]};
            c={1'b0,d[4]}+{1'b0,d[5]};
            e={1'b0,d[6]}+{1'b0,d[7]};
            lo={1'b0,a}+{1'b0,b};hi={1'b0,c}+{1'b0,e};
            count_ones={1'b0,lo}+{1'b0,hi};
        end
    endfunction

    wire [3:0] n1_d = count_ones(din);

    wire [8:0] q_m;
    wire use_xnor=(n1_d>4)||((n1_d==4)&&!din[0]);
    genvar parity_bit;
    generate for(parity_bit=0;parity_bit<8;parity_bit=parity_bit+1)begin:g_prefix
        assign q_m[parity_bit]=(^din[parity_bit:0]) ^ (use_xnor && (parity_bit%2));
    end endgenerate
    assign q_m[8]=!use_xnor;

    wire [3:0] n1_qm = count_ones(q_m[7:0]);
    wire [3:0] n0_qm = 4'd8 - n1_qm;

    wire signed [4:0] diff_n1n0 = $signed({1'b0, n1_qm}) - $signed({1'b0, n0_qm});
    wire signed [4:0] diff_n0n1 = -diff_n1n0;

    reg signed [7:0] cnt;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dout <= 10'd0;
            cnt  <= 8'sd0;
        end else if (de) begin

            if ((cnt == 8'sd0) || (n1_qm == n0_qm)) begin

                dout[9]   <= ~q_m[8];
                dout[8]   <=  q_m[8];
                dout[7:0] <=  q_m[8] ? q_m[7:0] : ~q_m[7:0];
                cnt <= q_m[8] ? (cnt + diff_n1n0) : (cnt + diff_n0n1);

            end else if (((cnt > 8'sd0) && (n1_qm > n0_qm)) ||
                         ((cnt < 8'sd0) && (n0_qm > n1_qm))) begin

                dout[9]   <= 1'b1;
                dout[8]   <= q_m[8];
                dout[7:0] <= ~q_m[7:0];
                cnt <= cnt + (q_m[8] ? 5'sd2 : 5'sd0) + diff_n0n1;

            end else begin

                dout[9]   <= 1'b0;
                dout[8]   <= q_m[8];
                dout[7:0] <= q_m[7:0];
                cnt <= cnt - (q_m[8] ? 5'sd0 : 5'sd2) + diff_n1n0;
            end

        end else begin

            cnt <= 8'sd0;
            case ({c1, c0})
                2'b00: dout <= 10'b1101010100;
                2'b01: dout <= 10'b0010101011;
                2'b10: dout <= 10'b0101010100;
                2'b11: dout <= 10'b1010101011;
            endcase
        end
    end

endmodule
