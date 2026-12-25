`timescale 1ns / 1ps

module div_unsigned (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start,
    input  wire [31:0] num,
    input  wire [31:0] den,
    output reg  [31:0] quot,
    output reg         busy,
    output reg         done,
    output reg         dbz
);

    reg  [63:0] sr;
    reg  [31:0] den_r;
    reg  [5:0]  cnt;

    wire [63:0] sh      = sr << 1;
    wire [32:0] df      = {1'b0, sh[63:32]} - {1'b0, den_r};

    wire [63:0] sr_next = df[32] ? sh : {df[31:0], sh[31:1], 1'b1};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sr    <= 64'd0;
            den_r <= 32'd0;
            cnt   <= 6'd0;
            quot  <= 32'd0;
            busy  <= 1'b0;
            done  <= 1'b0;
            dbz   <= 1'b0;
        end else begin
            done <= 1'b0;
            if (start && !busy) begin
                sr    <= {32'd0, num};
                den_r <= den;
                cnt   <= 6'd0;
                busy  <= 1'b1;
                dbz   <= (den == 32'd0);
            end else if (busy) begin
                sr <= sr_next;
                if (cnt == 6'd31) begin
                    busy <= 1'b0;
                    done <= 1'b1;
                    quot <= (den_r == 32'd0) ? 32'd0 : sr_next[31:0];
                end else begin
                    cnt <= cnt + 6'd1;
                end
            end
        end
    end

endmodule
