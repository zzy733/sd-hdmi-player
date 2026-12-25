`timescale 1ns / 1ps

module cdc_pulse (
    input  wire clk_src,
    input  wire rst_src_n,
    input  wire pulse_src,
    input  wire clk_dst,
    input  wire rst_dst_n,
    output wire pulse_dst
);

    reg tog_src;
    always @(posedge clk_src or negedge rst_src_n) begin
        if (!rst_src_n)      tog_src <= 1'b0;
        else if (pulse_src)  tog_src <= ~tog_src;
    end

    reg s1, s2, s3;
    always @(posedge clk_dst or negedge rst_dst_n) begin
        if (!rst_dst_n) begin
            s1 <= 1'b0;
            s2 <= 1'b0;
            s3 <= 1'b0;
        end else begin
            s1 <= tog_src;
            s2 <= s1;
            s3 <= s2;
        end
    end

    assign pulse_dst = s2 ^ s3;

endmodule
