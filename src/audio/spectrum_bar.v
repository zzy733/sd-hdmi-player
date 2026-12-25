`timescale 1ns / 1ps

module spectrum_bar
#(
    parameter [3:0] ATT_SHIFT   = 4'd5,
    parameter [3:0] REL_SHIFT   = 4'd10,
    parameter [5:0] SCALE_SHIFT = 6'd8,

    parameter integer EN_AGC   = 0,
    parameter [15:0]  AGC_MIN  = 16'd64,
    parameter [3:0]   PEAK_REL = 4'd12
)
(
    input  wire               clk,
    input  wire               rst_n,

    input  wire signed [15:0] smp,
    input  wire               smp_tick,

    output wire [63:0]        bar,
    output wire [191:0]       env
);

    function [3:0] msb16;
        input [15:0] v;
        integer i;
        begin
            msb16 = 4'd0;
            for (i = 0; i < 16; i = i + 1)
                if (v[i]) msb16 = i[3:0];
        end
    endfunction

    wire [15:0] ax  = smp[15] ? (~smp + 16'd1) : smp;
    reg  [15:0] pk;

    wire [15:0] pk_step  = pk >> PEAK_REL;
    wire [15:0] pk_decay = (pk_step == 16'd0) ? ((pk > 16'd0) ? (pk - 16'd1) : 16'd0)
                                              : (pk - pk_step);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            pk <= 16'd0;
        else if (smp_tick)
            pk <= (ax > pk) ? ax : pk_decay;
    end

    wire [3:0] pk_l  = msb16(pk);

    wire [4:0] sh5   = ({1'b0, pk_l} >= 5'd7) ? ({1'b0, pk_l} - 5'd7) : 5'd0;
    wire [3:0] agc_sh = (sh5 > 5'd15) ? 4'd15 : sh5[3:0];

    wire       agc_live = EN_AGC && (pk >= AGC_MIN);

    wire signed [24:0] x = {{9{smp[15]}}, smp};

    genvar j;
    generate
        for (j = 0; j < 8; j = j + 1) begin : band
            localparam integer K = 8 - j;

            reg signed [24:0] bp;
            reg signed [24:0] lp;
            reg        [23:0] e;

            wire signed [24:0] hp  = x - lp - (bp >>> 1);
            wire signed [24:0] bpn = bp + (hp  >>> K);
            wire signed [24:0] lpn = lp + (bpn >>> K);

            wire [24:0] u = bpn[24] ? (~bpn + 25'd1) : bpn;

            wire [23:0] dec  = (e - u[23:0]) >> REL_SHIFT;
            wire [23:0] rel  = (dec == 24'd0) ? ((e > 24'd0) ? (e - 24'd1) : 24'd0)
                                              : (e - dec);
            wire [23:0] en   = (u[23:0] > e) ? (e + ((u[23:0] - e) >> ATT_SHIFT))
                                             : rel;

            wire [23:0] sc = agc_live ? (e >> agc_sh) : (e >> SCALE_SHIFT);
            wire [7:0]  cc_raw = (sc > 24'd255) ? 8'd255 : sc[7:0];

            wire [7:0]  cc = (EN_AGC != 0 && !agc_live) ? 8'd0 : cc_raw;

            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    bp <= 25'sd0;
                    lp <= 25'sd0;
                    e  <= 24'd0;
                end else if (smp_tick) begin
                    bp <= bpn;
                    lp <= lpn;
                    e  <= en;
                end
            end

            assign bar[8*j +: 8]  = cc;
            assign env[24*j +: 24] = e;
        end
    endgenerate

endmodule
