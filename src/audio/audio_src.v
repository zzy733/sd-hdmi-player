`timescale 1ns / 1ps

module audio_src
#(
    parameter [31:0] INC_SAMPLE   = 32'd7635497,

    parameter [4:0]  SWEEP_SHIFT  = 5'd16,

    parameter integer DEMO_SEG     = 384000,

    parameter integer BEEP_PERIOD  = 48000,
    parameter integer BEEP_ON      = 24000,
    parameter EN_EXT_STEREO = 1'b0
)
(
    input  wire        clk,
    input  wire        rst_n,

    input  wire [2:0]  tone_sel,
    input  wire        active,
    input  wire        mute,
    input  wire        ext_en,
    input  wire [15:0] ext_smp,

    input  wire [2:0]  pull_cnt,
    input  wire        pull,
    output wire [2:0]  avail,

    output wire [23:0] q0_l, q0_r,
    output wire [23:0] q1_l, q1_r,
    output wire [23:0] q2_l, q2_r,
    output wire [23:0] q3_l, q3_r,

    output reg  [7:0]  frame_cnt,
    output reg  [31:0] sample_cnt,

    output wire [15:0] smp16,
    output wire        smp_tick_o,
    input wire [15:0] ext_smp_r
);

    reg  [31:0] acc_sample;
    wire        sample_tick = (acc_sample + INC_SAMPLE) < acc_sample;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) acc_sample <= 32'd0;
        else        acc_sample <= acc_sample + INC_SAMPLE;
    end

    localparam [31:0] INC_SWEEP_LO = 32'd2684355;
    localparam [31:0] INC_SWEEP_HI = 32'd375809818;

    reg [20:0] demo_cnt;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            demo_cnt <= 21'd0;
        else if (sample_tick && (tone_sel == 3'd6)) begin
            if (demo_cnt >= (3*DEMO_SEG - 1)) demo_cnt <= 21'd0;
            else                          demo_cnt <= demo_cnt + 21'd1;
        end
    end

    wire       demo_is_beep   = (demo_cnt >= (2*DEMO_SEG));
    wire       demo_is_sweep  = (demo_cnt >= DEMO_SEG) && (demo_cnt < 2*DEMO_SEG);

    wire [2:0] tone_eff = (tone_sel == 3'd6)
                        ? (demo_is_beep  ? 3'd5 :
                           demo_is_sweep ? 3'd4 :
                                           3'd2)
                        : tone_sel;
    reg [31:0] sweep_inc;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) sweep_inc <= INC_SWEEP_LO;
        else if (sample_tick) begin
            if (sweep_inc >= INC_SWEEP_HI) sweep_inc <= INC_SWEEP_LO;
            else                           sweep_inc <= sweep_inc + (sweep_inc >> SWEEP_SHIFT);
        end
    end

    localparam integer MEL_NOTE_LEN = 26000;

    function [31:0] note_inc;
        input [3:0] n;
        begin

            case (n)
                4'd0: note_inc = 32'd23409862;
                4'd1: note_inc = 32'd26276681;
                4'd2: note_inc = 32'd29494578;
                4'd3: note_inc = 32'd35075155;
                4'd4: note_inc = 32'd39370534;
                4'd5: note_inc = 32'd46819716;
                4'd6: note_inc = 32'd52553354;
                4'd7: note_inc = 32'd58989148;
                default: note_inc = 32'd0;
            endcase
        end
    endfunction

    function [3:0] mel_rom;
        input [3:0] i;
        begin

            case (i)
                4'd0: mel_rom = 4'd0;   4'd1: mel_rom = 4'd3;
                4'd2: mel_rom = 4'd4;   4'd3: mel_rom = 4'd2;
                4'd4: mel_rom = 4'd3;   4'd5: mel_rom = 4'd5;
                4'd6: mel_rom = 4'd4;   4'd7: mel_rom = 4'd3;
                4'd8: mel_rom = 4'd2;   4'd9: mel_rom = 4'd1;
                4'd10: mel_rom = 4'd2;   4'd11: mel_rom = 4'd3;
                4'd12: mel_rom = 4'd4;   4'd13: mel_rom = 4'd5;
                4'd14: mel_rom = 4'd4;   4'd15: mel_rom = 4'd8;
            endcase
        end
    endfunction

    reg [3:0]  mel_idx;
    reg [19:0] mel_cnt;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mel_idx <= 4'd0;
            mel_cnt <= 20'd0;
        end else if (sample_tick && (tone_sel == 3'd7)) begin
            if (mel_cnt >= (MEL_NOTE_LEN - 1)) begin
                mel_cnt <= 20'd0;
                mel_idx <= mel_idx + 4'd1;
            end else begin
                mel_cnt <= mel_cnt + 20'd1;
            end
        end
    end

    wire [3:0]  mel_note = mel_rom(mel_idx);
    wire [31:0] mel_inc  = note_inc(mel_note);

    reg  [31:0] inc_tone;
    always @(*) begin
        case (tone_eff)
            3'd0:    inc_tone = 32'd39350993;
            3'd1:    inc_tone = 32'd42949673;
            3'd2:    inc_tone = 32'd89478485;
            3'd3:    inc_tone = 32'd0;
            3'd4:    inc_tone = sweep_inc;
            3'd5:    inc_tone = 32'd89478485;
            3'd7:    inc_tone = mel_inc;
            default: inc_tone = 32'd42949673;
        endcase
    end

    reg  [31:0] acc_tone;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)                                acc_tone <= 32'd0;
        else if (sample_tick && (inc_tone != 0))   acc_tone <= acc_tone + inc_tone;
    end

    wire [4:0]  lut_idx  = acc_tone[31:27];
    wire [11:0] lut_frac = acc_tone[26:15];

    reg signed [15:0] y0, y1;
    always @(*) begin
        y0 = 16'sd0;
        y1 = 16'sd0;
        case (lut_idx)
            5'd0 : begin y0 =            0; y1 =         6393; end
            5'd1 : begin y0 =         6393; y1 =        12540; end
            5'd2 : begin y0 =        12540; y1 =        18205; end
            5'd3 : begin y0 =        18205; y1 =        23170; end
            5'd4 : begin y0 =        23170; y1 =        27246; end
            5'd5 : begin y0 =        27246; y1 =        30274; end
            5'd6 : begin y0 =        30274; y1 =        32138; end
            5'd7 : begin y0 =        32138; y1 =        32767; end
            5'd8 : begin y0 =        32767; y1 =        32138; end
            5'd9 : begin y0 =        32138; y1 =        30274; end
            5'd10: begin y0 =        30274; y1 =        27246; end
            5'd11: begin y0 =        27246; y1 =        23170; end
            5'd12: begin y0 =        23170; y1 =        18205; end
            5'd13: begin y0 =        18205; y1 =        12540; end
            5'd14: begin y0 =        12540; y1 =         6393; end
            5'd15: begin y0 =         6393; y1 =            0; end
            5'd16: begin y0 =            0; y1 =        -6393; end
            5'd17: begin y0 =        -6393; y1 =       -12540; end
            5'd18: begin y0 =       -12540; y1 =       -18205; end
            5'd19: begin y0 =       -18205; y1 =       -23170; end
            5'd20: begin y0 =       -23170; y1 =       -27246; end
            5'd21: begin y0 =       -27246; y1 =       -30274; end
            5'd22: begin y0 =       -30274; y1 =       -32138; end
            5'd23: begin y0 =       -32138; y1 =       -32767; end
            5'd24: begin y0 =       -32767; y1 =       -32138; end
            5'd25: begin y0 =       -32138; y1 =       -30274; end
            5'd26: begin y0 =       -30274; y1 =       -27246; end
            5'd27: begin y0 =       -27246; y1 =       -23170; end
            5'd28: begin y0 =       -23170; y1 =       -18205; end
            5'd29: begin y0 =       -18205; y1 =       -12540; end
            5'd30: begin y0 =       -12540; y1 =        -6393; end
            5'd31: begin y0 =        -6393; y1 =            0; end
            default: begin y0 =            0; y1 =            0; end
        endcase
    end

    wire signed [16:0]  dy   = y1 - y0;
    wire signed [31:0]  dmu  = dy * $signed({1'b0, lut_frac});
    wire signed [16:0]  dq   = dmu >>> 12;
    wire signed [16:0]  ssum = y0 + dq;
    wire signed [15:0]  sine_val = ssum[15:0];

    wire        muted      = (tone_eff == 3'd3);

    reg [15:0] beep_cnt;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)                                    beep_cnt <= 16'd0;
        else if (sample_tick && (tone_eff == 3'd5))    beep_cnt <= (beep_cnt >= (BEEP_PERIOD-1)) ? 16'd0 : beep_cnt + 16'd1;
    end

    wire beep_on   = (beep_cnt < BEEP_ON);
    wire beep_gate = (tone_eff == 3'd5) ? beep_on : 1'b1;

    wire [23:0] new_sample = (muted || !beep_gate || mute) ? 24'd0 :
                          (ext_en ? {ext_smp, 8'h00} : {sine_val, 8'h00});
    wire [23:0] new_sample_r = (ext_en && EN_EXT_STEREO) ?
        ((muted || !beep_gate || mute) ? 24'd0 : {ext_smp_r, 8'h00}) : new_sample;

    reg [23:0] buf_l [0:7];
    reg [23:0] buf_r [0:7];
    reg [2:0]  head;
    reg [2:0]  tail;
    reg [3:0]  cnt;

    assign avail = (cnt > 4'd7) ? 3'd7 : cnt[2:0];

    assign q0_l = buf_l[head];
    assign q0_r = buf_r[head];
    assign q1_l = buf_l[(head + 3'd1) & 3'd7];
    assign q1_r = buf_r[(head + 3'd1) & 3'd7];
    assign q2_l = buf_l[(head + 3'd2) & 3'd7];
    assign q2_r = buf_r[(head + 3'd2) & 3'd7];
    assign q3_l = buf_l[(head + 3'd3) & 3'd7];
    assign q3_r = buf_r[(head + 3'd3) & 3'd7];

    wire push = sample_tick && active && (cnt < 4'd8);

    wire [2:0] take = (cnt < {1'b0, pull_cnt}) ? cnt[2:0] : pull_cnt;
    wire pop  = pull && (take != 3'd0);

    assign smp16      = new_sample[23:8];
    assign smp_tick_o = push;

    wire [8:0] fc_next = {1'b0, frame_cnt} + {6'd0, take};

    integer i;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            head <= 3'd0;
            tail <= 3'd0;
            cnt  <= 4'd0;
            frame_cnt  <= 8'd0;
            sample_cnt <= 32'd0;
            for (i = 0; i < 8; i = i + 1) begin
                buf_l[i] <= 24'd0;
                buf_r[i] <= 24'd0;
            end
        end else begin

            if (push) begin
                buf_l[tail] <= new_sample;
                buf_r[tail] <= new_sample_r;
                tail <= tail + 3'd1;
            end

            if (pop) head <= head + take[2:0];

            case ({push, pop})
                2'b10:   cnt <= cnt + 4'd1;
                2'b01:   cnt <= cnt - {1'b0, take};
                2'b11:   cnt <= cnt + 4'd1 - {1'b0, take};
                default: cnt <= cnt;
            endcase

            if (pop)
                frame_cnt <= (fc_next >= 9'd192) ? fc_next[7:0] - 8'd192
                                                 : fc_next[7:0];

            if (push) sample_cnt <= sample_cnt + 32'd1;
        end
    end

endmodule
