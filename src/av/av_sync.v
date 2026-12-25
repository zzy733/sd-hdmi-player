`timescale 1ns / 1ps

module av_sync #(
    parameter integer SLOT_BASE = 4,
    parameter integer RING      = 3
) (

    input  wire        clk24,
    input  wire        rst24_n,
    input  wire        on,
    input  wire [15:0] spf,
    input  wire        pair_we,
    input  wire        frame_done,

    input  wire        clk_px,
    input  wire        rst_px_n,
    input  wire        vs_fall,

    output reg  [2:0]  disp_slot,
    output reg  [15:0] shown_cnt,
    output reg         underrun
);

    reg [15:0] acc;
    reg [15:0] due_cnt;
    reg        due_tgl;
    reg [15:0] done_cnt;
    reg        done_tgl;
    reg        armed;

    always @(posedge clk24 or negedge rst24_n) begin
        if (!rst24_n) begin
            acc      <= 16'd0;
            due_cnt  <= 16'd0;
            due_tgl  <= 1'b0;
            done_cnt <= 16'd0;
            done_tgl <= 1'b0;
            armed    <= 1'b0;
        end else begin
            if (frame_done) begin
                done_cnt <= done_cnt + 16'd1;
                done_tgl <= ~done_tgl;
            end

            if (!on)begin
                armed<=0;acc<=0;due_cnt<=0;due_tgl<=0;done_cnt<=0;done_tgl<=0;
            end

            if (on && (spf != 16'd0)) begin
                if (!armed) begin

                    armed <= 1'b1;
                    acc   <= spf;
                end else if (pair_we) begin
                    if (acc <= 16'd1) begin
                        acc      <= spf;
                        due_cnt  <= due_cnt + 16'd1;
                        due_tgl  <= ~due_tgl;
                    end else begin
                        acc <= acc - 16'd1;
                    end
                end
            end
        end
    end

    reg [2:0]  dtg_s, ktg_s;
    reg [15:0] due_lat, done_lat;
    reg        on_s1, on_s2;
    reg [15:0] advance;
    reg [2:0]  slot_ptr;

    wire [15:0] d_due  = due_lat  - advance;
    wire [15:0] d_done = done_lat - advance;
    wire due_now   = (d_due  != 16'd0) && (d_due  < 16'h8000);
    wire ready_now = (d_done != 16'd0) && (d_done < 16'h8000);
    wire on_px     = on_s2;

    wire [2:0] slot_next = (slot_ptr == (SLOT_BASE + RING - 1)) ? SLOT_BASE[2:0]
                                                                : (slot_ptr + 3'd1);

    always @(posedge clk_px or negedge rst_px_n) begin
        if (!rst_px_n) begin
            dtg_s     <= 3'd0;
            ktg_s     <= 3'd0;
            due_lat   <= 16'd0;
            done_lat  <= 16'd0;
            on_s1     <= 1'b0;
            on_s2     <= 1'b0;
            advance   <= 16'd0;
            slot_ptr  <= SLOT_BASE[2:0];
            shown_cnt <= 16'd0;
            disp_slot <= SLOT_BASE[2:0];
            underrun  <= 1'b0;
        end else begin
            dtg_s <= {dtg_s[1:0], due_tgl};
            ktg_s <= {ktg_s[1:0], done_tgl};
            on_s1 <= on;
            on_s2 <= on_s1;

            if (dtg_s[2] ^ dtg_s[1]) begin
                due_lat <= due_cnt;
            end
            if (ktg_s[2] ^ ktg_s[1]) done_lat <= done_cnt;

            if (!on_px) begin
                due_lat<=0;done_lat<=0;dtg_s<=0;ktg_s<=0;

                advance   <= 16'd0;
                slot_ptr  <= SLOT_BASE[2:0];
                shown_cnt <= 16'd0;
                disp_slot <= SLOT_BASE[2:0];
                underrun  <= 1'b0;
            end else if (vs_fall && due_now) begin
                if (ready_now) begin
                    disp_slot <= slot_ptr;
                    slot_ptr  <= slot_next;
                    advance   <= advance + 16'd1;
                    shown_cnt <= advance + 16'd1;
                end else begin
                    underrun <= 1'b1;
                end
            end
        end
    end

endmodule
