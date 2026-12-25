`timescale 1ns / 1ps

module img_play #(
    parameter integer VS_PER_FRAME = 3,
    parameter integer SRC_DEC      = 0,
    parameter integer FPS_WIN      = 24000000
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        vsync,

    input  wire        play_en,
    input  wire        pause,
    input  wire [31:0] frame_bytes,
    input  wire [15:0] n_frames,
    input  wire [10:0] src_w,
    input  wire [10:0] src_h,

    output reg         load_start,
    output reg  [15:0] load_frame,
    output reg  [31:0] load_off,
    output reg  [31:0] load_len,
    output reg  [2:0]  load_slot,
    input  wire        load_busy,
    input  wire        load_done,
    input  wire        load_ok,

    input  wire        dec_busy,
    input  wire        dec_done,
    input  wire [3:0]  dec_err,

    output reg  [2:0]  disp_slot,
    output reg  [15:0] frame_idx,
    output reg  [15:0] underrun_cnt,
    output reg         disp_valid,
    output reg  [15:0] err_cnt,
    output reg  [7:0]  fps,
    output wire [7:0]  dbg_ip,
    output reg  [3:0]  last_err

);

    wire        acq_busy = (SRC_DEC != 0) ? dec_busy : load_busy;
    wire        acq_done = (SRC_DEC != 0) ? dec_done : load_done;
    wire        acq_ok   = (SRC_DEC != 0) ? (dec_done && (dec_err == 4'd0)) : load_ok;

    localparam [1:0] S_IDLE  = 2'd0,
                     S_REQ   = 2'd1,
                     S_LOAD  = 2'd2,
                     S_READY = 2'd3;

    reg [1:0]  st;

    reg vs_m, vs_s;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            vs_m <= 1'b0;
            vs_s <= 1'b0;
        end else begin
            vs_m <= vsync;
            vs_s <= vs_m;
        end
    end
    wire vs_rise = vs_m & ~vs_s;

    reg [7:0] vs_cnt;
    reg       swap_now;

    wire vs_cnt_clr = (!play_en) || (st == S_IDLE);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            vs_cnt   <= 8'd0;
            swap_now <= 1'b0;
        end else begin
            swap_now <= 1'b0;
            if (vs_cnt_clr) begin
                vs_cnt <= 8'd0;
            end else if (vs_rise) begin
                if (vs_cnt >= VS_PER_FRAME - 1) begin
                    vs_cnt   <= 8'd0;
                    swap_now <= 1'b1;
                end else begin
                    vs_cnt <= vs_cnt + 8'd1;
                end
            end
        end
    end

    reg [15:0] cur_idx;
    reg [31:0] cur_off;

    wire [15:0] nframes_m1  = (n_frames == 16'd0) ? 16'd0 : (n_frames - 16'd1);
    wire        idx_is_last = (cur_idx >= nframes_m1);

    wire        do_swap     = (st == S_READY) && swap_now;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st            <= S_IDLE;
            load_start    <= 1'b0;
            load_frame    <= 16'd0;
            load_off      <= 32'd0;
            load_len      <= 32'd0;
            load_slot     <= 3'd2;
            disp_slot     <= 3'd1;
            frame_idx     <= 16'd0;
            underrun_cnt  <= 16'd0;
            disp_valid    <= 1'b0;
            err_cnt       <= 16'd0;
            last_err      <= 4'd0;
            cur_idx       <= 16'd0;
            cur_off       <= 32'd0;

        end else begin
            load_start <= 1'b0;

            if (!play_en) begin

                st         <= S_IDLE;
                disp_valid <= 1'b0;
            end else begin
                case (st)

                    S_IDLE: begin
                        cur_idx   <= 16'd0;
                        cur_off   <= 32'd0;
                        frame_idx <= 16'd0;

                        if (frame_bytes != 32'd0)
                            st <= S_REQ;
                    end

                    S_REQ: begin
                        if (!acq_busy) begin
                            load_start <= 1'b1;
                            load_frame <= cur_idx;
                            load_off   <= cur_off;
                            load_len   <= frame_bytes;
                            load_slot  <= 3'd3 - disp_slot;
                            st         <= S_LOAD;
                        end
                    end

                    S_LOAD: begin
                        if (acq_done) begin
                            if (acq_ok) begin
                                st       <= S_READY;
                                last_err <= 4'd0;
                            end else begin

                                if (underrun_cnt != 16'hFFFF)
                                    underrun_cnt <= underrun_cnt + 16'd1;
                                if (err_cnt != 16'hFFFF)
                                    err_cnt <= err_cnt + 16'd1;

                                last_err <= (SRC_DEC != 0) ? ((dec_err == 4'd0) ? 4'd1 : dec_err)
                                                           : 4'd9;
                                st <= S_REQ;
                            end
                        end
                    end

                    S_READY: begin

                        if (swap_now && !pause) begin

                            disp_slot  <= load_slot;
                            frame_idx  <= cur_idx;
                            disp_valid <= 1'b1;

                            if (idx_is_last) begin
                                cur_idx <= 16'd0;
                                cur_off <= 32'd0;
                            end else begin
                                cur_idx <= cur_idx + 16'd1;
                                cur_off <= cur_off + frame_bytes;
                            end
                            st <= S_REQ;
                        end
                    end

                    default: st <= S_IDLE;
                endcase

                if (swap_now && (st != S_READY) && (st != S_IDLE)) begin
                    if (underrun_cnt != 16'hFFFF)
                        underrun_cnt <= underrun_cnt + 16'd1;
                end
            end
        end
    end

    reg [24:0] fps_tick;
    reg [15:0] swap_cnt;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fps_tick <= 25'd0;
            swap_cnt <= 16'd0;
            fps      <= 8'd0;
        end else begin
            if (fps_tick >= FPS_WIN - 1) begin
                fps_tick <= 25'd0;
                fps      <= (swap_cnt > 16'd255) ? 8'd255 : swap_cnt[7:0];
                swap_cnt <= 16'd0;
            end else begin
                fps_tick <= fps_tick + 25'd1;
                if (do_swap && (swap_cnt != 16'hFFFF))
                    swap_cnt <= swap_cnt + 16'd1;
            end
        end
    end

    wire unused_src = (|src_w) ^ (|src_h);

    assign dbg_ip = {st, acq_busy, acq_done, swap_now, 3'b000};

endmodule
