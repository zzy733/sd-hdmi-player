`timescale 1ns / 1ps

module sd_to_sdram_stub #(
    parameter [31:0] HDR_BYTES = 32'd42
) (
    input             clk,
    input             rst_n,

    input             start,
    input      [1:0]  codec,
    input      [15:0] load_frame,
    input      [31:0] frame_bytes,
    input      [2:0]  slot,

    input      [7:0]  sd_byte,
    input             sd_valid,
    output            sd_ready,

    output wire [7:0] rd_byte,
    output wire       rd_byte_en,
    input             rd_byte_rdy,

    output reg [20:0] mem_addr,
    output reg [31:0] mem_wdata,
    output reg        mem_we,

    output reg        busy,
    output reg        done,
    output reg [3:0]  err
);

    localparam S_IDLE = 3'd0,
               S_HDR  = 3'd1,
               S_BODY = 3'd2,
               S_FIN  = 3'd3;

    reg [2:0]  st;

    reg [7:0]  out_d;
    reg        out_v;
    wire       out_take = out_v && rd_byte_rdy;
    assign rd_byte    = out_d;
    assign rd_byte_en = out_v;
    reg [31:0] hdr_cnt;
    reg [31:0] sent;
    reg [31:0] waddr;
    reg [15:0] half;
    reg        half_v;

    wire body_take = (codec == 2'd0) ? 1'b1 : (out_take || !out_v);
    assign sd_ready = (st == S_HDR) || ((st == S_BODY) && body_take);

    wire sd_hs = sd_valid && sd_ready;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st        <= S_IDLE;
            hdr_cnt   <= 32'd0;
            sent      <= 32'd0;
            waddr     <= 32'd0;
            half      <= 16'd0;
            half_v    <= 1'b0;
            out_d     <= 8'd0;
            out_v     <= 1'b0;
            mem_addr  <= 21'd0;
            mem_wdata <= 32'd0;
            mem_we    <= 1'b0;
            busy      <= 1'b0;
            done      <= 1'b0;
            err       <= 4'd0;
        end else begin

            mem_we <= 1'b0;
            done   <= 1'b0;
            if (out_take) out_v <= 1'b0;

            case (st)
                S_IDLE: begin
                    busy <= 1'b0;
                    if (start) begin
                        busy    <= 1'b1;
                        hdr_cnt <= 32'd0;
                        sent    <= 32'd0;
                        waddr   <= {slot, 18'd0};
                        half_v  <= 1'b0;
                        err     <= 4'd0;
                        st      <= (HDR_BYTES == 0) ? S_BODY : S_HDR;
                    end
                end

                S_HDR: begin
                    if (sd_hs) begin
                        hdr_cnt <= hdr_cnt + 32'd1;
                        if (hdr_cnt + 32'd1 >= HDR_BYTES) st <= S_BODY;
                    end
                end

                S_BODY: begin
                    if (codec == 2'd0) begin

                        if (sd_hs) begin
                            sent <= sent + 32'd1;
                            if (!half_v) begin
                                half   <= {8'd0, sd_byte};
                                half_v <= 1'b1;
                            end else begin
                                mem_addr  <= waddr;
                                mem_wdata <= {sd_byte, half};
                                mem_we    <= 1'b1;
                                waddr     <= waddr + 32'd1;
                                half_v    <= 1'b0;
                            end
                            if (sent + 32'd1 >= frame_bytes) st <= S_FIN;
                        end
                    end else begin

                        if (sd_hs) begin
                            out_d      <= sd_byte;
                            out_v      <= 1'b1;
                            sent       <= sent + 32'd1;
                            if (sent + 32'd1 >= frame_bytes) st <= S_FIN;
                        end
                    end
                end

                S_FIN: begin

                    if (!out_v || out_take) begin
                        busy <= 1'b0;
                        done <= 1'b1;
                        st   <= S_IDLE;
                    end
                end

                default: st <= S_IDLE;
            endcase
        end
    end

endmodule
