`timescale 1ns / 1ps

module img_play_stub (
    input             clk,
    input             rst_n,

    input             go,
    input      [2:0]  slot,
    input      [9:0]  src_w,
    input      [9:0]  src_h,

    output reg [20:0] rd_addr,
    output reg        rd_req,
    input      [31:0] rd_data,

    output reg [15:0] px,
    output reg        px_valid,
    output reg        px_eol,
    output reg        px_eof,

    output reg        busy,
    output reg        done
);

    localparam S_IDLE = 3'd0,
               S_ISSUE= 3'd1,
               S_EMIT0= 3'd2,
               S_EMIT1= 3'd3,
               S_END  = 3'd4;

    reg [2:0]  st;
    reg [9:0]  y;
    reg [9:0]  xw;
    reg [20:0] base;
    reg [16:0] wpl;

    wire        last_w = (xw == wpl[9:0] - 10'd1);
    wire        last_y = (y  == src_h - 10'd1);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st       <= S_IDLE;
            y        <= 10'd0;
            xw       <= 10'd0;
            base     <= 21'd0;
            wpl      <= 17'd320;
            rd_addr  <= 21'd0;
            rd_req   <= 1'b0;
            px       <= 16'd0;
            px_valid <= 1'b0;
            px_eol   <= 1'b0;
            px_eof   <= 1'b0;
            busy     <= 1'b0;
            done     <= 1'b0;
        end else begin
            rd_req   <= 1'b0;
            px_valid <= 1'b0;
            px_eol   <= 1'b0;
            px_eof   <= 1'b0;
            done     <= 1'b0;

            case (st)
                S_IDLE: begin
                    busy <= 1'b0;
                    if (go) begin
                        busy <= 1'b1;
                        base <= {slot, 18'd0};
                        wpl  <= {7'd0, src_w[9:1]};
                        y    <= 10'd0;
                        xw   <= 10'd0;
                        st   <= S_ISSUE;
                    end
                end

                S_ISSUE: begin
                    rd_addr <= base + {{4{1'b0}}, y} * wpl[16:0] + {{11{1'b0}}, xw};
                    rd_req  <= 1'b1;
                    st      <= S_EMIT0;
                end

                S_EMIT0: begin
                    px       <= rd_data[15:0];
                    px_valid <= 1'b1;
                    st       <= S_EMIT1;
                end

                S_EMIT1: begin
                    px       <= rd_data[31:16];
                    px_valid <= 1'b1;
                    px_eol   <= last_w;
                    px_eof   <= last_w && last_y;
                    if (last_w && last_y) begin
                        st <= S_END;
                    end else if (last_w) begin
                        y  <= y + 10'd1;
                        xw <= 10'd0;
                        st <= S_ISSUE;
                    end else begin
                        xw <= xw + 10'd1;
                        st <= S_ISSUE;
                    end
                end

                S_END: begin
                    busy <= 1'b0;
                    done <= 1'b1;
                    st   <= S_IDLE;
                end

                default: st <= S_IDLE;
            endcase
        end
    end

endmodule
