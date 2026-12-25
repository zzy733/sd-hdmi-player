`timescale 1ns / 1ps

module av_vid_out #(
    parameter integer SLOT_BASE = 4,
    parameter integer RING      = 3
) (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        en,

    input  wire        v_vld,
    input  wire [7:0]  v_byte,
    input  wire        v_fsop,
    input  wire        v_flast,

    input  wire [15:0] h_w,
    input  wire [15:0] h_h,

    input  wire        pal_we,
    input  wire [7:0]  pal_addr,
    input  wire [15:0] pal_data,

    output reg         img_cmd,
    output reg  [7:0]  img_cmd_byte,
    output reg         img_bvalid,
    output reg  [7:0]  img_byte,

    output reg         frame_done,
    output reg  [15:0] frames_done,
    output reg  [2:0]  wr_slot,
    output reg         ovf
);

    localparam [3:0] X_IDLE  = 4'd0,
                     X_CMD0  = 4'd1,
                     X_GAP0  = 4'd2,
                     X_ARG   = 4'd3,
                     X_CMD1  = 4'd8,
                     X_GAP1  = 4'd9,
                     X_POP   = 4'd10,
                     X_LUT   = 4'd11,
                     X_LO    = 4'd12,
                     X_HI    = 4'd13,
                     X_CLOSE = 4'd14,
                     X_ABORT = 4'd15;

    reg [3:0]  st;
    reg [2:0]  arg_i;
    reg [2:0]  cur_slot;
    reg [15:0] cval;
    reg        popped_last;
    reg        q_flush;

    (* ram_style = "block", syn_ramstyle = "block_ram" *) reg [15:0] pal_ram [0:255];
    reg [7:0]  pal_rd;
    reg [15:0] pal_q;

    always @(posedge clk) begin
        if (pal_we)
            pal_ram[pal_addr] <= pal_data;
        pal_q <= pal_ram[pal_rd];
    end

    reg [7:0]  vq [0:3];
    reg [1:0]  vt [0:3];
    reg [1:0]  vq_w, vq_r;
    reg [2:0]  vq_n;

    wire       q_empty = (vq_n == 3'd0);
    wire [7:0] q_byte  = vq[vq_r];
    wire [1:0] q_tag   = vt[vq_r];
    wire       q_pop   = (st == X_POP) && !q_empty;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            vq_w <= 2'd0;
            vq_r <= 2'd0;
            vq_n <= 3'd0;
            ovf  <= 1'b0;
        end else begin
            if (q_flush) begin
                vq_r <= vq_w;
                vq_n <= 3'd0;
            end else begin
                if (v_vld) begin
                    vq[vq_w] <= v_byte;
                    vt[vq_w] <= {v_flast, v_fsop};
                    vq_w     <= vq_w + 2'd1;
                    if (vq_n == 3'd4) ovf <= 1'b1;
                end
                if (q_pop) vq_r <= vq_r + 2'd1;

                if (v_vld && !q_pop)      vq_n <= vq_n + 3'd1;
                else if (!v_vld && q_pop) vq_n <= vq_n - 3'd1;
            end
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st           <= X_IDLE;
            arg_i        <= 3'd0;
            cur_slot     <= SLOT_BASE[2:0];
            cval         <= 16'd0;
            pal_rd       <= 8'd0;
            popped_last  <= 1'b0;
            img_cmd      <= 1'b0;
            img_cmd_byte <= 8'd0;
            img_bvalid   <= 1'b0;
            img_byte     <= 8'd0;
            frame_done   <= 1'b0;
            frames_done  <= 16'd0;
            wr_slot      <= SLOT_BASE[2:0];
            q_flush      <= 1'b0;
        end else begin
            img_cmd    <= 1'b0;
            img_bvalid <= 1'b0;
            frame_done <= 1'b0;
            q_flush    <= 1'b0;

            case (st)

                X_IDLE: begin
                    if (q_empty) begin
                        st <= X_IDLE;
                    end else if (q_tag[0]) begin

                        cur_slot <= wr_slot;
                        st       <= X_CMD0;
                    end else begin
                        st <= X_POP;
                    end
                end

                X_CMD0: begin
                    img_cmd      <= 1'b1;
                    img_cmd_byte <= 8'h30;
                    st           <= X_GAP0;
                end
                X_GAP0: st <= X_ARG;

                X_ARG: begin
                    img_bvalid <= 1'b1;
                    case (arg_i)
                        3'd0:    img_byte <= {5'd0, cur_slot};
                        3'd1:    img_byte <= h_w[7:0];
                        3'd2:    img_byte <= {5'd0, h_w[10:8]};
                        3'd3:    img_byte <= h_h[7:0];
                        default: img_byte <= {5'd0, h_h[10:8]};
                    endcase
                    if (arg_i == 3'd4) begin
                        arg_i <= 3'd0;
                        st    <= X_CMD1;
                    end else begin
                        arg_i <= arg_i + 3'd1;
                    end
                end

                X_CMD1: begin
                    img_cmd      <= 1'b1;
                    img_cmd_byte <= 8'h31;
                    st           <= X_GAP1;
                end
                X_GAP1: st <= X_POP;

                X_POP: begin
                    if (!q_empty) begin
                        pal_rd      <= q_byte;
                        popped_last <= q_tag[1];
                        st          <= X_LUT;
                    end
                end

                X_LUT: begin

                    st <= X_LO;
                end

                X_LO: begin
                    img_bvalid <= 1'b1;
                    img_byte   <= pal_q[7:0];
                    st         <= X_HI;
                end

                X_HI: begin
                    img_bvalid <= 1'b1;
                    img_byte   <= pal_q[15:8];
                    st         <= popped_last ? X_CLOSE : X_IDLE;
                end

                X_CLOSE: begin
                    frame_done  <= 1'b1;
                    frames_done <= frames_done + 16'd1;
                    wr_slot     <= (wr_slot == (SLOT_BASE + RING - 1)) ? SLOT_BASE[2:0]
                                                                      : (wr_slot + 3'd1);
                    st          <= X_IDLE;
                end

                X_ABORT: begin
                    img_cmd      <= 1'b1;
                    img_cmd_byte <= 8'h33;
                    st           <= X_IDLE;
                end

                default: st <= X_IDLE;
            endcase

            if (!en && (st != X_IDLE) && (st != X_ABORT)) begin
                st          <= X_ABORT;
                popped_last <= 1'b0;
                q_flush     <= 1'b1;
            end
        end
    end

endmodule
