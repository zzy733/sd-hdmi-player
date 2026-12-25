`timescale 1ns / 1ps

module sdram_wr_fifo #(
    parameter integer FIFO_AW  = 8,
    parameter integer BURST_LEN= 32,
    parameter integer IDLE_TO  = 16,
    parameter integer MEM_WORDS= 21'h1F_FFFF
) (
    input  wire                 clk,
    input  wire                 rst_n,

    input  wire                 s_valid,
    output wire                 s_ready,
    input  wire [31:0]          s_addr,
    input  wire [31:0]          s_wdata,
    input  wire [3:0]           s_wstrb,

    input  wire                 flush,

    output reg                  b_start,
    output wire [20:0]          b_base,
    output reg  [10:0]          b_total,
    output wire [31:0]          b_data,
    output wire [3:0]           b_dm,
    output wire                 b_valid,
    input  wire                 b_ready,
    input  wire                 b_busy,
    input  wire                 b_done,

    output wire [FIFO_AW:0]     level,
    output reg                  ovf
);

    localparam integer DEPTH = (1 << FIFO_AW);

    localparam integer BND_AW = 4;

    reg [20:0]       a_mem [0:DEPTH-1];
    reg [31:0]       d_mem [0:DEPTH-1];
    reg [3:0]        m_mem [0:DEPTH-1];

    reg [FIFO_AW:0] push_seq, pop_seq;
    wire [FIFO_AW-1:0] widx = push_seq[FIFO_AW-1:0];
    wire [FIFO_AW-1:0] ridx = pop_seq[FIFO_AW-1:0];
    wire [FIFO_AW:0]   cnt  = push_seq[FIFO_AW:0] - pop_seq[FIFO_AW:0];
    assign level = cnt;

    wire [20:0] wa_in = s_addr[22:2];
    wire [3:0]  dm_in = ~s_wstrb;

    reg [20:0] tail_addr;
    wire       cont     = (cnt == 0) || (wa_in == tail_addr);

    reg [FIFO_AW:0]  bnd_mem [0:(1<<BND_AW)-1];
    reg [BND_AW-1:0] bnd_w, bnd_r;
    reg [BND_AW:0]   bnd_cnt;
    wire             bnd_empty = (bnd_cnt == {(BND_AW+1){1'b0}});
    wire             bnd_full  = (bnd_cnt == (1<<BND_AW));
    wire [FIFO_AW:0] bnd_head  = bnd_mem[bnd_r];

    wire [FIFO_AW:0] run_distance = bnd_empty ? (push_seq - pop_seq) : (bnd_head - pop_seq);
    wire [31:0] run_left = run_distance;

    wire [10:0] fire_len = (run_left > BURST_LEN) ? BURST_LEN[10:0] : run_left[10:0];

    localparam [1:0] W_IDLE = 2'd0,
                     W_START= 2'd1,
                     W_BUSY = 2'd2,
                     W_WAIT = 2'd3;

    reg [1:0]  st;
    reg [10:0] burst_left;
    reg [20:0] burst_base;
    reg [15:0] idle_cnt;
    reg        flush_q;

    wire full      = (cnt == DEPTH[FIFO_AW:0]);
    wire fire      = (run_left >= BURST_LEN);
    wire idle_fire = (cnt != 0) && (idle_cnt >= IDLE_TO);
    wire disc_fire = (cnt != 0) && !cont && s_valid;

    assign s_ready = !full && !bnd_full;

    assign b_dm    = m_mem[ridx];
    assign b_base  = burst_base;
    assign b_data  = d_mem[ridx];

    assign b_valid = (st == W_BUSY) && (burst_left != 11'd0) && (cnt != {(FIFO_AW+1){1'b0}});

    wire push = s_ready && s_valid;
    wire pop  = (st == W_BUSY) && b_valid && b_ready;
    wire bnd_push = push && !cont && !bnd_full;
    wire bnd_pop  = !bnd_empty && (pop_seq == bnd_head) && (run_left == 32'd0);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            push_seq  <= 32'd0;
            pop_seq   <= 32'd0;
            ovf       <= 1'b0;
            tail_addr <= 21'd0;
            idle_cnt  <= 16'd0;
            flush_q   <= 1'b0;
            bnd_w     <= {BND_AW{1'b0}};
            bnd_r     <= {BND_AW{1'b0}};
            bnd_cnt   <= {(BND_AW+1){1'b0}};
        end else begin
            flush_q <= flush;

            if (push) begin
                a_mem[widx] <= wa_in;
                d_mem[widx] <= s_wdata;
                m_mem[widx] <= dm_in;
                push_seq    <= push_seq + 32'd1;
                tail_addr   <= wa_in + 1'b1;
                idle_cnt    <= 16'd0;
                if (s_valid && full) ovf <= 1'b1;

                if (!cont && !bnd_full) begin
                    bnd_mem[bnd_w] <= push_seq;
                    bnd_w          <= bnd_w + 1'b1;
                end
            end else if (cnt != 0) begin
                if (idle_cnt != 16'hFFFF) idle_cnt <= idle_cnt + 1'b1;
            end else begin
                idle_cnt <= 16'd0;
            end

            if (pop) pop_seq <= pop_seq + 32'd1;

            bnd_cnt <= bnd_cnt + (bnd_push ? {{BND_AW{1'b0}}, 1'b1} : {(BND_AW+1){1'b0}})
                               - (bnd_pop  ? {{BND_AW{1'b0}}, 1'b1} : {(BND_AW+1){1'b0}});

            if (bnd_pop) bnd_r <= bnd_r + 1'b1;
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st         <= W_IDLE;
            b_start    <= 1'b0;
            b_total    <= 11'd0;
            burst_left <= 11'd0;
            burst_base <= 21'd0;
        end else begin
            case (st)
                W_IDLE: begin
                    b_start <= 1'b0;
                    if ((cnt != 0) && (run_left != 0) &&
                        (fire || idle_fire || disc_fire || flush || flush_q)) begin
                        burst_base <= a_mem[ridx];
                        b_total    <= fire_len;
                        burst_left <= fire_len;
                        b_start    <= 1'b1;
                        st         <= W_START;
                    end
                end
                W_START: begin

                    if (b_busy) begin
                        b_start <= 1'b0;
                        st      <= W_BUSY;
                    end
                end
                W_BUSY: begin
                    if (pop) begin
                        if (burst_left == 11'd1) begin
                            burst_left <= 11'd0;
                            st         <= W_WAIT;
                        end else begin
                            burst_left <= burst_left - 1'b1;
                        end
                    end
                end
                W_WAIT: begin
                    if (b_done) st <= W_IDLE;
                end
                default: st <= W_IDLE;
            endcase
        end
    end

`ifdef BRG_DBG
    always @(posedge clk) if (push) $display("      <push> a=%0d d=%h", wa_in, s_wdata);
    always @(posedge clk) if (pop)  $display("      <pop > a=%0d d=%h", a_mem[ridx], d_mem[ridx]);
`endif

endmodule
