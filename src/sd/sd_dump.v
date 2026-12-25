`timescale 1ns / 1ps

module sd_dump
#(
    parameter integer CLKS_PER_BIT = 26,
    parameter integer DIV_INIT     = 16'd120,
    parameter integer DIV_FAST     = 16'd46,
    parameter integer TIMEOUT      = 24'd2_000_000,
    parameter integer ACMD_MAX     = 16'd1_000
)
(
    input  wire        clk,
    input  wire        rst_n,

    input  wire [7:0]  rx_data,
    input  wire        rx_valid,

    output wire        txd,

    output wire        spi_cs_n,
    output wire        spi_sclk,
    output wire        spi_mosi,
    input  wire        spi_miso,

    output wire [3:0]  dbg_state,
    output wire [7:0]  dbg_flags
);

    function [15:0] crc16_byte;
        input [15:0] crc_in;
        input [7:0]  din;
        integer i;
        reg [15:0] c;
        begin
            c = crc_in ^ {din, 8'h00};
            for (i = 0; i < 8; i = i + 1) begin
                if (c[15]) c = (c << 1) ^ 16'h1021;
                else       c = (c << 1);
            end
            crc16_byte = c;
        end
    endfunction

    wire        sd_init_done, sd_init_fail, sd_is_sdhc, sd_ctrl_busy;
    reg         sd_init_start;
    reg         sd_rd_start;
    reg  [31:0] sd_rd_sector;
    reg  [15:0] sd_rd_count;
    wire        sd_rd_done, sd_rd_fail;
    wire [7:0]  sd_rd_data;
    wire        sd_rd_dv;
    wire [4:0]  sd_dbg_state;
    wire [7:0]  sd_dbg_r1;
    wire [15:0] sd_dbg_ok;

    sd_card_ctrl #(.DIV_INIT(DIV_INIT), .DIV_FAST(DIV_FAST), .TIMEOUT(TIMEOUT),
                   .ACMD_MAX(ACMD_MAX)) u_sd (
        .clk           (clk),
        .rst_n         (rst_n),
        .init_start    (sd_init_start),
        .init_done     (sd_init_done),
        .init_fail     (sd_init_fail),
        .is_sdhc       (sd_is_sdhc),
        .busy          (sd_ctrl_busy),
        .rd_start      (sd_rd_start),
        .rd_sector     (sd_rd_sector),
        .rd_count      (sd_rd_count),
        .rd_done       (sd_rd_done),
        .rd_fail       (sd_rd_fail),
        .rd_data       (sd_rd_data),
        .rd_data_valid (sd_rd_dv),
        .spi_cs_n      (spi_cs_n),
        .spi_sclk      (spi_sclk),
        .spi_mosi      (spi_mosi),
        .spi_miso      (spi_miso),
        .dbg_state     (sd_dbg_state),
        .dbg_r1        (sd_dbg_r1),
        .dbg_ok_cnt    (sd_dbg_ok)
    );

    reg  [7:0] fifo_mem [0:15];
    reg  [4:0] fifo_wp, fifo_rp;
    wire [4:0] fifo_cnt = fifo_wp - fifo_rp;

    reg        tx_send;
    reg        tx_busy_d;
    reg        tx_inflight;
    reg  [7:0] tx_byte;
    wire       tx_busy;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_send     <= 1'b0;
            tx_inflight <= 1'b0;
            fifo_rp     <= 5'd0;
        end else begin
            tx_send <= 1'b0;

            if (tx_inflight && tx_busy) begin
                tx_inflight <= 1'b0;
                fifo_rp     <= fifo_rp + 5'd1;
            end

            if (!tx_send && !tx_inflight && !tx_busy && (fifo_cnt != 5'd0)) begin
                tx_byte     <= fifo_mem[fifo_rp[3:0]];
                tx_send     <= 1'b1;
                tx_inflight <= 1'b1;
            end
        end
    end

    uart_tx #(.CLKS_PER_BIT(CLKS_PER_BIT)) u_tx (
        .clk   (clk),
        .rst_n (rst_n),
        .send  (tx_send),
        .data  (tx_byte),
        .tx    (txd),
        .busy  (tx_busy)
    );

    reg        push;
    reg  [7:0] push_byte;
    reg        push_raw;

    reg  [15:0] crc_acc;
    reg         fifo_ovf;
    reg         crc_rst;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fifo_wp  <= 5'd0;
            crc_acc  <= 16'hFFFF;
            fifo_ovf <= 1'b0;
        end else begin
            if (crc_rst) begin
                crc_acc <= 16'hFFFF;
            end else if (push) begin
                if (fifo_cnt[4] || (fifo_cnt > 5'd14)) begin
                    fifo_ovf <= 1'b1;
                end else begin
                    fifo_mem[fifo_wp[3:0]] <= push_byte;
                    fifo_wp <= fifo_wp + 5'd1;
                end
                if (!push_raw) crc_acc <= crc16_byte(crc_acc, push_byte);
            end
        end
    end

    reg  [3:0]  rx_idx;
    reg  [7:0]  rx_xor;
    reg  [7:0]  rx_b2, rx_b3, rx_b4, rx_b5, rx_b6, rx_b7, rx_b8;
    reg         frame_ok;

    wire [7:0] rx_valid_xor = rx_xor ^ rx_data;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_idx   <= 4'd0;
            rx_xor   <= 8'h00;
            frame_ok <= 1'b0;
            rx_b2 <= 8'h00; rx_b3 <= 8'h00; rx_b4 <= 8'h00;
            rx_b5 <= 8'h00; rx_b6 <= 8'h00; rx_b7 <= 8'h00; rx_b8 <= 8'h00;
        end else begin
            frame_ok <= 1'b0;
            if (rx_valid) begin
                case (rx_idx)
                    4'd0: begin
                        if (rx_data == 8'hA7) begin
                            rx_xor <= rx_data;
                            rx_idx <= 4'd1;
                        end
                    end
                    4'd1: begin
                        if (rx_data == 8'h5A) begin
                            rx_xor <= rx_xor ^ rx_data;
                            rx_idx <= 4'd2;
                        end else if (rx_data == 8'hA7) begin
                            rx_xor <= 8'hA7;
                            rx_idx <= 4'd1;
                        end else begin
                            rx_idx <= 4'd0;
                        end
                    end
                    default: begin
                        if (rx_idx == 4'd9) begin

                            if (rx_valid_xor == 8'h00) begin
                                frame_ok <= 1'b1;
                            end
                            rx_idx <= 4'd0;
                        end else begin
                            rx_xor <= rx_valid_xor;
                            case (rx_idx)
                                4'd2: rx_b2 <= rx_data;
                                4'd3: rx_b3 <= rx_data;
                                4'd4: rx_b4 <= rx_data;
                                4'd5: rx_b5 <= rx_data;
                                4'd6: rx_b6 <= rx_data;
                                4'd7: rx_b7 <= rx_data;
                                4'd8: rx_b8 <= rx_data;
                                default: ;
                            endcase
                            rx_idx <= rx_idx + 4'd1;
                        end
                    end
                endcase
            end
        end
    end

    localparam [3:0] ST_IDLE   = 4'd0,
                     ST_TXHDR  = 4'd1,
                     ST_INIT   = 4'd2,
                     ST_REQ    = 4'd3,
                     ST_REQH   = 4'd4,
                     ST_RECV   = 4'd5,
                     ST_WAITD  = 4'd6,
                     ST_SEND   = 4'd7;

    localparam [1:0] ACT_NONE = 2'd0,
                     ACT_READ = 2'd1;

    reg  [3:0]  state;
    reg  [1:0]  act;
    reg  [3:0]  hdr_idx;
    reg  [3:0]  hdr_len;
    reg  [7:0]  hdr_buf [0:9];
    reg  [3:0]  crc_idx;

    reg  [31:0] cur_lba;
    reg  [15:0] cur_cnt;
    reg  [16:0] data_cnt;
    reg  [23:0] wdog;
    reg         inited;
    reg         init_fail_seen;
    reg         rd_fail_seen;
    reg  [7:0]  status_byte;

    wire [7:0] cmd_b  = rx_b2;
    wire [7:0] lba_b3 = rx_b3;
    wire [7:0] lba_b4 = rx_b4;
    wire [7:0] lba_b5 = rx_b5;
    wire [7:0] lba_b6 = rx_b6;

    assign dbg_state = state;
    assign dbg_flags = {inited, init_fail_seen, sd_is_sdhc, sd_ctrl_busy,
                        fifo_ovf, rd_fail_seen, sd_rd_fail, sd_init_fail};

    task t_build_hdr;
        input [7:0] st;
        input [31:0] lba;
        input [15:0] cnt;
        begin
            hdr_buf[0] <= 8'h5A;
            hdr_buf[1] <= 8'hA5;
            hdr_buf[2] <= st;
            hdr_buf[3] <= lba[31:24];
            hdr_buf[4] <= lba[23:16];
            hdr_buf[5] <= lba[15:8];
            hdr_buf[6] <= lba[7:0];
            hdr_buf[7] <= cnt[15:8];
            hdr_buf[8] <= cnt[7:0];
            hdr_len    <= 4'd9;
        end
    endtask

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= ST_IDLE;
            act            <= ACT_NONE;
            hdr_idx        <= 4'd0;
            hdr_len        <= 4'd0;
            crc_idx        <= 4'd0;
            cur_lba        <= 32'd0;
            cur_cnt        <= 16'd0;
            data_cnt       <= 17'd0;
            wdog           <= 24'd0;
            inited         <= 1'b0;
            init_fail_seen <= 1'b0;
            rd_fail_seen   <= 1'b0;
            status_byte    <= 8'h00;
            sd_init_start  <= 1'b0;
            sd_rd_start    <= 1'b0;
            sd_rd_sector   <= 32'd0;
            sd_rd_count    <= 16'd1;
            push           <= 1'b0;
            push_byte      <= 8'h00;
            push_raw       <= 1'b0;
            crc_rst        <= 1'b0;
        end else begin
            push <= 1'b0;
            crc_rst <= 1'b0;

            if (sd_rd_fail) rd_fail_seen   <= 1'b1;
            if (sd_init_fail) init_fail_seen <= 1'b1;
            if (sd_init_done) inited       <= 1'b1;

            case (state)

            ST_IDLE: begin
                sd_init_start <= 1'b0;
                sd_rd_start   <= 1'b0;
                hdr_idx       <= 4'd0;
                crc_idx       <= 4'd0;
                if (frame_ok) begin
                    crc_rst <= 1'b1;
                    if (cmd_b == 8'h02) begin

                        hdr_buf[0] <= 8'h5A;
                        hdr_buf[1] <= 8'hA5;
                        hdr_buf[2] <= 8'h53;
                        hdr_buf[3] <= {7'b0, inited};
                        hdr_buf[4] <= {7'b0, sd_is_sdhc};
                        hdr_buf[5] <= {7'b0, sd_ctrl_busy};
                        hdr_buf[6] <= {7'b0, rd_fail_seen};
                        hdr_buf[7] <= {6'b0, fifo_ovf, sd_rd_fail};
                        hdr_buf[8] <= sd_dbg_r1;
                        hdr_len    <= 4'd9;
                        act        <= ACT_NONE;
                        state      <= ST_TXHDR;
                    end else if (cmd_b == 8'h01) begin

                        cur_lba <= {lba_b3, lba_b4, lba_b5, lba_b6};
                        cur_cnt <= 16'd1;
                        t_build_hdr(8'h00, {lba_b3, lba_b4, lba_b5, lba_b6}, 16'd1);
                        act     <= ACT_READ;
                        state   <= ST_TXHDR;
                        data_cnt <= 17'd0;
                        wdog     <= 24'd0;
                    end else begin

                        t_build_hdr(8'h03, 32'd0, 16'd0);
                        act   <= ACT_NONE;
                        state <= ST_TXHDR;
                    end
                end
            end

            ST_TXHDR: begin
                if (hdr_idx >= hdr_len) begin
                    state <= (act == ACT_READ) ? (inited ? ST_REQ : ST_INIT) : ST_SEND;
                end else if (fifo_cnt <= 5'd12) begin
                    push      <= 1'b1;
                    push_byte <= hdr_buf[hdr_idx];
                    push_raw  <= 1'b0;
                    hdr_idx   <= hdr_idx + 4'd1;
                end
            end

            ST_INIT: begin
                sd_init_start <= 1'b1;
                if (sd_init_done) begin
                    sd_init_start <= 1'b0;
                    inited        <= 1'b1;
                    state         <= ST_REQ;
                end else if (sd_init_fail) begin
                    sd_init_start <= 1'b0;
                    init_fail_seen <= 1'b1;
                    status_byte   <= 8'h01;

                    hdr_buf[0] <= 8'h5A;
                    hdr_buf[1] <= 8'hA5;
                    hdr_buf[2] <= 8'h01;
                    hdr_buf[3] <= cur_lba[31:24];
                    hdr_buf[4] <= cur_lba[23:16];
                    hdr_buf[5] <= cur_lba[15:8];
                    hdr_buf[6] <= cur_lba[7:0];
                    hdr_buf[7] <= 8'h00;
                    hdr_buf[8] <= 8'h01;
                    hdr_len    <= 4'd9;
                    hdr_idx    <= 4'd0;
                    act        <= ACT_NONE;
                    state      <= ST_TXHDR;
                end
            end

            ST_REQ: begin
                if (!sd_ctrl_busy) begin
                    sd_rd_sector <= cur_lba;
                    sd_rd_count  <= 16'd1;
                    sd_rd_start  <= 1'b1;
                    state        <= ST_REQH;
                    wdog         <= 24'd0;
                end
            end

            ST_REQH: begin
                if (sd_ctrl_busy) begin
                    sd_rd_start <= 1'b0;
                    data_cnt    <= 17'd0;
                    state       <= ST_RECV;
                end else begin
                    wdog <= wdog + 24'd1;
                    if (wdog > 24'd200_000) begin
                        sd_rd_start <= 1'b0;
                        state       <= ST_SEND;
                    end
                end
            end

            ST_RECV: begin
                if (sd_rd_dv) begin
                    push      <= 1'b1;
                    push_byte <= sd_rd_data;
                    push_raw  <= 1'b0;
                    data_cnt  <= data_cnt + 17'd1;
                    wdog      <= 24'd0;
                end else begin
                    wdog <= wdog + 24'd1;
                end

                if (data_cnt >= 17'd512) begin
                    state <= ST_WAITD;
                end else if (sd_rd_fail) begin
                    rd_fail_seen <= 1'b1;
                    state        <= ST_SEND;
                end else if (wdog > 24'd3_000_000) begin
                    state <= ST_SEND;
                end
            end

            ST_WAITD: begin
                if (sd_rd_done || sd_rd_fail) state <= ST_SEND;
            end

            ST_SEND: begin

                if (crc_idx == 4'd0) begin
                    push      <= 1'b1;
                    push_byte <= crc_acc[15:8];
                    push_raw  <= 1'b1;
                    crc_idx   <= 4'd1;
                end else begin
                    push      <= 1'b1;
                    push_byte <= crc_acc[7:0];
                    push_raw  <= 1'b1;
                    crc_idx   <= 4'd0;
                    state     <= ST_IDLE;
                end
            end

            default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
