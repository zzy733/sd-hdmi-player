`timescale 1ns / 1ps

module sd_card_ctrl
#(
    parameter integer DIV_INIT = 16'd46,
    parameter integer DIV_FAST = 16'd2,
    parameter integer TIMEOUT  = 24'd2_000_000,
    parameter integer TOUT_MAX = 24'd600,
    parameter integer TOK_MAX  = 24'd3_400_000,
    parameter integer CMD0_DLY = 24'd400_000,
    parameter integer ACMD_GAP = 24'd70_000,
    parameter integer PWR_DLY  = 24'd5_000_000,
    parameter integer ACMD_MAX = 16'd300,
    parameter integer ABORT_REINIT = 1,
    parameter integer FORCE_CMD17 = 0,
    parameter integer PWR_CMD12 = 1,
    parameter integer RQUIET   = 24'd4_000
)
(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        init_start,
    output reg         init_done,
    output reg         init_fail,
    output reg         is_sdhc,
    output reg         busy,

    input  wire        rd_start,
    input  wire [31:0] rd_sector,
    input  wire [15:0] rd_count,
    output reg         rd_done,
    output reg         rd_fail,
    output reg  [7:0]  rd_data,
    output reg         rd_data_valid,

    output reg         spi_cs_n,
    output wire        spi_sclk,
    output wire        spi_mosi,
    input  wire        spi_miso,
    output wire [4:0]  dbg_state,
    output wire [7:0]  dbg_r1,
    output wire [15:0] dbg_ok_cnt,
    output wire [4:0]  dbg_fail_st_out,
    output wire [31:0] dbg_rxlog,
    output wire [15:0] dbg_try,
    output wire [31:0] dbg_r1log,
    output wire [31:0] dbg_cmdlog,
    output wire        dbg_fz_v,
    output wire [4:0]  dbg_fz_st,
    output wire [7:0]  dbg_fz_r1,
    output wire [9:0]  dbg_fz_cnt,
    output wire [15:0] dbg_fz_sec,
    output wire [31:0] dbg_fz_rx,
    output wire [31:0] dbg_fz_r1log,
    output wire [31:0] dbg_fz_cmdlog
);

    reg         spi_start;
    reg  [7:0]  spi_tx;
    wire [7:0]  spi_rx;
    wire        spi_done;
    reg         spi_stream;
    wire        spi_rx_valid;
    reg  [15:0] spi_div;
    wire        spi_busy;

    spi_master u_spi (
        .clk     (clk),
        .rst_n   (rst_n),
        .start   (spi_start),
        .stream  (spi_stream),
        .rx_valid(spi_rx_valid),
        .tx_data (spi_tx),
        .rx_data (spi_rx),
        .done    (spi_done),
        .busy    (spi_busy),
        .div     (spi_div),
        .sclk    (spi_sclk),
        .mosi    (spi_mosi),
        .miso    (spi_miso)
    );

    localparam [4:0] S_IDLE        = 5'd0,
                     S_PWRUP       = 5'd1,
                     S_SEND        = 5'd2,
                     S_RESP        = 5'd3,
                     S_READY       = 5'd4,
                     S_RD_TOKEN    = 5'd5,
                     S_RD_DATA     = 5'd6,
                     S_RD_CRC      = 5'd7,
                     S_RD_FIN      = 5'd8,
                     S_FAIL        = 5'd9,
                     S_CMD0_DONE   = 5'd10,
                     S_CMD8_DONE   = 5'd11,
                     S_ACMD55_DONE = 5'd12,
                     S_ACMD41_DONE = 5'd13,
                     S_CMD58_DONE  = 5'd14,
                     S_CMD16_DONE  = 5'd15,
                     S_CS_WAIT     = 5'd16,
                     S_GAP         = 5'd17,
                     S_RD_MTOK     = 5'd18,
                     S_ABORT_DONE  = 5'd19,
                     S_RD_QUIET    = 5'd20,
                     S_RD_STOP     = 5'd21;

    reg [4:0] state;
    reg       multi;
    reg [15:0] resp_ok_cnt;

    reg [7:0]  cmd_buf [0:5];
    reg [5:0]  cmd_len;
    reg [3:0]  tx_i;

    reg [3:0]  resp_len;
    reg [3:0]  resp_cnt;
    reg        resp_r1_got;
    reg        send_first;
    reg        keep_cs;

    reg [4:0]  next_state;
    reg [23:0] tout;
    reg [9:0]  data_cnt;
    reg [15:0] sec_left;
    reg [4:0]  pwr_cnt;
    reg [23:0] pwr_delay;
    reg [7:0]  rx_log0, rx_log1, rx_log2, rx_log3;
    reg [7:0]  r1_log0, r1_log1, r1_log2, r1_log3;
    reg [7:0]  cmd_log0, cmd_log1, cmd_log2, cmd_log3;
    reg [23:0] acmd_gap;
    reg [23:0] cmd0_wait;
    reg [23:0] quiet_cnt;
    localparam [23:0] PWR_DELAY_CYC = PWR_DLY[23:0];

    reg [1:0]  gap_cnt;
    reg [31:0] cur_lba;
    reg        rd_err_flag;

    reg        ccs_bit;
    reg [7:0]  last_r1;
    reg        abort_to_init;
    assign dbg_state  = state;
    assign dbg_r1     = last_r1;
    assign dbg_ok_cnt = resp_ok_cnt;

    reg [15:0] acmd_try;

    integer i;

    reg [4:0] st_d;
    reg [4:0] dbg_fail_st;

    reg rd_start_d;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) rd_start_d <= 1'b0;
        else        rd_start_d <= rd_start;
    end
    wire rd_req = rd_start & ~rd_start_d;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) st_d <= S_IDLE;
        else        st_d <= state;
    end

    reg rd_pending;
    wire rd_take = rd_req | rd_pending;

    wire [31:0] lba_0   = rd_take ? rd_sector : cur_lba;
    wire [31:0] addr_0  = is_sdhc ? lba_0 : {lba_0[22:0], 9'd0};
    wire [31:0] lba_n   = cur_lba + 32'd1;
    wire [31:0] addr_n  = is_sdhc ? lba_n : {lba_n[22:0], 9'd0};

    task t_start_cmd;
    input [4:0] ns;
    input [3:0] nresp;
    input       kcs;
        begin
            tx_i        <= 4'd0;
            resp_len    <= nresp;
            resp_cnt    <= 4'd0;
            resp_r1_got <= 1'b0;
            next_state  <= ns;
            tout        <= 24'd0;
            keep_cs     <= kcs;
            spi_cs_n    <= 1'b1;
            spi_start   <= 1'b0;
            state       <= S_GAP;
            send_first  <= 1'b1;
        end
    endtask

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= S_IDLE;
            tx_i        <= 4'd0;
            cmd_len     <= 6'd6;
            resp_len    <= 4'd1;
            resp_cnt    <= 4'd0;
            resp_r1_got <= 1'b0;
            send_first  <= 1'b0;
            keep_cs     <= 1'b0;
            next_state  <= S_IDLE;
            tout        <= 24'd0;
            data_cnt    <= 10'd0;
            pwr_cnt     <= 5'd0;
            pwr_delay   <= 24'd0;
        cmd0_wait   <= 24'd0;
        acmd_gap    <= 24'd0;
            gap_cnt     <= 2'd0;
            sec_left    <= 16'd1;
            cur_lba     <= 32'd0;
            rd_pending  <= 1'b0;
            rd_err_flag <= 1'b0;
            ccs_bit     <= 1'b0;
            last_r1     <= 8'hFF;
            r1_log0 <= 8'h0; r1_log1 <= 8'h0; r1_log2 <= 8'h0; r1_log3 <= 8'h0;
            cmd_log0 <= 8'h0; cmd_log1 <= 8'h0; cmd_log2 <= 8'h0; cmd_log3 <= 8'h0;
            resp_ok_cnt <= 16'd0;
            acmd_try    <= 16'd0;
            spi_start   <= 1'b0;
            spi_tx      <= 8'hFF;
            spi_div     <= DIV_INIT;
            spi_stream  <= 1'b0;
            spi_cs_n    <= 1'b1;
            init_done   <= 1'b0;
            init_fail   <= 1'b0;
            is_sdhc     <= 1'b0;
            busy        <= 1'b0;
            rd_done     <= 1'b0;
            rd_fail     <= 1'b0;
            rd_data     <= 8'h00;
            rd_data_valid <= 1'b0;
            for (i = 0; i < 6; i = i + 1) cmd_buf[i] <= 8'hFF;
        end else begin
            rd_done       <= 1'b0;
            rd_fail       <= 1'b0;
            rd_data_valid <= 1'b0;

            spi_start     <= 1'b0;

            if (rd_req)
                rd_pending <= 1'b1;

            case (state)

                S_IDLE: begin
                    spi_cs_n   <= 1'b1;
                    spi_div    <= DIV_INIT;
                    busy       <= 1'b0;
                    spi_stream <= 1'b0;

                    if (!spi_busy && !spi_start) begin
                        spi_tx    <= 8'hFF;
                        spi_start <= 1'b1;
                    end
                    if (init_start) begin
                        busy       <= 1'b1;
                        init_done  <= 1'b0;
                        init_fail  <= 1'b0;
                        pwr_cnt    <= 5'd0;
                        pwr_delay  <= 24'd0;
                        cmd0_wait  <= 24'd0;
                        acmd_gap   <= 24'd0;
                        acmd_try   <= 16'd0;
                        spi_tx     <= 8'hFF;
                        spi_start  <= 1'b1;
                        state      <= S_PWRUP;
                    end
                end

                S_PWRUP: begin
                    spi_cs_n <= 1'b1;
                    if (pwr_delay < PWR_DELAY_CYC) begin
                        pwr_delay <= pwr_delay + 24'd1;
                    end else if (spi_done) begin
                        if (pwr_cnt == 5'd15) begin
                            if (PWR_CMD12 == 0) begin

                                cmd_buf[0] <= 8'h40;
                                cmd_buf[1] <= 8'h00;
                                cmd_buf[2] <= 8'h00;
                                cmd_buf[3] <= 8'h00;
                                cmd_buf[4] <= 8'h00;
                                cmd_buf[5] <= 8'h95;
                                cmd_len    <= 6'd6;
                                abort_to_init <= 1'b0;
                                t_start_cmd(S_CMD0_DONE, 4'd1, 1'b0);
                            end else begin

                            cmd_buf[0] <= 8'h4C;
                            cmd_buf[1] <= 8'h00;
                            cmd_buf[2] <= 8'h00;
                            cmd_buf[3] <= 8'h00;
                            cmd_buf[4] <= 8'h00;
                            cmd_buf[5] <= 8'hFF;
                            cmd_len    <= 6'd6;
                            abort_to_init <= 1'b1;
                            t_start_cmd(S_ABORT_DONE, 4'd2, 1'b0);
                            end
                        end else begin
                            pwr_cnt   <= pwr_cnt + 5'd1;
                            spi_tx    <= 8'hFF;
                            spi_start <= 1'b1;
                        end
                    end else if (!spi_busy && !spi_start) begin
                        spi_tx    <= 8'hFF;
                        spi_start <= 1'b1;
                    end
                end

                S_GAP: begin
                    spi_cs_n <= 1'b1;
                    if (gap_cnt == 2'd2) begin
                        gap_cnt <= 2'd0;
                        state   <= S_CS_WAIT;
                    end else if (spi_done) begin
                        gap_cnt   <= gap_cnt + 2'd1;
                        spi_tx    <= 8'hFF;
                        spi_start <= 1'b1;
                    end else if (!spi_busy && !spi_start) begin
                        spi_tx    <= 8'hFF;
                        spi_start <= 1'b1;
                    end
                end

                S_CS_WAIT: begin
                    if (!spi_busy && !spi_start) begin
                        spi_cs_n <= 1'b0;
                        state    <= S_SEND;
                    end
                end

                S_SEND: begin
                    if (send_first) begin
                        send_first <= 1'b0;
                        tx_i       <= 4'd0;
                        spi_tx     <= 8'hFF;
                        spi_start  <= 1'b1;
                    end else if (spi_done) begin
                        if (tx_i >= cmd_len[3:0]) begin
                            resp_cnt    <= 4'd0;
                            resp_r1_got <= 1'b0;
                            tout        <= 24'd0;
                            spi_tx      <= 8'hFF;
                            spi_start   <= 1'b1;
                            state       <= S_RESP;
                        end else begin
                            tx_i      <= tx_i + 4'd1;
                            spi_tx    <= cmd_buf[tx_i];
                            spi_start <= 1'b1;
                        end
                    end
                end

                S_RESP: begin
                    if (spi_done) begin
                        if (!resp_r1_got) begin
                            if (spi_rx[7] == 1'b0) begin
                                last_r1     <= spi_rx;
                                r1_log0 <= r1_log1; r1_log1 <= r1_log2; r1_log2 <= r1_log3; r1_log3 <= spi_rx;
                                cmd_log0 <= cmd_log1; cmd_log1 <= cmd_log2; cmd_log2 <= cmd_log3; cmd_log3 <= cmd_buf[0];
                                resp_r1_got <= 1'b1;
                                resp_cnt    <= 4'd1;
                                if (spi_rx == 8'h00)
                                    resp_ok_cnt <= resp_ok_cnt + 16'd1;
                                spi_tx    <= 8'hFF;
                                spi_start <= 1'b1;
                                if (resp_len == 4'd1) begin
                                    if (!keep_cs) begin
                                        spi_cs_n <= 1'b1;
                                        state    <= next_state;
                                    end else if (next_state == S_RD_TOKEN) begin

                                        spi_start <= 1'b0;
                                        quiet_cnt <= 24'd0;
                                        state     <= S_RD_QUIET;
                                    end else begin

                                        spi_start <= 1'b0;
                                        spi_cs_n  <= 1'b1;
                                        state     <= next_state;
                                    end
                                end

                            end else if (tout >= TOUT_MAX) begin
                                spi_cs_n <= 1'b1;

                                if (next_state == S_ABORT_DONE)
                                    state <= S_ABORT_DONE;
                                else if (next_state == S_RD_STOP)
                                    state <= S_RD_STOP;
                                else
                                    state <= S_FAIL;
                            end else begin
                                tout      <= tout + 24'd1;
                                spi_tx    <= 8'hFF;
                                spi_start <= 1'b1;
                            end
                        end else begin
                            if (resp_cnt == resp_len - 4'd1) begin
                                if (!keep_cs) spi_cs_n <= 1'b1;
                                state <= next_state;
                            end else begin
                                if (resp_cnt == 4'd1) ccs_bit <= spi_rx[6];
                                resp_cnt  <= resp_cnt + 4'd1;
                                spi_tx    <= 8'hFF;
                                spi_start <= 1'b1;
                            end
                        end
                    end
                end

                S_CMD0_DONE: begin
                    if (last_r1 != 8'h01) begin
                        state <= S_FAIL;
                    end else if (cmd0_wait < CMD0_DLY) begin

                        cmd0_wait <= cmd0_wait + 24'd1;
                    end else begin
                        cmd_buf[0] <= 8'h48;
                        cmd_buf[1] <= 8'h00;
                        cmd_buf[2] <= 8'h00;
                        cmd_buf[3] <= 8'h01;
                        cmd_buf[4] <= 8'hAA;
                        cmd_buf[5] <= 8'h87;
                        cmd_len    <= 6'd6;
                        t_start_cmd(S_CMD8_DONE, 4'd5, 1'b0);
                    end
                end

                S_CMD8_DONE: begin
                    cmd_buf[0] <= 8'h77;
                    cmd_buf[1] <= 8'h00;
                    cmd_buf[2] <= 8'h00;
                    cmd_buf[3] <= 8'h00;
                    cmd_buf[4] <= 8'h00;
                    cmd_buf[5] <= 8'hFF;
                    cmd_len    <= 6'd6;
                    t_start_cmd(S_ACMD55_DONE, 4'd1, 1'b0);
                end

                S_ACMD55_DONE: begin
                    cmd_buf[0] <= 8'h69;
                    cmd_buf[1] <= 8'h40;
                    cmd_buf[2] <= 8'h00;
                    cmd_buf[3] <= 8'h00;
                    cmd_buf[4] <= 8'h00;
                    cmd_buf[5] <= 8'hFF;
                    cmd_len    <= 6'd6;
                    t_start_cmd(S_ACMD41_DONE, 4'd1, 1'b0);
                end

                S_ACMD41_DONE: begin
                    if (last_r1 == 8'h00) begin
                        cmd_buf[0] <= 8'h7A;
                        cmd_buf[1] <= 8'h00;
                        cmd_buf[2] <= 8'h00;
                        cmd_buf[3] <= 8'h00;
                        cmd_buf[4] <= 8'h00;
                        cmd_buf[5] <= 8'hFF;
                        cmd_len    <= 6'd6;
                        t_start_cmd(S_CMD58_DONE, 4'd5, 1'b0);
                    end else if (acmd_try >= ACMD_MAX) begin
                        state <= S_FAIL;
                    end else if (acmd_gap < ACMD_GAP) begin

                        acmd_gap <= acmd_gap + 24'd1;
                    end else begin
                        acmd_gap   <= 24'd0;
                        acmd_try   <= acmd_try + 16'd1;
                        cmd_buf[0] <= 8'h77;
                        cmd_buf[1] <= 8'h00;
                        cmd_buf[2] <= 8'h00;
                        cmd_buf[3] <= 8'h00;
                        cmd_buf[4] <= 8'h00;
                        cmd_buf[5] <= 8'hFF;
                        cmd_len    <= 6'd6;
                        t_start_cmd(S_ACMD55_DONE, 4'd1, 1'b0);
                    end
                end

                S_CMD58_DONE: begin
                    is_sdhc <= ccs_bit;
                    if (ccs_bit) begin
                        init_done <= 1'b1;
                        busy      <= 1'b0;
                        spi_div   <= DIV_FAST;
                        state     <= S_READY;
                    end else begin
                        cmd_buf[0] <= 8'h50;
                        cmd_buf[1] <= 8'h00;
                        cmd_buf[2] <= 8'h00;
                        cmd_buf[3] <= 8'h02;
                        cmd_buf[4] <= 8'h00;
                        cmd_buf[5] <= 8'hFF;
                        cmd_len    <= 6'd6;
                        t_start_cmd(S_CMD16_DONE, 4'd1, 1'b0);
                    end
                end

                S_CMD16_DONE: begin
                    init_done <= 1'b1;
                    busy      <= 1'b0;
                    spi_div   <= DIV_FAST;
                    state     <= S_READY;
                end

                S_READY: begin
                    busy     <= 1'b0;
                    spi_cs_n <= 1'b1;
                    if (rd_take) begin
                        rd_pending <= 1'b0;
                        busy       <= 1'b1;
                        sec_left   <= (rd_count == 16'd0) ? 16'd1 : rd_count;
                        cur_lba    <= rd_sector;
                        rd_err_flag<= 1'b0;
                        rd_done    <= 1'b0;
                        rd_fail    <= 1'b0;

                        multi      <= (rd_count > 16'd1) && (FORCE_CMD17 == 0);
                        cmd_buf[0] <= ((rd_count > 16'd1) && (FORCE_CMD17 == 0)) ? 8'h52 : 8'h51;
                        cmd_buf[1] <= addr_0[31:24];
                        cmd_buf[2] <= addr_0[23:16];
                        cmd_buf[3] <= addr_0[15:8];
                        cmd_buf[4] <= addr_0[7:0];
                        cmd_buf[5] <= 8'hFF;
                        cmd_len    <= 6'd6;
                        t_start_cmd(S_RD_TOKEN, 4'd1, 1'b1);
                    end
                end

                S_RD_QUIET: begin
                    if (quiet_cnt >= RQUIET) begin
                        tout      <= 24'd0;
                        spi_tx    <= 8'hFF;
                        spi_start <= 1'b1;
                        state     <= S_RD_TOKEN;
                    end else begin
                        quiet_cnt <= quiet_cnt + 24'd1;
                    end
                end

                S_RD_TOKEN: begin
                    if (spi_done) begin
                        if (spi_rx == 8'hFE) begin
                            data_cnt   <= 10'd0;
                            spi_stream <= 1'b1;
                            spi_tx     <= 8'hFF;
                            spi_start  <= 1'b1;
                            state      <= S_RD_DATA;
                        end else if (tout >= TOK_MAX) begin
                            spi_cs_n    <= 1'b1;
                            spi_stream  <= 1'b0;
                            rd_err_flag <= 1'b1;
                            state       <= S_RD_FIN;
                        end else begin
                            tout      <= tout + 24'd1;
                            spi_tx    <= 8'hFF;
                            spi_start <= 1'b1;
                        end
                    end
                end

                S_RD_DATA: begin
                    spi_tx <= 8'hFF;
                    if (spi_rx_valid) begin
                        if (data_cnt <= 10'd511) begin
                            rd_data       <= spi_rx;
                            rd_data_valid <= 1'b1;
                        end
                        if (data_cnt == 10'd513) begin
                            data_cnt <= 10'd0;
                            if (multi && (sec_left > 16'd1)) begin

                                tout  <= 24'd0;
                                state <= S_RD_MTOK;
                            end else begin
                                spi_stream <= 1'b0;
                                state      <= S_RD_CRC;
                            end
                        end else begin
                            data_cnt <= data_cnt + 10'd1;
                        end
                    end
                end

                S_RD_MTOK: begin
                    spi_tx <= 8'hFF;
                    if (spi_rx_valid) begin
                        if (spi_rx == 8'hFE) begin
                            sec_left <= sec_left - 16'd1;
                            cur_lba  <= lba_n;
                            data_cnt <= 10'd0;
                            state    <= S_RD_DATA;
                        end
                    end else if (tout >= TOK_MAX) begin
                        spi_cs_n    <= 1'b1;
                        spi_stream  <= 1'b0;
                        rd_err_flag <= 1'b1;
                        state       <= S_RD_FIN;
                    end else begin
                        tout <= tout + 24'd1;
                    end
                end

                S_RD_CRC: begin
                    if (multi) begin

                        spi_cs_n <= 1'b1;
                        state    <= S_RD_FIN;
                    end else if (sec_left <= 16'd1) begin
                        spi_cs_n <= 1'b1;
                        state    <= S_RD_FIN;
                    end else begin

                        sec_left   <= sec_left - 16'd1;
                        cur_lba    <= lba_n;
                        cmd_buf[0] <= 8'h51;
                        cmd_buf[1] <= addr_n[31:24];
                        cmd_buf[2] <= addr_n[23:16];
                        cmd_buf[3] <= addr_n[15:8];
                        cmd_buf[4] <= addr_n[7:0];
                        cmd_buf[5] <= 8'hFF;
                        cmd_len    <= 6'd6;
                        t_start_cmd(S_RD_TOKEN, 4'd1, 1'b1);
                    end
                end

                S_RD_FIN: begin

                    spi_cs_n   <= multi ? 1'b0 : 1'b1;
                    spi_stream <= 1'b0;
                    busy       <= 1'b0;
                    rd_done    <= 1'b1;
                    rd_fail    <= rd_err_flag;
                    if (rd_err_flag) begin

                        cmd_buf[0]    <= 8'h4C;
                        cmd_buf[1]    <= 8'h00;
                        cmd_buf[2]    <= 8'h00;
                        cmd_buf[3]    <= 8'h00;
                        cmd_buf[4]    <= 8'h00;
                        cmd_buf[5]    <= 8'hFF;
                        cmd_len       <= 6'd6;

                        abort_to_init <= (ABORT_REINIT != 0);
                        if (ABORT_REINIT != 0)
                            t_start_cmd(S_ABORT_DONE, 4'd2, 1'b0);
                        else
                            state <= S_FAIL;
                    end else if (multi) begin

                        cmd_buf[0]    <= 8'h4C;
                        cmd_buf[1]    <= 8'h00;
                        cmd_buf[2]    <= 8'h00;
                        cmd_buf[3]    <= 8'h00;
                        cmd_buf[4]    <= 8'h00;
                        cmd_buf[5]    <= 8'hFF;
                        cmd_len       <= 6'd6;
                        t_start_cmd(S_RD_STOP, 4'd1, 1'b1);
                    end else begin
                        state <= S_READY;
                    end
                end

                S_RD_STOP: begin
                    spi_cs_n    <= 1'b1;
                    spi_stream  <= 1'b0;
                    busy        <= 1'b0;
                    state       <= S_READY;
                end

                S_FAIL: begin
                    spi_cs_n    <= 1'b1;
                    spi_stream  <= 1'b0;
                    busy        <= 1'b0;
                    init_fail   <= 1'b1;
                    dbg_fail_st <= st_d;
                    init_done  <= 1'b0;
                    state      <= S_IDLE;
                end

                S_ABORT_DONE: begin
                    if (abort_to_init) begin
                        cmd_buf[0] <= 8'h40;
                        cmd_buf[1] <= 8'h00;
                        cmd_buf[2] <= 8'h00;
                        cmd_buf[3] <= 8'h00;
                        cmd_buf[4] <= 8'h00;
                        cmd_buf[5] <= 8'h95;
                        cmd_len    <= 6'd6;
                        t_start_cmd(S_CMD0_DONE, 4'd1, 1'b0);
                    end else begin
                        state <= S_READY;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

    assign dbg_fail_st_out = dbg_fail_st;
    assign dbg_rxlog = {rx_log3, rx_log2, rx_log1, rx_log0};
    assign dbg_try   = acmd_try;
    assign dbg_r1log  = {r1_log0, r1_log1, r1_log2, r1_log3};
    assign dbg_cmdlog = {cmd_log0, cmd_log1, cmd_log2, cmd_log3};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_log0 <= 8'h00; rx_log1 <= 8'h00; rx_log2 <= 8'h00; rx_log3 <= 8'h00;
        end else if (spi_rx_valid) begin
            rx_log0 <= spi_rx; rx_log1 <= rx_log0; rx_log2 <= rx_log1; rx_log3 <= rx_log2;
        end
    end

    reg        fz_v;
    reg [4:0]  fz_st;
    reg [7:0]  fz_r1;
    reg [9:0]  fz_cnt;
    reg [15:0] fz_sec;
    reg [31:0] fz_rx;
    reg [31:0] fz_r1log;
    reg [31:0] fz_cmdlog;
    reg        rd_err_d;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd_err_d <= 1'b0; fz_v <= 1'b0; fz_st <= 5'd0; fz_r1 <= 8'h00;
            fz_cnt <= 10'd0; fz_sec <= 16'd0; fz_rx <= 32'h0;
            fz_r1log <= 32'h0; fz_cmdlog <= 32'h0;
        end else begin
            rd_err_d <= rd_err_flag;
            if ((rd_err_flag && !rd_err_d) || ((state == S_FAIL) && !fz_v)) begin
                fz_v      <= 1'b1;
                fz_st     <= state;
                fz_r1     <= last_r1;
                fz_cnt    <= data_cnt;
                fz_sec    <= sec_left;
                fz_rx     <= {rx_log3, rx_log2, rx_log1, rx_log0};
                fz_r1log  <= {r1_log0, r1_log1, r1_log2, r1_log3};
                fz_cmdlog <= {cmd_log0, cmd_log1, cmd_log2, cmd_log3};
            end
        end
    end

    assign dbg_fz_v      = fz_v;
    assign dbg_fz_st     = fz_st;
    assign dbg_fz_r1     = fz_r1;
    assign dbg_fz_cnt    = fz_cnt;
    assign dbg_fz_sec    = fz_sec;
    assign dbg_fz_rx     = fz_rx;
    assign dbg_fz_r1log  = fz_r1log;
    assign dbg_fz_cmdlog = fz_cmdlog;

endmodule
