`timescale 1ns / 1ps

module param_store #(

    parameter integer CHECK_ID    = 1,
    parameter [7:0]   EXPECT_MANU = 8'h68,
    parameter [7:0]   EXPECT_TYPE = 8'h40,
    parameter [7:0]   EXPECT_CAP  = 8'h15,

    parameter [23:0]  SLOT_A_ADDR = 24'h1FE000,
    parameter [23:0]  SLOT_B_ADDR = 24'h1FF000,

    parameter integer SPI_DIV    = 8,
    parameter integer BOOT_DELAY = 2400,
    parameter integer STABLE_CYC = 12_000_000,
    parameter integer POLL_TMO   = 12_000_000,

    parameter [3:0]   DEF_GAIN   = 4'd0,
    parameter [3:0]   DEF_OFFSET = 4'd8,
    parameter [31:0]  DEF_EXTRA  = 32'h00000101,
    parameter [7:0]   REC_VER    = 8'h02,

    parameter integer MANUAL_SAVE = 0
)(
    input  wire        clk,
    input  wire        rst_n,

    input  wire [3:0]  live_gain,
    input  wire [3:0]  live_offset,
    input wire [31:0] live_extra,
    input wire apply_ready,

    output reg         param_valid,
    output reg  [3:0]  param_gain,
    output reg  [3:0]  param_offset,
    output reg [31:0] param_extra,

    input  wire        save_req,

    output wire        busy,
    output reg         save_done,
    output reg         save_fail,
    output reg  [3:0]  status,
    output reg  [23:0] jedec_id,
    output reg         id_ok,

    output wire        flash_cs_n,
    output wire        flash_sclk,
    output wire        flash_mosi,
    input  wire        flash_miso
);

    localparam [15:0] DIV_CYC  = SPI_DIV;
    localparam [23:0] BOOT_CYC = BOOT_DELAY;
    localparam [24:0] STBL_CYC = STABLE_CYC;
    localparam [24:0] TMO_CYC  = POLL_TMO;

    reg         spi_start;
    reg  [7:0]  spi_tx;
    wire [7:0]  spi_rx;
    wire        spi_done;
    reg         cs_n;

    spi_master u_spi (
        .clk     (clk),
        .rst_n   (rst_n),
        .start   (spi_start),
        .tx_data (spi_tx),
        .rx_data (spi_rx),
        .done    (spi_done),
        .div     (DIV_CYC),
        .sclk    (flash_sclk),
        .mosi    (flash_mosi),
        .miso    (flash_miso)
    );

    assign flash_cs_n = cs_n;

    localparam [7:0] C_RDID = 8'h9F,
                     C_READ = 8'h03,
                     C_WREN = 8'h06,
                     C_RDSR = 8'h05,
                     C_PP   = 8'h02,
                     C_SE   = 8'h20;

    reg         op_req;
    reg  [7:0]  x_cmd;
    reg         x_has_addr;
    reg  [23:0] x_addr;
    reg  [4:0]  x_ndata;
    reg         x_read;
    reg         x_prog;
    reg         op_done;

    reg  [7:0]  capbuf [0:15];
    reg  [7:0]  wr_buf [0:15];

    wire [4:0]  hdr_len = x_has_addr ? 5'd4 : 5'd1;
    wire [5:0]  x_total = {1'b0, hdr_len} + {1'b0, x_ndata};

    reg  [2:0]  seq_st;
    reg  [5:0]  bidx;
    reg  [4:0]  didx;
    reg  [3:0]  gap;

    localparam [2:0] SEQ_IDLE   = 3'd0,
                     SEQ_CSLOW  = 3'd1,
                     SEQ_BYTE   = 3'd2,
                     SEQ_WAIT   = 3'd3,
                     SEQ_CSHIGH = 3'd4,
                     SEQ_DONE   = 3'd5;

    reg [7:0] tx_byte;
    always @(*) begin
        if (bidx == 6'd0)
            tx_byte = x_cmd;
        else if (x_has_addr && bidx < {1'b0, hdr_len}) begin
            case (bidx)
                6'd1:    tx_byte = x_addr[23:16];
                6'd2:    tx_byte = x_addr[15:8];
                default: tx_byte = x_addr[7:0];
            endcase
        end else if (x_prog)
            tx_byte = wr_buf[bidx - {1'b0, hdr_len}];
        else
            tx_byte = 8'hFF;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            seq_st    <= SEQ_IDLE;
            cs_n      <= 1'b1;
            spi_start <= 1'b0;
            spi_tx    <= 8'hFF;
            bidx      <= 6'd0;
            didx      <= 5'd0;
            gap       <= 4'd0;
            op_done   <= 1'b0;
        end else begin
            op_done   <= 1'b0;
            spi_start <= 1'b0;

            case (seq_st)
                SEQ_IDLE: begin
                    cs_n <= 1'b1;
                    if (op_req) begin
                        cs_n   <= 1'b0;
                        gap    <= 4'd2;
                        bidx   <= 6'd0;
                        didx   <= 5'd0;
                        seq_st <= SEQ_CSLOW;
                    end
                end

                SEQ_CSLOW: begin
                    if (gap == 4'd0) seq_st <= SEQ_BYTE;
                    else             gap    <= gap - 4'd1;
                end

                SEQ_BYTE: begin
                    spi_tx    <= tx_byte;
                    spi_start <= 1'b1;
                    seq_st    <= SEQ_WAIT;
                end

                SEQ_WAIT: begin
                    if (spi_done) begin
                        if (x_read && bidx >= {1'b0, hdr_len}) begin
                            capbuf[didx] <= spi_rx;
                            didx         <= didx + 5'd1;
                        end
                        if (bidx + 6'd1 == x_total) begin
                            gap    <= 4'd2;
                            seq_st <= SEQ_CSHIGH;
                        end else begin
                            bidx   <= bidx + 6'd1;
                            seq_st <= SEQ_BYTE;
                        end
                    end
                end

                SEQ_CSHIGH: begin
                    cs_n <= 1'b1;
                    if (gap == 4'd0) seq_st <= SEQ_DONE;
                    else             gap    <= gap - 4'd1;
                end

                SEQ_DONE: begin
                    op_done <= 1'b1;
                    seq_st  <= SEQ_IDLE;
                end

                default: seq_st <= SEQ_IDLE;
            endcase
        end
    end

    function [15:0] crc16_byte;
        input [15:0] c_in;
        input [7:0]  d;
        reg   [15:0] c;
        integer      i;
        begin
            c = c_in ^ {d, 8'h00};
            for (i = 0; i < 8; i = i + 1) begin
                if (c[15]) c = (c << 1) ^ 16'h1021;
                else       c = (c << 1);
            end
            crc16_byte = c;
        end
    endfunction

    reg [7:0]  recA [0:15];
    reg [7:0]  recB [0:15];
    reg [7:0]  new_rec [0:15];
    reg [15:0] crcA, crcB, crc_new;

    reg  [7:0] stored_seq;
    wire [7:0] stored_seq_next = stored_seq + 8'd1;
    integer    kc;
    integer    kn;
    integer    ks;

    always @(*) begin
        crcA = 16'hFFFF;
        for (kc = 0; kc < 14; kc = kc + 1)
            crcA = crc16_byte(crcA, recA[kc]);
        crcB = 16'hFFFF;
        for (kc = 0; kc < 14; kc = kc + 1)
            crcB = crc16_byte(crcB, recB[kc]);
    end

    always @(*) begin
        new_rec[0] = 8'h44;
        new_rec[1] = 8'h31;
        new_rec[2] = REC_VER;
        new_rec[3] = stored_seq_next;
        new_rec[4] = {4'h0, live_gain};
        new_rec[5] = {4'h0, live_offset};
        for (kn = 6; kn < 14; kn = kn + 1)
            new_rec[kn] = 8'hA5;
        new_rec[6]=live_extra[7:0]; new_rec[7]=live_extra[15:8];
        new_rec[8]=live_extra[23:16]; new_rec[9]=live_extra[31:24];
        crc_new = 16'hFFFF;
        for (kn = 0; kn < 14; kn = kn + 1)
            crc_new = crc16_byte(crc_new, new_rec[kn]);
        new_rec[14] = crc_new[7:0];
        new_rec[15] = crc_new[15:8];
    end

    function extra_ok;
      input [31:0] x;
      begin extra_ok=x[31:14]==0 && x[1:0]<=2 && x[3:2]<=2 && x[7:5]<=6; end
    endfunction
    wire [31:0] extraA={recA[9],recA[8],recA[7],recA[6]};
    wire [31:0] extraB={recB[9],recB[8],recB[7],recB[6]};

    wire okA = (recA[0] == 8'h44) && (recA[1] == 8'h31) &&
               (recA[2] == REC_VER) && ({recA[15], recA[14]} == crcA) && recA[4]<=7 && recA[5]<=15 && extra_ok(extraA);
    wire okB = (recB[0] == 8'h44) && (recB[1] == 8'h31) &&
               (recB[2] == REC_VER) && ({recB[15], recB[14]} == crcB) && recB[4]<=7 && recB[5]<=15 && extra_ok(extraB);

    wire [7:0] seq_diff = recB[3] - recA[3];
    wire       take_B   = okB && (!okA || (seq_diff[7] == 1'b0));

    wire cfg_ok = (SLOT_A_ADDR >= 24'h100000) && (SLOT_B_ADDR >= 24'h100000) &&
                  (SLOT_A_ADDR <  24'h20_0000) &&
                  (SLOT_B_ADDR <  24'h20_0000) &&
                  (SLOT_A_ADDR[11:0] == 12'd0) &&
                  (SLOT_B_ADDR[11:0] == 12'd0) &&
                  (SLOT_A_ADDR != SLOT_B_ADDR);

    localparam [4:0] S_BOOT    = 5'd0,
                     S_RDID    = 5'd1,
                     S_RDID_W  = 5'd2,
                     S_RDA     = 5'd3,
                     S_RDA_W   = 5'd4,
                     S_RDB     = 5'd5,
                     S_RDB_W   = 5'd6,
                     S_PARSE   = 5'd7,
                     S_RUN     = 5'd8,
                     S_WREN    = 5'd9,
                     S_WREN_W  = 5'd10,
                     S_ERASE   = 5'd11,
                     S_ERASE_W = 5'd12,
                     S_EPOLL   = 5'd13,
                     S_EPOLL_W = 5'd14,
                     S_WREN2   = 5'd15,
                     S_WREN2_W = 5'd16,
                     S_PROG    = 5'd17,
                     S_PROG_W  = 5'd18,
                     S_PPOLL   = 5'd19,
                     S_PPOLL_W = 5'd20,
                     S_VREAD   = 5'd21,
                     S_VREAD_W = 5'd22,
                     S_VCHK    = 5'd23,
                     S_SAVEOK  = 5'd24,
                     S_SAVEBAD = 5'd25;

    reg [4:0]  st;
    reg [23:0] boot_cnt;
    reg [24:0] stable_cnt;
    reg [24:0] poll_cnt;

    reg [3:0]  stored_gain, stored_offset;
    reg [31:0] stored_extra;
    reg [39:0] last_live;
    reg has_record;
    wire [39:0] live_all={live_gain,live_offset,live_extra};
    wire live_changed=live_all!=last_live;
    reg        wr_slot;
    reg [23:0] save_addr;
    reg        ver_bad;
    reg        armed;
    reg [24:0] grace_cnt;
    reg        id_bad;
    reg        save_pend;

    assign busy = (st != S_RUN);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st            <= S_BOOT;
            boot_cnt      <= 24'd0;
            stable_cnt    <= 25'd0;
            poll_cnt      <= 25'd0;
            op_req        <= 1'b0;
            x_cmd         <= 8'hFF;
            x_has_addr    <= 1'b0;
            x_addr        <= 24'd0;
            x_ndata       <= 5'd0;
            x_read        <= 1'b0;
            x_prog        <= 1'b0;
            param_valid   <= 1'b0;
            param_gain    <= DEF_GAIN;
            param_offset  <= DEF_OFFSET;
            param_extra <= DEF_EXTRA;
            save_done     <= 1'b0;
            save_fail     <= 1'b0;
            status        <= 4'd0;
            jedec_id      <= 24'd0;
            id_ok         <= 1'b0;
            stored_gain   <= DEF_GAIN;
            stored_offset <= DEF_OFFSET;
            stored_extra <= DEF_EXTRA;
            stored_seq    <= 8'd0;
            last_live <= {DEF_GAIN,DEF_OFFSET,DEF_EXTRA};
            has_record <= 0;
            wr_slot       <= 1'b0;
            save_addr     <= SLOT_A_ADDR;
            ver_bad       <= 1'b0;
            armed         <= 1'b0;
            grace_cnt     <= 25'd0;
            id_bad        <= 1'b0;
            save_pend     <= 1'b0;
        end else begin
            save_done <= 1'b0;
            save_fail <= 1'b0;
            op_req    <= 1'b0;
            last_live <= live_all;
            if((st==S_EPOLL || st==S_EPOLL_W || st==S_PPOLL || st==S_PPOLL_W) && poll_cnt<TMO_CYC)
                poll_cnt<=poll_cnt+1'b1;

            if (save_req === 1'b1) save_pend <= 1'b1;

            case (st)

                S_BOOT: begin
                    status <= 4'd0;
                    if (boot_cnt >= BOOT_CYC) begin
                        x_cmd      <= C_RDID;
                        x_has_addr <= 1'b0;
                        x_addr     <= 24'd0;
                        x_ndata    <= 5'd3;
                        x_read     <= 1'b1;
                        x_prog     <= 1'b0;
                        op_req     <= 1'b1;
                        st         <= S_RDID;
                    end else
                        boot_cnt <= boot_cnt + 24'd1;
                end

                S_RDID: if (op_done) st <= S_RDID_W;

                S_RDID_W: begin
                    jedec_id <= {capbuf[0], capbuf[1], capbuf[2]};
                    id_ok    <= (CHECK_ID == 0) ||
                                ((capbuf[0] == EXPECT_MANU) &&
                                 (capbuf[1] == EXPECT_TYPE) &&
                                 (capbuf[2] == EXPECT_CAP));
                    if ((CHECK_ID != 0) && !((capbuf[0] == EXPECT_MANU) &&
                                             (capbuf[1] == EXPECT_TYPE) &&
                                             (capbuf[2] == EXPECT_CAP))) begin
                        status <= 4'd1;
                        id_bad <= 1'b1;
                    end

                    x_cmd      <= C_READ;
                    x_has_addr <= 1'b1;
                    x_addr     <= SLOT_A_ADDR;
                    x_ndata    <= 5'd16;
                    x_read     <= 1'b1;
                    x_prog     <= 1'b0;
                    op_req     <= 1'b1;
                    st         <= S_RDA;
                end

                S_RDA: if (op_done) st <= S_RDA_W;

                S_RDA_W: begin
                    for (ks = 0; ks < 16; ks = ks + 1)
                        recA[ks] <= capbuf[ks];

                    x_cmd      <= C_READ;
                    x_has_addr <= 1'b1;
                    x_addr     <= SLOT_B_ADDR;
                    x_ndata    <= 5'd16;
                    x_read     <= 1'b1;
                    x_prog     <= 1'b0;
                    op_req     <= 1'b1;
                    st         <= S_RDB;
                end

                S_RDB: if (op_done) st <= S_RDB_W;

                S_RDB_W: begin
                    for (ks = 0; ks < 16; ks = ks + 1)
                        recB[ks] <= capbuf[ks];
                    st <= S_PARSE;
                end

                S_PARSE: begin
                    if (take_B) begin
                        param_gain    <= recB[4][3:0];
                        param_offset  <= recB[5][3:0];
                        param_extra <= extraB;
                        stored_gain   <= recB[4][3:0];
                        stored_offset <= recB[5][3:0];
                        stored_extra <= extraB;
                        stored_seq    <= recB[3];
                        wr_slot       <= 1'b0;
                        status        <= 4'd4;
                    end else if (okA) begin
                        param_gain    <= recA[4][3:0];
                        param_offset  <= recA[5][3:0];
                        param_extra <= extraA;
                        stored_gain   <= recA[4][3:0];
                        stored_offset <= recA[5][3:0];
                        stored_extra <= extraA;
                        stored_seq    <= recA[3];
                        wr_slot       <= 1'b1;
                        status        <= 4'd3;
                    end else begin
                        param_gain    <= DEF_GAIN;
                        param_offset  <= DEF_OFFSET;
            param_extra <= DEF_EXTRA;
                        stored_gain   <= DEF_GAIN;
                        stored_offset <= DEF_OFFSET;
            stored_extra <= DEF_EXTRA;
                        stored_seq    <= 8'd0;
                        wr_slot       <= 1'b0;
                        if (status != 4'd1) status <= 4'd2;
                    end
                    has_record <= okA || okB;
                    param_valid <= 1'b1;
                    stable_cnt  <= 25'd0;
                    armed       <= 1'b0;
                    grace_cnt   <= 25'd0;

                    if (!cfg_ok) status <= 4'd8;
                    st          <= S_RUN;
                end

                S_RUN: begin
                    if(live_gain==stored_gain && live_offset==stored_offset && live_extra==stored_extra)
                        armed<=1;

                    if (grace_cnt < STBL_CYC) begin
                        grace_cnt <= grace_cnt + 25'd1;
                    end else begin
                        armed <= 1'b1;
                    end

                    if (id_bad || !cfg_ok) begin
                        stable_cnt <= 25'd0;
                        if (save_pend || (save_req === 1'b1)) begin
                            save_pend <= 1'b0;
                            save_fail <= 1'b1;
                        end
                    end else if (!apply_ready) begin

                        stable_cnt<=0;
                    end else if ((live_gain == stored_gain) && (live_offset == stored_offset) && (live_extra == stored_extra) && has_record) begin
                        armed      <= 1'b1;
                        stable_cnt <= 25'd0;
                        if (save_pend || (save_req === 1'b1)) begin
                            save_pend <= 1'b0;
                            save_done <= 1'b1;
                            status    <= 4'd6;
                        end
                    end else if (!armed && (grace_cnt < STBL_CYC)) begin

                        stable_cnt <= 25'd0;
                    end else if (save_pend || (save_req === 1'b1)) begin

                        for (ks = 0; ks < 16; ks = ks + 1)
                            wr_buf[ks] <= new_rec[ks];
                        save_addr  <= wr_slot ? SLOT_B_ADDR : SLOT_A_ADDR;
                        status     <= 4'd5;
                        stable_cnt <= 25'd0;
                        st         <= S_WREN;
                        save_pend  <= 1'b0;
                    end else if ((MANUAL_SAVE == 0) && (stable_cnt >= STBL_CYC) && !live_changed) begin

                        for (ks = 0; ks < 16; ks = ks + 1)
                            wr_buf[ks] <= new_rec[ks];
                        save_addr  <= wr_slot ? SLOT_B_ADDR : SLOT_A_ADDR;
                        status     <= 4'd5;
                        stable_cnt <= 25'd0;
                        st         <= S_WREN;
                    end else
                        stable_cnt <= live_changed ? 25'd0 : stable_cnt + 25'd1;
                end

                S_WREN: begin
                    x_cmd      <= C_WREN;
                    x_has_addr <= 1'b0;
                    x_ndata    <= 5'd0;
                    x_read     <= 1'b0;
                    x_prog     <= 1'b0;
                    op_req     <= 1'b1;
                    st         <= S_WREN_W;
                end

                S_WREN_W: if (op_done) st <= S_ERASE;

                S_ERASE: begin
                    x_cmd      <= C_SE;
                    x_has_addr <= 1'b1;
                    x_addr     <= save_addr;
                    x_ndata    <= 5'd0;
                    x_read     <= 1'b0;
                    x_prog     <= 1'b0;
                    op_req     <= 1'b1;
                    st         <= S_ERASE_W;
                end

                S_ERASE_W: begin
                    if (op_done) begin
                        poll_cnt <= 25'd0;
                        st       <= S_EPOLL;
                    end
                end

                S_EPOLL: begin
                    x_cmd      <= C_RDSR;
                    x_has_addr <= 1'b0;
                    x_ndata    <= 5'd1;
                    x_read     <= 1'b1;
                    x_prog     <= 1'b0;
                    op_req     <= 1'b1;
                    st         <= S_EPOLL_W;
                end

                S_EPOLL_W: begin
                    if (op_done) begin
                        if (poll_cnt >= TMO_CYC)
                            st <= S_SAVEBAD;
                        else begin
                            if (capbuf[0][0] == 1'b0)
                                st <= S_WREN2;
                            else
                                st <= S_EPOLL;
                        end
                    end
                end

                S_WREN2: begin
                    x_cmd      <= C_WREN;
                    x_has_addr <= 1'b0;
                    x_ndata    <= 5'd0;
                    x_read     <= 1'b0;
                    x_prog     <= 1'b0;
                    op_req     <= 1'b1;
                    st         <= S_WREN2_W;
                end

                S_WREN2_W: if (op_done) st <= S_PROG;

                S_PROG: begin
                    x_cmd      <= C_PP;
                    x_has_addr <= 1'b1;
                    x_addr     <= save_addr;
                    x_ndata    <= 5'd16;
                    x_read     <= 1'b0;
                    x_prog     <= 1'b1;
                    op_req     <= 1'b1;
                    st         <= S_PROG_W;
                end

                S_PROG_W: begin
                    if (op_done) begin
                        poll_cnt <= 25'd0;
                        st       <= S_PPOLL;
                    end
                end

                S_PPOLL: begin
                    x_cmd      <= C_RDSR;
                    x_has_addr <= 1'b0;
                    x_ndata    <= 5'd1;
                    x_read     <= 1'b1;
                    x_prog     <= 1'b0;
                    op_req     <= 1'b1;
                    st         <= S_PPOLL_W;
                end

                S_PPOLL_W: begin
                    if (op_done) begin
                        if (poll_cnt >= TMO_CYC)
                            st <= S_SAVEBAD;
                        else begin
                            if (capbuf[0][0] == 1'b0)
                                st <= S_VREAD;
                            else
                                st <= S_PPOLL;
                        end
                    end
                end

                S_VREAD: begin
                    x_cmd      <= C_READ;
                    x_has_addr <= 1'b1;
                    x_addr     <= save_addr;
                    x_ndata    <= 5'd16;
                    x_read     <= 1'b1;
                    x_prog     <= 1'b0;
                    op_req     <= 1'b1;
                    st         <= S_VREAD_W;
                end

                S_VREAD_W: begin
                    if (op_done) begin
                        ver_bad <= 1'b0;
                        for (ks = 0; ks < 16; ks = ks + 1)
                            if (capbuf[ks] != wr_buf[ks])
                                ver_bad <= 1'b1;
                        st <= S_VCHK;
                    end
                end

                S_VCHK: begin
                    if (!ver_bad) st <= S_SAVEOK;
                    else          st <= S_SAVEBAD;
                end

                S_SAVEOK: begin
                    stored_gain   <= wr_buf[4][3:0];
                    stored_offset <= wr_buf[5][3:0];
                    stored_extra <= {wr_buf[9],wr_buf[8],wr_buf[7],wr_buf[6]};
                    has_record <= 1;
                    stored_seq    <= stored_seq_next;
                    wr_slot       <= ~wr_slot;
                    save_done     <= 1'b1;
                    status        <= 4'd6;
                    stable_cnt    <= 25'd0;
                    armed         <= 1'b1;
                    st            <= S_RUN;
                end

                S_SAVEBAD: begin

                    stored_gain   <= live_gain;
                    stored_offset <= live_offset;
                    stored_extra <= live_extra;
                    has_record <= 1;
                    save_fail     <= 1'b1;
                    status        <= 4'd7;
                    stable_cnt    <= 25'd0;
                    armed         <= 1'b1;
                    st            <= S_RUN;
                end

                default: st <= S_BOOT;
            endcase
        end
    end

endmodule
