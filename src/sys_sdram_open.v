`timescale 1ns / 1ps

module sys_sdram_open (
    input wire clk,
    input wire rst_n,
    input wire i_valid,
    output reg o_ready,
    input wire [31:0] i_addr,
    input wire [31:0] i_wdata,
    input wire [3:0] i_wstrb,
    output wire init_done,
    output reg [31:0] o_rdata,

    output wire [10:0] o_addr,
    output wire [1:0]  o_ba,
    output wire        o_cs_n,
    output wire        o_ras_n,
    output wire        o_cas_n,
    output wire        o_we_n,
    output wire        o_cke,
    output wire [3:0]  o_dm,
    inout  wire [31:0] io_dq
);

parameter CLK_CYCLE_NS = 41;
parameter POWERON_DELAY_NS = 200000;
parameter REFRESH_INTERVAL_NS = 15000;
parameter T_RC = 3+1;
parameter T_RP = 1+1;
parameter T_WR = 2+1;
parameter T_MRD = 2+1;
parameter T_RFC = 3+1;
parameter T_RCD = 1+1;
parameter T_RRD = 1+1;
parameter CL = 3+1;

reg sdram_ras_n;
reg sdram_cas_n;
reg sdram_we_n;
reg [10:0] sdram_addr;
reg [1:0] sdram_ba;

reg [31:0] sdram_dq_r;
reg sdram_dq_ie;

assign io_dq = (sdram_dq_ie && rst_n) ? sdram_dq_r : 32'bz;

reg sdram_cs_n;
reg [3:0] sdram_dm;
reg sdram_cke;

assign o_addr  = sdram_addr;
assign o_ba    = sdram_ba;
assign o_cs_n  = sdram_cs_n;
assign o_ras_n = sdram_ras_n;
assign o_cas_n = sdram_cas_n;
assign o_we_n  = sdram_we_n;
assign o_cke   = sdram_cke;
assign o_dm    = sdram_dm;

reg [31:0] counter;
reg [31:0] counter_refresh;

reg [4:0] stage;
reg [31:0] request_addr, request_wdata;
reg [3:0] request_wstrb;
assign init_done = (stage >= 4);

always @ (negedge clk) begin
    if (!rst_n) begin
        counter <= 0;
        counter_refresh <= 0;
        stage <= 0;
        o_ready <= 0;
        o_rdata <= 0;
        request_addr <= 0;
        request_wdata <= 0;
        request_wstrb <= 0;
        sdram_dq_ie <= 0;
        sdram_dq_r <= 0;
        sdram_ras_n <= 1;
        sdram_cas_n <= 1;
        sdram_we_n <= 1;
        sdram_cs_n <= 1;
        sdram_cke <= 0;
        sdram_addr <= 0;
        sdram_ba <= 0;
        sdram_dm <= 4'b1111;
    end
    if (rst_n) begin
        o_ready <= 0;
        sdram_dq_ie <= 0;
        counter_refresh <= counter_refresh + 1;
        if (stage == 'h0) begin

            sdram_cke <= 1;
            sdram_cs_n <= 0;
            sdram_ras_n <= 1;
            sdram_cas_n <= 1;
            sdram_we_n <= 1;

            sdram_dm <= 4'b1;

            if (counter < POWERON_DELAY_NS/CLK_CYCLE_NS) begin
                counter <= counter + 1;
            end else begin
                counter <= 0;

                sdram_cke <= 1;
                sdram_cs_n <= 0;
                sdram_ras_n <= 1;
                sdram_cas_n <= 1;
                sdram_we_n <= 1;

                stage <= 1;
            end
        end
        if (stage == 'h1) begin
            if (counter == 0) begin

                sdram_cke <= 1;
                sdram_addr[10] <= 1;
                sdram_cs_n <= 0;
                sdram_ras_n <= 0;
                sdram_cas_n <= 1;
                sdram_we_n <= 0;
            end else begin

                sdram_cke <= 1;
                sdram_cs_n <= 0;
                sdram_ras_n <= 1;
                sdram_cas_n <= 1;
                sdram_we_n <= 1;
            end
            if (counter < T_RP) begin
                counter <= counter + 1;
            end else begin
                counter <= 0;

                sdram_cke <= 1;
                sdram_cs_n <= 0;
                sdram_ras_n <= 1;
                sdram_cas_n <= 1;
                sdram_we_n <= 1;

                stage <= 2;
            end
        end
        if (stage == 'h2) begin
            if (counter == 0) begin

                sdram_cke <= 1;
                sdram_cs_n <= 0;
                sdram_ras_n <= 0;
                sdram_cas_n <= 0;
                sdram_we_n <= 1;
            end else if (counter == T_RFC) begin

                sdram_cke <= 1;
                sdram_cs_n <= 0;
                sdram_ras_n <= 0;
                sdram_cas_n <= 0;
                sdram_we_n <= 1;
            end else begin

                sdram_cke <= 1;
                sdram_cs_n <= 0;
                sdram_ras_n <= 1;
                sdram_cas_n <= 1;
                sdram_we_n <= 1;
            end
            if (counter < T_RFC*2) begin
                counter <= counter + 1;
            end else begin
                counter <= 0;

                sdram_cke <= 1;
                sdram_cs_n <= 0;
                sdram_ras_n <= 1;
                sdram_cas_n <= 1;
                sdram_we_n <= 1;

                stage <= 3;
            end
        end
        if (stage == 'h3) begin
            if (counter == 0) begin

                sdram_cke <= 1;
                sdram_cs_n <= 0;
                sdram_ras_n <= 0;
                sdram_cas_n <= 0;
                sdram_we_n <= 0;

                sdram_ba <= 2'b00;
                sdram_addr[10] <= 1'b0;

                sdram_addr[9] <= 1;

                sdram_addr[8:7] <= 2'b00;

                sdram_addr[6:4] <= 3'b011;

                sdram_addr[3] <= 1'b0;

                sdram_addr[2:0] <= 3'b000;
            end else begin

                sdram_cke <= 1;
                sdram_cs_n <= 0;
                sdram_ras_n <= 1;
                sdram_cas_n <= 1;
                sdram_we_n <= 1;
            end
            if (counter < T_MRD) begin
                counter <= counter + 1;
            end else begin
                counter <= 0;
                counter_refresh <= 0;

                sdram_cke <= 1;
                sdram_cs_n <= 0;
                sdram_ras_n <= 1;
                sdram_cas_n <= 1;
                sdram_we_n <= 1;

                stage <= 4;
            end
        end
        if (stage == 'h4) begin
            if (counter_refresh > REFRESH_INTERVAL_NS/CLK_CYCLE_NS) begin

                counter <= 0;
                counter_refresh <= 0;

                sdram_cke <= 1;
                sdram_cs_n <= 0;
                sdram_ras_n <= 1;
                sdram_cas_n <= 1;
                sdram_we_n <= 1;

                stage <= 5;
            end else if (i_valid) begin
                request_addr <= i_addr;
                request_wdata <= i_wdata;
                request_wstrb <= i_wstrb;
                if (i_wstrb == 'h0) begin

                    counter <= 0;

                    sdram_cke <= 1;
                    sdram_cs_n <= 0;
                    sdram_ras_n <= 1;
                    sdram_cas_n <= 1;
                    sdram_we_n <= 1;

                    stage <= 6;
                end else begin

                    counter <= 0;

                    sdram_cke <= 1;
                    sdram_cs_n <= 0;
                    sdram_ras_n <= 1;
                    sdram_cas_n <= 1;
                    sdram_we_n <= 1;

                    stage <= 7;
                end
            end else begin

                sdram_cke <= 1;
                sdram_cs_n <= 0;
                sdram_ras_n <= 1;
                sdram_cas_n <= 1;
                sdram_we_n <= 1;
            end
        end
        if (stage == 'h5) begin
            if (counter == 0) begin

                sdram_cke <= 1;
                sdram_addr[10] <= 1;
                sdram_cs_n <= 0;
                sdram_ras_n <= 0;
                sdram_cas_n <= 1;
                sdram_we_n <= 0;

                sdram_dm <= 4'b0;
            end else if (counter == T_RP) begin

                sdram_cke <= 1;
                sdram_cs_n <= 0;
                sdram_ras_n <= 0;
                sdram_cas_n <= 0;
                sdram_we_n <= 1;
            end else begin

                sdram_cke <= 1;
                sdram_cs_n <= 0;
                sdram_ras_n <= 1;
                sdram_cas_n <= 1;
                sdram_we_n <= 1;
            end
            if (counter < T_RP+T_RFC) begin
                counter <= counter + 1;
            end else begin
                counter <= 0;

                sdram_cke <= 1;
                sdram_cs_n <= 0;
                sdram_ras_n <= 1;
                sdram_cas_n <= 1;
                sdram_we_n <= 1;

                stage <= 4;
            end
        end
        if (stage == 'h6) begin
            if (counter == 0) begin

                sdram_cke <= 1;
                sdram_ba <= request_addr[3:2];
                sdram_addr <= request_addr[22:12];
                sdram_cs_n <= 0;
                sdram_ras_n <= 0;
                sdram_cas_n <= 1;
                sdram_we_n <= 1;

                sdram_dm <= 4'b0;
            end else if (counter == T_RCD) begin

                sdram_cke <= 1;
                sdram_dm <= 4'b0;
                sdram_ba <= request_addr[3:2];
                sdram_addr[10] <= 1;
                sdram_addr[7:0] <= request_addr[11:4];
                sdram_cs_n <= 0;
                sdram_ras_n <= 1;
                sdram_cas_n <= 0;
                sdram_we_n <= 1;

                sdram_dq_ie <= 0;
            end else if (counter == T_RCD+CL) begin

                o_rdata <= io_dq;
                o_ready <= 1;
            end else begin
                o_ready <= 0;

                sdram_cke <= 1;
                sdram_cs_n <= 0;
                sdram_ras_n <= 1;
                sdram_cas_n <= 1;
                sdram_we_n <= 1;
            end
            if (counter < T_RCD+CL+T_RP) begin
                counter <= counter + 1;
            end else begin
                counter <= 0;

                sdram_cke <= 1;
                sdram_cs_n <= 0;
                sdram_ras_n <= 1;
                sdram_cas_n <= 1;
                sdram_we_n <= 1;

                stage <= 4;
            end
        end
        if (stage == 'h7) begin
            if (counter == 0) begin

                sdram_cke <= 1;
                sdram_ba <= request_addr[3:2];
                sdram_addr <= request_addr[22:12];
                sdram_cs_n <= 0;
                sdram_ras_n <= 0;
                sdram_cas_n <= 1;
                sdram_we_n <= 1;

                sdram_dm <= ~request_wstrb;
            end else if (counter == T_RCD) begin

                sdram_cke <= 1;
                sdram_dm <= ~request_wstrb;
                sdram_ba <= request_addr[3:2];
                sdram_addr[10] <= 1;
                sdram_addr[7:0] <= request_addr[11:4];
                sdram_cs_n <= 0;
                sdram_ras_n <= 1;
                sdram_cas_n <= 0;
                sdram_we_n <= 0;

                sdram_dq_ie <= 1;
                sdram_dq_r <= request_wdata;
                o_ready <= 1;
            end else begin
                o_ready <= 0;

                sdram_cke <= 1;
                sdram_cs_n <= 0;
                sdram_ras_n <= 1;
                sdram_cas_n <= 1;
                sdram_we_n <= 1;
            end
            if (counter < T_RCD+T_WR+T_RP) begin
                counter <= counter + 1;
            end else begin
                counter <= 0;

                sdram_cke <= 1;
                sdram_cs_n <= 0;
                sdram_ras_n <= 1;
                sdram_cas_n <= 1;
                sdram_we_n <= 1;

                stage <= 4;
            end
        end
    end
end

endmodule
