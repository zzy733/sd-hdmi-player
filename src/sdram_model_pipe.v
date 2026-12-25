`timescale 1ns / 1ps

module EG_PHY_SDRAM_2M_32 #(
    parameter integer MEM_WORDS = 2097152,
    parameter integer CL        = 3,
    parameter integer T_RCD_NS  = 18,
    parameter integer T_RP_NS   = 18,
    parameter integer REFRESH_DEADLINE_NS = 64000000
) (
    input  wire        clk,
    input  wire        ras_n,
    input  wire        cas_n,
    input  wire        we_n,
    input  wire [10:0] addr,
    input  wire [1:0]  ba,
    inout  wire [31:0] dq,
    input  wire        cs_n,
    input  wire        dm0,
    input  wire        dm1,
    input  wire        dm2,
    input  wire        dm3,
    input  wire        cke
);

    reg [31:0] mem [0:MEM_WORDS-1];

    reg [10:0] row_reg  [0:3];
    reg        bank_active [0:3];
    time       active_time [0:3];
    time       prech_time  [0:3];

    reg        configured = 0;

    reg [31:0] rd_pipe [0:CL];
    reg        rd_val  [0:CL];
    integer    p;

    assign dq = rd_val[CL] ? rd_pipe[CL] : 32'bz;

    reg [3:0]  wr_mask;
    integer    wr_index;
    reg        do_write;
    reg [31:0] wr_data;

    time last_refresh = 0;
    integer reads = 0, writes = 0, refreshes = 0;

    integer b;

    always @(posedge clk) begin

        for (p = CL; p > 0; p = p - 1) begin
            rd_pipe[p] <= rd_pipe[p-1];
            rd_val[p]  <= rd_val[p-1];
        end
        rd_pipe[0] <= 32'd0;
        rd_val[0]  <= 1'b0;

        if (!cke) begin
            configured <= 0;
            for (b = 0; b < 4; b = b + 1) bank_active[b] <= 0;
        end else if (!cs_n) begin
            case ({ras_n, cas_n, we_n})

                3'b011: begin
                    row_reg[ba]     <= addr;
                    bank_active[ba] <= 1'b1;
                    active_time[ba] <= $time;
                end

                3'b101: begin
                    if (!bank_active[ba])
                        $fatal(1, "READ without ACTIVE (bank %0d)", ba);
                    if (($time - active_time[ba]) < T_RCD_NS)
                        $fatal(1, "tRCD violation on READ");

                    wr_index = {row_reg[ba], addr[7:0], ba};
                    if (wr_index >= MEM_WORDS)
                        $fatal(1, "READ address out of range: %0d", wr_index);
                    rd_pipe[0] <= mem[wr_index];
                    rd_val[0]  <= 1'b1;
                    reads = reads + 1;
                    if (addr[10]) begin
                        bank_active[ba] <= 1'b0;
                        prech_time[ba]  <= $time;
                    end
                end

                3'b100: begin
                    if (!bank_active[ba])
                        $fatal(1, "WRITE without ACTIVE (bank %0d)", ba);
                    if (($time - active_time[ba]) < T_RCD_NS)
                        $fatal(1, "tRCD violation on WRITE");
                    wr_index = {row_reg[ba], addr[7:0], ba};
                    if (wr_index >= MEM_WORDS)
                        $fatal(1, "WRITE address out of range: %0d", wr_index);

                    wr_mask = {dm3, dm2, dm1, dm0};
                    for (p = 0; p < 4; p = p + 1) begin
                        if (!wr_mask[p])
                            mem[wr_index][p*8 +: 8] <= dq[p*8 +: 8];
                    end
                    writes = writes + 1;
                    if (addr[10]) begin
                        bank_active[ba] <= 1'b0;
                        prech_time[ba]  <= $time;
                    end
                end

                3'b010: begin
                    if (addr[10]) begin
                        for (b = 0; b < 4; b = b + 1) begin
                            bank_active[b] <= 1'b0;
                            prech_time[b]  <= $time;
                        end
                    end else begin
                        bank_active[ba] <= 1'b0;
                        prech_time[ba]  <= $time;
                    end
                end

                3'b001: begin
                    refreshes = refreshes + 1;
                    last_refresh = $time;
                end

                3'b000: begin
                    configured <= 1'b1;
                    last_refresh = $time;
                end

                default: ;
            endcase
        end
    end

    always @(posedge clk) begin
        if (configured && (($time - last_refresh) > REFRESH_DEADLINE_NS)) begin
            $display("[SDRAM模型] 刷新超时！距上次刷新 %0t ns", $time - last_refresh);
            $fatal(1, "Refresh deadline missed");
        end
    end

endmodule
