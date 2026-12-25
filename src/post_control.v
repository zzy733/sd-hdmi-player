`timescale 1ns / 1ps

module post_control #(
    parameter [3:0] DEFAULT_GAIN = 4'd0,
    parameter [3:0] DEFAULT_OFFSET = 4'd8
) (
    input wire clk_control,
    input wire clk_pixel,
    input wire rst_n,
    input wire packet_rst_n,
    input wire cmd_valid,
    input wire [7:0] cmd,
    input wire [15:0] packet_len,
    input wire byte_valid,
    input wire [7:0] byte_data,
    input wire frame_ok,
    input wire frame_boundary,

    input wire load_valid,
    input wire [3:0] load_gain,
    input wire [3:0] load_offset,
    output wire command_ok,
    output wire busy,
    output wire [3:0] gain,
    output wire [3:0] offset
);
    reg [1:0] count;
    reg [7:0] pending_gain, pending_offset;
    wire receive_rst_n = rst_n && packet_rst_n;
    always @(posedge clk_control or negedge receive_rst_n) begin
        if (!receive_rst_n) begin
            count <= 0;
            pending_gain <= 0;
            pending_offset <= 0;
        end else if (cmd_valid) begin
            count <= 0;
            pending_gain <= 0;
            pending_offset <= 0;
        end else if (byte_valid && cmd == 8'h34) begin
            if (count == 0) pending_gain <= byte_data;
            if (count == 1) pending_offset <= byte_data;
            if (count != 3) count <= count + 1'b1;
        end
    end
    reg [7:0] cfg_hold;
    reg request_toggle;
    reg ack_toggle;
    (* async_reg = "true" *) reg [1:0] ack_sync;
    assign busy = request_toggle != ack_sync[1];
    assign command_ok = packet_len == 2 && count == 2 &&
                        pending_gain < 8 && pending_offset < 16 && !busy;
    always @(posedge clk_control or negedge rst_n) begin
        if (!rst_n) begin
            cfg_hold <= {DEFAULT_GAIN, DEFAULT_OFFSET};
            request_toggle <= 0;
            ack_sync <= 0;
        end else begin
            ack_sync <= {ack_sync[0], ack_toggle};
            if (packet_rst_n && frame_ok && cmd == 8'h34 && command_ok) begin
                cfg_hold <= {pending_gain[3:0], pending_offset[3:0]};
                request_toggle <= ~request_toggle;
            end else if (load_valid) begin

                cfg_hold <= {load_gain, load_offset};
                request_toggle <= ~request_toggle;
            end
        end
    end
    (* async_reg = "true" *) reg [2:0] request_sync;
    (* async_reg = "true" *) reg [7:0] cfg_s1, cfg_s2;
    reg [7:0] cfg_pending, cfg_active;
    always @(posedge clk_pixel or negedge rst_n) begin
        if (!rst_n) begin
            request_sync <= 0;
            ack_toggle <= 0;
            cfg_s1 <= {DEFAULT_GAIN, DEFAULT_OFFSET};
            cfg_s2 <= {DEFAULT_GAIN, DEFAULT_OFFSET};
            cfg_pending <= {DEFAULT_GAIN, DEFAULT_OFFSET};
            cfg_active <= {DEFAULT_GAIN, DEFAULT_OFFSET};
        end else begin
            request_sync <= {request_sync[1:0], request_toggle};
            cfg_s1 <= cfg_hold;
            cfg_s2 <= cfg_s1;
            if (request_sync[2] != ack_toggle) begin
                cfg_pending <= cfg_s2;
                ack_toggle <= request_sync[2];
            end
            if (frame_boundary) cfg_active <= cfg_pending;
        end
    end
    assign gain = cfg_active[7:4];
    assign offset = cfg_active[3:0];
endmodule
