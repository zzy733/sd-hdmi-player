module jpeg_idct (
    input  wire               clk,
    input  wire               rst_n,

    input  wire               clr,
    input  wire               bank,
    input  wire               coef_we,
    input  wire        [5:0]  coef_idx,
    input  wire signed [15:0] coef_data,

    input  wire               start,
    output reg                busy,
    output reg                done,

    output reg                px_row_we,
    output reg         [2:0]  px_row_idx,
    output reg         [63:0] px_row
);

    localparam S = 11;
    localparam signed [31:0] R1 = 32'sd1 <<< (S - 3);
    localparam signed [31:0] R2 = 32'sd1 <<< (S + 1);

    function signed [15:0] KF;
        input [2:0] r;
        input [2:0] u;
        begin
            case ({r, u})
                6'd0:  KF = 16'sd724;   6'd1:  KF = 16'sd1004;  6'd2:  KF = 16'sd946;   6'd3:  KF = 16'sd851;
                6'd4:  KF = 16'sd724;   6'd5:  KF = 16'sd569;   6'd6:  KF = 16'sd392;   6'd7:  KF = 16'sd200;
                6'd8:  KF = 16'sd724;   6'd9:  KF = 16'sd851;   6'd10: KF = 16'sd392;   6'd11: KF = -16'sd200;
                6'd12: KF = -16'sd724;  6'd13: KF = -16'sd1004; 6'd14: KF = -16'sd946;  6'd15: KF = -16'sd569;
                6'd16: KF = 16'sd724;   6'd17: KF = 16'sd569;   6'd18: KF = -16'sd392;  6'd19: KF = -16'sd1004;
                6'd20: KF = -16'sd724;  6'd21: KF = 16'sd200;   6'd22: KF = 16'sd946;   6'd23: KF = 16'sd851;
                6'd24: KF = 16'sd724;   6'd25: KF = 16'sd200;   6'd26: KF = -16'sd946;  6'd27: KF = -16'sd569;
                6'd28: KF = 16'sd724;   6'd29: KF = 16'sd851;   6'd30: KF = -16'sd392;  6'd31: KF = -16'sd1004;
                6'd32: KF = 16'sd724;   6'd33: KF = -16'sd200;  6'd34: KF = -16'sd946;  6'd35: KF = 16'sd569;
                6'd36: KF = 16'sd724;   6'd37: KF = -16'sd851;  6'd38: KF = -16'sd392;  6'd39: KF = 16'sd1004;
                6'd40: KF = 16'sd724;   6'd41: KF = -16'sd569;  6'd42: KF = -16'sd392;  6'd43: KF = 16'sd1004;
                6'd44: KF = -16'sd724;  6'd45: KF = -16'sd200;  6'd46: KF = 16'sd946;   6'd47: KF = -16'sd851;
                6'd48: KF = 16'sd724;   6'd49: KF = -16'sd851;  6'd50: KF = 16'sd392;   6'd51: KF = 16'sd200;
                6'd52: KF = -16'sd724;  6'd53: KF = 16'sd1004;  6'd54: KF = -16'sd946;  6'd55: KF = 16'sd569;
                default: begin
                    case ({r, u})
                        6'd56: KF = 16'sd724;   6'd57: KF = -16'sd1004; 6'd58: KF = 16'sd946;   6'd59: KF = -16'sd851;
                        6'd60: KF = 16'sd724;   6'd61: KF = -16'sd569;  6'd62: KF = 16'sd392;   6'd63: KF = -16'sd200;
                        default: KF = 16'sd0;
                    endcase
                end
            endcase
        end
    endfunction

    reg signed [15:0] F [0:127];
    reg signed [17:0] W [0:63];

    reg signed [30:0] acc [0:7];

    reg [2:0] t_i, u_i, y_i;
    reg [1:0] st;
    reg       bank_r;
    localparam ST_IDLE = 2'd0, ST_P1 = 2'd1, ST_P2 = 2'd2, ST_END = 2'd3;

    integer cr_i;
    wire [5:0] idx_p1  = {t_i, u_i};
    wire [5:0] idx_p2  = {y_i, t_i};
    wire [5:0] idx_p1b = {t_i + 3'd1, u_i};
    wire [5:0] idx_p2b = {y_i, t_i + 3'd1};
    wire signed [15:0] src1  = F[{bank_r, idx_p1}];
    wire signed [15:0] src1b = F[{bank_r, idx_p1b}];
    wire signed [17:0] src2  = W[idx_p2];
    wire signed [17:0] src2b = W[idx_p2b];

    reg  signed [31:0] s;

    reg signed [27:0] pa0, pa1, pa2, pa3;
    reg signed [27:0] pb0, pb1, pb2, pb3;
    reg signed [30:0] s0, s1, s2, s3, s4, s5, s6, s7;

    wire signed [17:0] mul_a = (st == ST_P2) ? src2  : src1;
    wire signed [17:0] mul_b = (st == ST_P2) ? src2b : src1b;
    reg  signed [31:0] v2;
    reg         [7:0]  pxc;
    integer r;

    reg signed [10:0] ka0, ka1, ka2, ka3, kb0, kb1, kb2, kb3;
    always @* begin
        case (t_i)
        3'd0: begin
            ka0 = 11'sd724;
            ka1 = 11'sd724;
            ka2 = 11'sd724;
            ka3 = 11'sd724;
            kb0 = 11'sd1004;
            kb1 = 11'sd851;
            kb2 = 11'sd569;
            kb3 = 11'sd200;
        end
        3'd2: begin
            ka0 = 11'sd946;
            ka1 = 11'sd392;
            ka2 = -11'sd392;
            ka3 = -11'sd946;
            kb0 = 11'sd851;
            kb1 = -11'sd200;
            kb2 = -11'sd1004;
            kb3 = -11'sd569;
        end
        3'd4: begin
            ka0 = 11'sd724;
            ka1 = -11'sd724;
            ka2 = -11'sd724;
            ka3 = 11'sd724;
            kb0 = 11'sd569;
            kb1 = -11'sd1004;
            kb2 = 11'sd200;
            kb3 = 11'sd851;
        end
        3'd6: begin
            ka0 = 11'sd392;
            ka1 = -11'sd946;
            ka2 = 11'sd946;
            ka3 = -11'sd392;
            kb0 = 11'sd200;
            kb1 = -11'sd569;
            kb2 = 11'sd851;
            kb3 = -11'sd1004;
        end
        default: begin
            ka0 = 11'sd0; kb0 = 11'sd0;
            ka1 = 11'sd0; kb1 = 11'sd0;
            ka2 = 11'sd0; kb2 = 11'sd0;
            ka3 = 11'sd0; kb3 = 11'sd0;
        end
        endcase
    end

    always @* pa0 = ka0 * mul_a;
    always @* pa1 = ka1 * mul_a;
    always @* pa2 = ka2 * mul_a;
    always @* pa3 = ka3 * mul_a;
    always @* pb0 = kb0 * mul_b;
    always @* pb1 = kb1 * mul_b;
    always @* pb2 = kb2 * mul_b;
    always @* pb3 = kb3 * mul_b;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy      <= 1'b0;
            done      <= 1'b0;
            px_row_we <= 1'b0;
            px_row_idx <= 3'd0;
            px_row    <= 64'd0;
            st        <= ST_IDLE;
            bank_r    <= 1'b0;
            t_i       <= 3'd0;
            u_i       <= 3'd0;
            y_i       <= 3'd0;
        end else begin
            done      <= 1'b0;
            px_row_we <= 1'b0;

            if (clr) begin
                for (cr_i = 0; cr_i < 64; cr_i = cr_i + 1) F[{bank, cr_i[5:0]}] <= 16'sd0;
            end else if (coef_we) F[{bank, coef_idx}] <= coef_data;

            case (st)

            ST_IDLE: begin
                if (start) begin
                    busy   <= 1'b1;
                    bank_r <= bank;
                    st   <= ST_P1;
                    t_i  <= 3'd0;
                    u_i  <= 3'd0;
                    for (r = 0; r < 8; r = r + 1) acc[r] <= 32'sd0;
                end
            end

            ST_P1: begin
                s0 = acc[0] + pa0 + pb0;
                s1 = acc[1] + pa1 + pb1;
                s2 = acc[2] + pa2 + pb2;
                s3 = acc[3] + pa3 + pb3;
                s4 = acc[4] + pa3 - pb3;
                s5 = acc[5] + pa2 - pb2;
                s6 = acc[6] + pa1 - pb1;
                s7 = acc[7] + pa0 - pb0;
                if (t_i == 3'd6) begin
                    W[{3'd0, u_i}] <= (s0 + R1) >>> (S - 3);
                    W[{3'd1, u_i}] <= (s1 + R1) >>> (S - 3);
                    W[{3'd2, u_i}] <= (s2 + R1) >>> (S - 3);
                    W[{3'd3, u_i}] <= (s3 + R1) >>> (S - 3);
                    W[{3'd4, u_i}] <= (s4 + R1) >>> (S - 3);
                    W[{3'd5, u_i}] <= (s5 + R1) >>> (S - 3);
                    W[{3'd6, u_i}] <= (s6 + R1) >>> (S - 3);
                    W[{3'd7, u_i}] <= (s7 + R1) >>> (S - 3);
                    acc[0] <= 32'sd0;
                    acc[1] <= 32'sd0;
                    acc[2] <= 32'sd0;
                    acc[3] <= 32'sd0;
                    acc[4] <= 32'sd0;
                    acc[5] <= 32'sd0;
                    acc[6] <= 32'sd0;
                    acc[7] <= 32'sd0;
                end else begin
                    acc[0] <= s0;
                    acc[1] <= s1;
                    acc[2] <= s2;
                    acc[3] <= s3;
                    acc[4] <= s4;
                    acc[5] <= s5;
                    acc[6] <= s6;
                    acc[7] <= s7;
                end
                if (t_i == 3'd6) begin
                    t_i <= 3'd0;
                    if (u_i == 3'd7) begin
                        st  <= ST_P2;
                        y_i <= 3'd0;
                    end else begin
                        u_i <= u_i + 3'd1;
                    end
                end else begin
                    t_i <= t_i + 3'd2;
                end
            end

            ST_P2: begin
                s0 = acc[0] + pa0 + pb0;
                s1 = acc[1] + pa1 + pb1;
                s2 = acc[2] + pa2 + pb2;
                s3 = acc[3] + pa3 + pb3;
                s4 = acc[4] + pa3 - pb3;
                s5 = acc[5] + pa2 - pb2;
                s6 = acc[6] + pa1 - pb1;
                s7 = acc[7] + pa0 - pb0;
                if (t_i == 3'd6) begin
                    v2  = (s0 + R2) >>> (S + 2);
                    v2  = v2 + 32'sd128;
                    pxc = (v2 < 0) ? 8'd0 : ((v2 > 255) ? 8'd255 : v2[7:0]);
                    px_row[8*3'd0 +: 8] <= pxc;
                    v2  = (s1 + R2) >>> (S + 2);
                    v2  = v2 + 32'sd128;
                    pxc = (v2 < 0) ? 8'd0 : ((v2 > 255) ? 8'd255 : v2[7:0]);
                    px_row[8*3'd1 +: 8] <= pxc;
                    v2  = (s2 + R2) >>> (S + 2);
                    v2  = v2 + 32'sd128;
                    pxc = (v2 < 0) ? 8'd0 : ((v2 > 255) ? 8'd255 : v2[7:0]);
                    px_row[8*3'd2 +: 8] <= pxc;
                    v2  = (s3 + R2) >>> (S + 2);
                    v2  = v2 + 32'sd128;
                    pxc = (v2 < 0) ? 8'd0 : ((v2 > 255) ? 8'd255 : v2[7:0]);
                    px_row[8*3'd3 +: 8] <= pxc;
                    v2  = (s4 + R2) >>> (S + 2);
                    v2  = v2 + 32'sd128;
                    pxc = (v2 < 0) ? 8'd0 : ((v2 > 255) ? 8'd255 : v2[7:0]);
                    px_row[8*3'd4 +: 8] <= pxc;
                    v2  = (s5 + R2) >>> (S + 2);
                    v2  = v2 + 32'sd128;
                    pxc = (v2 < 0) ? 8'd0 : ((v2 > 255) ? 8'd255 : v2[7:0]);
                    px_row[8*3'd5 +: 8] <= pxc;
                    v2  = (s6 + R2) >>> (S + 2);
                    v2  = v2 + 32'sd128;
                    pxc = (v2 < 0) ? 8'd0 : ((v2 > 255) ? 8'd255 : v2[7:0]);
                    px_row[8*3'd6 +: 8] <= pxc;
                    v2  = (s7 + R2) >>> (S + 2);
                    v2  = v2 + 32'sd128;
                    pxc = (v2 < 0) ? 8'd0 : ((v2 > 255) ? 8'd255 : v2[7:0]);
                    px_row[8*3'd7 +: 8] <= pxc;
                    acc[0] <= 32'sd0;
                    acc[1] <= 32'sd0;
                    acc[2] <= 32'sd0;
                    acc[3] <= 32'sd0;
                    acc[4] <= 32'sd0;
                    acc[5] <= 32'sd0;
                    acc[6] <= 32'sd0;
                    acc[7] <= 32'sd0;
                end else begin
                    acc[0] <= s0;
                    acc[1] <= s1;
                    acc[2] <= s2;
                    acc[3] <= s3;
                    acc[4] <= s4;
                    acc[5] <= s5;
                    acc[6] <= s6;
                    acc[7] <= s7;
                end
                if (t_i == 3'd6) begin
                    px_row_we  <= 1'b1;
                    px_row_idx <= y_i;
                    t_i        <= 3'd0;
                    for (r = 0; r < 8; r = r + 1) acc[r] <= 32'sd0;
                    if (y_i == 3'd7) begin
                        st <= ST_END;
                    end else begin
                        y_i <= y_i + 3'd1;
                    end
                end else begin
                    t_i <= t_i + 3'd2;
                end
            end

            ST_END: begin
                busy <= 1'b0;
                done <= 1'b1;
                st   <= ST_IDLE;
            end
            default: st <= ST_IDLE;
            endcase
        end
    end

endmodule
