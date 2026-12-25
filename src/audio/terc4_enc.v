`timescale 1ns / 1ps

module terc4_enc
(
    input  wire [3:0]  din,
    output reg  [9:0]  dout
);

    always @(*) begin
        case (din)
            4'h0: dout = 10'b1010011100;
            4'h1: dout = 10'b1001100011;
            4'h2: dout = 10'b1011100100;
            4'h3: dout = 10'b1011100010;
            4'h4: dout = 10'b0101110001;
            4'h5: dout = 10'b0100011110;
            4'h6: dout = 10'b0110001110;
            4'h7: dout = 10'b0100111100;
            4'h8: dout = 10'b1011001100;
            4'h9: dout = 10'b0100111001;
            4'hA: dout = 10'b0110011100;
            4'hB: dout = 10'b1011000110;
            4'hC: dout = 10'b1010001110;
            4'hD: dout = 10'b1001110001;
            4'hE: dout = 10'b0101100011;
            4'hF: dout = 10'b1011000011;
            default: dout = 10'b1010011100;
        endcase
    end

endmodule
