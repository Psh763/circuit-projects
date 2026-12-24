`timescale 1ns/1ps
module csa #(parameter W = 34) (input [W-1:0] x, input [W-1:0] y, input [W-1:0] z, output [W-1:0] s, output [W-1:0] c);
    wire [W-1:0] p = x ^ y;
    assign s = p ^ z;
    assign c = (x & y) | (p & z);
endmodule
