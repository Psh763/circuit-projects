`timescale 1ns/1ps
module booth_enc (input [2:0] bits, output one, output two, output neg);
    assign one = bits[1] ^ bits[0];
    assign two = (~bits[2] & bits[1] & bits[0]) | (bits[2] & ~bits[1] & ~bits[0]);
    assign neg = bits[2] & ~(bits[1] & bits[0]);
endmodule
