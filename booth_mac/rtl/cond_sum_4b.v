`timescale 1ns/1ps
// Bedrij (1962) + Ling (1981) 4-bit conditional-sum block (s23):
// - Zero XORs on any carry path (uses t = a | b).
// - Direct c3_for_0/c3_for_1 -> XOR eliminates slow XNOR2+MUX2 chain on bit 3.
// - Exposes both h_ling (cin=0) and h_ling1 (cin=1) for dual-block Ling carry.
module cond_sum_4b (
    input  [3:0] a,
    input  [3:0] b,
    output [3:0] s0,
    output [3:0] s1,
    output       gb,
    output       tb,
    output       h_ling,
    output       h_ling1,
    output       i_ling,
    output       t3,
    output       pb_xor,
    output [1:0] p_lo
);
    wire [3:0] g = a & b;
    wire [3:0] t = a | b;
    wire [3:0] p = a ^ b;

    assign p_lo   = p[1:0];
    assign pb_xor = p[3] & p[2] & p[1] & p[0];
    assign t3     = t[3];

    // Lower 2-bit pair [1:0]
    assign s0[0] =  p[0];
    assign s1[0] = ~p[0];
    assign s0[1] = p[1] ^ g[0];
    assign s1[1] = p[1] ^ t[0];

    wire G10 = g[1] | (t[1] & g[0]);
    wire T10 = t[1] & t[0];

    // Upper 2-bit pair [3:2]: direct carry into bit 2 & bit 3 (zero MUX2 on p[3]!)
    wire c2_for_0 = G10;
    wire c2_for_1 = g[1] | T10;
    wire c3_for_0 = g[2] | (t[2] & c2_for_0);
    wire c3_for_1 = g[2] | (t[2] & c2_for_1);

    assign s0[2] = p[2] ^ c2_for_0;
    assign s0[3] = p[3] ^ c3_for_0;
    assign s1[2] = p[2] ^ c2_for_1;
    assign s1[3] = p[3] ^ c3_for_1;

    wire G32 = g[3] | (t[3] & g[2]);
    wire T32 = t[3] & t[2];

    assign gb      = G32 | (T32 & G10);
    assign tb      = T32 & T10;
    assign h_ling  = (g[3] | g[2]) | ((t[2] & t[1]) & (g[1] | g[0]));
    assign h_ling1 = (g[3] | g[2]) | ((t[2] & t[1]) & (g[1] | t[0]));
    assign i_ling  = t[2] & t[1] & t[0];
endmodule
