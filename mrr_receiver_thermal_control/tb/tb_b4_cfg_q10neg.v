`timescale 1ns/1ps
// B4 Q10 gate, negative control: no starvation. The strengthened gate must report "not exercised".
module tb_b4_q10gate_neg;
  tb_b4_q10gate #(.STARVE(0)) u ();
endmodule
