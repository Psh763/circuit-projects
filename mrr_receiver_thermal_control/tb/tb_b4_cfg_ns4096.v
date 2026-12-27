`timescale 1ns/1ps
// B4 epoch bench at the tb_mrr_tcu_phase4.v simulation scaling (Ns=4096, G=12, T_SETTLE=250, T_WATCH=1250, T_TIMEOUT=16384).
module tb_b4_epoch_ns4096;
  tb_b4_epoch #(.NS_LOG2(12), .TSET(250), .TWATCH(1250), .TTIMEOUT(16384), .GAIN(12)) u ();
endmodule
