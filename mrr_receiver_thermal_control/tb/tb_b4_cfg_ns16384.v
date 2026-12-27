`timescale 1ns/1ps
// B4 epoch bench at the RTL default scaling (Ns=16384, G=3, T_SETTLE=1000, T_WATCH=5000, T_TIMEOUT=65535).
module tb_b4_epoch_ns16384;
  tb_b4_epoch #(.NS_LOG2(14), .TSET(1000), .TWATCH(5000), .TTIMEOUT(65535), .GAIN(3)) u ();
endmodule
