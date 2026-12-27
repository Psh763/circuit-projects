`timescale 1ns/1ps
//============================================================================
// tb_b4_epoch.v -- B4 targeted test: enable-restart stale response.
// Stimulus follows the test that first reproduced the defect in a separate code review
// (old baseline window one sample short, legal samp_valid pause, 2-clock disable, the last OLD sample placed one
// clock before / exactly at / one clock after the new BASE_REQ), but this bench REQUIRES THE CORRECT RESULT:
// the new reference m_lock must come from a window requested after the restart (all out-of-band -> 65535).
// Expected: FAILS on the pre-fix controller at delta = 0 (stale m_lock), PASSES after the controller fix.
// Unchanged RTL under test: mrr_tcu_phase4_top (+ ctrl, metric engine, dither probe). No force/release.
//============================================================================
module tb_b4_epoch;
  parameter integer NS_LOG2 = 4, TSET = 3, TWATCH = 5, TTIMEOUT = 128, GAIN = 1000;
  localparam integer NS  = (1 << NS_LOG2);
  localparam integer OLD = 65535 - GAIN * NS;        // score of the old, all-in-band window
  reg clk = 1'b0;
  always #5 clk = ~clk;
  reg rst = 1'b0, en = 1'b0, sv = 1'b0, lo = 1'b0, hi = 1'b0;
  wire [9:0] h, hc;
  wire lock, rf, err, req, mv, mb, mt, ca;
  wire [4:0] st;
  wire [1:0] act;
  integer failures = 0, checks = 0, stale_seen = 0;

  mrr_tcu_phase4_top #(.NS_LOG2(NS_LOG2), .METRIC_GAIN(GAIN), .MAX_LATENCY(3*NS+2), .T_SETTLE(TSET),
    .T_WATCH(TWATCH), .T_TIMEOUT(TTIMEOUT), .AVG_N_LOG2(1)) dut (
    .clk(clk), .rst_n(rst), .enable(en), .samp_valid(sv), .cmp_lo(lo), .cmp_hi(hi),
    .amp_est(10'd400), .ctr_est(10'd512), .dith_en(1'b0), .ndwell(8'd2), .nblk(8'd2), .rand_en(1'b1),
    .obs_gap(4'd1), .rearm_n(8'd2), .rl_win(16'd0),
    .heater_code(h), .heater_code_core(hc), .lock(lock), .action(act), .relock_fail(rf), .err_timeout(err),
    .state_o(st), .campaign_active(ca), .measure_req_o(req), .metric_valid_o(mv), .metric_busy_o(mb),
    .metric_timeout_o(mt));

  task tick; input integer n; integer k; begin for (k = 0; k < n; k = k + 1) @(negedge clk); end endtask
  task reset; begin rst = 0; en = 0; sv = 0; lo = 0; hi = 0; tick(5); rst = 1; en = 1; tick(1); end endtask
  task require;
    input c; input [8*96-1:0] msg;
    begin
      checks = checks + 1;
      if (c !== 1'b1) begin failures = failures + 1; $display("  CHECK_FAIL %0s", msg); end
      else $display("  CHECK_PASS %0s", msg);
    end
  endtask
  task await_lock; integer k;
    begin k = 0; while (lock !== 1'b1 && k < 6*NS + 4*TSET + 2*TTIMEOUT + 100) begin tick(1); k = k + 1; end end
  endtask
  task collision; input integer delta; integer k;
    begin
      reset; k = 0;
      while (mb !== 1'b1 && k < NS + TSET + 100) begin tick(1); k = k + 1; end
      require(mb === 1'b1, "old baseline window is busy");
      lo = 1; hi = 0; sv = 1; tick(NS - 1); sv = 0;                       // NS-1 in-band samples, then a legal pause
      require(dut.u_eng.n_samp === NS - 1, "old window is exactly one sample short");
      en = 0; tick(2);                                                     // enable restart (2 clocks low)
      require(st === 5'd0, "controller is in S_IDLE after the disable");
      require(mb === 1'b1, "engine still holds the old window (not cancelled by disable)");
      en = 1; k = 0;
      if (delta == -1) begin while (!(st == 5'd1 && dut.u_ctrl.tmr >= TSET - 1) && k < TSET + 20) begin tick(1); k = k + 1; end end
      else if (delta == 0) begin while (st != 5'd2 && k < TSET + 20) begin tick(1); k = k + 1; end end
      else begin while (!(st == 5'd3 && req == 1'b1) && k < TSET + 20) begin tick(1); k = k + 1; end end
      $display("  EPOCH_INJECT NS=%0d delta=%0d state=%0d req=%b busy=%b old_n=%0d", NS, delta, st, req, mb, dut.u_eng.n_samp);
      sv = 1; lo = 1; hi = 0; tick(1);                                     // the last OLD in-band sample
      lo = 0; hi = 0; sv = 1;                                              // new window: all out of band -> 65535
      await_lock;
      $display("  EPOCH_RESULT NS=%0d delta=%0d m_lock=%0d fresh=65535 old=%0d stale=%0d",
               NS, delta, dut.u_ctrl.m_lock, OLD, (dut.u_ctrl.m_lock == OLD));
      if (dut.u_ctrl.m_lock == OLD) stale_seen = stale_seen + 1;
      require(lock === 1'b1, "controller locked after the restart");
      require(dut.u_ctrl.m_lock === 16'd65535, "new m_lock comes from a window requested after the restart");
    end
  endtask
  initial begin
    $display("=== tb_b4_epoch  NS=%0d GAIN=%0d T_SETTLE=%0d T_WATCH=%0d T_TIMEOUT=%0d", NS, GAIN, TSET, TWATCH, TTIMEOUT);
    collision(-1); collision(0); collision(1);
    $display(" RESULT: %0d PASS / %0d FAIL  (stale references captured: %0d of 3 timings)", checks - failures, failures, stale_seen);
    if (failures == 0) $display("TB_RESULT PASS"); else $display("TB_RESULT FAIL");
    $finish;
  end
  initial begin #500000000; $display("TB_RESULT FAIL (bench watchdog)"); $finish; end
endmodule
