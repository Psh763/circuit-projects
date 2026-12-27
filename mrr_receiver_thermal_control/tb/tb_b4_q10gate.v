`timescale 1ns/1ps
//============================================================================
// tb_b4_q10gate.v -- B4 coverage: a NON-VACUOUS activation gate for the starvation/timeout safety path.
// The canonical Q10.3 check in tb_mrr_tcu_phase4.v is "(err_timeout===1)||(n_camp>=1)"; a separate
// code review showed it also passes when starvation is removed. Here the same safety properties are checked only when
// the path is PROVABLY exercised (starved clocks, metric timeout edge, controller timeout edge, restore check),
// and a negative control (STARVE=0) must make the gate report "not exercised" while the legacy OR-check still
// passes. TB-only change; the RTL is unchanged. Expected: PASS on HEAD and on the fixed controller.
// v2 (2026-10-24): the monitor block runs 1 ns after the negedge. v1 read samp_valid in the same negedge as the
// stimulus process, so its starved-clock count differed by one between Questa and VCS (gate verdict unaffected).
//============================================================================
module tb_b4_q10gate;
  parameter integer STARVE = 1;
  localparam integer NS_LOG2 = 6, NS = (1 << NS_LOG2), GAIN = 400, TSET = 10, TWATCH = 20, TTIMEOUT = 1000;
  reg clk = 1'b0;
  always #5 clk = ~clk;
  reg rst = 1'b0, en = 1'b0, sv = 1'b0, lo = 1'b0, hi = 1'b0, pat = 1'b0;
  wire [9:0] h, hc;
  wire lock, rf, err, req, mv, mb, mt, ca;
  wire [4:0] st;
  wire [1:0] act;
  integer failures = 0, checks = 0;
  integer starve_clk = 0, mt_rise = 0, et_rise = 0, restore_chk = 0, restore_fail = 0, n_camp = 0;
  reg mt_q = 1'b0, et_q = 1'b0, ca_q = 1'b0;
  reg [15:0] mlock0;

  mrr_tcu_phase4_top #(.NS_LOG2(NS_LOG2), .METRIC_GAIN(GAIN), .MAX_LATENCY(3*NS+2), .T_SETTLE(TSET),
    .T_WATCH(TWATCH), .T_TIMEOUT(TTIMEOUT), .AVG_N_LOG2(1)) dut (
    .clk(clk), .rst_n(rst), .enable(en), .samp_valid(sv), .cmp_lo(lo), .cmp_hi(hi),
    .amp_est(10'd400), .ctr_est(10'd512), .dith_en(1'b0), .ndwell(8'd2), .nblk(8'd2), .rand_en(1'b1),
    .obs_gap(4'd1), .rearm_n(8'd2), .rl_win(16'd0),
    .heater_code(h), .heater_code_core(hc), .lock(lock), .action(act), .relock_fail(rf), .err_timeout(err),
    .state_o(st), .campaign_active(ca), .measure_req_o(req), .metric_valid_o(mv), .metric_busy_o(mb),
    .metric_timeout_o(mt));

  always @(negedge clk) begin
    #1;                                          // v2: run AFTER the stimulus process -> no same-edge race
    if (rst) begin
      if (pat) lo = ~lo;                         // 50 % in-band pattern -> metric drops -> watchdog trips
      if (!sv && mb) starve_clk = starve_clk + 1;
      if (mt && !mt_q) mt_rise = mt_rise + 1;
      if (ca && !ca_q) n_camp = n_camp + 1;
      if (err && !et_q) begin                    // controller timeout edge: Phase-1 restore properties
        et_rise = et_rise + 1;
        restore_chk = restore_chk + 1;
        if (hc !== dut.u_ctrl.h_base || dut.u_ctrl.m_lock !== mlock0 || lock !== 1'b0 || act !== 2'b00)
          restore_fail = restore_fail + 1;
        $display("  TIMEOUT_EDGE heater_core=%0d h_base=%0d m_lock=%0d (before %0d) lock=%b action=%0d",
                 hc, dut.u_ctrl.h_base, dut.u_ctrl.m_lock, mlock0, lock, act);
      end
      mt_q = mt; et_q = err; ca_q = ca;
    end
  end

  task tick; input integer n; integer k; begin for (k = 0; k < n; k = k + 1) @(negedge clk); end endtask
  task require;
    input c; input [8*96-1:0] msg;
    begin
      checks = checks + 1;
      if (c !== 1'b1) begin failures = failures + 1; $display("  CHECK_FAIL %0s", msg); end
      else $display("  CHECK_PASS %0s", msg);
    end
  endtask
  integer k;
  reg gate, legacy;
  initial begin
    $display("=== tb_b4_q10gate  STARVE=%0d  NS=%0d GAIN=%0d T_TIMEOUT=%0d MAX_LATENCY=%0d", STARVE, NS, GAIN, TTIMEOUT, 3*NS+2);
    rst = 0; en = 0; tick(5); rst = 1; en = 1; sv = 1; lo = 0; hi = 0;
    k = 0; while (lock !== 1'b1 && k < 20*NS) begin tick(1); k = k + 1; end
    require(lock === 1'b1, "initial lock");
    mlock0 = dut.u_ctrl.m_lock;
    pat = 1'b1;
    k = 0; while (st != 5'd9 && k < 40*NS + 4*TTIMEOUT) begin tick(1); k = k + 1; end   // S_PLUS_WAIT
    require(st === 5'd9, "a +Delta probe request is outstanding (S_PLUS_WAIT)");
    if (STARVE) begin sv = 0; tick(TTIMEOUT + 50); sv = 1; end
    tick(4 * TTIMEOUT + 40 * NS);
    gate   = (starve_clk > 0) && (mt_rise >= 1) && (et_rise >= 1) && (restore_chk >= 1) && (restore_fail == 0);
    legacy = (err === 1'b1) || (n_camp >= 1);
    $display("  ACTIVATION starve_clk=%0d metric_timeout_edges=%0d ctrl_timeout_edges=%0d restore_checks=%0d restore_fail=%0d campaigns=%0d",
             starve_clk, mt_rise, et_rise, restore_chk, restore_fail, n_camp);
    $display("  GATE strengthened=%0d legacy_Q10.3=%0d", gate, legacy);
    if (STARVE) require(gate === 1'b1, "strengthened gate: starvation path exercised and restore properties hold");
    else begin
      require(gate === 1'b0, "negative control: strengthened gate correctly reports NOT exercised");
      require(legacy === 1'b1, "negative control: legacy OR-check passes anyway (shows its vacuity)");
    end
    $display(" RESULT: %0d PASS / %0d FAIL", checks - failures, failures);
    if (failures == 0) $display("TB_RESULT PASS"); else $display("TB_RESULT FAIL");
    $finish;
  end
  initial begin #100000000; $display("TB_RESULT FAIL (bench watchdog)"); $finish; end
endmodule
