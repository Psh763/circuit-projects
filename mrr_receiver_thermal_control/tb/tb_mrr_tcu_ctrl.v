//============================================================================
// tb_mrr_tcu_ctrl  -  self-checking testbench, Phase-1
//----------------------------------------------------------------------------
// Behavioral plant (NOT a physical model):
//     metric = max(0, peak - k*|heater_code - h_opt|)
//   h_opt  <- resonance position   (detuning  = move h_opt)
//   peak   <- optical power level  (power drift = move peak)
//
// This plant exists only to exercise controller SEQUENCING.  It must NOT be
// read as evidence about optical-power immunity - that property belongs to
// the metric engine and is verified in a later phase.   (SPEC v0.2 s10)
//============================================================================
`timescale 1ns/1ps
module tb_mrr_tcu_ctrl;

  localparam integer METRIC_W = 16;
  localparam integer HCODE_W  = 10;
  localparam integer T_SETTLE = 3;      // TB override for runtime
  localparam integer T_WATCH  = 5;
  localparam integer T_TIMEOUT= 200;
  localparam integer AVGL     = 2;      // 4 pairs in TB (16 in silicon default)
  localparam integer CORR_MAX = 16;
  localparam integer PEAK0    = 60000;
  localparam integer KSLOPE   = 400;

  integer n_pass = 0, n_fail = 0;
  reg     clk = 0, rst_n = 0, enable = 0;
  always #5 clk = ~clk;

  task check; input cond; input [1023:0] nm; begin
    if (cond) begin n_pass = n_pass + 1; $display("  [PASS] %0s", nm); end
    else      begin n_fail = n_fail + 1; $display("  [FAIL] %0s", nm); end
  end endtask
  task banner; input [1023:0] nm; begin
    $display("\n========== %0s ==========", nm); end
  endtask

  //=========================================================== MAIN DUT ====
  wire                m_req;
  reg                 m_val = 0;
  reg  [METRIC_W-1:0] m_dat = 0;
  wire [HCODE_W-1:0]  hcode;
  wire                lock, sat, relock_fail, err_to, degen;
  wire [1:0]          act;
  wire [4:0]          st;

  integer h_opt = 512, peak = PEAK0, lat = 1, noise = 0, sensor_dead = 0;
  integer seed = 32'hC0FFEE;

  function [METRIC_W-1:0] plant;
    input integer hc; integer e, v;
    begin
      e = (hc > h_opt) ? (hc - h_opt) : (h_opt - hc);
      v = peak - KSLOPE*e;
      if (noise != 0) v = v + ($dist_uniform(seed, -noise, noise));
      if (v < 0) v = 0;
      if (v > 65535) v = 65535;
      plant = v[METRIC_W-1:0];
    end
  endfunction

  integer i;
  always @(posedge clk) begin
    if (m_req && !sensor_dead) begin
      for (i = 0; i < lat; i = i + 1) @(posedge clk);
      m_dat <= plant(hcode);
      m_val <= 1'b1;
      @(posedge clk);
      m_val <= 1'b0;
    end
  end

  mrr_tcu_ctrl #(
    .METRIC_W(METRIC_W), .HCODE_W(HCODE_W), .HCODE_RST(512),
    .HCODE_MIN(0), .HCODE_MAX(1023), .PROBE_DELTA(8), .CORR_STEP(4),
    .AVG_N_LOG2(AVGL), .CORR_MAX(CORR_MAX), .T_SETTLE(T_SETTLE),
    .T_WATCH(T_WATCH), .T_TIMEOUT(T_TIMEOUT), .WD_NUM(10), .WD_SHIFT(7),
    .DZ_NUM(12), .DZ_SHIFT(8), .METRIC_HIGH_IS_BETTER(1)
  ) dut (
    .clk(clk), .rst_n(rst_n), .enable(enable),
    .measure_req(m_req), .metric_valid(m_val), .metric_value(m_dat),
    .obs_active(1'b0), .drift_req(1'b0),
    .heater_code(hcode), .lock(lock), .action(act), .sat(sat),
    .relock_fail(relock_fail), .err_timeout(err_to),
    .metric_degenerate(degen), .state_o(st)
  );

  //================================================ SATURATION DUTs (min/max)
  wire s0_req, s0_sat, s0_lock; wire [1:0] s0_act; wire [HCODE_W-1:0] s0_h;
  reg  s0_val = 0; reg [METRIC_W-1:0] s0_dat = 0;
  wire s1_req, s1_sat, s1_lock; wire [1:0] s1_act; wire [HCODE_W-1:0] s1_h;
  reg  s1_val = 0; reg [METRIC_W-1:0] s1_dat = 0;
  integer s_drift = 0;   // 0: metric at baseline, 1: metric drops -> watchdog trips

  always @(posedge clk) if (s0_req) begin
    @(posedge clk); s0_dat <= (s_drift ? 20000 : 40000); s0_val <= 1'b1;
    @(posedge clk); s0_val <= 1'b0; end
  always @(posedge clk) if (s1_req) begin
    @(posedge clk); s1_dat <= (s_drift ? 20000 : 40000); s1_val <= 1'b1;
    @(posedge clk); s1_val <= 1'b0; end

  mrr_tcu_ctrl #(.METRIC_W(METRIC_W), .HCODE_W(HCODE_W), .HCODE_RST(4),
    .HCODE_MIN(0), .HCODE_MAX(1023), .PROBE_DELTA(8), .CORR_STEP(4),
    .AVG_N_LOG2(AVGL), .CORR_MAX(4), .T_SETTLE(T_SETTLE), .T_WATCH(T_WATCH),
    .T_TIMEOUT(T_TIMEOUT), .WD_NUM(10), .WD_SHIFT(7), .DZ_NUM(12),
    .DZ_SHIFT(8), .METRIC_HIGH_IS_BETTER(1)
  ) dut_min (.clk(clk), .rst_n(rst_n), .enable(enable), .measure_req(s0_req),
    .metric_valid(s0_val), .metric_value(s0_dat), .heater_code(s0_h),
    .obs_active(1'b0), .drift_req(1'b0),
    .lock(s0_lock), .action(s0_act), .sat(s0_sat), .relock_fail(),
    .err_timeout(), .metric_degenerate(), .state_o());

  mrr_tcu_ctrl #(.METRIC_W(METRIC_W), .HCODE_W(HCODE_W), .HCODE_RST(1019),
    .HCODE_MIN(0), .HCODE_MAX(1023), .PROBE_DELTA(8), .CORR_STEP(4),
    .AVG_N_LOG2(AVGL), .CORR_MAX(4), .T_SETTLE(T_SETTLE), .T_WATCH(T_WATCH),
    .T_TIMEOUT(T_TIMEOUT), .WD_NUM(10), .WD_SHIFT(7), .DZ_NUM(12),
    .DZ_SHIFT(8), .METRIC_HIGH_IS_BETTER(1)
  ) dut_max (.clk(clk), .rst_n(rst_n), .enable(enable), .measure_req(s1_req),
    .metric_valid(s1_val), .metric_value(s1_dat), .heater_code(s1_h),
    .obs_active(1'b0), .drift_req(1'b0),
    .lock(s1_lock), .action(s1_act), .sat(s1_sat), .relock_fail(),
    .err_timeout(), .metric_degenerate(), .state_o());

  //---------------------------------------------------------------- helpers
  task wait_lock; input integer maxc; integer c; begin
    c = 0; while (!lock && c < maxc) begin @(posedge clk); c = c + 1; end
  end endtask
  task wait_unlock; input integer maxc; integer c; begin
    c = 0; while (lock && c < maxc) begin @(posedge clk); c = c + 1; end
    if (lock) begin n_fail = n_fail + 1;
      $display("  [FAIL] watchdog never tripped (lock stayed high)"); end
  end endtask
  task wait_relock_or_fail; input integer maxc; integer c; begin
    c = 0; while (!lock && !relock_fail && c < maxc) begin @(posedge clk); c=c+1; end
  end endtask
  task nclk; input integer n; integer c; begin
    for (c=0;c<n;c=c+1) @(posedge clk); end
  endtask

  //--------------------------------------- Phase-1 timeout-robustness support
  // Wait until the DUT reaches a specific FSM state (state_o encoding).
  task wait_state; input [4:0] s; input integer maxc; integer c; begin
    c = 0;
    while ((st !== s) && (c < maxc)) begin @(posedge clk); c = c + 1; end
    if (st !== s) begin
      n_fail = n_fail + 1;
      $display("  [FAIL] wait_state: state %0d not reached within %0d clk", s, maxc);
    end
  end endtask

  // Watches for an automatic BASELINE CALIBRATION (S_BASE_REQ = 2) while armed.
  // Used to prove a probe/verify timeout does not silently re-reference m_lock.
  reg arm_base_watch = 1'b0;
  reg saw_base_req   = 1'b0;
  always @(posedge clk)
    if (arm_base_watch && (st == 5'd2)) saw_base_req <= 1'b1;

  integer m_lock_before;
  integer hbase_before;
  integer hcode_at_probe;

  integer h_before;

  //===================================================================== RUN
  initial begin
    $display("\n############ mrr_tcu_ctrl Phase-1 regression ############");
    rst_n = 0; enable = 0; nclk(5);
    rst_n = 1; nclk(2);

    //---------------------------------------------------- 1 baseline lock
    banner("T1  baseline lock");
    check(hcode == 512, "reset heater_code = HCODE_RST");
    check(lock == 0 && act == 2'b00, "reset lock=0, action=HOLD");
    enable = 1; wait_lock(2000);
    check(lock == 1, "lock acquired");
    h_before = hcode; nclk(400);
    check(hcode == h_before, "heater does not move while in band");
    check(relock_fail == 0, "no relock_fail while healthy");

    //------------------------------------------------ 2 positive detuning
    banner("T2  positive detuning (h_opt +40)");
    h_before = hcode; h_opt = 552;
    wait_unlock(40000); wait_relock_or_fail(40000);
    check(lock == 1, "re-locked after positive detuning");
    check(relock_fail == 0, "relock_fail not raised");
    check(hcode > h_before, "heater moved UP toward new optimum");
    $display("   heater %0d -> %0d   (h_opt=%0d)", h_before, hcode, h_opt);

    //------------------------------------------------ 3 negative detuning
    banner("T3  negative detuning (h_opt -80)");
    h_before = hcode; h_opt = 472;
    wait_unlock(40000); wait_relock_or_fail(40000);
    check(lock == 1, "re-locked after negative detuning");
    check(hcode < h_before, "heater moved DOWN toward new optimum");
    $display("   heater %0d -> %0d   (h_opt=%0d)", h_before, hcode, h_opt);

    //-------------------- 4 dead-zone == optical power drift, NOT detuning
    banner("T4  power drift (peak down, h_opt unchanged) -> HOLD + relock_fail");
    h_opt = hcode;                       // heater already optimal
    nclk(200); wait_lock(20000);         // re-establish a clean lock here
    h_before = hcode;
    peak = 50000;                        // power drops; resonance unchanged
    wait_unlock(40000); wait_relock_or_fail(400000);
    check(relock_fail == 1, "relock_fail raised (heater cannot fix power drift)");
    check(act == 2'b00, "final action = HOLD");
    check((hcode >= h_before-4) && (hcode <= h_before+4), "heater essentially frozen");
    $display("   heater %0d -> %0d, relock_fail=%0b", h_before, hcode, relock_fail);
    // watchdog must stay inhibited: no further heater wandering
    h_before = hcode; nclk(3000);
    check(hcode == h_before, "no further heater movement after relock_fail");
    peak = PEAK0;                        // power restored
    wait_lock(20000);
    check(lock == 1, "auto re-lock once the metric returns on its own");
    check(relock_fail == 0, "relock_fail cleared on natural recovery");

    //------------------------------------------------ 5 metric latency
    banner("T5  delayed metric_valid (lat = 1 / 5 / 50)");
    lat = 5;  h_opt = hcode + 40; wait_unlock(80000); wait_relock_or_fail(80000);
    check(lock == 1, "lat=5  re-lock ok");
    lat = 50; h_opt = hcode - 40; wait_unlock(200000); wait_relock_or_fail(400000);
    check(lock == 1, "lat=50 re-lock ok");
    lat = 1;

    //------------------------------------------------ 10 noisy metric
    banner("T10 noisy metric (+-800 LSB)");
    noise = 800; h_opt = hcode + 40;
    wait_unlock(200000); wait_relock_or_fail(400000);
    check(lock == 1, "re-lock under noise");
    noise = 0;

    //------------------------------------------------ 9 enable toggle
    banner("T9  enable low / high");
    h_before = hcode; enable = 0; nclk(50);
    check(hcode == h_before, "heater HELD while disabled");
    check(lock == 0, "lock cleared while disabled");
    enable = 1; wait_lock(20000);
    check(lock == 1, "re-locks after enable rises");

    //------------------------------------------------ 8 reset mid-flight
    banner("T8  async reset mid-operation");
    h_opt = hcode + 60; nclk(80);        // force a campaign in progress
    rst_n = 0; nclk(3);
    check(hcode == 512, "reset restores HCODE_RST");
    check(lock == 0 && act == 2'b00 && sat == 0, "reset clears lock/action/sat");
    check(relock_fail == 0 && err_to == 0, "reset clears flags");
    rst_n = 1; h_opt = 512; nclk(2);
    wait_lock(20000);
    check(lock == 1, "operational again after reset");

    //------------------------------------------------ 11 sensor timeout
    banner("T11 metric_valid timeout");
    h_before = hcode; sensor_dead = 1; h_opt = 512 + 60;
    nclk(4000);
    check(err_to == 1, "err_timeout asserted");
    check(hcode == h_before, "heater_code untouched on timeout");
    sensor_dead = 0; h_opt = hcode;
    wait_lock(40000);
    check(lock == 1 && err_to == 0, "recovers after sensor returns");

    //------------------------------------------------ 6/7 saturation
    banner("T6/T7  heater code saturation (probe clamped -> forced HOLD)");
    // both saturation DUTs are locked at 40000; drop the metric so the
    // watchdog trips and a probe campaign runs against the range limit
    s_drift = 1; nclk(6000);
    check(s0_sat == 1, "MIN-side: sat asserted when probe clamps at HCODE_MIN");
    check(s0_h <= 8,   "MIN-side: heater stays pinned near HCODE_MIN");
    check(s0_act == 2'b00, "MIN-side: forced HOLD (asymmetric probe)");
    check(s1_sat == 1, "MAX-side: sat asserted when probe clamps at HCODE_MAX");
    check(s1_h >= 1015,"MAX-side: heater stays pinned near HCODE_MAX");
    check(s1_act == 2'b00, "MAX-side: forced HOLD (asymmetric probe)");

    //=========================================================================
    // T12-T14  measurement timeout INSIDE a probe / verify state
    //-------------------------------------------------------------------------
    // Regression for the re-reference hazard.  On timeout the controller must
    // not leave the heater parked on a TEMPORARY code (+-PROBE_DELTA, or an
    // unverified correction): S_IDLE would latch that code as the new h_base
    // and S_BASE_WAIT would then re-latch m_lock against a knowingly detuned
    // operating point, clearing err_timeout on the way.
    //
    // Scope note: a timeout during ORDINARY MONITORING (S_WATCH_WAIT) still
    // returns to S_IDLE and re-calibrates.  That is existing intended
    // behaviour and is covered by T11 - the heater is already at h_base
    // there, so no temporary code can be adopted.  T12-T14 cover only the
    // probe/verify paths, where a temporary code IS applied.
    //=========================================================================

    //--------------------------------------- 12 timeout during +Delta probe
    banner("T12 timeout during +Delta probe (S_PLUS_WAIT)");
    sensor_dead = 0; lat = 1; noise = 0; peak = PEAK0;
    enable = 0; nclk(20); h_opt = hcode; enable = 1; nclk(50);
    wait_lock(40000);
    check(lock == 1, "T12 healthy lock established before the test");
    saw_base_req = 1'b0; arm_base_watch = 1'b1;

    h_opt = hcode + 60;                       // provoke a correction campaign
    wait_state(5'd7, 200000);                 // S_PLUS_SETTLE: +Delta applied
    hbase_before  = dut.h_base;               // campaign base is valid here
    m_lock_before = dut.m_lock;
    sensor_dead   = 1;                        // sensor dies before S_PLUS_REQ
    nclk(3);
    hcode_at_probe = hcode;
    nclk(T_TIMEOUT + 60);                     // let S_PLUS_WAIT time out

    $display("   h_base=%0d  probe=%0d  heater_after=%0d  m_lock=%0d/%0d",
             hbase_before, hcode_at_probe, hcode, m_lock_before, dut.m_lock);
    check(hcode_at_probe == hbase_before + 8, "T12 +Delta probe code was applied");
    check(err_to == 1, "T12 err_timeout asserted");
    check(lock == 0,   "T12 lock deasserted on timeout");
    check(hcode == hbase_before,       "T12 heater RESTORED to h_base");
    check(dut.h_base == hbase_before,  "T12 h_base not re-referenced to probe code");
    check(dut.m_lock == m_lock_before, "T12 m_lock preserved during timeout");
    check(saw_base_req == 0,           "T12 no automatic re-calibration from probe point");

    // Invariant that must survive whatever happens next: the probe code must
    // never become the reference, even after the controller resumes.
    sensor_dead = 0; nclk(3000);
    check(dut.h_base != hbase_before + 8, "T12 probe code never adopted as h_base");
    arm_base_watch = 1'b0;

    //--------------------------------------- 13 timeout during -Delta probe
    banner("T13 timeout during -Delta probe (S_MINUS_WAIT)");
    sensor_dead = 0;
    enable = 0; nclk(20); h_opt = hcode; enable = 1; nclk(50);
    wait_lock(40000);
    check(lock == 1, "T13 healthy lock established before the test");
    saw_base_req = 1'b0; arm_base_watch = 1'b1;

    h_opt = hcode + 60;
    wait_state(5'd10, 200000);                // S_MINUS_SETTLE: -Delta applied
    hbase_before  = dut.h_base;
    m_lock_before = dut.m_lock;
    sensor_dead   = 1;
    nclk(3);
    hcode_at_probe = hcode;
    nclk(T_TIMEOUT + 60);

    $display("   h_base=%0d  probe=%0d  heater_after=%0d  m_lock=%0d/%0d",
             hbase_before, hcode_at_probe, hcode, m_lock_before, dut.m_lock);
    check(hcode_at_probe == hbase_before - 8, "T13 -Delta probe code was applied");
    check(err_to == 1, "T13 err_timeout asserted");
    check(lock == 0,   "T13 lock deasserted on timeout");
    check(hcode == hbase_before,       "T13 heater RESTORED to h_base");
    check(dut.h_base == hbase_before,  "T13 h_base not re-referenced to probe code");
    check(dut.m_lock == m_lock_before, "T13 m_lock preserved during timeout");
    check(saw_base_req == 0,           "T13 no automatic re-calibration from probe point");
    sensor_dead = 0; nclk(3000);
    check(dut.h_base != hbase_before - 8, "T13 probe code never adopted as h_base");
    arm_base_watch = 1'b0;

    //------------------------------------------- 14 timeout during VERIFY
    banner("T14 timeout during VERIFY (S_VERIFY_WAIT)");
    sensor_dead = 0;
    enable = 0; nclk(20); h_opt = hcode; enable = 1; nclk(50);
    wait_lock(40000);
    check(lock == 1, "T14 healthy lock established before the test");
    saw_base_req = 1'b0; arm_base_watch = 1'b1;

    h_opt = hcode + 60;
    wait_state(5'd14, 200000);                // S_CORR_SETTLE: correction applied
    hbase_before  = dut.h_base;
    m_lock_before = dut.m_lock;
    sensor_dead   = 1;                        // dies before S_VERIFY_REQ
    nclk(3);
    hcode_at_probe = hcode;
    nclk(T_TIMEOUT + 60);                     // let S_VERIFY_WAIT time out

    $display("   h_base=%0d  corr=%0d  heater_after=%0d  m_lock=%0d/%0d",
             hbase_before, hcode_at_probe, hcode, m_lock_before, dut.m_lock);
    check(hcode_at_probe != hbase_before, "T14 an unverified correction was applied");
    check(err_to == 1, "T14 err_timeout asserted");
    check(lock == 0,   "T14 lock deasserted on timeout");
    check(hcode == hbase_before,       "T14 heater RESTORED to h_base (correction undone)");
    check(dut.h_base == hbase_before,  "T14 h_base not re-referenced to correction code");
    check(dut.m_lock == m_lock_before, "T14 m_lock preserved during timeout");
    check(saw_base_req == 0,           "T14 no automatic re-calibration from correction point");
    sensor_dead = 0; nclk(3000);
    check(dut.h_base != hcode_at_probe, "T14 correction code never adopted as h_base");
    arm_base_watch = 1'b0;

    //-------------------------------------------------------------- report
    $display("\n############################################");
    $display("  PASS = %0d    FAIL = %0d", n_pass, n_fail);
    if (n_fail == 0) $display("  RESULT: ALL TESTS PASSED");
    else             $display("  RESULT: *** %0d FAILURE(S) ***", n_fail);
    $display("############################################\n");
    $finish;
  end

  initial begin
    #20_000_000;
    $display("\n*** GLOBAL TIMEOUT - simulation did not finish ***");
    $display("  PASS = %0d    FAIL = %0d  (incomplete)", n_pass, n_fail);
    $finish;
  end

  initial if ($test$plusargs("dump")) begin
    $dumpfile("sim/tb.vcd"); $dumpvars(0, tb_mrr_tcu_ctrl);
  end
endmodule
