`timescale 1ns/1ps
//============================================================================
// tb_mrr_tcu_phase3.v  -  Phase-3 integrated closed-loop testbench
//----------------------------------------------------------------------------
// Drives rtl/mrr_tcu_phase3_top.v (= UNMODIFIED Phase-2B core + the new
// mrr_dither_probe) with the Phase-2B behavioural plant EXTENDED by a
// first-order heater:
//
//   heater_code -> [first-order thermal lag tau_h] -> h_therm
//               -> detuning vs h_opt -> Lorentzian eye amplitude
//               -> sampled NRZ levels + Gaussian noise
//               -> cmp_lo / cmp_hi against the engine's own thresholds
//               -> metric engine -> metric_value -> controller -> heater_code
//                                                -> dither probe -> drift_*
//
// The plant is byte-for-byte the Phase-2B plant when tau_h_clk == 0 and
// dith_en == 0, which is how scenario M1 proves the Phase-2B regression is
// preserved THROUGH this wrapper rather than merely re-run beside it.
//
// SCOPE OF WHAT IS VERIFIED HERE
//   Phase-3 as built is an OBSERVER.  mrr_dither_probe REPORTS drift via
//   drift_valid / drift_dir / drift_mag; nothing feeds that back into the
//   controller, because closing the loop would require editing the frozen
//   mrr_tcu_ctrl.v.  Automatic actuation on drift_valid is a PHASE-4 item and
//   is NOT implemented or claimed here.
//
// CLAIM SCOPE (unchanged from the accepted behavioural study)
//   Phase-3 SUBSTANTIALLY RELAXES the tau_amp dependence over the tested
//   behavioural-model range, provided the heater can follow the selected
//   dither cadence.  It does NOT eliminate it.  Design condition:
//                      tau_heater  <=  NDWELL  <=  tau_amp
//   Scenario M3c deliberately VIOLATES the left inequality and shows the
//   detection collapsing, so the condition is demonstrated, not assumed.
//
// NOTE: the thermal lag is the Euler discretisation h += (cmd - h)/tau_h_clk,
// not 1-exp(-1/tau), to stay inside Verilog-2001 (no $exp).  For tau_h_clk in
// the thousands the two are indistinguishable.
//
// ALL TIMING PARAMETERS BELOW ARE SIMULATION-ONLY.  See the Phase-2B SCALING
// note; this TB reuses that scaling unchanged and adds DECIDE_THR to it.
//
// Verilog-2001 only (no SystemVerilog) so QuestaSim, VCS and Icarus compile
// byte-identical sources.
//============================================================================

// Icarus substitutes macro parameters inside string literals, so parameter
// names are underscore-suffixed to stay collision-proof on all three tools.
`define CHK(c_,m_)     begin if (c_) begin npass=npass+1; $display("  PASS  %s",m_); end \
                        else begin nfail=nfail+1; $display("  FAIL  %s",m_); end end
`define CHKE(g_,e_,m_) begin if ((g_)===(e_)) begin npass=npass+1; $display("  PASS  %s",m_); end \
                        else begin nfail=nfail+1; $display("  FAIL  %s   got=%0d exp=%0d",m_,g_,e_); end end

module tb_mrr_tcu_phase3;

  //=========================================================================
  //  SCALING  -  SIMULATION-ONLY, inherited from tb_mrr_tcu_phase2 unchanged
  //=========================================================================
  localparam integer METRIC_W    = 16;
  localparam integer HCODE_W     = 10;
  localparam integer HCODE_RST   = 512;
  localparam integer HCODE_MIN   = 0;
  localparam integer HCODE_MAX   = 1023;
  localparam integer AMP_W       = 10;
  localparam integer NS_LOG2     = 12;
  localparam integer NS          = (1 << NS_LOG2);     // 4096
  localparam integer METRIC_GAIN = 12;
  localparam integer MAX_LATENCY = 12288;              // 3 * Ns
  localparam integer T_SETTLE    = 250;
  localparam integer T_WATCH     = 1250;
  localparam integer T_TIMEOUT   = 16384;              // 4 * Ns
  localparam integer AVG_N_LOG2  = 4;
  localparam integer PROBE_DELTA = 8;
  localparam integer CORR_STEP   = 4;
  localparam integer CORR_MAX    = 16;
  localparam integer METRIC_FULL = 65535;
  localparam integer CAMP_LO     = 7;
  localparam integer CAMP_HI     = 16;

  // ---- Phase-3, also SIMULATION-ONLY ----
  //  One metric response ~= Ns = 4096 clk at samp_div = 1; outside a campaign
  //  the watchdog cadence puts them ~5400 clk apart.
  //
  //  OPERATING POINT CHOSEN FROM MEASUREMENT, not from the behavioural study.
  //  The behavioural study recommended DITHER_AMP = 2 and a long accumulation.
  //  In RTL that FAILS: the dither's own metric excursion trips the Phase-1
  //  relative watchdog, and the resulting campaign gates the probe and discards
  //  its partial block, so a long decision never completes.  Measured |D| over
  //  a slow ramp (quiet-window noise floor vs drift signal):
  //
  //    DITHER_AMP ndwell nblk | quiet max|D| | drift max|D| | separation
  //        1        1     1   |     1236     |     5412     |   4.4x
  //        1        2     1   |      984     |    12108     |  12.3x   <== used
  //        1        4     1   |     1092     |    13536     |  12.4x
  //        2        1     1   |     1236     |     4932     |   4.0x
  //
  //  DITHER_AMP = 2 bought no measured |D| over DITHER_AMP = 1 while doubling
  //  the link perturbation and the watchdog interference, so DITHER_AMP = 1.
  //  DECIDE_THR = 3000 sits ~3x above the measured quiet-window maximum and
  //  ~4x below the drift signal.
  localparam integer DITH_W      = 5;
  localparam integer DITHER_AMP  = 1;
  localparam integer ACC_W       = 32;
  localparam integer DECIDE_THR  = 3000;
  localparam integer NDWELL_SIM  = 2;
  localparam integer NBLK_SIM    = 1;

  localparam [4:0] ST_IDLE = 5'd0, ST_BASE_WAIT = 5'd3;

  integer npass, nfail;

  //=========================================================================
  //  DUT
  //=========================================================================
  reg  clk, rst_n, enable;
  reg  samp_valid, cmp_lo, cmp_hi;
  reg  [AMP_W-1:0] amp_est, ctr_est;
  reg  dith_en, rand_en;
  reg  [7:0] ndwell, nblk;

  wire [HCODE_W-1:0] heater_code, heater_code_core;
  wire lock, sat, relock_fail, err_timeout, metric_degenerate;
  wire [1:0] action;
  wire [4:0] state_o;
  wire campaign_active, norm_frozen;
  wire [AMP_W:0] thr_lo, thr_hi;
  wire measure_req, metric_valid, metric_busy, metric_timeout, metric_sat;
  wire [METRIC_W-1:0] metric_value;
  wire [NS_LOG2:0] e_count, n_samp;
  wire signed [DITH_W-1:0] dith_offset;
  wire drift_valid, drift_dir, dith_active, dith_blk_pol, dith_acc_sat;
  wire [ACC_W-1:0] drift_mag;
  wire [1:0] dith_phase;

  mrr_tcu_phase3_top #(
    .METRIC_W(METRIC_W), .HCODE_W(HCODE_W), .HCODE_RST(HCODE_RST),
    .HCODE_MIN(HCODE_MIN), .HCODE_MAX(HCODE_MAX),
    .PROBE_DELTA(PROBE_DELTA), .CORR_STEP(CORR_STEP),
    .AVG_N_LOG2(AVG_N_LOG2), .CORR_MAX(CORR_MAX),
    .T_SETTLE(T_SETTLE), .T_WATCH(T_WATCH), .T_TIMEOUT(T_TIMEOUT),
    .NS_LOG2(NS_LOG2), .AMP_W(AMP_W), .ALPHA_NUM(8),
    .METRIC_GAIN(METRIC_GAIN), .MAX_LATENCY(MAX_LATENCY),
    .CAMP_LO(CAMP_LO), .CAMP_HI(CAMP_HI),
    .DITH_W(DITH_W), .DITHER_AMP(DITHER_AMP), .ACC_W(ACC_W),
    .DECIDE_THR(DECIDE_THR)
  ) dut (
    .clk(clk), .rst_n(rst_n), .enable(enable),
    .samp_valid(samp_valid), .cmp_lo(cmp_lo), .cmp_hi(cmp_hi),
    .amp_est(amp_est), .ctr_est(ctr_est),
    .dith_en(dith_en), .ndwell(ndwell), .nblk(nblk), .rand_en(rand_en),
    .heater_code(heater_code), .heater_code_core(heater_code_core),
    .lock(lock), .action(action), .sat(sat),
    .relock_fail(relock_fail), .err_timeout(err_timeout),
    .metric_degenerate(metric_degenerate), .state_o(state_o),
    .campaign_active(campaign_active), .norm_frozen(norm_frozen),
    .thr_lo(thr_lo), .thr_hi(thr_hi),
    .measure_req_o(measure_req), .metric_valid_o(metric_valid),
    .metric_value_o(metric_value), .metric_busy_o(metric_busy),
    .metric_timeout_o(metric_timeout), .metric_saturated_o(metric_sat),
    .e_count_o(e_count), .n_samp_o(n_samp),
    .dith_offset(dith_offset), .drift_valid(drift_valid),
    .drift_dir(drift_dir), .drift_mag(drift_mag),
    .dith_active(dith_active), .dith_phase(dith_phase),
    .dith_blk_pol(dith_blk_pol), .dith_acc_sat(dith_acc_sat)
  );

  //=========================================================================
  //  CLAMP INSTANCE
  //  A second wrapper whose core heater code is PINNED (HCODE_MIN == HCODE_MAX
  //  == HCODE_RST == 512).  Both wrapper clamps therefore engage every block:
  //  the + dither asks for 513 and the - dither for 511, and both must be
  //  clamped to 512.  Driving the main DUT's core to a rail through the control
  //  loop would take hundreds of campaigns, so this is the only practical way
  //  to exercise the clamp arithmetic itself rather than assume it.
  //=========================================================================
  localparam integer RAIL = 512;
  reg  r_rst_n, r_en, r_sv, r_lo, r_hi;
  reg  [AMP_W-1:0] r_amp, r_ctr;
  wire [HCODE_W-1:0] r_hc, r_hcc;
  wire [AMP_W:0] r_tlo, r_thi;
  wire signed [DITH_W-1:0] r_doff;
  wire r_lock, r_mvl;
  real r_lvl;
  integer r_seed;

  mrr_tcu_phase3_top #(
    .METRIC_W(METRIC_W), .HCODE_W(HCODE_W), .HCODE_RST(RAIL),
    .HCODE_MIN(RAIL), .HCODE_MAX(RAIL),
    .PROBE_DELTA(PROBE_DELTA), .CORR_STEP(CORR_STEP),
    .AVG_N_LOG2(AVG_N_LOG2), .CORR_MAX(CORR_MAX),
    .T_SETTLE(T_SETTLE), .T_WATCH(T_WATCH), .T_TIMEOUT(T_TIMEOUT),
    .NS_LOG2(NS_LOG2), .AMP_W(AMP_W), .ALPHA_NUM(8),
    .METRIC_GAIN(METRIC_GAIN), .MAX_LATENCY(MAX_LATENCY),
    .CAMP_LO(CAMP_LO), .CAMP_HI(CAMP_HI),
    .DITH_W(DITH_W), .DITHER_AMP(DITHER_AMP), .ACC_W(ACC_W),
    .DECIDE_THR(DECIDE_THR)
  ) dutr (
    .clk(clk), .rst_n(r_rst_n), .enable(r_en),
    .samp_valid(r_sv), .cmp_lo(r_lo), .cmp_hi(r_hi),
    .amp_est(r_amp), .ctr_est(r_ctr),
    .dith_en(1'b1), .ndwell(NDWELL_SIM[7:0]), .nblk(NBLK_SIM[7:0]),
    .rand_en(1'b1),
    .heater_code(r_hc), .heater_code_core(r_hcc),
    .lock(r_lock), .action(), .sat(), .relock_fail(), .err_timeout(),
    .metric_degenerate(), .state_o(),
    .campaign_active(), .norm_frozen(), .thr_lo(r_tlo), .thr_hi(r_thi),
    .measure_req_o(), .metric_valid_o(r_mvl), .metric_value_o(),
    .metric_busy_o(), .metric_timeout_o(), .metric_saturated_o(),
    .e_count_o(), .n_samp_o(),
    .dith_offset(r_doff), .drift_valid(), .drift_dir(), .drift_mag(),
    .dith_active(), .dith_phase(), .dith_blk_pol(), .dith_acc_sat()
  );

  // pinned plant: the ring sits exactly at the rail, so the amplitude is
  // constant and amp_est needs no adaptation.
  reg r_clamp_err, r_dith_seen;
  always @(negedge clk) begin
    if (!r_rst_n) begin
      r_sv = 1'b0; r_lo = 1'b0; r_hi = 1'b0;
    end else begin
      r_lvl = (($dist_uniform(r_seed,0,1) == 1) ? (512.0 + 200.0) : (512.0 - 200.0))
              + $itor($dist_normal(r_seed, 0, 28));
      r_lo = (r_lvl > $itor(r_tlo));
      r_hi = (r_lvl > $itor(r_thi));
      r_sv = 1'b1;
    end
  end
  always @(posedge clk) if (r_rst_n) begin
    if (r_hc !== RAIL[HCODE_W-1:0]) r_clamp_err <= 1'b1;
    if (r_doff !== {DITH_W{1'b0}})  r_dith_seen <= 1'b1;
  end

  initial clk = 1'b0;
  always #5 clk = ~clk;

  //=========================================================================
  //  BEHAVIOURAL PLANT  (Phase-2B plant + first-order heater)
  //=========================================================================
  real    h_opt;          // thermal optimum, heater codes
  real    h_therm;        // ACTUAL ring temperature, heater codes (lagged)
  real    tau_h_clk;      // heater time constant in clk; 0 => instantaneous
  real    hw_codes;       // ring half-width, heater codes
  real    a0_codes;       // eye amplitude at resonance, DAC codes
  real    k_opt;          // optical amplitude scale (1.0 = nominal)
  real    c0_codes;       // nominal eye centre, DAC codes
  real    dc_off;         // DC centre offset, DAC codes
  real    k_ramp;         // optical scale change per clk (linear ramp)
  real    drift_rate;     // h_opt change per clk (slow thermal drift)
  real    tone_amp;       // optical tone locked to the chop fundamental
  integer sigma_codes;    // sample noise sigma, DAC codes
  integer samp_div;       // clocks per samp_valid (1 = every cycle)
  integer force_starve;   // 1 => withhold samp_valid entirely
  integer adapt_en;       // 1 => amp_est/ctr_est track outside campaigns
  integer adapt_div;      // clocks per 1-code adaptation step
  integer seed;
  integer samp_phase, adapt_cnt;
  real    lvl, k_eff;

  // Verilog-2001 requires at least one function input, hence the unused arg.
  function real amp_true;
    input integer dmy_;
    real x;
    begin
      x = (h_therm - h_opt) / hw_codes;
      amp_true = k_eff * a0_codes / (1.0 + x * x);
    end
  endfunction

  function real ctr_true;
    input integer dmy_;
    begin ctr_true = c0_codes + dc_off; end
  endfunction

  function real sample_level;
    input integer dmy_;
    real a, c, m;
    begin
      a = amp_true(0);
      c = ctr_true(0);
      m = ($dist_uniform(seed, 0, 1) == 1) ? (c + a / 2.0) : (c - a / 2.0);
      sample_level = m + $itor($dist_normal(seed, 0, sigma_codes));
    end
  endfunction

  // --- thermal plant + optical environment, updated every clk ------------
  always @(negedge clk) begin
    if (!rst_n) begin
      h_therm = $itor(heater_code);
    end else begin
      // first-order heater: tau_h_clk == 0 reproduces the Phase-2B plant
      if (tau_h_clk <= 0.0) h_therm = $itor(heater_code);
      else h_therm = h_therm + ($itor(heater_code) - h_therm) / tau_h_clk;
      // slow thermal drift of the resonance
      if (drift_rate != 0.0) h_opt = h_opt + drift_rate;
      // slow linear optical ramp
      if (k_ramp != 0.0) k_opt = k_opt + k_ramp;
    end
    // optical tone deliberately LOCKED to the chop fundamental: the worst case
    // for a fixed chop, and the thing block randomisation has to defeat.
    if (tone_amp != 0.0)
      k_eff = k_opt + (((dith_phase == 2'd0) || (dith_phase == 2'd3))
                        ? tone_amp : -tone_amp);
    else
      k_eff = k_opt;
  end

  // --- sample generator ---------------------------------------------------
  always @(negedge clk) begin
    if (!rst_n) begin
      samp_valid = 1'b0; cmp_lo = 1'b0; cmp_hi = 1'b0; samp_phase = 0;
    end else begin
      samp_phase = samp_phase + 1;
      if ((force_starve == 0) && ((samp_phase % samp_div) == 0)) begin
        lvl    = sample_level(0);
        cmp_lo = (lvl >  $itor(thr_lo));
        cmp_hi = (lvl >  $itor(thr_hi));
        samp_valid = 1'b1;
      end else begin
        samp_valid = 1'b0;
      end
    end
  end

  // --- front-end normalisation estimator: tracks ONLY outside campaigns ---
  //     This is the tau_amp that hides slow drift from the Phase-2B watchdog.
  always @(negedge clk) begin
    if (!rst_n) begin
      adapt_cnt = 0;
    end else if (adapt_en == 1 && campaign_active == 1'b0) begin
      adapt_cnt = adapt_cnt + 1;
      if (adapt_cnt >= adapt_div) begin
        adapt_cnt = 0;
        if (amp_est < $rtoi(amp_true(0))) amp_est = amp_est + 1'b1;
        else if (amp_est > $rtoi(amp_true(0))) amp_est = amp_est - 1'b1;
        if (ctr_est < $rtoi(ctr_true(0))) ctr_est = ctr_est + 1'b1;
        else if (ctr_est > $rtoi(ctr_true(0))) ctr_est = ctr_est - 1'b1;
      end
    end
  end

  //=========================================================================
  //  MONITORS
  //=========================================================================
  integer n_camp, n_dv, n_dv_raise, n_dv_lower, n_resp;
  integer m_min, m_max;         // metric excursion OUTSIDE campaigns
  integer last_mag;
  reg     last_dir;
  reg     camp_q;
  // whole-run invariant violation flags
  reg err_dith_range, err_hc_range, err_dith_in_camp, err_dv_in_camp;
  reg err_core_mismatch;      // armed only while dith_en == 0
  reg arm_core_check;
  reg [ACC_W-1:0] mag_tmp;

  integer hsum;
  always @(posedge clk) begin
    if (!rst_n) begin
      n_camp=0; n_dv=0; n_dv_raise=0; n_dv_lower=0; n_resp=0;
      camp_q=1'b0;
    end else begin
      if (campaign_active && !camp_q) n_camp <= n_camp + 1;
      camp_q <= campaign_active;
      if (metric_valid) begin
        n_resp <= n_resp + 1;
        if (!campaign_active) begin
          if (metric_value < m_min) m_min <= metric_value;
          if (metric_value > m_max) m_max <= metric_value;
        end
      end
      if (drift_valid) begin
        n_dv <= n_dv + 1;
        last_dir <= drift_dir;
        last_mag <= drift_mag;
        if (drift_dir) n_dv_raise <= n_dv_raise + 1;
        else           n_dv_lower <= n_dv_lower + 1;
      end
      //---- Z invariants, checked every clock of the whole run -------------
      hsum = $signed({1'b0, heater_code}) - $signed({1'b0, heater_code_core});
      if (hsum > DITHER_AMP || hsum < -DITHER_AMP) err_dith_range <= 1'b1;
      if (heater_code > HCODE_MAX || heater_code < HCODE_MIN) err_hc_range <= 1'b1;
      if (campaign_active && (dith_offset !== {DITH_W{1'b0}})) err_dith_in_camp <= 1'b1;
      if (campaign_active && drift_valid) err_dv_in_camp <= 1'b1;
      if (arm_core_check && (heater_code !== heater_code_core)) err_core_mismatch <= 1'b1;
    end
  end

  //=========================================================================
  //  HELPERS
  //=========================================================================
  task tick; input integer n; integer q;
    begin for (q=0;q<n;q=q+1) @(negedge clk); end endtask

  task clr_counts;
    begin n_camp=0; n_dv=0; n_dv_raise=0; n_dv_lower=0; n_resp=0;
          m_min=METRIC_FULL; m_max=0; end
  endtask

  task plant_reset_defaults;
    begin
      h_opt = 512.0; hw_codes = 40.0; a0_codes = 400.0; k_opt = 1.0;
      c0_codes = 512.0; dc_off = 0.0; k_ramp = 0.0;
      sigma_codes = 28; samp_div = 1; force_starve = 0;
      adapt_en = 1; adapt_div = 2048; seed = 20261003;
      tau_h_clk = 0.0; drift_rate = 0.0; tone_amp = 0.0;
      h_therm = 512.0; k_eff = 1.0;
    end
  endtask

  task do_reset;
    begin
      rst_n = 1'b0; enable = 1'b0;
      plant_reset_defaults;
      dith_en = 1'b0; rand_en = 1'b1;
      ndwell = NDWELL_SIM[7:0]; nblk = NBLK_SIM[7:0];
      amp_est = a0_codes; ctr_est = c0_codes;
      err_dith_range=1'b0; err_hc_range=1'b0; err_dith_in_camp=1'b0;
      err_dv_in_camp=1'b0; err_core_mismatch=1'b0; arm_core_check=1'b0;
      samp_phase=0; adapt_cnt=0; last_dir=1'b0; last_mag=0;
      m_min=METRIC_FULL; m_max=0;
      tick(6);
      rst_n = 1'b1; tick(2); clr_counts;
      enable = 1'b1;
    end
  endtask

  task wait_lock; input integer n; integer q; begin
    q=0; while (q<n && lock !== 1'b1) begin @(negedge clk); q=q+1; end
  end endtask

  task wait_campaign_end; input integer n; integer q; begin
    q=0; while (q<n && campaign_active === 1'b1) begin @(negedge clk); q=q+1; end
  end endtask

  // Wait until the control loop has been campaign-free for q_ clocks, so a
  // convergence or probe-state check is not taken mid-correction.
  task settle; input integer q_; input integer lim_; integer c_, w_;
    begin
      c_ = 0; w_ = 0;
      while (w_ < lim_ && c_ < q_) begin
        @(negedge clk); w_ = w_ + 1;
        if (campaign_active) c_ = 0; else c_ = c_ + 1;
      end
    end
  endtask

  function integer herr;   // |h_therm - h_opt| in codes
    input integer dmy_;
    begin herr = $rtoi((h_therm > h_opt) ? (h_therm - h_opt) : (h_opt - h_therm)); end
  endfunction

  task banner; input [8*72-1:0] nm_; begin
    $display("");
    $display("----------------------------------------------------------------");
    $display("%0s", nm_);
  end endtask

  integer i;

  //=========================================================================
  //  SCENARIOS
  //=========================================================================
  initial begin
    npass = 0; nfail = 0;
    $display("");
    $display("================================================================");
    $display(" tb_mrr_tcu_phase3  -  Phase-3 integrated closed-loop regression");
    $display("   DUT: mrr_tcu_phase3_top (Phase-2B core UNMODIFIED + probe)");
    $display("   NDWELL=%0d  NBLK=%0d  DITHER_AMP=%0d  DECIDE_THR=%0d",
             NDWELL_SIM, NBLK_SIM, DITHER_AMP, DECIDE_THR);
    $display("================================================================");

    //=====================================================================
    // M1  Phase-2B equivalence: dith_en = 0 must be bit-identical
    //=====================================================================
    banner("[M1] dith_en=0 : Phase-2B behaviour preserved through the wrapper");
    do_reset;
    dith_en = 1'b0; arm_core_check = 1'b1;   // continuous equivalence monitor
    wait_lock(40*NS);
    `CHK(lock === 1'b1, "M1.1 lock acquired with the dither disabled")
    h_opt = 524.0;                            // the Phase-2B [B] step drift
    tick(2*NS);
    settle(6*NS, 400*NS);                     // several campaigns may be needed
    `CHK(n_camp > 0,  "M1.2 step drift still triggers the Phase-2B watchdog")
    `CHK(herr(0) <= CORR_STEP,
         "M1.3 heater still converges to within one CORR_STEP of h_opt")
    `CHK(err_core_mismatch === 1'b0,
         "M1.4 heater_code === heater_code_core at EVERY clock (bit-identical)")
    `CHK(dith_offset === {DITH_W{1'b0}}, "M1.5 dith_offset held at zero")
    `CHKE(n_dv, 0, "M1.6 no drift decision issued while the probe is disabled")
    arm_core_check = 1'b0;

    //=====================================================================
    // M2  fast step drift with the dither ON: Phase-3 must not interfere
    //=====================================================================
    banner("[M2] dith_en=1 : fast step drift, Phase-2B path must still work");
    do_reset;
    dith_en = 1'b1; tau_h_clk = 512.0;
    wait_lock(40*NS);
    `CHK(lock === 1'b1, "M2.1 lock acquired with the dither running")
    clr_counts;
    h_opt = 524.0;
    tick(2*NS);
    settle(6*NS, 400*NS);
    `CHK(n_camp > 0, "M2.2 watchdog still trips on a fast step with dither on")
    `CHK(herr(0) <= CORR_STEP + DITHER_AMP,
         "M2.3 heater converges to within CORR_STEP + DITHER_AMP of h_opt")
    `CHK(err_dith_range === 1'b0,
         "M2.4 |heater_code - heater_code_core| never exceeded DITHER_AMP")

    //=====================================================================
    // M3  THE CORE CLAIM: a slow ramp Phase-2B MISSES, Phase-3 detects
    //=====================================================================
    banner("[M3a] slow ramp, dither OFF : Phase-2B is BLIND (control case)");
    do_reset;
    dith_en = 1'b0;
    wait_lock(40*NS);
    clr_counts;
    // 0.0001 code/clk = 0.41 code per metric response.  The estimator slews
    // 2 codes/response, so it normalises this away and the relative watchdog
    // never sees it.  This is the Phase-2B blind spot, reproduced in RTL.
    drift_rate = 0.0001;
    tick(40*NS);
    drift_rate = 0.0;
    $display("        h_opt drifted 512 -> %0d, |h_therm-h_opt| = %0d codes",
             $rtoi(h_opt), herr(0));
    `CHK(herr(0) >= 8,
         "M3a.1 the ramp really did open a >=8-code detuning")
    `CHKE(n_camp, 0,
         "M3a.2 Phase-2B watchdog NEVER tripped: the drift is invisible to it")
    `CHKE(n_dv, 0, "M3a.3 no drift decision (probe disabled)")

    banner("[M3b] same slow ramp, dither ON : Phase-3 DETECTS it");
    do_reset;
    dith_en = 1'b1; rand_en = 1'b1; tau_h_clk = 256.0;
    wait_lock(40*NS);
    settle(4*NS, 200*NS);
    clr_counts;
    drift_rate = 0.0001;
    tick(40*NS);
    drift_rate = 0.0;
    $display("        h_opt drifted 512 -> %0d, |h_therm-h_opt| = %0d codes",
             $rtoi(h_opt), herr(0));
    $display("        campaigns=%0d responses=%0d  decisions=%0d (raise=%0d lower=%0d) last |D|=%0d",
             n_camp, n_resp, n_dv, n_dv_raise, n_dv_lower, last_mag);
    `CHK(n_dv > 0,
         "M3b.1 Phase-3 issued a drift decision the Phase-2B watchdog missed")
    `CHK(last_dir === 1'b1,
         "M3b.2 h_opt rose above the heater -> drift_dir = RAISE (correct sign)")
    `CHK(n_dv_raise > 0 && n_dv_lower == 0,
         "M3b.3 every decision pointed the same, correct way")
    `CHK(last_mag > DECIDE_THR,
         "M3b.4 reported |D| exceeds DECIDE_THR")

    banner("[M3c] DESIGN CONDITION tau_h <= NDWELL : violate it on purpose");
    do_reset;
    dith_en = 1'b1; rand_en = 1'b1;
    // one dwell = NDWELL metric responses ~= 10800 clk.  tau_h = 64*Ns makes
    // tanh(dwell/tau_h) ~= 0.04, i.e. the chop is attenuated ~24x before it
    // reaches the ring, so detection must collapse.  This is the stated limit
    // of the accepted claim, demonstrated rather than assumed.
    tau_h_clk = 64.0*NS;
    wait_lock(40*NS);
    clr_counts;
    drift_rate = 0.0001;
    tick(40*NS);
    drift_rate = 0.0;
    $display("        tau_h = %0d clk (8 responses): decisions = %0d",
             $rtoi(tau_h_clk), n_dv);
    `CHK(n_dv == 0,
         "M3c.1 tau_h >> NDWELL: dither is filtered out, detection collapses")
    `CHK(n_resp > 4*NDWELL_SIM*NBLK_SIM,
         "M3c.2 responses still flowed: the collapse is FILTERING, not starvation")

    //=====================================================================
    // M4  opposite-direction slow ramp
    //=====================================================================
    banner("[M4] slow ramp DOWNWARD : drift_dir must flip");
    do_reset;
    dith_en = 1'b1; rand_en = 1'b1; tau_h_clk = 256.0;
    wait_lock(40*NS);
    settle(4*NS, 200*NS);
    clr_counts;
    drift_rate = -0.0001;
    tick(40*NS);
    drift_rate = 0.0;
    $display("        h_opt drifted 512 -> %0d, |h_therm-h_opt| = %0d codes",
             $rtoi(h_opt), herr(0));
    $display("        campaigns=%0d responses=%0d  decisions=%0d (raise=%0d lower=%0d) last |D|=%0d",
             n_camp, n_resp, n_dv, n_dv_raise, n_dv_lower, last_mag);
    `CHK(n_dv > 0,            "M4.1 downward ramp also detected")
    `CHK(last_dir === 1'b0,
         "M4.2 h_opt fell below the heater -> drift_dir = LOWER (correct sign)")
    `CHK(n_dv_lower > 0 && n_dv_raise == 0,
         "M4.3 no decision pointed the wrong way")

    //=====================================================================
    // M5  no drift at the optimum: false-alarm floor
    //=====================================================================
    banner("[M5] at the optimum, no drift : zero false decisions");
    do_reset;
    dith_en = 1'b1; rand_en = 1'b1; tau_h_clk = 256.0;
    wait_lock(40*NS);
    clr_counts;
    tick(60*NS);
    $display("        responses=%0d  false decisions=%0d", n_resp, n_dv);
    `CHKE(n_dv, 0, "M5.1 no false drift decision over the whole quiet window")
    `CHK(n_resp > 8*NBLK_SIM,
         "M5.2 the quiet window really did contain several decision points")
    `CHK(dith_acc_sat === 1'b0, "M5.3 accumulator never saturated")

    //=====================================================================
    // M6  optical interference rejection
    //=====================================================================
    banner("[M6a] linear optical ramp, dither ON : ABBA must cancel it");
    do_reset;
    dith_en = 1'b1; rand_en = 1'b1; tau_h_clk = 256.0;
    wait_lock(40*NS);
    clr_counts;
    k_ramp = -0.0000020;            // ~ -8% optical power over the window
    tick(40*NS);
    k_ramp = 0.0;
    $display("        k_opt ended at %f, decisions = %0d", k_opt, n_dv);
    `CHK(k_opt < 0.95, "M6a.1 the optical ramp really was applied")
    `CHKE(n_dv, 0,
         "M6a.2 a linear optical ramp produces NO drift decision (ABBA cancels)")

    banner("[M6b] chop-coherent tone at the Phase-2B adaptation rate");
    // Tone sizing: dM_tone = G*Ns*phi(0)/(2*sigma)*a0*tone ~= 140000*tone LSB
    // per response.  tone = 0.030 gives 4200 LSB, which trips the 3199 LSB
    // watchdog FIRST and gates the probe.  tone = 0.010 gives ~1400 LSB:
    // invisible to the watchdog, and 8 responses would accumulate coherently to
    // ~11000, far above DECIDE_THR = 3000.
    do_reset;
    dith_en = 1'b1; rand_en = 1'b0;        // FIXED chop: worst case
    tau_h_clk = 256.0;
    wait_lock(40*NS);
    settle(4*NS, 200*NS);
    clr_counts;
    tone_amp = 0.010;
    tick(40*NS);
    $display("        adapt_div=%0d (Phase-2B rate): decisions=%0d |D|=%0d camp=%0d",
             adapt_div, n_dv, last_mag, n_camp);
    // MEASURED RESULT, and NOT what the behavioural study predicted:
    //   at the Phase-2B adaptation rate the normalisation estimator slews
    //   10800/2048 = 5.3 codes per dwell, which EXCEEDS the tone's 4-code
    //   amplitude swing, so the estimator tracks the tone out and the metric
    //   never sees it.  The lock-in blind spot therefore does NOT reproduce
    //   here.  It is real, but conditional on tau_amp - see M6c.
    `CHKE(n_dv, 0,
         "M6b.1 at the Phase-2B adaptation rate the estimator CANCELS the tone")

    banner("[M6c] same tone, SLOW estimator : the blind spot does appear");
    do_reset;
    dith_en = 1'b1; rand_en = 1'b0;
    tau_h_clk = 256.0;
    adapt_div = 65536;                     // tone now OUTSIDE estimator bandwidth
    wait_lock(40*NS);
    settle(4*NS, 200*NS);
    clr_counts;
    tone_amp = 0.010;
    tick(40*NS);
    $display("        adapt_div=%0d (slow): decisions=%0d |D|=%0d camp=%0d",
             adapt_div, n_dv, last_mag, n_camp);
    `CHK(n_dv > 0,
         "M6c.1 SLOW estimator + FIXED chop: the coherent tone fakes a drift")
    `CHK(last_mag > DECIDE_THR,
         "M6c.2 the spurious |D| exceeds DECIDE_THR (it is a real false call)")

    banner("[M6d] same, RANDOMISED chop : NBLK=1 cannot suppress it");
    do_reset;
    dith_en = 1'b1; rand_en = 1'b1;        // randomisation ON
    tau_h_clk = 256.0;
    adapt_div = 65536;
    wait_lock(40*NS);
    settle(4*NS, 200*NS);
    clr_counts;
    tone_amp = 0.010;
    tick(40*NS);
    $display("        randomised, slow estimator: decisions=%0d |D|=%0d",
             n_dv, last_mag);
    // KNOWN LIMITATION, measured here and NOT fixed:
    //   with NBLK = 1 there is one block per decision, so inverting that block
    //   flips the sign of BOTH the applied dither and the demodulation.  |D| is
    //   unchanged and so is the threshold crossing: randomisation randomises the
    //   DIRECTION of the false call but not its RATE.  Useful suppression needs
    //   NBLK >> 1 (the unit TB measures 16x at NBLK = 32), but the watchdog
    //   campaign cadence caps the usable accumulation near one block at this
    //   scaling.  The coherent-tone blind spot is therefore OPEN whenever
    //   tau_amp is long enough for a tone to survive the estimator.
    `CHK(n_dv > 0,
         "M6d.1 KNOWN LIMITATION: at NBLK=1 randomisation does not cut the rate")
    `CHK(last_mag > DECIDE_THR,
         "M6d.2 spurious |D| is as large as with a fixed chop (rate unchanged)")

    //=====================================================================
    // M7  campaign interaction and heater rail
    //=====================================================================
    banner("[M7] campaign interaction and heater clamping");
    do_reset;
    dith_en = 1'b1; rand_en = 1'b1; tau_h_clk = 256.0;
    wait_lock(40*NS);
    clr_counts;
    h_opt = 524.0;                       // force a relock campaign
    // wait for the campaign to start, then inspect the probe inside it
    i = 0;
    while (i < 60*NS && campaign_active !== 1'b1) begin @(negedge clk); i=i+1; end
    `CHK(campaign_active === 1'b1, "M7.1 a relock campaign started")
    `CHK(dith_offset === {DITH_W{1'b0}},
         "M7.2 dither offset is zero INSIDE the campaign")
    `CHK(dith_active === 1'b0, "M7.3 probe reports itself inactive in campaign")
    settle(2*NS, 400*NS);
    `CHK(dith_active === 1'b1, "M7.4 probe resumes after the campaign ends")
    `CHK(err_dith_in_camp === 1'b0,
         "M7.5 dith_offset was zero for EVERY campaign clock of this run")
    `CHK(err_dv_in_camp === 1'b0,
         "M7.6 no drift decision was ever issued inside a campaign")

    // heater rail: exercised on the PINNED clamp instance (see CLAMP INSTANCE)
    banner("[M7] heater rail: core pinned at the rail, clamp must hold it");
    r_rst_n = 1'b0; r_en = 1'b0; r_clamp_err = 1'b0; r_dith_seen = 1'b0;
    r_amp = 400; r_ctr = 512; r_seed = 7771;
    tick(6);
    r_rst_n = 1'b1; tick(2); r_en = 1'b1;
    i = 0;
    while (i < 40*NS && r_lock !== 1'b1) begin @(negedge clk); i = i + 1; end
    `CHK(r_lock === 1'b1, "M7.7 clamp instance locked with its core at the rail")
    tick(20*NS);
    `CHK(r_dith_seen === 1'b1,
         "M7.8 the dither really did request codes outside [HCODE_MIN,HCODE_MAX]")
    `CHK(r_clamp_err === 1'b0,
         "M7.9 BOTH wrapper clamps held the effective code at the rail exactly")
    `CHKE(r_hcc, RAIL, "M7.10 pinned core heater code was never corrupted")
    `CHK(err_hc_range === 1'b0,
         "M7.11 main DUT effective code stayed in [HCODE_MIN,HCODE_MAX] all run")

    //=====================================================================
    // M8  WATCHDOG CO-EXISTENCE  (found in RTL, not predicted behaviourally)
    //     The dither perturbs the SAME metric the relative watchdog decides
    //     on.  At the optimum d(amp)/dh = 0, so a correctly sized dither must
    //     cause NO spurious campaign.  This bounds the link-penalty claim to
    //     what is actually measured, at the optimum, at this scaling.
    //=====================================================================
    banner("[M8] watchdog co-existence: dither must not fake a drift at optimum");
    do_reset;
    dith_en = 1'b1; rand_en = 1'b1; tau_h_clk = 256.0;
    wait_lock(40*NS);
    settle(4*NS, 200*NS);
    clr_counts;
    tick(80*NS);
    $display("        quiet run: campaigns=%0d  responses=%0d  metric[%0d..%0d] swing=%0d",
             n_camp, n_resp, m_min, m_max, m_max - m_min);
    $display("        watchdog threshold = %0d LSB (WD_NUM/2^WD_SHIFT * m_lock)",
             (10*40959)/128);
    `CHKE(n_camp, 0,
         "M8.1 dither alone caused NO spurious watchdog campaign at the optimum")
    `CHKE(n_dv, 0, "M8.2 dither alone caused no false drift decision")
    `CHK(m_max - m_min < (10*40959)/128,
         "M8.3 metric excursion at the optimum stayed below the watchdog threshold")

    //=====================================================================
    //  SUMMARY
    //=====================================================================
    $display("");
    $display("================================================================");
    $display(" RESULT: %0d PASS / %0d FAIL", npass, nfail);
    if (nfail == 0) $display(" TB_STATUS: PASS");
    else            $display(" TB_STATUS: FAIL");
    $display("================================================================");
    $display("");
    $finish;
  end

  initial begin
    #900_000_000;
    $display(" FAIL  watchdog: tb_mrr_tcu_phase3 did not finish");
    $display(" TB_STATUS: FAIL");
    $finish;
  end

endmodule
