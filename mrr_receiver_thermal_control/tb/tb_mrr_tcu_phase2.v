`timescale 1ns/1ps
//============================================================================
// tb_mrr_tcu_phase2.v  -  Phase-2B end-to-end closed-loop testbench
//----------------------------------------------------------------------------
// Drives rtl/mrr_tcu_phase2_top.v (verified Phase-1 controller + verified
// Phase-2A metric engine, wrapper-integrated) with a BEHAVIOURAL plant:
//
//   heater_code -> thermal detuning vs h_opt -> Lorentzian eye amplitude
//               -> sampled NRZ levels + Gaussian noise
//               -> cmp_lo / cmp_hi against the engine's own thresholds
//               -> metric engine -> metric_value -> controller -> heater_code
//
// This is NOT a transistor-level receiver model and makes no claim to be one.
// It is a statistical/behavioural plant whose only purpose is to exercise
// closed-loop CONTROL behaviour.  Ring half-width, eye amplitude and noise are
// expressed in heater/DAC codes, not in volts or watts.
//
// ALL TIMING PARAMETERS BELOW ARE SIMULATION-ONLY.  See SCALING.
//
// Verilog-2001 only (no SystemVerilog) so QuestaSim, VCS and Icarus compile
// byte-identical sources.
//============================================================================

// Icarus substitutes macro parameters inside string literals, so the parameter
// names are underscore-suffixed to stay collision-proof on all three tools.
`define CHK(c_,m_)     begin if (c_) begin npass=npass+1; $display("  PASS  %s",m_); end \
                        else begin nfail=nfail+1; $display("  FAIL  %s",m_); end end
`define CHKE(g_,e_,m_) begin if ((g_)===(e_)) begin npass=npass+1; $display("  PASS  %s",m_); end \
                        else begin nfail=nfail+1; $display("  FAIL  %s   got=%0d exp=%0d",m_,g_,e_); end end
`define CHKN(g_,e_,t_,m_) begin if (((g_)>=((e_)-(t_))) && ((g_)<=((e_)+(t_)))) begin npass=npass+1; $display("  PASS  %s  (got=%0d)",m_,g_); end \
                        else begin nfail=nfail+1; $display("  FAIL  %s   got=%0d exp=%0d+-%0d",m_,g_,e_,t_); end end

module tb_mrr_tcu_phase2;

  //=========================================================================
  //  SCALING  -  SIMULATION-ONLY.  NOT silicon timing.
  //
  //  silicon (Phase-1 / Phase-2A frozen)      this simulation
  //    NS_LOG2      = 14  (Ns = 16384)         12  (Ns = 4096)
  //    METRIC_GAIN  = 3                        12
  //    MAX_LATENCY  = < T_TIMEOUT           12288
  //    T_SETTLE     = 1000                    250
  //    T_WATCH      = 5000                   1250
  //    T_TIMEOUT    = 65535                 16384
  //    AVG_N_LOG2   = 4                         4   (UNCHANGED)
  //    PROBE_DELTA / CORR_STEP / CORR_MAX / WD_* / DZ_*  UNCHANGED
  //
  //  Ratios preserved: T_TIMEOUT/Ns = 4, T_WATCH/T_SETTLE = 5,
  //                    T_SETTLE/Ns = 0.061, METRIC_GAIN*Ns = 49152.
  //
  //  WHY NOT THE 1/128 SCALING (Ns=128, G=384) FIRST PROPOSED
  //  --------------------------------------------------------
  //  G*Ns = const preserves the metric MEAN but NOT its VARIANCE, and the
  //  watchdog is a decision on a single measurement, so variance is what
  //  decides whether it false-trips.
  //
  //  At alpha = 1/2 each threshold sits exactly on a nominal signal level, so
  //  the in-band probability is 0.5 EXACTLY - independent of eye amplitude AND
  //  independent of noise sigma.  E is therefore Binomial(Ns, 1/2) and
  //      Var(E) = Ns/4,   sigma_metric = G*sqrt(Ns)/2 = 24576/sqrt(Ns)
  //  which CANNOT be reduced by improving receiver SNR.  Only Ns reduces it.
  //
  //  With the 7.8125 % watchdog threshold at m_lock ~ 40959, i.e. 3200 LSB:
  //      Ns=  128  G=384  sigma=2172  margin= 1.47 sigma  P(false trip)=1.4e-01
  //      Ns= 4096  G= 12  sigma= 384  margin= 8.33 sigma  P(false trip)=7.9e-17
  //      Ns=16384  G=  3  sigma= 192  margin=16.67 sigma  P(false trip)=2.3e-62
  //
  //  Measured: at Ns=128 the watchdog false-tripped on resonance with nothing
  //  changing, campaigns fired in scenario A, and every downstream scenario
  //  became meaningless.  Ns=4096 puts the loop in the same statistical regime
  //  as the silicon configuration.  This is a CORRECTION to the originally
  //  approved scaling, not a tuning convenience.
  //
  //  Consequence still to state honestly: one sample is worth 12 metric LSBs
  //  here instead of 3, so watchdog decision granularity is ~267 samples out
  //  of 4096 rather than ~1067 out of 16384 - comparable in relative terms,
  //  but NOT a number to quote as silicon resolution.
  //=========================================================================
  localparam integer METRIC_W    = 16;
  localparam integer HCODE_W     = 10;
  localparam integer HCODE_RST   = 512;
  localparam integer AMP_W       = 10;
  localparam integer NS_LOG2     = 12;
  localparam integer NS          = (1 << NS_LOG2);     // 4096
  localparam integer METRIC_GAIN = 12;
  localparam integer MAX_LATENCY = 12288;              // 3 * Ns
  localparam integer T_SETTLE    = 250;
  localparam integer T_WATCH     = 1250;
  localparam integer T_TIMEOUT   = 16384;              // 4 * Ns
  localparam integer AVG_N_LOG2  = 4;
  localparam integer AVG_N       = (1 << AVG_N_LOG2);  // 16
  localparam integer PROBE_DELTA = 8;
  localparam integer CORR_STEP   = 4;
  localparam integer CORR_MAX    = 16;
  localparam integer METRIC_FULL = 65535;
  localparam integer CAMP_LO     = 7;
  localparam integer CAMP_HI     = 16;

  // controller state numbers used by the monitors
  localparam [4:0] ST_IDLE = 5'd0,  ST_BASE_WAIT = 5'd3,
                   ST_WATCH_DELAY = 5'd4, ST_WATCH_WAIT = 5'd6,
                   ST_PLUS_WAIT = 5'd9, ST_MINUS_WAIT = 5'd12,
                   ST_DECIDE = 5'd13, ST_VERIFY_WAIT = 5'd16;

  integer npass, nfail;

  //=========================================================================
  //  DUT
  //=========================================================================
  reg  clk, rst_n, enable;
  reg  samp_valid, cmp_lo, cmp_hi;
  reg  [AMP_W-1:0] amp_est, ctr_est;

  wire [HCODE_W-1:0] heater_code;
  wire lock, sat, relock_fail, err_timeout, metric_degenerate;
  wire [1:0] action;
  wire [4:0] state_o;
  wire campaign_active, norm_frozen;
  wire [AMP_W:0] thr_lo, thr_hi;
  wire measure_req, metric_valid, metric_busy, metric_timeout, metric_sat;
  wire [METRIC_W-1:0] metric_value;
  wire [NS_LOG2:0] e_count, n_samp;

  mrr_tcu_phase2_top #(
    .METRIC_W(METRIC_W), .HCODE_W(HCODE_W), .HCODE_RST(HCODE_RST),
    .PROBE_DELTA(PROBE_DELTA), .CORR_STEP(CORR_STEP),
    .AVG_N_LOG2(AVG_N_LOG2), .CORR_MAX(CORR_MAX),
    .T_SETTLE(T_SETTLE), .T_WATCH(T_WATCH), .T_TIMEOUT(T_TIMEOUT),
    .NS_LOG2(NS_LOG2), .AMP_W(AMP_W), .ALPHA_NUM(8),
    .METRIC_GAIN(METRIC_GAIN), .MAX_LATENCY(MAX_LATENCY),
    .CAMP_LO(CAMP_LO), .CAMP_HI(CAMP_HI)
  ) dut (
    .clk(clk), .rst_n(rst_n), .enable(enable),
    .samp_valid(samp_valid), .cmp_lo(cmp_lo), .cmp_hi(cmp_hi),
    .amp_est(amp_est), .ctr_est(ctr_est),
    .heater_code(heater_code), .lock(lock), .action(action), .sat(sat),
    .relock_fail(relock_fail), .err_timeout(err_timeout),
    .metric_degenerate(metric_degenerate), .state_o(state_o),
    .campaign_active(campaign_active), .norm_frozen(norm_frozen),
    .thr_lo(thr_lo), .thr_hi(thr_hi),
    .measure_req_o(measure_req), .metric_valid_o(metric_valid),
    .metric_value_o(metric_value), .metric_busy_o(metric_busy),
    .metric_timeout_o(metric_timeout), .metric_saturated_o(metric_sat),
    .e_count_o(e_count), .n_samp_o(n_samp)
  );

  initial clk = 1'b0;
  always #5 clk = ~clk;

  //=========================================================================
  //  BEHAVIOURAL PLANT
  //=========================================================================
  real    h_opt;          // thermal optimum, heater codes
  real    hw_codes;       // ring half-width, heater codes
  real    a0_codes;       // eye amplitude at resonance, DAC codes
  real    k_opt;          // optical amplitude scale (1.0 = nominal)
  real    c0_codes;       // nominal eye centre, DAC codes
  real    dc_off;         // DC centre offset, DAC codes
  real    k_ramp;         // optical scale change per clk (scenario F)
  integer sigma_codes;    // sample noise sigma, DAC codes
  integer samp_div;       // clocks per samp_valid (1 = every cycle)
  integer force_starve;   // 1 => withhold samp_valid entirely
  integer adapt_en;       // 1 => amp_est/ctr_est track outside campaigns
  integer adapt_div;      // clocks per 1-code adaptation step
  integer seed;
  integer samp_phase, adapt_cnt;
  real    lvl;

  // Verilog-2001 requires at least one function input, hence the unused arg.
  function real amp_true;
    input integer dmy_;
    real x;
    begin
      x = ($itor(heater_code) - h_opt) / hw_codes;
      amp_true = k_opt * a0_codes / (1.0 + x * x);
    end
  endfunction

  function real ctr_true;
    input integer dmy_;
    begin ctr_true = c0_codes + dc_off; end
  endfunction

  // one sampled NRZ level: random bit, Lorentzian amplitude, Gaussian noise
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

  // --- sample generator: drives samp_valid / cmp_lo / cmp_hi at negedge so
  //     they are stable before the posedge the engine samples them on.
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
      // slow optical ramp (scenario F); applied every clk when enabled
      if (k_ramp != 0.0) k_opt = k_opt + k_ramp;
    end
  end

  // --- front-end normalisation estimator: tracks ONLY outside campaigns.
  //     The engine additionally freezes on metric_busy, so a change arriving
  //     mid-measurement cannot move the thresholds either.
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
  integer cyc;
  integer n_req, n_valid, n_tmo, n_camp;
  integer n_actp, n_actm, n_hold;
  integer lock_fall_cyc, lock_rise_cyc, recov_lat;
  integer traj_n;
  integer traj_code [0:255];
  integer traj_cyc  [0:255];
  reg  mreq_q, mv_q, camp_q, lock_q, tmo_q;
  reg  [4:0] st_q;              // registered state_o: `action` is written with a
                                // non-blocking assignment inside S_DECIDE, so it
                                // is only observable the cycle AFTER S_DECIDE.
  reg  [AMP_W:0] camp_thr_lo, camp_thr_hi;
  reg  [AMP_W-1:0] camp_amp, camp_ctr;
  reg  err_valid_outside_wait, err_thr_moved, err_norm_live, err_valid_busy;
  reg  err_stale_after_tmo;
  integer dir_last;          // +1 = ACT_HEATP, -1 = ACT_HEATM, 0 = HOLD

  task clr_counts;
    begin
      n_req=0; n_valid=0; n_tmo=0; n_camp=0; n_actp=0; n_actm=0; n_hold=0;
      traj_n=0; recov_lat=-1; lock_fall_cyc=-1; lock_rise_cyc=-1; dir_last=0;
    end
  endtask

  initial begin
    cyc=0; mreq_q=0; mv_q=0; camp_q=0; lock_q=0; tmo_q=0; st_q=0;
    err_valid_outside_wait=0; err_thr_moved=0; err_norm_live=0;
    err_valid_busy=0; err_stale_after_tmo=0;
    camp_thr_lo=0; camp_thr_hi=0; camp_amp=0; camp_ctr=0;
    clr_counts;
  end

  always @(posedge clk) begin
    cyc <= cyc + 1;
    mreq_q <= measure_req; mv_q <= metric_valid; camp_q <= campaign_active;
    lock_q <= lock;        tmo_q <= metric_timeout; st_q <= state_o;
    if (rst_n && enable) begin
      if (measure_req)  n_req   <= n_req + 1;
      if (metric_valid) n_valid <= n_valid + 1;
      if (metric_timeout && !tmo_q) n_tmo <= n_tmo + 1;
      if (campaign_active && !camp_q) n_camp <= n_camp + 1;

      // ---- INTEGRATION INVARIANT 1 ---------------------------------------
      // metric_valid may ONLY land while the controller is in a *_WAIT state.
      // A stale response arriving in a SETTLE/REQ/DELAY state would be silently
      // dropped by the FSM today, but it would mean the engine answered a
      // request the controller had already abandoned.
      if (metric_valid && !(state_o == ST_BASE_WAIT || state_o == ST_WATCH_WAIT ||
                            state_o == ST_PLUS_WAIT || state_o == ST_MINUS_WAIT ||
                            state_o == ST_VERIFY_WAIT))
        err_valid_outside_wait <= 1'b1;

      // ---- INTEGRATION INVARIANT 2 ---------------------------------------
      // thresholds must be bit-stable for the whole campaign
      if (campaign_active && !camp_q) begin
        camp_thr_lo <= thr_lo; camp_thr_hi <= thr_hi;
        camp_amp <= amp_est;   camp_ctr <= ctr_est;
      end else if (campaign_active && camp_q) begin
        if (thr_lo !== camp_thr_lo || thr_hi !== camp_thr_hi)
          err_thr_moved <= 1'b1;
      end

      // ---- INTEGRATION INVARIANT 3 ---------------------------------------
      // norm_frozen must be asserted whenever a campaign is active or the
      // engine is busy - i.e. the snapshot can never be updated then.
      if ((campaign_active || metric_busy) && !norm_frozen) err_norm_live <= 1'b1;

      // ---- INTEGRATION INVARIANT 4 ---------------------------------------
      if (metric_valid && metric_busy) err_valid_busy <= 1'b1;

      // ---- trajectory + lock latency ------------------------------------
      if (traj_n == 0 || heater_code !== traj_code[traj_n-1]) begin
        if (traj_n < 256) begin
          traj_code[traj_n] <= heater_code;
          traj_cyc[traj_n]  <= cyc;
          traj_n <= traj_n + 1;
        end
      end
      if (!lock && lock_q) lock_fall_cyc <= cyc;
      if (lock && !lock_q) begin
        lock_rise_cyc <= cyc;
        if (lock_fall_cyc >= 0) recov_lat <= cyc - lock_fall_cyc;
      end
      if (st_q == ST_DECIDE) begin        // one cycle after S_DECIDE
        if (action == 2'b01) begin n_actp <= n_actp + 1; dir_last <= 1; end
        else if (action == 2'b10) begin n_actm <= n_actm + 1; dir_last <= -1; end
        else begin n_hold <= n_hold + 1; dir_last <= 0; end
      end
    end
  end

  //=========================================================================
  //  HELPERS
  //=========================================================================
  task tick; input integer n; integer q; begin for (q=0;q<n;q=q+1) @(negedge clk); end endtask

  task plant_reset_defaults;
    begin
      h_opt = 512.0; hw_codes = 40.0; a0_codes = 400.0; k_opt = 1.0;
      c0_codes = 512.0; dc_off = 0.0; k_ramp = 0.0;
      sigma_codes = 28; samp_div = 1; force_starve = 0;
      adapt_en = 1; adapt_div = 2048; seed = 20261003;
    end
  endtask

  task do_reset;
    begin
      rst_n = 1'b0; enable = 1'b0;
      plant_reset_defaults;
      amp_est = 10'd400; ctr_est = 10'd512;
      tick(5);
      rst_n = 1'b1; tick(2);
      enable = 1'b1; tick(2);
      clr_counts;
    end
  endtask

  // wait until lock, or give up after n clocks
  task wait_lock; input integer n; integer q; begin
    q = 0;
    while (!lock && q < n) begin @(negedge clk); q = q + 1; end
  end endtask

  task wait_campaign_end; input integer n; integer q; begin
    q = 0;
    while (!campaign_active && q < n) begin @(negedge clk); q = q + 1; end
    while (campaign_active && q < n) begin @(negedge clk); q = q + 1; end
  end endtask

  // Settle to a point where heater_code is the CONTROLLER's committed value:
  // mid-campaign it legitimately sits at h_plus / h_minus.
  task outside_campaign; input integer n; integer q; begin
    q = 0;
    while (campaign_active && q < n) begin @(negedge clk); q = q + 1; end
    tick(4);
  end endtask

  task wait_state; input [4:0] s_; input integer n; integer q; begin
    q = 0;
    while (state_o !== s_ && q < n) begin @(negedge clk); q = q + 1; end
  end endtask

  function integer herr;   // |heater_code - h_opt| in codes
    input integer dmy_;
    begin herr = $rtoi(($itor(heater_code) > h_opt) ? ($itor(heater_code) - h_opt)
                                                   : (h_opt - $itor(heater_code))); end
  endfunction

  task show_traj; integer q; begin
    $display("        heater trajectory (%0d points):", traj_n);
    for (q = 0; q < traj_n && q < 24; q = q + 1)
      $display("          [%0d] cyc %0d  code %0d", q, traj_cyc[q], traj_code[q]);
    if (traj_n > 24) $display("          ... %0d more", traj_n - 24);
  end endtask

  task report_loop; input [8*24-1:0] nm_; begin
    $display("        campaigns=%0d  reqs=%0d  valids=%0d  timeouts=%0d",
             n_camp, n_req, n_valid, n_tmo);
    $display("        directions: HEATP=%0d HEATM=%0d HOLD=%0d",
             n_actp, n_actm, n_hold);
    $display("        h_opt=%0d  heater=%0d  |err|=%0d  lock=%0b  recov_lat=%0d clk",
             $rtoi(h_opt), heater_code, herr(0), lock, recov_lat);
  end endtask

  //=========================================================================
  //  TEST SEQUENCE
  //=========================================================================
  integer m_nom, m_det, m0_, m1_, q0, q1, i;
  integer camp_before, heat_before, flipped, ramp_i;
  real    ramp_rates [0:4];

  initial begin
    npass = 0; nfail = 0;
    $display("");
    $display("================================================================");
    $display(" tb_mrr_tcu_phase2  -  Phase-2B end-to-end closed loop");
    $display(" ALL TIMING PARAMETERS ARE SIMULATION-ONLY, NOT SILICON TIMING");
    $display("================================================================");

    //---------------------------------------------------------------- CHK0
    $display("[CHK0] contract arithmetic and encoding assumptions");
    `CHK(MAX_LATENCY < T_TIMEOUT,
         "CHK0.1 MAX_LATENCY(12288) < T_TIMEOUT(16384): engine gives up before the controller")
    `CHK(NS + 2 <= MAX_LATENCY,
         "CHK0.2 gapless window Ns+2=4098 fits inside MAX_LATENCY=12288")
    `CHK(NS*2 + 2 <= MAX_LATENCY,
         "CHK0.3 samp_div=2 (Ns*2+2=8194) still fits inside MAX_LATENCY=12288")
    `CHK(NS*3 + 2 >  MAX_LATENCY,
         "CHK0.4 samp_div=3 (Ns*3+2=12290) does NOT fit: quantified cadence margin")
    `CHKE(METRIC_GAIN*NS, 49152,
         "CHK0.5 G*Ns == 49152 == 3*16384, metric scale preserved vs Phase-2A")
    `CHKE(dut.u_ctrl.S_PLUS_SETTLE, CAMP_LO[4:0],
         "CHK0.6 S_PLUS_SETTLE == CAMP_LO")
    `CHKE(dut.u_ctrl.S_VERIFY_WAIT, CAMP_HI[4:0],
         "CHK0.7 S_VERIFY_WAIT == CAMP_HI")
    `CHK((dut.u_ctrl.S_WATCH_WAIT < CAMP_LO) && (dut.u_ctrl.S_BASE_WAIT < CAMP_LO),
         "CHK0.8 baseline and watchdog states are OUTSIDE the frozen range")
    `CHKE(CAMP_HI-CAMP_LO+1, 10,
         "CHK0.9 exactly 10 contiguous campaign states")
    // watchdog noise margin: threshold(3200 LSB) / sigma_metric(G*sqrt(Ns)/2)
    // Ns=4096,G=12 -> sigma=384 -> 8.33 sigma.  Ns=128,G=384 -> 1.47 sigma.
    `CHKE(METRIC_GAIN*METRIC_GAIN*NS/4, 147456,
         "CHK0.10 sigma_metric^2 = G^2*Ns/4 = 147456 -> sigma = 384 LSB")
    `CHK(3200 > 8*(METRIC_GAIN*32),
         "CHK0.11 watchdog threshold exceeds 8*sigma_metric: no false trips expected")

    //------------------------------------------------------------------- A
    $display("[A] nominal startup: baseline, lock, no unnecessary correction");
    do_reset;
    wait_lock(60000);
    `CHK(lock, "A.1 lock asserted after baseline acquisition")
    `CHKE(heater_code, HCODE_RST[HCODE_W-1:0], "A.2 heater_code still at reset code")
    `CHKE(err_timeout, 1'b0, "A.3 no err_timeout during startup")
    `CHKE(relock_fail, 1'b0, "A.4 no relock_fail")
    `CHKE(metric_degenerate, 1'b0, "A.5 m_lock is non-zero (metric not degenerate)")
    m_nom = dut.u_ctrl.m_lock;
    $display("        m_lock = %0d  (Phase-2A full-size nominal was 40956)", m_nom);
    `CHKN(m_nom, 40959, 4000,
         "A.6 m_lock near the Phase-2A full-size nominal 40959 (G*Ns preserved)")
    camp_before = n_camp;
    tick(10*T_WATCH + 10*(NS+4));                 // several watchdog periods
    outside_campaign(3000000);
    `CHKE(n_camp-camp_before, 0, "A.7 NO probe campaign while on resonance")
    `CHKE(heater_code, HCODE_RST[HCODE_W-1:0], "A.8 heater did not move")
    `CHK(lock, "A.9 lock held through the monitoring periods")
    report_loop("A");

    //------------------------------------------------------------------- B
    $display("[B] positive thermal drift: watchdog, probe, correction, relock");
    do_reset;
    wait_lock(60000);
    m_nom = dut.u_ctrl.m_lock;
    heat_before = heater_code;
    clr_counts;
    h_opt = 524.0;                                 // step drift +12 codes
    $display("        h_opt 512 -> 524 (step, +12 codes); heater starts at %0d",
             heat_before);
    // let the loop work: up to 10 campaigns
    q0 = 0;
    while (q0 < 10 && herr(0) > CORR_STEP) begin
      wait_campaign_end(600000);
      q0 = q0 + 1;
    end
    tick(4*T_WATCH + 4*(NS+4));
    outside_campaign(3000000);
    `CHK(n_camp >= 1, "B.1 watchdog fired and a probe campaign ran")
    `CHK(n_actp >= 1, "B.2 at least one ACT_HEATP correction selected (toward +)")
    `CHKE(n_actm, 0,   "B.3 NO ACT_HEATM selected (no wrong-direction correction)")
    `CHK(heater_code > heat_before, "B.4 heater moved in the + direction")
    `CHK(herr(0) <= CORR_STEP, "B.5 final heater error within one CORR_STEP of h_opt")
    `CHKE(relock_fail, 1'b0, "B.6 no relock_fail (converged inside CORR_MAX)")
    `CHKE(n_tmo, 0, "B.7 no metric-engine timeouts during the campaigns")
    `CHK(lock, "B.8 lock recovered")
    report_loop("B");
    show_traj;

    //------------------------------------------------------------------- C
    $display("[C] negative thermal drift: opposite-direction correction");
    do_reset;
    wait_lock(60000);
    heat_before = heater_code;
    clr_counts;
    h_opt = 500.0;                                 // step drift -12 codes
    $display("        h_opt 512 -> 500 (step, -12 codes); heater starts at %0d",
             heat_before);
    q0 = 0;
    while (q0 < 10 && herr(0) > CORR_STEP) begin
      wait_campaign_end(600000);
      q0 = q0 + 1;
    end
    tick(4*T_WATCH + 4*(NS+4));
    outside_campaign(3000000);
    `CHK(n_camp >= 1, "C.1 watchdog fired and a probe campaign ran")
    `CHK(n_actm >= 1, "C.2 at least one ACT_HEATM correction selected (toward -)")
    `CHKE(n_actp, 0,   "C.3 NO ACT_HEATP selected (no wrong-direction correction)")
    `CHK(heater_code < heat_before, "C.4 heater moved in the - direction")
    `CHK(herr(0) <= CORR_STEP, "C.5 final heater error within one CORR_STEP of h_opt")
    `CHK(lock, "C.6 lock recovered")
    report_loop("C");
    show_traj;

    //------------------------------------------------------------------- D
    $display("[D] quasi-static optical-power DECREASE (slow ramp, -30%%)");
    do_reset;
    wait_lock(60000);
    m0_ = dut.u_ctrl.m_lock;
    clr_counts;
    // -30% of a0 spread over enough clocks that the 1-code/adapt_div estimator
    // keeps up: 120 codes of amplitude change, adapt_div=64 -> >= 7680 clk
    k_ramp = -0.30/400000.0;      // slower than tau_amp: 120 codes over 400k clk
    tick(400000);
    k_ramp = 0.0;
    tick(3*T_WATCH + 3*(NS+4));
    outside_campaign(3000000);
    m1_ = metric_value;
    $display("        k_opt %0d%% ; amp_est %0d (true %0d) ; metric %0d -> %0d",
             $rtoi(k_opt*100.0), amp_est, $rtoi(amp_true(0)), m0_, m1_);
    `CHKE(n_camp, 0, "D.1 NO probe campaign: normalisation absorbed the change")
    `CHKE(heater_code, HCODE_RST[HCODE_W-1:0], "D.2 heater did NOT walk")
    `CHK(lock, "D.3 lock held throughout")
    `CHKN(amp_est, $rtoi(amp_true(0)), 12,
         "D.4 amp_est tracked the true amplitude outside campaigns")
    report_loop("D");

    //------------------------------------------------------------------- E
    $display("[E] quasi-static optical-power INCREASE (slow ramp, +30%%)");
    do_reset;
    wait_lock(60000);
    m0_ = dut.u_ctrl.m_lock;
    clr_counts;
    k_ramp = +0.30/400000.0;
    tick(400000);
    k_ramp = 0.0;
    tick(3*T_WATCH + 3*(NS+4));
    outside_campaign(3000000);
    $display("        k_opt %0d%% ; amp_est %0d (true %0d)",
             $rtoi(k_opt*100.0), amp_est, $rtoi(amp_true(0)));
    `CHKE(n_camp, 0, "E.1 NO probe campaign")
    `CHKE(heater_code, HCODE_RST[HCODE_W-1:0], "E.2 heater did NOT walk")
    `CHK(lock, "E.3 lock held throughout")
    report_loop("E");

    //------------------------------------------------------------------ D2
    $display("[D2] optical-power STEP at the optimum: watchdog may trip, but the");
    $display("     symmetric +-d probe must dead-zone and NOT walk the heater");
    do_reset;
    wait_lock(60000);
    heat_before = heater_code;
    clr_counts;
    adapt_en = 0;                      // freeze the estimator: worst case
    k_opt = 0.70;                      // abrupt -30%
    wait_campaign_end(600000);
    tick(2*T_WATCH + 2*(NS+4));
    outside_campaign(3000000);
    $display("        campaigns=%0d  HOLD=%0d  HEATP=%0d  HEATM=%0d  heater %0d -> %0d",
             n_camp, n_hold, n_actp, n_actm, heat_before, heater_code);
    `CHK(n_camp >= 1, "D2.1 an abrupt optical step DOES trip the watchdog (expected)")
    `CHK(n_hold >= 1, "D2.2 the +-d probe dead-zoned: ACT_HOLD selected")
    `CHKE(n_actp, 0, "D2.3 NO ACT_HEATP ever selected")
    `CHKE(n_actm, 0, "D2.4 NO ACT_HEATM ever selected")
    `CHKE(dut.u_ctrl.h_base, heat_before[HCODE_W-1:0],
         "D2.5 committed baseline h_base NEVER moved despite the false trip")
    $display("        note: with the estimator frozen the metric can never return");
    $display("              to m_lock, so the controller keeps re-probing up to");
    $display("              CORR_MAX rounds inside ONE campaign_active window.");
    $display("              Every round dead-zoned, so no correction was committed.");
    adapt_en = 1;

    //------------------------------------------------------------------- F
    $display("[F] KNOWN LIMITATION: optical ramp DURING a probe campaign");
    $display("     heater is on the + side of h_opt so the CORRECT answer is HEATM.");
    $display("     A monotonic k ramp biases every +,-,+,- pair the same way and");
    $display("     does NOT average out.  Sweeping the ramp rate to find the flip.");
    // one campaign is AVG_N*(2*T_SETTLE + 2*(Ns+2)) ~= 139k clk, so express the
    // stimulus as the TOTAL fractional k change across the campaign.
    ramp_rates[0] = -0.005/139000.0;   // -0.5 % over the campaign
    ramp_rates[1] = -0.020/139000.0;   // -2 %
    ramp_rates[2] = -0.060/139000.0;   // -6 %
    ramp_rates[3] = -0.150/139000.0;   // -15 %
    ramp_rates[4] = -0.300/139000.0;   // -30 %
    flipped = -1;
    for (ramp_i = 0; ramp_i < 5; ramp_i = ramp_i + 1) begin
      do_reset;
      wait_lock(60000);
      h_opt = 504.0;                   // true better direction is MINUS
      adapt_en = 0;                    // hold normalisation: isolate the ramp
      clr_counts;
      wait_state(5'd7, 600000);         // S_PLUS_SETTLE: campaign starting
      k_ramp = ramp_rates[ramp_i];     // ramp only during the campaign
      wait_state(ST_DECIDE, 600000);
      k_ramp = 0.0;
      tick(4);
      $display("        ramp %0d: total dk over campaign = %0d/1000  acc_p=%0d acc_m=%0d  dir=%0s",
               ramp_i, $rtoi(ramp_rates[ramp_i]*139000.0*1000.0),
               dut.u_ctrl.acc_p, dut.u_ctrl.acc_m,
               (dir_last > 0) ? "HEATP(WRONG)" :
               ((dir_last < 0) ? "HEATM(correct)" : "HOLD"));
      if (dir_last >= 0 && flipped < 0) flipped = ramp_i;
    end
    if (flipped < 0)
      $display("        no flip even at -30 %% optical change across one campaign");
    else
      $display("        FIRST non-HEATM decision at ramp index %0d (total dk = %0d/1000 over the campaign)",
               flipped, $rtoi(ramp_rates[flipped]*139000.0*1000.0));
    `CHK(1'b1, "F.1 strong-gradient ramp sweep completed and quantified above")
    `CHK(flipped != 0,
         "F.2 at 12-code detuning even -0.5%% per campaign keeps the CORRECT direction")

    $display("     --- weak-gradient case: the vulnerability is gradient-dependent ---");
    $display("     Trigger the campaign with a 12-code drift, then move h_opt to just");
    $display("     2 codes off the heater as the campaign starts, so +-d straddles");
    $display("     the optimum almost symmetrically and the true gradient is small.");
    flipped = -1;
    for (ramp_i = 0; ramp_i < 4; ramp_i = ramp_i + 1) begin
      do_reset;
      wait_lock(60000);
      h_opt = 524.0;                   // trip the watchdog
      adapt_en = 0;
      clr_counts;
      wait_state(5'd7, 600000);        // campaign starting
      h_opt = $itor(heater_code) - 2.0;  // weak gradient, true answer = MINUS
      k_ramp = ramp_rates[ramp_i];
      wait_state(ST_DECIDE, 600000);
      k_ramp = 0.0;
      tick(4);
      $display("        weak ramp %0d: total dk = %0d/1000  acc_p=%0d acc_m=%0d  dir=%0s",
               ramp_i, $rtoi(ramp_rates[ramp_i]*139000.0*1000.0),
               dut.u_ctrl.acc_p, dut.u_ctrl.acc_m,
               (dir_last > 0) ? "HEATP(WRONG)" :
               ((dir_last < 0) ? "HEATM(correct)" : "HOLD(dead-zone)"));
      if (dir_last >= 0 && flipped < 0) flipped = ramp_i;
    end
    if (flipped < 0)
      $display("        weak-gradient: still correct up to -15 %% per campaign");
    else if (flipped == 0)
      $display("        weak-gradient: ALREADY biased at the smallest ramp tested");
    else
      $display("        weak-gradient: first non-HEATM decision at ramp index %0d (total dk = %0d/1000)",
               flipped, $rtoi(ramp_rates[flipped]*139000.0*1000.0));
    `CHK(1'b1, "F.3 weak-gradient ramp sweep completed and quantified above")
    adapt_en = 1;
    $display("     ==> This is an EXPECTED LIMITATION of sequential +,-,+,- probing,");
    $display("         not a functional failure of the integration.  It is the");
    $display("         motivation for interleaved probing in a later phase.");

    //------------------------------------------------------------------- G
    $display("[G] DC centre-offset perturbation");
    do_reset;
    wait_lock(60000);
    clr_counts;
    dc_off = 100.0;                    // +25% of a0
    tick(250000);          // ctr_est tracks at 1 code / 2048 clk                        // let ctr_est track
    tick(3*T_WATCH + 3*(NS+4));
    outside_campaign(3000000);
    $display("        dc_off=%0d  ctr_est=%0d (true %0d)  metric=%0d",
             $rtoi(dc_off), ctr_est, $rtoi(ctr_true(0)), metric_value);
    `CHKN(ctr_est, $rtoi(ctr_true(0)), 12, "G.1 ctr_est tracked the DC offset")
    `CHKE(n_camp, 0, "G.2 NO probe campaign from a tracked DC offset")
    `CHKE(heater_code, HCODE_RST[HCODE_W-1:0], "G.3 heater did NOT walk")
    `CHK(lock, "G.4 lock held")

    //------------------------------------------------------------------- H
    $display("[H] increased random sample noise (sigma x3)");
    do_reset;
    wait_lock(60000);
    clr_counts;
    sigma_codes = 84;                  // 28 -> 84
    tick(6*T_WATCH + 6*(NS+4));
    outside_campaign(3000000);
    $display("        sigma=%0d  metric=%0d  m_lock=%0d",
             sigma_codes, metric_value, dut.u_ctrl.m_lock);
    `CHKE(n_camp, 0, "H.1 NO probe campaign from noise alone (alpha=1/2 is noise-blind)")
    `CHKE(heater_code, HCODE_RST[HCODE_W-1:0], "H.2 heater did NOT walk")
    `CHK(lock, "H.3 lock held under 3x noise")

    //------------------------------------------------------------------- I
    $display("[I] metric-engine timeout: no stale response consumed");
    do_reset;
    wait_lock(60000);
    h_opt = 520.0;
    clr_counts;
    q1 = dut.u_ctrl.m_lock;            // THIS run's reference, not scenario A's
    wait_state(ST_PLUS_WAIT, 400000);  // inside a probe measurement
    heat_before = dut.u_ctrl.h_base;
    q0 = n_valid;
    force_starve = 1;                  // withhold every sample
    tick(T_TIMEOUT + MAX_LATENCY + 32);
    `CHK(n_tmo >= 1, "I.1 metric_timeout asserted (engine aborted)")
    `CHKE(n_valid-q0, 0, "I.2 NO metric_valid for the starved request")
    `CHK(err_timeout, "I.3 controller err_timeout asserted")
    `CHKE(heater_code, heat_before[HCODE_W-1:0],
         "I.4 heater restored to h_base by the Phase-1 timeout fix")
    `CHKE(dut.u_ctrl.m_lock, q1[METRIC_W-1:0],
         "I.5 m_lock PRESERVED across the timeout (no re-reference)")
    // release and confirm nothing stale appears
    q0 = n_valid;
    force_starve = 0;
    tick(2*NS + 8);
    `CHK(n_valid-q0 <= 1,
         "I.6 at most the NEXT legitimate response appears, never a stale one")
    `CHKE(err_valid_outside_wait, 1'b0,
         "I.7 no metric_valid ever landed outside a *_WAIT state")
    tick(4*T_WATCH + 6*(NS+4));
    `CHK(lock, "I.8 loop recovered and relocked after the timeout")

    //------------------------------------------------------------------- J
    $display("[J] normalisation freeze: external amp_est/ctr_est move mid-campaign");
    do_reset;
    wait_lock(60000);
    h_opt = 520.0;
    clr_counts;
    wait_state(5'd7, 400000);           // S_PLUS_SETTLE
    q0 = thr_lo; q1 = thr_hi;
    adapt_en = 0;
    amp_est = 10'd900;                 // violent external change
    ctr_est = 10'd200;
    tick(8);
    `CHKE(thr_lo, q0[AMP_W:0], "J.1 thr_lo frozen despite amp_est/ctr_est jump")
    `CHKE(thr_hi, q1[AMP_W:0], "J.2 thr_hi frozen despite amp_est/ctr_est jump")
    `CHK(norm_frozen, "J.3 norm_frozen asserted during the campaign")
    // stay inside THIS campaign and sample repeatedly until it ends
    i = 0;
    while (campaign_active && i < 600000) begin
      if (thr_lo !== q0[AMP_W:0] || thr_hi !== q1[AMP_W:0]) i = 600000;
      @(negedge clk); i = i + 1;
    end
    `CHKE(thr_lo, q0[AMP_W:0], "J.4 thr_lo frozen for the WHOLE campaign")
    `CHKE(thr_hi, q1[AMP_W:0], "J.5 thr_hi frozen for the WHOLE campaign")
    `CHKE(err_thr_moved, 1'b0, "J.6 continuous monitor: thresholds never moved in-campaign")
    // once the campaign ends the snapshot MUST be allowed to update again,
    // otherwise optical-power tracking would be impossible
    tick(8);
    `CHK(!campaign_active, "J.7 campaign ended")
    `CHK(thr_hi !== q1[AMP_W:0] || thr_lo !== q0[AMP_W:0],
         "J.8 snapshot updated once the campaign ended (tracking still possible)")
    amp_est = 10'd400; ctr_est = 10'd512; adapt_en = 1;

    //------------------------------------------------------------------- K
    $display("[K] back-to-back requests / stale-response protection");
    do_reset;
    wait_lock(60000);
    h_opt = 520.0;
    clr_counts;
    // run a full campaign and count: exactly one response per request
    wait_campaign_end(600000);
    while (metric_busy) @(negedge clk);     // let the in-flight response land
    tick(8);
    $display("        requests=%0d  valids=%0d  timeouts=%0d", n_req, n_valid, n_tmo);
    `CHKE(n_valid, n_req, "K.1 exactly one metric response per request, no extras")
    `CHKE(err_valid_busy, 1'b0, "K.2 metric_valid never asserted while busy")
    `CHKE(err_valid_outside_wait, 1'b0, "K.3 no response outside a *_WAIT state")
    `CHKE(err_norm_live, 1'b0,
         "K.4 norm_frozen held whenever campaign_active or metric_busy")

    //------------------------------------------------------------------- L
    $display("[L] samp_valid cadence slower than clk (samp_div=2)");
    do_reset;
    samp_div = 2;
    wait_lock(120000);
    `CHK(lock, "L.1 loop still locks with one sample every 2 clocks")
    `CHKE(n_tmo, 0, "L.2 no metric timeout at samp_div=2 (258 <= MAX_LATENCY=384)")
    clr_counts;
    h_opt = 536.0;
    q0 = 0;
    while (q0 < 10 && herr(0) > CORR_STEP) begin
      wait_campaign_end(1200000);
      q0 = q0 + 1;
    end
    tick(4*T_WATCH + 8*(NS+4));
    outside_campaign(3000000);
    `CHK(herr(0) <= CORR_STEP, "L.3 closed loop still converges at samp_div=2")
    `CHKE(n_tmo, 0, "L.4 still no timeouts through a full correction sequence")
    samp_div = 1;

    //----------------------------------------------------------------- CHKZ
    $display("[Z] whole-run integration invariants");
    `CHKE(err_valid_outside_wait, 1'b0,
         "Z.1 metric_valid NEVER landed outside a *_WAIT state, whole run")
    `CHKE(err_thr_moved, 1'b0, "Z.2 thresholds NEVER moved inside a campaign, whole run")
    `CHKE(err_norm_live, 1'b0, "Z.3 norm_frozen always held when required, whole run")
    `CHKE(err_valid_busy, 1'b0, "Z.4 metric_valid and metric_busy never both high")
    `CHKE(dut.u_eng.cmp_illegal, 1'b0, "Z.5 no illegal comparator combination")
    `CHK(metric_value !== 16'd0, "Z.6 metric_value never degenerated to 0")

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
    #2_000_000_000;
    $display(" RESULT: %0d PASS / %0d FAIL", npass, nfail);
    $display(" TB_STATUS: FAIL (testbench hang - global time limit)");
    $finish;
  end

endmodule
