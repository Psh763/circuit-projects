//============================================================================
// mrr_tcu_phase4_top  -  Phase-4 closed drift-correction loop
//----------------------------------------------------------------------------
// Phase-3 proved OBSERVABILITY of a slow thermal drift (mrr_dither_probe) but
// left ACTUATION open: drift_valid went nowhere.  Phase-4 closes that loop.
//
// WHY THIS IS A SIBLING OF mrr_tcu_phase3_top, NOT A WRAPPER AROUND IT
//   The probe's verdict has to reach the CONTROLLER, which sits two levels down
//   inside mrr_tcu_phase2_top.  Wrapping phase3_top would therefore force new
//   ports onto two accepted modules.  Instead mrr_tcu_phase2_top keeps its
//   Phase-4 inputs explicitly tied to zero and stays exactly the module the
//   Phase-2B and Phase-3 regressions verify, and this module re-does the same
//   integration with the Phase-4 path connected.  The duplicated wiring is not
//   taken on trust: Q0 in tb_mrr_tcu_phase4 compares THIS module at P4_EN=0,
//   P4_OBS=0, dith_en=0 against mrr_tcu_phase3_top cycle by cycle.
//
// CONTROL CONTRACT  (unchanged from the accepted Phase-4 architecture review)
//   * The campaign still measures +PROBE_DELTA and -PROBE_DELTA and the
//     existing dead-zone decision is the SOLE correction-direction authority.
//   * drift_dir / drift_mag are DIAGNOSTIC ONLY.  They are exported for
//     observability and are deliberately not used to choose a direction or to
//     skip either probe, so a false request can never move the heater the wrong
//     way: it costs one campaign that lands in the dead zone (ACT_HOLD).
//   * The rate limiter bounds how OFTEN a drift verdict may start a campaign.
//     It is a chatter/cost control, not a correctness mechanism.
//   * WD_NUM_HARD is SIMULATION-ONLY scaling, exactly like WD_NUM.
//
// Style: synthesizable Verilog-2001 subset.
//============================================================================
module mrr_tcu_phase4_top #(
  // ---- Phase-1 controller ----
  parameter integer METRIC_W    = 16,
  parameter integer HCODE_W     = 10,
  parameter integer HCODE_RST   = 512,
  parameter integer HCODE_MIN   = 0,
  parameter integer HCODE_MAX   = 1023,
  parameter integer PROBE_DELTA = 8,
  parameter integer CORR_STEP   = 4,
  parameter integer AVG_N_LOG2  = 4,
  parameter integer CORR_MAX    = 16,
  parameter integer T_SETTLE    = 1000,
  parameter integer T_WATCH     = 5000,
  parameter integer T_TIMEOUT   = 65535,
  parameter integer WD_NUM      = 10,
  parameter integer WD_SHIFT    = 7,
  parameter integer DZ_NUM      = 12,
  parameter integer DZ_SHIFT    = 8,
  parameter integer METRIC_HIGH_IS_BETTER = 1,
  // ---- Phase-2A metric engine ----
  parameter integer NS_LOG2     = 14,
  parameter integer AMP_W       = 10,
  parameter integer ALPHA_NUM   = 8,
  parameter integer METRIC_GAIN = 3,
  parameter integer METRIC_FULL = 65535,
  parameter integer METRIC_FLOOR= 256,
  parameter integer METRIC_RST  = 32768,
  parameter integer MAX_LATENCY = 3*(1<<NS_LOG2) + 2,
  parameter integer CAMP_LO     = 7,
  parameter integer CAMP_HI     = 16,
  // ---- Phase-3 dither probe ----
  parameter integer DITH_W      = 5,
  parameter integer DITHER_AMP  = 1,
  parameter integer NDWELL_W    = 8,
  parameter integer NBLK_W      = 8,
  parameter integer ACC_W       = 32,
  parameter integer DECIDE_THR  = 20000,
  parameter integer LFSR_SEED   = 16'hACE1,
  // ---- Phase-4 ----
  parameter integer P4_EN        = 1,    // controller observation/drift path
  parameter integer P4_OBS       = 1,    // probe obs_active / re-arm / gap
  parameter integer WD_NUM_HARD  = 40,   // SIMULATION-ONLY, like WD_NUM
  parameter integer OBS_MAX_RESP = 80,   // 320 for the NBLK=32 characterization
  parameter integer THR_MODE     = 1,    // 1 = sqrt(NBLK) lookup
  parameter integer THR_B1       = 3574,
  parameter integer THR_B2       = 5054,
  parameter integer THR_B4       = 7148,
  parameter integer THR_B8       = 10108,
  parameter integer THR_B16      = 14296,
  parameter integer THR_B32      = 20217,
  parameter integer GAP_W        = 4,
  parameter integer REARM_W      = 8,
  // ---- campaign rate limiter ----
  parameter integer RL_W         = 16,   // rate-limit window counter width
  parameter integer RL_MAX       = 2     // drift-initiated campaigns per window
)(
  input  wire                  clk,
  input  wire                  rst_n,
  input  wire                  enable,
  // ---- behavioural RX front end ----
  input  wire                  samp_valid,
  input  wire                  cmp_lo,
  input  wire                  cmp_hi,
  input  wire [AMP_W-1:0]      amp_est,
  input  wire [AMP_W-1:0]      ctr_est,
  // ---- Phase-3 configuration ----
  input  wire                  dith_en,
  input  wire [NDWELL_W-1:0]   ndwell,
  input  wire [NBLK_W-1:0]     nblk,
  input  wire                  rand_en,
  // ---- Phase-4 configuration ----
  input  wire [GAP_W-1:0]      obs_gap,   // responses obs_active LOW per window
  input  wire [REARM_W-1:0]    rearm_n,   // responses skipped after a campaign
  input  wire [RL_W-1:0]       rl_win,    // responses per rate-limit window
                                          // 0 => limiter disabled
  // ---- effective heater command ----
  output wire [HCODE_W-1:0]    heater_code,
  output wire [HCODE_W-1:0]    heater_code_core,
  // ---- controller outputs ----
  output wire                  lock,
  output wire [1:0]            action,
  output wire                  sat,
  output wire                  relock_fail,
  output wire                  err_timeout,
  output wire                  metric_degenerate,
  output wire [4:0]            state_o,
  // ---- Phase-2B observability ----
  output wire                  campaign_active,
  output wire                  norm_frozen,
  output wire [AMP_W:0]        thr_lo,
  output wire [AMP_W:0]        thr_hi,
  output wire                  measure_req_o,
  output wire                  metric_valid_o,
  output wire [METRIC_W-1:0]   metric_value_o,
  output wire                  metric_busy_o,
  output wire                  metric_timeout_o,
  output wire                  metric_saturated_o,
  output wire [NS_LOG2:0]      e_count_o,
  output wire [NS_LOG2:0]      n_samp_o,
  // ---- Phase-3 observability ----
  output wire signed [DITH_W-1:0] dith_offset,
  output wire                  drift_valid,
  output wire                  drift_dir,       // DIAGNOSTIC ONLY
  output wire [ACC_W-1:0]      drift_mag,       // DIAGNOSTIC ONLY
  output wire                  dith_active,
  output wire [1:0]            dith_phase,
  output wire                  dith_blk_pol,
  output wire                  dith_acc_sat,
  // ---- Phase-4 observability ----
  output wire                  obs_active,
  output wire                  drift_req,       // rate-limited request
  output wire [15:0]           rl_dropped       // verdicts the limiter discarded
);

  wire                measure_req;
  wire                metric_valid;
  wire [METRIC_W-1:0] metric_value;

  assign measure_req_o  = measure_req;
  assign metric_valid_o = metric_valid;
  assign metric_value_o = metric_value;

  //----------------------------------------------- campaign_active decode
  assign campaign_active = (state_o >= CAMP_LO[4:0]) && (state_o <= CAMP_HI[4:0]);

  //----------------------------------------------------------- controller
  mrr_tcu_ctrl #(
    .METRIC_W(METRIC_W), .HCODE_W(HCODE_W), .HCODE_RST(HCODE_RST),
    .HCODE_MIN(HCODE_MIN), .HCODE_MAX(HCODE_MAX),
    .PROBE_DELTA(PROBE_DELTA), .CORR_STEP(CORR_STEP),
    .AVG_N_LOG2(AVG_N_LOG2), .CORR_MAX(CORR_MAX),
    .T_SETTLE(T_SETTLE), .T_WATCH(T_WATCH), .T_TIMEOUT(T_TIMEOUT),
    .WD_NUM(WD_NUM), .WD_SHIFT(WD_SHIFT),
    .DZ_NUM(DZ_NUM), .DZ_SHIFT(DZ_SHIFT),
    .METRIC_HIGH_IS_BETTER(METRIC_HIGH_IS_BETTER),
    .P4_EN(P4_EN), .WD_NUM_HARD(WD_NUM_HARD), .OBS_MAX_RESP(OBS_MAX_RESP)
  ) u_ctrl (
    .clk(clk), .rst_n(rst_n), .enable(enable),
    .measure_req(measure_req),
    .metric_valid(metric_valid),
    .metric_value(metric_value),
    .obs_active(obs_active), .drift_req(drift_req),
    .heater_code(heater_code_core),
    .lock(lock), .action(action), .sat(sat),
    .relock_fail(relock_fail), .err_timeout(err_timeout),
    .metric_degenerate(metric_degenerate),
    .state_o(state_o)
  );

  //--------------------------------------------------------- metric engine
  mrr_metric_engine #(
    .METRIC_W(METRIC_W), .NS_LOG2(NS_LOG2), .AMP_W(AMP_W),
    .ALPHA_NUM(ALPHA_NUM), .METRIC_GAIN(METRIC_GAIN),
    .METRIC_FULL(METRIC_FULL), .METRIC_FLOOR(METRIC_FLOOR),
    .METRIC_RST(METRIC_RST), .MAX_LATENCY(MAX_LATENCY)
  ) u_eng (
    .clk(clk), .rst_n(rst_n),
    .measure_req(measure_req),
    .metric_valid(metric_valid),
    .metric_value(metric_value),
    .metric_busy(metric_busy_o),
    .metric_timeout(metric_timeout_o),
    .samp_valid(samp_valid), .cmp_lo(cmp_lo), .cmp_hi(cmp_hi),
    .amp_est(amp_est), .ctr_est(ctr_est),
    .campaign_active(campaign_active),
    .thr_lo(thr_lo), .thr_hi(thr_hi),
    .norm_frozen(norm_frozen),
    .metric_saturated(metric_saturated_o),
    .cnt_overflow(),
    .e_count_o(e_count_o), .n_samp_o(n_samp_o)
  );

  //------------------------------------------------- Phase-3 dither probe
  wire signed [DITH_W-1:0] dith_raw;

  mrr_dither_probe #(
    .METRIC_W(METRIC_W), .DITH_W(DITH_W), .DITHER_AMP(DITHER_AMP),
    .NDWELL_W(NDWELL_W), .NBLK_W(NBLK_W), .ACC_W(ACC_W),
    .DECIDE_THR(DECIDE_THR), .LFSR_SEED(LFSR_SEED),
    .P4_OBS(P4_OBS), .GAP_W(GAP_W), .REARM_W(REARM_W),
    .THR_MODE(THR_MODE), .THR_B1(THR_B1), .THR_B2(THR_B2), .THR_B4(THR_B4),
    .THR_B8(THR_B8), .THR_B16(THR_B16), .THR_B32(THR_B32)
  ) u_dith (
    .clk(clk), .rst_n(rst_n),
    .enable(enable && dith_en),
    .campaign_active(campaign_active),
    .metric_valid(metric_valid),
    .metric_value(metric_value),
    .ndwell(ndwell), .nblk(nblk), .rand_en(rand_en),
    .obs_gap(obs_gap), .rearm_n(rearm_n), .obs_active(obs_active),
    .dith_offset(dith_raw),
    .drift_valid(drift_valid), .drift_dir(drift_dir), .drift_mag(drift_mag),
    .dith_active(dith_active), .phase_o(dith_phase),
    .blk_pol_o(dith_blk_pol), .acc_o(), .acc_sat(dith_acc_sat)
  );

  assign dith_offset = dith_raw;

  //=============================================== campaign rate limiter ====
  // At most RL_MAX drift-initiated campaigns per rl_win metric responses.
  // Counted in RESPONSES, not clocks, so the bound does not change when the
  // measurement window or the clock rate changes.  rl_win == 0 disables it.
  // This is a CHATTER bound, not a correctness mechanism: a verdict the limiter
  // discards costs one delayed correction, never a wrong one, because the
  // campaign's own +-Delta probe remains the direction authority.
  localparam integer RLU_W = 8;

  wire                 rl_on   = (rl_win != {RL_W{1'b0}});
  reg  [RL_W-1:0]      rl_cnt;
  reg  [RLU_W-1:0]     rl_used;
  reg  [15:0]          rl_drop_cnt;

  wire rl_roll = metric_valid && rl_on && (rl_cnt >= (rl_win - {{(RL_W-1){1'b0}},1'b1}));
  wire rl_ok   = !rl_on || (rl_used < RL_MAX[RLU_W-1:0]);
  wire drift_fire = drift_valid && rl_ok;

  assign drift_req  = drift_fire;
  assign rl_dropped = rl_drop_cnt;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rl_cnt <= {RL_W{1'b0}}; rl_used <= {RLU_W{1'b0}}; rl_drop_cnt <= 16'd0;
    end else if (!enable) begin
      rl_cnt <= {RL_W{1'b0}}; rl_used <= {RLU_W{1'b0}};
    end else begin
      if (rl_roll)            rl_cnt <= {RL_W{1'b0}};
      else if (metric_valid)  rl_cnt <= rl_cnt + {{(RL_W-1){1'b0}},1'b1};

      if (rl_roll)            rl_used <= drift_fire ? {{(RLU_W-1){1'b0}},1'b1}
                                                    : {RLU_W{1'b0}};
      else if (drift_fire && (rl_used != {RLU_W{1'b1}}))
                              rl_used <= rl_used + {{(RLU_W-1){1'b0}},1'b1};

      if (drift_valid && !rl_ok && (rl_drop_cnt != 16'hFFFF))
                              rl_drop_cnt <= rl_drop_cnt + 16'd1;
    end
  end

  //----------------------------------------------- effective heater command
  // Identical arithmetic to mrr_tcu_phase3_top, so Q0 can compare the two.
  localparam integer HSUM_W = HCODE_W + 2;
  wire signed [HSUM_W-1:0] h_sum =
        $signed({2'b00, heater_code_core}) + $signed({{(HSUM_W-DITH_W){dith_raw[DITH_W-1]}}, dith_raw});

  wire signed [HSUM_W-1:0] h_lo = HCODE_MIN[HSUM_W-1:0];
  wire signed [HSUM_W-1:0] h_hi = HCODE_MAX[HSUM_W-1:0];
  wire signed [HSUM_W-1:0] h_cl = (h_sum < h_lo) ? h_lo :
                                  (h_sum > h_hi) ? h_hi : h_sum;
  assign heater_code = h_cl[HCODE_W-1:0];

  //-------------------------------------------------- elaboration contracts
  // synthesis translate_off
  initial begin
    if (MAX_LATENCY >= T_TIMEOUT)
      $display("FATAL mrr_tcu_phase4_top: MAX_LATENCY(%0d) >= T_TIMEOUT(%0d)",
               MAX_LATENCY, T_TIMEOUT);
    if (DITHER_AMP >= PROBE_DELTA)
      $display("FATAL mrr_tcu_phase4_top: DITHER_AMP(%0d) must stay well below PROBE_DELTA(%0d)",
               DITHER_AMP, PROBE_DELTA);
    if ((P4_EN != 0) && (P4_OBS == 0))
      $display("NOTE mrr_tcu_phase4_top: P4_EN=1 with P4_OBS=0 - the controller will accept an observation window the probe never requests");
    if ((P4_EN == 0) && (P4_OBS != 0))
      $display("FATAL mrr_tcu_phase4_top: P4_OBS=1 with P4_EN=0 - the probe would assert obs_active into a controller that ignores it");
    if (RL_MAX <= 0)
      $display("FATAL mrr_tcu_phase4_top: RL_MAX(%0d) must be positive", RL_MAX);
    if (u_ctrl.S_PLUS_SETTLE !== CAMP_LO[4:0])
      $display("FATAL mrr_tcu_phase4_top: S_PLUS_SETTLE is %0d, CAMP_LO is %0d",
               u_ctrl.S_PLUS_SETTLE, CAMP_LO);
    if (u_ctrl.S_VERIFY_WAIT !== CAMP_HI[4:0])
      $display("FATAL mrr_tcu_phase4_top: S_VERIFY_WAIT is %0d, CAMP_HI is %0d",
               u_ctrl.S_VERIFY_WAIT, CAMP_HI);
  end
  // synthesis translate_on

endmodule
