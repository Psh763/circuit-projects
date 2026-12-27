//============================================================================
// mrr_tcu_phase3_top  -  Phase-2B core + Phase-3 background dither probe
//----------------------------------------------------------------------------
// Adds slow-thermal-drift observability to the ACCEPTED Phase-2B datapath
// without modifying any committed module.  This wrapper instantiates
// mrr_tcu_phase2_top (which itself instantiates the unmodified Phase-1
// controller and Phase-2A metric engine) and adds mrr_dither_probe beside it.
//
//   heater_code_eff = clamp( heater_code_core + dith_offset )
//
// The dither probe is driven from the observability ports Phase-2B already
// exports (campaign_active, metric_valid_o, metric_value_o), so nothing inside
// the verified path changes.  With DITH_EN = 0 the effective heater code is
// bit-identical to Phase-2B, which is how the existing regression stays
// reproducible through this wrapper.
//
// Claim scope (behavioural study, 2026-10-06):
//   Phase-3 SUBSTANTIALLY RELAXES the tau_amp dependence over the tested
//   behavioural-model range, provided the heater can follow the selected
//   dither cadence.  It does NOT eliminate it.  Design condition:
//                    tau_heater  <=  NDWELL  <=  tau_amp
//
// Style: synthesizable Verilog-2001 subset.
//============================================================================
module mrr_tcu_phase3_top #(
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
  parameter integer DITHER_AMP  = 1,   // 1, not 2: see WATCHDOG INTERACTION
  parameter integer NDWELL_W    = 8,
  parameter integer NBLK_W      = 8,
  parameter integer ACC_W       = 32,
  parameter integer DECIDE_THR  = 20000,
  parameter integer LFSR_SEED   = 16'hACE1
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
  input  wire                  dith_en,   // 0 => bit-identical to Phase-2B
  input  wire [NDWELL_W-1:0]   ndwell,
  input  wire [NBLK_W-1:0]     nblk,
  input  wire                  rand_en,
  // ---- effective heater command (what the thermal plant sees) ----
  output wire [HCODE_W-1:0]    heater_code,       // core + dither, clamped
  output wire [HCODE_W-1:0]    heater_code_core,  // Phase-2B value, unmodified
  // ---- Phase-1 controller outputs (pass-through) ----
  output wire                  lock,
  output wire [1:0]            action,
  output wire                  sat,
  output wire                  relock_fail,
  output wire                  err_timeout,
  output wire                  metric_degenerate,
  output wire [4:0]            state_o,
  // ---- Phase-2B observability (pass-through) ----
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
  // ---- Phase-3 outputs ----
  output wire signed [DITH_W-1:0] dith_offset,
  output wire                  drift_valid,
  output wire                  drift_dir,
  output wire [ACC_W-1:0]      drift_mag,
  output wire                  dith_active,
  output wire [1:0]            dith_phase,
  output wire                  dith_blk_pol,
  output wire                  dith_acc_sat
);

  //-------------------------------------------- unmodified Phase-2B instance
  mrr_tcu_phase2_top #(
    .METRIC_W(METRIC_W), .HCODE_W(HCODE_W), .HCODE_RST(HCODE_RST),
    .HCODE_MIN(HCODE_MIN), .HCODE_MAX(HCODE_MAX), .PROBE_DELTA(PROBE_DELTA),
    .CORR_STEP(CORR_STEP), .AVG_N_LOG2(AVG_N_LOG2), .CORR_MAX(CORR_MAX),
    .T_SETTLE(T_SETTLE), .T_WATCH(T_WATCH), .T_TIMEOUT(T_TIMEOUT),
    .WD_NUM(WD_NUM), .WD_SHIFT(WD_SHIFT), .DZ_NUM(DZ_NUM), .DZ_SHIFT(DZ_SHIFT),
    .METRIC_HIGH_IS_BETTER(METRIC_HIGH_IS_BETTER),
    .NS_LOG2(NS_LOG2), .AMP_W(AMP_W), .ALPHA_NUM(ALPHA_NUM),
    .METRIC_GAIN(METRIC_GAIN), .METRIC_FULL(METRIC_FULL),
    .METRIC_FLOOR(METRIC_FLOOR), .METRIC_RST(METRIC_RST),
    .MAX_LATENCY(MAX_LATENCY), .CAMP_LO(CAMP_LO), .CAMP_HI(CAMP_HI)
  ) u_p2 (
    .clk(clk), .rst_n(rst_n), .enable(enable),
    .samp_valid(samp_valid), .cmp_lo(cmp_lo), .cmp_hi(cmp_hi),
    .amp_est(amp_est), .ctr_est(ctr_est),
    .heater_code(heater_code_core),
    .lock(lock), .action(action), .sat(sat), .relock_fail(relock_fail),
    .err_timeout(err_timeout), .metric_degenerate(metric_degenerate),
    .state_o(state_o),
    .campaign_active(campaign_active), .norm_frozen(norm_frozen),
    .thr_lo(thr_lo), .thr_hi(thr_hi),
    .measure_req_o(measure_req_o), .metric_valid_o(metric_valid_o),
    .metric_value_o(metric_value_o), .metric_busy_o(metric_busy_o),
    .metric_timeout_o(metric_timeout_o), .metric_saturated_o(metric_saturated_o),
    .e_count_o(e_count_o), .n_samp_o(n_samp_o)
  );

  //------------------------------------------------- Phase-3 dither probe
  wire signed [DITH_W-1:0] dith_raw;

  mrr_dither_probe #(
    .METRIC_W(METRIC_W), .DITH_W(DITH_W), .DITHER_AMP(DITHER_AMP),
    .NDWELL_W(NDWELL_W), .NBLK_W(NBLK_W), .ACC_W(ACC_W),
    .DECIDE_THR(DECIDE_THR), .LFSR_SEED(LFSR_SEED)
  ) u_dith (
    .clk(clk), .rst_n(rst_n),
    .enable(enable && dith_en),
    .campaign_active(campaign_active),
    .metric_valid(metric_valid_o),
    .metric_value(metric_value_o),
    .ndwell(ndwell), .nblk(nblk), .rand_en(rand_en),
    .obs_gap(4'd0), .rearm_n(8'd0), .obs_active(),
    .dith_offset(dith_raw),
    .drift_valid(drift_valid), .drift_dir(drift_dir), .drift_mag(drift_mag),
    .dith_active(dith_active), .phase_o(dith_phase),
    .blk_pol_o(dith_blk_pol), .acc_o(), .acc_sat(dith_acc_sat)
  );

  assign dith_offset = dith_raw;

  //----------------------------------------------- effective heater command
  // Signed sum, then clamp into [HCODE_MIN, HCODE_MAX].  With dith_en = 0 the
  // probe holds dith_raw at zero, so heater_code == heater_code_core exactly.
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
      $display("FATAL mrr_tcu_phase3_top: MAX_LATENCY(%0d) >= T_TIMEOUT(%0d)",
               MAX_LATENCY, T_TIMEOUT);
    if (DITHER_AMP >= PROBE_DELTA)
      $display("FATAL mrr_tcu_phase3_top: DITHER_AMP(%0d) must stay well below PROBE_DELTA(%0d)",
               DITHER_AMP, PROBE_DELTA);
    if (HSUM_W <= DITH_W)
      $display("FATAL mrr_tcu_phase3_top: HSUM_W(%0d) <= DITH_W(%0d)", HSUM_W, DITH_W);
  end
  // synthesis translate_on

endmodule
