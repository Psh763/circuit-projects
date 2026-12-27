//============================================================================
// mrr_tcu_phase2_top  -  Phase-2B integration wrapper
//----------------------------------------------------------------------------
// Wires the VERIFIED Phase-1 controller (rtl/mrr_tcu_ctrl.v, checkpoint
// 070e670, 62/0) to the VERIFIED Phase-2A metric engine
// (rtl/mrr_metric_engine.v, 125/0) with NO changes to either.
//
// This file is wrapper-level integration only.  It does not touch the Phase-1
// FSM, the watchdog or dead-zone equations, the heater probe sequence, or the
// timeout policy.
//
//----------------------------------------------------------------------------
// campaign_active
//----------------------------------------------------------------------------
// The metric engine must freeze its normalisation basis for the whole +d/-d/
// VERIFY campaign.  The controller already exposes its state as state_o, and
// the campaign states happen to be CONTIGUOUS in the current encoding:
//
//   S_PLUS_SETTLE  = 7    S_PLUS_REQ   = 8    S_PLUS_WAIT   = 9
//   S_MINUS_SETTLE = 10   S_MINUS_REQ  = 11   S_MINUS_WAIT  = 12
//   S_DECIDE       = 13   S_CORR_SETTLE= 14   S_VERIFY_REQ  = 15
//   S_VERIFY_WAIT  = 16
//
// so the decode is a simple range test and no new controller output is needed.
// That contiguity is an ASSUMPTION about someone else's encoding, so it is
// checked at elaboration below against the controller's own localparams via a
// downward hierarchical reference.  If the encoding is ever renumbered the
// check fires instead of silently freezing the wrong states.
//
// Baseline acquisition (states 1..3) and watchdog monitoring (states 4..6) are
// deliberately NOT frozen: outside a campaign the normalisation MUST track so
// that a quasi-static optical-power change does not look like detuning.  A
// change arriving in the middle of one measurement is already covered by the
// engine's own metric_busy freeze.
//
//----------------------------------------------------------------------------
// Why the freeze is load-bearing (not just hygiene)
//----------------------------------------------------------------------------
// At alpha = 1/2 the thresholds sit exactly on the nominal signal levels, so
// with a perfectly adapted amp_est the in-band probability is 0.5 for ANY eye
// amplitude.  If amp_est were allowed to track during the campaign, the +d and
// -d measurements would both read ~0.5*Ns and the direction decision would
// have NO SIGNAL AT ALL.  Freezing is what gives the probe its gradient.
//
//----------------------------------------------------------------------------
// Timing contract (checked at elaboration)
//----------------------------------------------------------------------------
//   NS_TOTAL * SAMP_PERIOD + 2  <=  MAX_LATENCY  <  T_TIMEOUT
//
// The right-hand inequality is mandatory: the engine must give up BEFORE the
// controller does, otherwise a response can arrive after the controller has
// already abandoned the request.  Note the controller resets its tmr on every
// *_REQ state and on every metric_valid, so T_TIMEOUT applies PER RESPONSE,
// not across the whole AVG_N accumulation.
//
// SAMP_PERIOD (clocks per samp_valid) is a property of the front end, not of
// this wrapper, so the left-hand inequality is checked in the testbench where
// the cadence is actually known.
//============================================================================
module mrr_tcu_phase2_top #(
  // ---- controller (Phase-1, values unchanged except the scaled timers) ----
  parameter integer METRIC_W    = 16,
  parameter integer HCODE_W     = 10,
  parameter integer HCODE_RST   = 512,
  parameter integer HCODE_MIN   = 0,
  parameter integer HCODE_MAX   = 1023,
  parameter integer PROBE_DELTA = 8,
  parameter integer CORR_STEP   = 4,
  parameter integer AVG_N_LOG2  = 4,
  parameter integer CORR_MAX    = 16,
  parameter integer T_SETTLE    = 8,      // SIMULATION-ONLY (silicon: 1000)
  parameter integer T_WATCH     = 40,     // SIMULATION-ONLY (silicon: 5000)
  parameter integer T_TIMEOUT   = 512,    // SIMULATION-ONLY (silicon: 65535)
  parameter integer WD_NUM      = 10,
  parameter integer WD_SHIFT    = 7,
  parameter integer DZ_NUM      = 12,
  parameter integer DZ_SHIFT    = 8,
  parameter integer METRIC_HIGH_IS_BETTER = 1,
  // ---- metric engine (Phase-2A, G*Ns preserved) ----
  parameter integer NS_LOG2     = 7,      // SIMULATION-ONLY (silicon: 14)
  parameter integer AMP_W       = 10,
  parameter integer ALPHA_NUM   = 8,      // alpha = 1/2
  parameter integer METRIC_GAIN = 384,    // SIMULATION-ONLY: 384*128 == 3*16384
  parameter integer METRIC_FULL = 65535,
  parameter integer METRIC_FLOOR= 256,
  parameter integer METRIC_RST  = 32768,
  parameter integer MAX_LATENCY = 384,    // SIMULATION-ONLY, must be < T_TIMEOUT
  // ---- campaign decode ----
  parameter integer CAMP_LO     = 7,      // S_PLUS_SETTLE
  parameter integer CAMP_HI     = 16      // S_VERIFY_WAIT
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
  // ---- controller outputs ----
  output wire [HCODE_W-1:0]    heater_code,
  output wire                  lock,
  output wire [1:0]            action,
  output wire                  sat,
  output wire                  relock_fail,
  output wire                  err_timeout,
  output wire                  metric_degenerate,
  output wire [4:0]            state_o,
  // ---- observability (no functional role) ----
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
  output wire [NS_LOG2:0]      n_samp_o
);

  wire                measure_req;
  wire                metric_valid;
  wire [METRIC_W-1:0] metric_value;

  assign measure_req_o      = measure_req;
  assign metric_valid_o     = metric_valid;
  assign metric_value_o     = metric_value;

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
    .METRIC_HIGH_IS_BETTER(METRIC_HIGH_IS_BETTER)
  ) u_ctrl (
    .clk(clk), .rst_n(rst_n), .enable(enable),
    .measure_req(measure_req),
    .metric_valid(metric_valid),
    .metric_value(metric_value),
    .obs_active(1'b0), .drift_req(1'b0),
    .heater_code(heater_code),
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

  //==================================================== elaboration checks
  // synthesis translate_off
  initial begin
    // 1. the engine must give up strictly before the controller
    if (MAX_LATENCY >= T_TIMEOUT)
      $display("FATAL mrr_tcu_phase2_top: MAX_LATENCY(%0d) >= T_TIMEOUT(%0d) - a stale metric response could outlive the controller's own timeout",
               MAX_LATENCY, T_TIMEOUT);
    // 2. one window must fit inside the engine's own abort limit
    if ((1 << NS_LOG2) + 2 > MAX_LATENCY)
      $display("FATAL mrr_tcu_phase2_top: window 2^NS_LOG2(%0d)+2 > MAX_LATENCY(%0d): even a gapless samp_valid cannot complete",
               (1 << NS_LOG2), MAX_LATENCY);
    // 3. the campaign_active range decode must still match the controller's
    //    own state encoding.  Downward hierarchical references to a child's
    //    localparams; if the encoding is renumbered these fire.
    if (u_ctrl.S_PLUS_SETTLE  !== CAMP_LO[4:0])
      $display("FATAL mrr_tcu_phase2_top: S_PLUS_SETTLE is %0d, CAMP_LO is %0d",
               u_ctrl.S_PLUS_SETTLE, CAMP_LO);
    if (u_ctrl.S_VERIFY_WAIT  !== CAMP_HI[4:0])
      $display("FATAL mrr_tcu_phase2_top: S_VERIFY_WAIT is %0d, CAMP_HI is %0d",
               u_ctrl.S_VERIFY_WAIT, CAMP_HI);
    // 4. contiguity: all ten campaign states inside [CAMP_LO, CAMP_HI], and
    //    none of the seven non-campaign states inside it.
    if (!(u_ctrl.S_PLUS_SETTLE  >= CAMP_LO && u_ctrl.S_PLUS_SETTLE  <= CAMP_HI &&
          u_ctrl.S_PLUS_REQ     >= CAMP_LO && u_ctrl.S_PLUS_REQ     <= CAMP_HI &&
          u_ctrl.S_PLUS_WAIT    >= CAMP_LO && u_ctrl.S_PLUS_WAIT    <= CAMP_HI &&
          u_ctrl.S_MINUS_SETTLE >= CAMP_LO && u_ctrl.S_MINUS_SETTLE <= CAMP_HI &&
          u_ctrl.S_MINUS_REQ    >= CAMP_LO && u_ctrl.S_MINUS_REQ    <= CAMP_HI &&
          u_ctrl.S_MINUS_WAIT   >= CAMP_LO && u_ctrl.S_MINUS_WAIT   <= CAMP_HI &&
          u_ctrl.S_DECIDE       >= CAMP_LO && u_ctrl.S_DECIDE       <= CAMP_HI &&
          u_ctrl.S_CORR_SETTLE  >= CAMP_LO && u_ctrl.S_CORR_SETTLE  <= CAMP_HI &&
          u_ctrl.S_VERIFY_REQ   >= CAMP_LO && u_ctrl.S_VERIFY_REQ   <= CAMP_HI &&
          u_ctrl.S_VERIFY_WAIT  >= CAMP_LO && u_ctrl.S_VERIFY_WAIT  <= CAMP_HI))
      $display("FATAL mrr_tcu_phase2_top: a campaign state falls outside [%0d,%0d]",
               CAMP_LO, CAMP_HI);
    if (( u_ctrl.S_IDLE         >= CAMP_LO && u_ctrl.S_IDLE         <= CAMP_HI) ||
        ( u_ctrl.S_BASE_SETTLE  >= CAMP_LO && u_ctrl.S_BASE_SETTLE  <= CAMP_HI) ||
        ( u_ctrl.S_BASE_REQ     >= CAMP_LO && u_ctrl.S_BASE_REQ     <= CAMP_HI) ||
        ( u_ctrl.S_BASE_WAIT    >= CAMP_LO && u_ctrl.S_BASE_WAIT    <= CAMP_HI) ||
        ( u_ctrl.S_WATCH_DELAY  >= CAMP_LO && u_ctrl.S_WATCH_DELAY  <= CAMP_HI) ||
        ( u_ctrl.S_WATCH_REQ    >= CAMP_LO && u_ctrl.S_WATCH_REQ    <= CAMP_HI) ||
        ( u_ctrl.S_WATCH_WAIT   >= CAMP_LO && u_ctrl.S_WATCH_WAIT   <= CAMP_HI))
      $display("FATAL mrr_tcu_phase2_top: a NON-campaign state falls inside [%0d,%0d] and would be frozen",
               CAMP_LO, CAMP_HI);
    // 5. G*Ns scaling: the metric scale must match the Phase-2A full-size set
    if (METRIC_GAIN * (1 << NS_LOG2) != 49152)
      $display("WARNING mrr_tcu_phase2_top: METRIC_GAIN*Ns = %0d, not the Phase-2A 3*16384 = 49152; the metric scale differs from the frozen configuration",
               METRIC_GAIN * (1 << NS_LOG2));
  end
  // synthesis translate_on

endmodule
