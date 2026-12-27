//============================================================================
// mrr_tcu_ctrl  -  MRR thermal-control unit, Phase-1 controller core
//----------------------------------------------------------------------------
// Scope (SPEC v0.2):
//   TRACKING controller only.  Assumes the heater is ALREADY coarse-locked.
//   Initial resonance acquisition / search is OUT OF SCOPE.
//   The sensor is abstract (metric_valid / metric_value); no histogram or
//   CV_ref arithmetic lives here.
//
// Key properties:
//   * m_lock is a CALIBRATED REFERENCE latched once per lock acquisition and
//     NEVER re-latched after a correction.            (SPEC v0.2 review #1)
//   * Every threshold test is cross-multiplied: no divider, no sqrt.
//   * A correction campaign is bounded by CORR_MAX.  Exhausting it raises
//     relock_fail and FREEZES the heater - the controller-level guard against
//     false thermal correction when the metric moved for a reason the heater
//     cannot fix (e.g. input optical power drift).
//   * Degenerate denominators are guarded: m_lock==0 inhibits the watchdog,
//     (M+ + M-)==0 forces HOLD.                       (SPEC v0.2 review #7)
//   * A measurement timeout inside a PROBE or VERIFY state restores the
//     heater to h_base, KEEPS m_lock and returns to the watchdog loop.  It
//     must not fall through S_IDLE, which would latch the temporary probe/
//     correction code as the new h_base and re-reference m_lock to it.
//   * A response is accepted only AFTER its request cycle (resp_ok).  The
//     metric engine restarts its window on the request edge, so a
//     metric_valid seen while tmr == 0 in a WAIT state belongs to a window
//     requested earlier - e.g. one left running across an enable restart,
//     because the engine is not reset by enable - and is ignored.  (B4 fix)
//
//----------------------------------------------------------------------------
// PHASE-4 EXTENSION  (SPEC v0.5 draft, architecture A)   --  P4_EN = 0 => inert
//
//   Phase-3 proved that a background dither restores observability of a slow
//   thermal drift that the relative watchdog cannot see.  Its decision needs an
//   uninterrupted observation window of many metric responses, but the watchdog
//   is NOT an independent monitor: it is a decision taken in S_WATCH_WAIT on
//   this controller's OWN measure_req response, and the probe demodulates those
//   same responses.  Any wrapper that withholds or delays metric_valid to buy a
//   quiet window therefore recreates the Phase-1 reference-corruption bug class
//   (S_WATCH_WAIT timeout -> S_IDLE -> h_base AND m_lock are re-latched).
//
//   So the window is granted HERE, and granted in the narrowest possible way:
//
//     EVERY accepted response (resp_ok) in S_WATCH_WAIT is consumed as before and tmr
//     is reset exactly as before.  The ONLY thing the observation window
//     changes is the single combinational term that decides whether the
//     ordinary relative trip ACTS:
//
//         wd_act = wd_hard || (wd_trip && !obs_inh)
//
//     There is NO separate observation branch.  The FSM case statement is
//     therefore modified on exactly ONE line, and no path exists that consumes
//     a response while skipping the ordinary watchdog decision.
//
//   New inputs / parameters:
//     obs_active  (in)  - probe is mid-decision; suppress the ordinary ACTION
//     drift_req   (in)  - 1-cycle pulse: the probe reached an above-threshold
//                         verdict and requests a campaign
//     WD_NUM_HARD (par) - a second, much looser relative threshold that always
//                         ACTS, so a broken or hostile probe cannot blind the
//                         watchdog to a gross loss of lock.  Characterized in
//                         Phase-4 STEP 0C.  SIMULATION-ONLY value, like WD_NUM.
//     OBS_MAX_RESP(par) - hard cap on granted responses.  At the cap obs_inh
//                         simply goes low and ordinary watchdog behaviour is
//                         RESTORED; the cap creates no branch of its own.
//
//   drift_req only REQUESTS a campaign.  The campaign still measures
//   +PROBE_DELTA and -PROBE_DELTA and the existing dead-zone decision remains
//   the SOLE direction authority; the probe's own sign is deliberately NOT used
//   to skip either probe.  A false request therefore costs one campaign that
//   lands in the dead zone (ACT_HOLD, heater unmoved), never a wrong-direction
//   correction.
//
//   wd_hard is a STRICT SUBSET of wd_trip (WD_NUM_HARD > WD_NUM with a shared
//   WD_SHIFT), so it needs no entry path of its own.
//
//   wd_hard deliberately does NOT override relock_fail.  relock_fail is an
//   accepted Phase-1 safety property (freeze the heater when the metric moved
//   for a reason the heater cannot fix) and is orthogonal to probe liveness.
//
//   LIFECYCLE: drift_pend and obs_cnt are updated in their OWN always blocks,
//   NOT inside the FSM case statement, so no FSM branch can swallow a
//   drift_req pulse.  Each has one explicit priority list; see below.
//
// Style: synthesizable Verilog-2001 subset (portable to Vivado / DC).
//============================================================================
module mrr_tcu_ctrl #(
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
  // ---- Phase-4.  P4_EN = 0 reproduces Phase-1/2B exactly (STEP 2 equivalence)
  parameter integer P4_EN        = 0,
  parameter integer WD_NUM_HARD  = 40,   // SIMULATION-ONLY, from STEP 0C
  parameter integer OBS_MAX_RESP = 80    // NDWELL=2, NBLK<=8.  Use 320 for the
                                         // NBLK=32 characterization override.
)(
  input  wire                 clk,
  input  wire                 rst_n,
  input  wire                 enable,
  output reg                  measure_req,
  input  wire                 metric_valid,
  input  wire [METRIC_W-1:0]  metric_value,
  // ---- Phase-4 observation interface.  Tie both to 0 when P4_EN = 0.
  input  wire                 obs_active,
  input  wire                 drift_req,
  output reg  [HCODE_W-1:0]   heater_code,
  output reg                  lock,
  output reg  [1:0]           action,
  output reg                  sat,
  output reg                  relock_fail,
  output reg                  err_timeout,
  output reg                  metric_degenerate,
  output wire [4:0]           state_o
);

  localparam [1:0] ACT_HOLD = 2'b00, ACT_HEATP = 2'b01, ACT_HEATM = 2'b10;

  localparam [4:0]
    S_IDLE       = 5'd0,  S_BASE_SETTLE = 5'd1,  S_BASE_REQ    = 5'd2,
    S_BASE_WAIT  = 5'd3,  S_WATCH_DELAY = 5'd4,  S_WATCH_REQ   = 5'd5,
    S_WATCH_WAIT = 5'd6,  S_PLUS_SETTLE = 5'd7,  S_PLUS_REQ    = 5'd8,
    S_PLUS_WAIT  = 5'd9,  S_MINUS_SETTLE= 5'd10, S_MINUS_REQ   = 5'd11,
    S_MINUS_WAIT = 5'd12, S_DECIDE      = 5'd13, S_CORR_SETTLE = 5'd14,
    S_VERIFY_REQ = 5'd15, S_VERIFY_WAIT = 5'd16;

  function integer clog2; input integer v; integer i;
    begin clog2 = 1; for (i = v-1; i > 1; i = i >> 1) clog2 = clog2 + 1; end
  endfunction

  localparam integer AVG_N  = (1 << AVG_N_LOG2);
  localparam integer ACC_W  = METRIC_W + AVG_N_LOG2;
  localparam integer TMR_W  = clog2((T_TIMEOUT > T_WATCH ? T_TIMEOUT : T_WATCH) + 2) + 1;
  localparam integer PCNT_W = AVG_N_LOG2 + 2;
  localparam integer CCNT_W = clog2(CORR_MAX + 2) + 1;
  localparam integer WCMP_W = METRIC_W + WD_SHIFT + 8;
  localparam integer DCMP_W = ACC_W    + DZ_SHIFT + 10;
  localparam integer HEXT_W = HCODE_W + 4;
  localparam integer OCNT_W = clog2(OBS_MAX_RESP + 2) + 1;   // Phase-4

  reg [4:0]          state;
  reg [TMR_W-1:0]    tmr;
  reg [PCNT_W-1:0]   pair_cnt;
  reg [CCNT_W-1:0]   corr_cnt;
  reg [METRIC_W-1:0] m_lock;
  reg [ACC_W-1:0]    acc_p, acc_m;
  reg [HCODE_W-1:0]  h_base;
  reg                probe_clamped;
  reg [OCNT_W-1:0]   obs_cnt;      // Phase-4: granted responses, saturating
  reg                drift_pend;   // Phase-4: probe verdict awaiting entry

  assign state_o = state;

  // synthesis translate_off
  initial begin
    if ((P4_EN != 0) && (WD_NUM_HARD <= WD_NUM))
      $display("FATAL mrr_tcu_ctrl: WD_NUM_HARD(%0d) must exceed WD_NUM(%0d)",
               WD_NUM_HARD, WD_NUM);
    if ((P4_EN != 0) && (OBS_MAX_RESP <= 0))
      $display("FATAL mrr_tcu_ctrl: OBS_MAX_RESP(%0d) must be positive",
               OBS_MAX_RESP);
  end
  // synthesis translate_on

  //-------------------------------------------------------------- clamping
  function [HEXT_W-1:0] clamp_h;
    input signed [HEXT_W-1:0] v;
    begin
      if (v < HCODE_MIN)      clamp_h = HCODE_MIN[HEXT_W-1:0];
      else if (v > HCODE_MAX) clamp_h = HCODE_MAX[HEXT_W-1:0];
      else                    clamp_h = v[HEXT_W-1:0];
    end
  endfunction
  function clamped_q;
    input signed [HEXT_W-1:0] v;
    begin clamped_q = (v < HCODE_MIN) || (v > HCODE_MAX); end
  endfunction

  wire signed [HEXT_W-1:0] h_ext   = $signed({4'b0, h_base});
  wire signed [HEXT_W-1:0] h_plus  = h_ext + PROBE_DELTA;
  wire signed [HEXT_W-1:0] h_minus = h_ext - PROBE_DELTA;

  //-------- watchdog, evaluated combinationally on the INCOMING sample -----
  //   |m - m_lock| * 2^WD_SHIFT  >  WD_NUM * m_lock
  //   m_lock == 0 => relative test undefined => never trip (safe HOLD)
  wire [METRIC_W-1:0] wd_abs = (metric_value > m_lock) ? (metric_value - m_lock)
                                                      : (m_lock - metric_value);
  wire [WCMP_W-1:0] wd_lhs = {{(WCMP_W-METRIC_W){1'b0}}, wd_abs} << WD_SHIFT;
  wire [WCMP_W-1:0] wd_rhs = WD_NUM * {{(WCMP_W-METRIC_W){1'b0}}, m_lock};
  wire              wd_trip = (m_lock != 0) && (wd_lhs > wd_rhs);

  //-------------------------------------------------------------- dead-zone
  //   |M+ - M-| * 2^(DZ_SHIFT+1)  >  DZ_NUM * (M+ + M-)
  wire [ACC_W:0]    dz_sum = {1'b0, acc_p} + {1'b0, acc_m};
  wire [ACC_W-1:0]  dz_abs = (acc_p > acc_m) ? (acc_p - acc_m) : (acc_m - acc_p);
  wire [DCMP_W-1:0] dz_lhs = {{(DCMP_W-ACC_W){1'b0}}, dz_abs} << (DZ_SHIFT+1);
  wire [DCMP_W-1:0] dz_rhs = DZ_NUM * {{(DCMP_W-ACC_W-1){1'b0}}, dz_sum};
  wire              dz_out = (dz_sum != 0) && (dz_lhs > dz_rhs);

  // Move toward the better metric.  Physical heater/ring polarity is
  // irrelevant: +-DELTA is applied to the heater code itself, so the probe
  // already measures which code direction is better.
  wire better_is_plus = (METRIC_HIGH_IS_BETTER != 0) ? (acc_p > acc_m)
                                                     : (acc_p < acc_m);
  wire act_now = dz_out && !probe_clamped;   // asymmetric probe => forced HOLD
  wire signed [HEXT_W-1:0] h_corr =
        h_ext + (better_is_plus ? CORR_STEP : -CORR_STEP);

  wire tmo = (tmr >= T_TIMEOUT-1);

  // B4: S_*_REQ clears tmr and raises measure_req; the engine sees that edge in
  // the first WAIT cycle (tmr == 0) and cannot answer it before Ns+1 cycles, so
  // a metric_valid while tmr == 0 is a stale answer to an older request.  tmo
  // implies tmr != 0, so kill_now (which needs !metric_valid && tmo) is unchanged.
  wire resp_ok = metric_valid && (tmr != {TMR_W{1'b0}});

  //=================================================== Phase-4 combinational
  // p4 is a constant: every Phase-4 term below folds away at P4_EN = 0, and
  // because (0 && x) == 0 in Verilog an UNDRIVEN obs_active / drift_req cannot
  // propagate x into any register or output.
  wire p4 = (P4_EN != 0);

  // Second, much looser relative threshold.  wd_hard => wd_trip, always.
  wire [WCMP_W-1:0] wd_rhs_hard = WD_NUM_HARD * {{(WCMP_W-METRIC_W){1'b0}}, m_lock};
  wire              wd_hard = p4 && (m_lock != 0) && (wd_lhs > wd_rhs_hard);

  // Suppression is qualified COMBINATIONALLY.  Reaching OBS_MAX_RESP drops
  // obs_inh, which restores ordinary watchdog behaviour; it does not branch.
  // lock and !relock_fail are checked HERE, in the controller, rather than
  // trusting the probe to honour its own gating contract: suppression is
  // accepted only while this controller itself considers the operating point
  // locked and not frozen.  Every term fails SAFE (obs_inh low => ordinary
  // watchdog).  campaign_act is deliberately NOT included - S_WATCH_WAIT, the
  // only place obs_inh is read, is already outside the campaign range.
  wire obs_cap = (obs_cnt >= OBS_MAX_RESP[OCNT_W-1:0]);
  wire obs_inh = p4 && obs_active && lock && !relock_fail && !obs_cap;

  // THE single watchdog-action term.  At P4_EN = 0 this is literally wd_trip.
  wire wd_act = wd_hard || (wd_trip && !obs_inh);

  wire drift_go     = p4 && drift_pend;
  wire campaign_act = (state >= S_PLUS_SETTLE) && (state <= S_VERIFY_WAIT);

  // Exact combinational detector for "err_timeout is being set THIS cycle".
  // It kills a pending verdict across any disturbance that re-enters S_IDLE and
  // re-latches h_base and m_lock.  Every lock 1->0 transition in this FSM is
  // either this condition or a campaign entry, so no lock-edge detector is
  // needed.  Note kill_now requires !metric_valid, so it can NEVER coincide
  // with a drift_req that accompanies a metric response.
  wire in_wait  = (state == S_BASE_WAIT)  || (state == S_WATCH_WAIT) ||
                  (state == S_PLUS_WAIT)  || (state == S_MINUS_WAIT) ||
                  (state == S_VERIFY_WAIT);
  wire kill_now = p4 && in_wait && !metric_valid && tmo;

  // drift_pend lifecycle terms.
  //   drq_cap  : capture a request.  The STEP-0 validity conditions are checked
  //              HERE: a faulty or stale probe request while lock is low, during
  //              a campaign, or while frozen by relock_fail is ignored by the
  //              controller itself rather than trusted not to arrive.
  //   pend_clr : the verdict has been acted on - S_WATCH_WAIT processed a
  //              response that either started a campaign (wd_act or drift_go)
  //              or was inhibited by relock_fail.  Both reach the same term.
  wire drq_cap  = p4 && drift_req && lock && !campaign_act && !relock_fail;
  wire pend_clr = (state == S_WATCH_WAIT) && resp_ok && (wd_act || drift_go);

  //============================= Phase-4 register 1 of 2 : drift_pend ========
  // Independent of the FSM below.  CAPTURE sits ABOVE consume, so a drift_req
  // pulse is never lost when it coincides with the final metric_valid of an
  // observation window, with obs_active falling, or with a campaign entry.
  always @(posedge clk or negedge rst_n) begin
    if      (!rst_n)    drift_pend <= 1'b0;   // L0  reset
    else if (!enable)   drift_pend <= 1'b0;   // L1  disabled
    else if (!p4)       drift_pend <= 1'b0;   // L2  Phase-4 off (const fold)
    else if (kill_now)  drift_pend <= 1'b0;   // L3  stale kill (no metric_valid)
    else if (drq_cap)   drift_pend <= 1'b1;   // L4  CAPTURE   - beats L5
    else if (pend_clr)  drift_pend <= 1'b0;   // L5  consume
  end

  //============================= Phase-4 register 2 of 2 : obs_cnt ==========
  // Counts the responses for which suppression was ACTUALLY granted - the
  // increment is gated by obs_inh, not merely by obs_active - and SATURATES at
  // OBS_MAX_RESP.  Counting responses that obs_inh refused (lock low, frozen,
  // already capped) would let a transient unlock eat the budget and cut a
  // legitimate window short, so OBS_MAX_RESP would no longer bound what it
  // names.  Cleared while obs_active is low, which is identical to a
  // falling-edge re-arm because obs_cnt is only read while obs_active is high
  // - and, unlike a timer, it cannot be defeated by a probe that simply keeps
  // asserting obs_active.
  //
  // The budget must hold responses from ONE valid locked observation epoch, so
  // it is also cleared whenever that epoch ends - lock lost or relock_fail - and
  // not merely frozen.  A faulty probe that holds obs_active through a transient
  // unlock therefore cannot resume a half-spent budget into the NEW lock epoch.
  always @(posedge clk or negedge rst_n) begin
    if      (!rst_n)                obs_cnt <= 0;   // L0  reset
    else if (!enable)               obs_cnt <= 0;   // L1  disabled
    else if (!p4 || !obs_active || !lock || relock_fail)
                                    obs_cnt <= 0;   // L2  off / re-arm / epoch end
    else if (kill_now)              obs_cnt <= 0;   // L3  stale kill
    else if (obs_inh && resp_ok) obs_cnt <= obs_cnt + 1'b1;       // L4 saturating
  end

  //============================================================== sequential
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state <= S_IDLE; tmr <= 0; pair_cnt <= 0; corr_cnt <= 0;
      m_lock <= 0; acc_p <= 0; acc_m <= 0;
      h_base      <= HCODE_RST[HCODE_W-1:0];
      heater_code <= HCODE_RST[HCODE_W-1:0];
      lock <= 1'b0; action <= ACT_HOLD; sat <= 1'b0;
      relock_fail <= 1'b0; err_timeout <= 1'b0; metric_degenerate <= 1'b0;
      measure_req <= 1'b0; probe_clamped <= 1'b0;
    end else if (!enable) begin
      // heater_code deliberately HELD - no thermal slam on disable
      state <= S_IDLE; tmr <= 0; pair_cnt <= 0; corr_cnt <= 0;
      acc_p <= 0; acc_m <= 0; lock <= 1'b0; measure_req <= 1'b0;
      relock_fail <= 1'b0; err_timeout <= 1'b0; probe_clamped <= 1'b0;
    end else begin
      measure_req <= 1'b0;                       // default: 1-cycle pulse

      case (state)
      //--------------------------------------------------------------- IDLE
      S_IDLE: begin
        tmr <= 0; corr_cnt <= 0;
        h_base <= heater_code;
        state  <= S_BASE_SETTLE;
      end

      //------------------------------------------ initial lock calibration
      S_BASE_SETTLE:
        if (tmr >= T_SETTLE-1) begin tmr <= 0; state <= S_BASE_REQ; end
        else tmr <= tmr + 1'b1;

      S_BASE_REQ: begin measure_req <= 1'b1; tmr <= 0; state <= S_BASE_WAIT; end

      S_BASE_WAIT:
        if (resp_ok) begin
          m_lock <= metric_value;               // <<< ONLY place m_lock is set
          metric_degenerate <= (metric_value == 0);
          lock <= 1'b1; relock_fail <= 1'b0; corr_cnt <= 0;
          err_timeout <= 1'b0;          // cleared by a successful lock
          action <= ACT_HOLD; tmr <= 0; state <= S_WATCH_DELAY;
        end else if (tmo) begin
          err_timeout <= 1'b1; lock <= 1'b0; state <= S_IDLE; // heater_code untouched
        end else tmr <= tmr + 1'b1;

      //------------------------------------------------------------ watchdog
      S_WATCH_DELAY:
        if (tmr >= T_WATCH-1) begin tmr <= 0; state <= S_WATCH_REQ; end
        else tmr <= tmr + 1'b1;

      S_WATCH_REQ: begin measure_req <= 1'b1; tmr <= 0; state <= S_WATCH_WAIT; end

      S_WATCH_WAIT:
        if (resp_ok) begin
          tmr <= 0;
          if (!wd_act && !drift_go) begin       // inside band -> healthy
            lock <= 1'b1; relock_fail <= 1'b0; corr_cnt <= 0;
            state <= S_WATCH_DELAY;
          end else if (relock_fail) begin       // inhibited: keep monitoring
            state <= S_WATCH_DELAY;
          end else begin                        // detuning suspected
            lock <= 1'b0;
            h_base <= heater_code; acc_p <= 0; acc_m <= 0; pair_cnt <= 0;
            probe_clamped <= 1'b0; sat <= 1'b0;   // new campaign
            state <= S_PLUS_SETTLE;
          end
        end else if (tmo) begin
          err_timeout <= 1'b1; lock <= 1'b0; state <= S_IDLE;
        end else tmr <= tmr + 1'b1;

      //------------------------------------------------- +d / -d campaign
      S_PLUS_SETTLE: begin
        if (tmr == 0) begin
          heater_code <= clamp_h(h_plus);
          if (clamped_q(h_plus)) begin sat <= 1'b1; probe_clamped <= 1'b1; end
        end
        if (tmr >= T_SETTLE-1) begin tmr <= 0; state <= S_PLUS_REQ; end
        else tmr <= tmr + 1'b1;
      end

      S_PLUS_REQ: begin measure_req <= 1'b1; tmr <= 0; state <= S_PLUS_WAIT; end

      S_PLUS_WAIT:
        if (resp_ok) begin
          acc_p <= acc_p + {{AVG_N_LOG2{1'b0}}, metric_value};
          tmr <= 0; state <= S_MINUS_SETTLE;
        end else if (tmo) begin
          err_timeout <= 1'b1;
          lock        <= 1'b0;
          heater_code <= h_base;          // undo the temporary probe/correction code
          action      <= ACT_HOLD;
          tmr         <= 0;
          state       <= S_WATCH_DELAY;   // keep m_lock; no re-calibration
        end else tmr <= tmr + 1'b1;

      S_MINUS_SETTLE: begin
        if (tmr == 0) begin
          heater_code <= clamp_h(h_minus);
          if (clamped_q(h_minus)) begin sat <= 1'b1; probe_clamped <= 1'b1; end
        end
        if (tmr >= T_SETTLE-1) begin tmr <= 0; state <= S_MINUS_REQ; end
        else tmr <= tmr + 1'b1;
      end

      S_MINUS_REQ: begin measure_req <= 1'b1; tmr <= 0; state <= S_MINUS_WAIT; end

      S_MINUS_WAIT:
        if (resp_ok) begin
          acc_m <= acc_m + {{AVG_N_LOG2{1'b0}}, metric_value};
          tmr <= 0;
          if (pair_cnt >= AVG_N-1) state <= S_DECIDE;
          else begin pair_cnt <= pair_cnt + 1'b1; state <= S_PLUS_SETTLE; end
        end else if (tmo) begin
          err_timeout <= 1'b1;
          lock        <= 1'b0;
          heater_code <= h_base;          // undo the temporary probe/correction code
          action      <= ACT_HOLD;
          tmr         <= 0;
          state       <= S_WATCH_DELAY;   // keep m_lock; no re-calibration
        end else tmr <= tmr + 1'b1;

      //-------------------------------------------------------------- decide
      S_DECIDE: begin
        if (act_now) begin
          heater_code <= clamp_h(h_corr);
          if (clamped_q(h_corr)) sat <= 1'b1;   // latched for the campaign
          action      <= better_is_plus ? ACT_HEATP : ACT_HEATM;
        end else begin
          heater_code <= h_base;                // dead-zone or clamped probe
          action      <= ACT_HOLD;
        end
        tmr <= 0; state <= S_CORR_SETTLE;
      end

      S_CORR_SETTLE:
        if (tmr >= T_SETTLE-1) begin tmr <= 0; state <= S_VERIFY_REQ; end
        else tmr <= tmr + 1'b1;

      //----------------------- verify against the ORIGINAL m_lock reference
      S_VERIFY_REQ: begin measure_req <= 1'b1; tmr <= 0; state <= S_VERIFY_WAIT; end

      S_VERIFY_WAIT:
        if (resp_ok) begin
          tmr <= 0;
          if (!wd_trip) begin                   // relock succeeded
            lock <= 1'b1; relock_fail <= 1'b0; corr_cnt <= 0;
            state <= S_WATCH_DELAY;
          end else if (corr_cnt >= CORR_MAX-1) begin
            relock_fail <= 1'b1;                // give up, freeze heater
            action <= ACT_HOLD;
            state  <= S_WATCH_DELAY;
          end else begin                        // another correction step
            corr_cnt <= corr_cnt + 1'b1;
            h_base <= heater_code; acc_p <= 0; acc_m <= 0; pair_cnt <= 0;
            probe_clamped <= 1'b0; sat <= 1'b0;   // new campaign
            state <= S_PLUS_SETTLE;
          end
        end else if (tmo) begin
          err_timeout <= 1'b1;
          lock        <= 1'b0;
          heater_code <= h_base;          // undo the temporary probe/correction code
          action      <= ACT_HOLD;
          tmr         <= 0;
          state       <= S_WATCH_DELAY;   // keep m_lock; no re-calibration
        end else tmr <= tmr + 1'b1;

      default: state <= S_IDLE;
      endcase
    end
  end
endmodule
