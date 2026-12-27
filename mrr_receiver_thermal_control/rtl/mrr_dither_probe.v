//============================================================================
// mrr_dither_probe  -  Phase-3 background dither observability probe
//----------------------------------------------------------------------------
// Purpose
//   Phase-2B (checkpoint 716fa48) can lose a SLOW thermal drift: if the
//   amplitude estimator adapts faster than the drift, it normalises away the
//   detuning-induced amplitude loss and the relative watchdog never trips.
//   This block restores observability WITHOUT any extra photodiode, by
//   modulating the heater with a small background dither and demodulating the
//   metric synchronously.
//
// Why it works
//   At alpha = 1/2 the degeneracy kills DC observability only.  Placing the
//   dither ABOVE the estimator bandwidth makes the estimator's low-pass act as
//   a HIGH-pass on the detuning signal.  amp(h) is even about h_opt, so the
//   component of the metric at the dither fundamental is proportional to
//   dM/dh, i.e. it carries BOTH magnitude and sign of the detuning and is zero
//   exactly at the optimum.
//
// Sign sequence
//   ABBA  ( + - - + ) with NDWELL metric responses per phase.  Summed over one
//   complete block the signs cancel, so the large metric DC term cancels
//   exactly and a LINEAR optical-power ramp cancels as well
//   (sum of s[k]*k = 1-2-3+4 = 0).
//
//   NOTE: because the pattern repeats, the effective square-wave half period
//   seen by the heater is 2*NDWELL, not NDWELL.  The behavioural study showed
//   the dither amplitude surviving a first-order heater of time constant
//   tau_h is  tanh(NDWELL / tau_h).
//
// Block-level polarity randomisation  (REQUIRED, not optional)
//   A fixed chop has a lock-in blind spot: optical-power modulation coherent
//   with the chop fundamental produced a spurious correlation 14.3x LARGER
//   than a real 4-code detuning in the behavioural study, with the WRONG sign.
//   Inverting the whole block from an LFSR bit suppressed the worst case to
//   0.24x at no cost in real-signal SNR.  Both the applied dither and the
//   demodulation use the same sign, so inverting a block leaves the detected
//   statistic unchanged while decorrelating it from any fixed external tone.
//
// WATCHDOG INTERACTION  (found in RTL, NOT predicted by the behavioural model)
//   The dither perturbs the SAME metric the Phase-1 relative watchdog decides
//   on.  Its single-measurement excursion is
//       dM = METRIC_GAIN * Ns * phi(0)/(2*sigma) * |d(amp)/dh| * DITHER_AMP
//   which at the Phase-2B simulation scaling reaches ~4100 LSB for a 16-code
//   detuning with DITHER_AMP = 2, against a watchdog threshold of 3200 LSB.
//   The dither therefore trips the watchdog, the resulting campaign gates this
//   block off, and the partially accumulated block is discarded - so the probe
//   is STARVED by its own side effect and never reaches a decision.
//
//   The behavioural study could not see this: it modelled no watchdog.  The
//   measured consequence is that DITHER_AMP = 1 with a SHORT decision
//   (NDWELL = 2, NBLK = 1, i.e. 8 metric responses) is the working operating
//   point, and doubling DITHER_AMP bought no measured |D| at all.  A decision
//   must fit inside the quiet interval between watchdog campaigns.
//
// Interface contract
//   * Counts PHASES in units of metric responses, never in clocks, so the
//     sequence stays aligned with the measurement cadence.
//   * campaign_active (or !enable) forces dith_offset to zero and clears the
//     accumulator and the phase/block state.  A partially accumulated block
//     is DISCARDED, never carried, because an incomplete block does not
//     cancel the metric DC term.
//   * drift_valid is a single-cycle pulse.  drift_dir / drift_mag are updated
//     ONLY on a pulse and then held, so they always describe the most recent
//     ABOVE-THRESHOLD decision.  A decision point whose |D| is below
//     DECIDE_THR clears the accumulator but leaves the outputs untouched.
//
// Style: synthesizable Verilog-2001 subset.  No SystemVerilog constructs,
//        no multiplier, no divider - add/subtract and shifts only.
//============================================================================
module mrr_dither_probe #(
  parameter integer METRIC_W   = 16,
  parameter integer DITH_W     = 5,       // signed, must hold +-DITHER_AMP
  parameter integer DITHER_AMP = 1,       // heater codes - see WATCHDOG note
  parameter integer NDWELL_W   = 8,
  parameter integer NBLK_W     = 8,
  parameter integer ACC_W      = 32,      // signed accumulator
  parameter integer DECIDE_THR = 20000,   // |acc| threshold for drift_valid
  parameter integer LFSR_SEED  = 16'hACE1, // non-zero
  // ---- Phase-4 observation interface.  P4_OBS = 0 reproduces Phase-3 EXACTLY.
  parameter integer P4_OBS     = 0,
  parameter integer GAP_W      = 4,
  parameter integer REARM_W    = 8,
  // ---- DECIDE_THR lookup.  THR_MODE = 0 keeps the flat DECIDE_THR (Phase-3).
  //      Values are z*sigma_D with z = 3.2905 (P_fa = 1e-3) and
  //      sigma_D = 1086*sqrt(NBLK), from Phase-4 STEP 0A.  No multiplier, no
  //      divider, no sqrt: a 6-way range mux.  A non-power-of-two nblk rounds
  //      UP to the next entry, so the threshold is never too LOW.
  parameter integer THR_MODE   = 0,
  parameter integer THR_B1     = 3574,
  parameter integer THR_B2     = 5054,
  parameter integer THR_B4     = 7148,
  parameter integer THR_B8     = 10108,
  parameter integer THR_B16    = 14296,
  parameter integer THR_B32    = 20217
)(
  input  wire                     clk,
  input  wire                     rst_n,
  input  wire                     enable,
  input  wire                     campaign_active,
  input  wire                     metric_valid,
  input  wire [METRIC_W-1:0]      metric_value,
  // runtime configuration (NOT hard-coded: tau_heater is unknown)
  input  wire [NDWELL_W-1:0]      ndwell,   // metric responses per phase, 0 -> 1
  input  wire [NBLK_W-1:0]        nblk,     // ABBA blocks per decision, 0 -> 1
  input  wire                     rand_en,  // 1 = randomise block polarity
  // ---- Phase-4 observation (inert when P4_OBS = 0) ----
  input  wire [GAP_W-1:0]         obs_gap,  // responses with obs_active LOW
                                            // after each decision, 0 -> 1
  input  wire [REARM_W-1:0]       rearm_n,  // responses skipped after a campaign
  output wire                     obs_active,
  // heater perturbation (combinationally gated: zero in the SAME cycle that
  // campaign_active rises, not one clock later)
  output wire signed [DITH_W-1:0] dith_offset,
  // decision
  output reg                      drift_valid,
  output reg                      drift_dir,   // 1 = raise heater, 0 = lower
  output reg  [ACC_W-1:0]         drift_mag,   // |acc| at decision
  // status / observability (no functional role)
  output wire                     dith_active,
  output wire [1:0]               phase_o,
  output wire                     blk_pol_o,
  output wire signed [ACC_W-1:0]  acc_o,
  output reg                      acc_sat
);

  //------------------------------------------------------------------ guards
  // synthesis translate_off
  initial begin
    if (DITHER_AMP <= 0)
      $display("FATAL mrr_dither_probe: DITHER_AMP(%0d) must be positive", DITHER_AMP);
    if ((1 << (DITH_W-1)) <= DITHER_AMP)
      $display("FATAL mrr_dither_probe: DITH_W(%0d) cannot hold +-DITHER_AMP(%0d)",
               DITH_W, DITHER_AMP);
    if (LFSR_SEED == 0)
      $display("FATAL mrr_dither_probe: LFSR_SEED must be non-zero");
    if (ACC_W <= METRIC_W + 2)
      $display("FATAL mrr_dither_probe: ACC_W(%0d) too small for METRIC_W(%0d)",
               ACC_W, METRIC_W);
  end
  // synthesis translate_on

  //--------------------------------------------------------------- effective
  wire [NDWELL_W-1:0] nd_eff = (ndwell == {NDWELL_W{1'b0}}) ? {{(NDWELL_W-1){1'b0}},1'b1}
                                                            : ndwell;
  wire [NBLK_W-1:0]   nb_eff = (nblk   == {NBLK_W{1'b0}})   ? {{(NBLK_W-1){1'b0}},1'b1}
                                                            : nblk;
  //=========================================== Phase-4 observation interface
  // P4_OBS = 0 reproduces Phase-3 exactly: armed and obs_en fold to 1, gate is
  // unchanged and obs_active is tied low.  An UNDRIVEN obs_gap / rearm_n cannot
  // propagate x, because (!0 || x) == 1.
  wire p4o = (P4_OBS != 0);
  wire [REARM_W-1:0] rn_eff = (rearm_n == {REARM_W{1'b0}})
                              ? {{(REARM_W-1){1'b0}},1'b1} : rearm_n;
  wire [GAP_W-1:0]   gp_eff = (obs_gap == {GAP_W{1'b0}})
                              ? {{(GAP_W-1){1'b0}},1'b1} : obs_gap;

  reg [REARM_W-1:0] rearm_cnt;    // responses still to skip after a campaign
  reg [GAP_W-1:0]   gap_cnt;      // responses still to run with obs_active LOW

  wire armed  = !p4o || (rearm_cnt == {REARM_W{1'b0}});
  wire obs_en = !p4o || (gap_cnt   == {GAP_W{1'b0}});

  wire gate = enable && !campaign_active && armed && obs_en;

  // obs_active means EXACTLY "this probe is accumulating a decision", so the
  // controller's observation budget counts only responses the probe needs.  It
  // drops for gp_eff responses after every decision, which gives the ordinary
  // watchdog an unsuppressed look at the metric once per window and re-arms the
  // controller's obs_cnt.  A probe that stalls therefore cannot blind the
  // watchdog indefinitely even before OBS_MAX_RESP is reached.
  assign obs_active = p4o && gate;

  //------------------------------------------------------------------ state
  reg  [NDWELL_W-1:0]     dwell_cnt;
  reg  [1:0]              phase;
  reg  [NBLK_W-1:0]       blk_cnt;
  reg  signed [ACC_W-1:0] acc;
  reg  [15:0]             lfsr;
  reg                     blk_pol;
  reg  signed [DITH_W-1:0] dith_q;      // registered sign, gated on the output

  // ABBA base pattern: phase 0 -> +, 1 -> -, 2 -> -, 3 -> +
  wire base_pos = (phase == 2'd0) || (phase == 2'd3);
  // whole block inverted when blk_pol is set
  wire sgn_pos  = base_pos ^ blk_pol;

  assign dith_offset = gate ? dith_q : {DITH_W{1'b0}};
  assign dith_active = gate;
  assign phase_o     = phase;
  assign blk_pol_o   = blk_pol;
  assign acc_o       = acc;

  //------------------------------------------------- accumulate (sat-guarded)
  // metric zero-extended into the signed accumulator
  wire signed [ACC_W-1:0] m_ext = {{(ACC_W-METRIC_W){1'b0}}, metric_value};
  wire signed [ACC_W:0]   acc_wide = sgn_pos ? ({acc[ACC_W-1],acc} + {m_ext[ACC_W-1],m_ext})
                                             : ({acc[ACC_W-1],acc} - {m_ext[ACC_W-1],m_ext});
  wire ovf = (acc_wide[ACC_W] != acc_wide[ACC_W-1]);
  wire signed [ACC_W-1:0] acc_max =  {1'b0, {(ACC_W-1){1'b1}}};
  wire signed [ACC_W-1:0] acc_min =  {1'b1, {(ACC_W-1){1'b0}}};
  wire signed [ACC_W-1:0] acc_nxt = ovf ? (acc_wide[ACC_W] ? acc_min : acc_max)
                                        : acc_wide[ACC_W-1:0];

  // magnitude and threshold comparison on the PROSPECTIVE value
  wire signed [ACC_W-1:0] acc_abs = (acc_nxt[ACC_W-1]) ? (-acc_nxt) : acc_nxt;
  wire [ACC_W-1:0] thr_lut = (nb_eff <=  1) ? THR_B1 [ACC_W-1:0] :
                            (nb_eff <=  2) ? THR_B2 [ACC_W-1:0] :
                            (nb_eff <=  4) ? THR_B4 [ACC_W-1:0] :
                            (nb_eff <=  8) ? THR_B8 [ACC_W-1:0] :
                            (nb_eff <= 16) ? THR_B16[ACC_W-1:0] :
                                             THR_B32[ACC_W-1:0];
  wire [ACC_W-1:0]        thr_v   = (THR_MODE != 0) ? thr_lut
                                                    : DECIDE_THR[ACC_W-1:0];
  wire                    over_thr= ($unsigned(acc_abs) > thr_v);

  // LFSR: x^16 + x^14 + x^13 + x^11 + 1  (maximal length, deterministic)
  wire lfsr_fb  = lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10];
  wire [15:0] lfsr_nxt = {lfsr[14:0], lfsr_fb};

  wire dwell_last = (dwell_cnt == nd_eff - {{(NDWELL_W-1){1'b0}},1'b1});
  wire blk_last   = dwell_last && (phase == 2'd3);
  wire dec_now    = blk_last  && (blk_cnt == nb_eff - {{(NBLK_W-1){1'b0}},1'b1});

  //------------------------- Phase-4 re-arm / gap counters (P4_OBS only) -----
  // Counted in metric RESPONSES, never clocks, like every other counter here.
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rearm_cnt <= {REARM_W{1'b0}};
      gap_cnt   <= {GAP_W{1'b0}};
    end else if (!p4o || !enable) begin
      rearm_cnt <= {REARM_W{1'b0}};
      gap_cnt   <= {GAP_W{1'b0}};
    end else begin
      if (campaign_active)                       rearm_cnt <= rn_eff;
      else if (metric_valid && (rearm_cnt != {REARM_W{1'b0}}))
                                                 rearm_cnt <= rearm_cnt - 1'b1;
      if (campaign_active)                       gap_cnt <= {GAP_W{1'b0}};
      else if (metric_valid && dec_now)          gap_cnt <= gp_eff;
      else if (metric_valid && (gap_cnt != {GAP_W{1'b0}}))
                                                 gap_cnt <= gap_cnt - 1'b1;
    end
  end

  //-------------------------------------------------------------- sequential
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      dwell_cnt   <= {NDWELL_W{1'b0}};
      phase       <= 2'd0;
      blk_cnt     <= {NBLK_W{1'b0}};
      acc         <= {ACC_W{1'b0}};
      lfsr        <= LFSR_SEED[15:0];
      blk_pol     <= 1'b0;
      dith_q      <= {DITH_W{1'b0}};
      drift_valid <= 1'b0;
      drift_dir   <= 1'b0;
      drift_mag   <= {ACC_W{1'b0}};
      acc_sat     <= 1'b0;
    end else begin
      drift_valid <= 1'b0;                       // default: 1-cycle pulse

      if (!gate) begin
        // campaign in progress or block disabled: no perturbation, discard a
        // partial block (an incomplete block does not cancel the metric DC).
        dith_q      <= {DITH_W{1'b0}};
        dwell_cnt   <= {NDWELL_W{1'b0}};
        phase       <= 2'd0;
        blk_cnt     <= {NBLK_W{1'b0}};
        acc         <= {ACC_W{1'b0}};
      end else begin
        dith_q      <= sgn_pos ?  DITHER_AMP[DITH_W-1:0]
                               : -DITHER_AMP[DITH_W-1:0];

        if (metric_valid) begin
          if (ovf) acc_sat <= 1'b1;              // sticky fault flag

          if (dec_now) begin
            // A below-threshold decision point is NOT a decision: drift_dir and
            // drift_mag keep the last VALID result so a consumer that samples
            // them late never reads an unqualified value.
            if (over_thr) begin
              drift_valid <= 1'b1;
              drift_dir   <= ~acc_nxt[ACC_W-1];  // acc > 0  => raise heater
              drift_mag   <= $unsigned(acc_abs);
            end
            acc         <= {ACC_W{1'b0}};
            blk_cnt     <= {NBLK_W{1'b0}};
          end else begin
            acc <= acc_nxt;
            if (blk_last) blk_cnt <= blk_cnt + {{(NBLK_W-1){1'b0}},1'b1};
          end

          if (dwell_last) begin
            dwell_cnt <= {NDWELL_W{1'b0}};
            phase     <= phase + 2'd1;
            if (phase == 2'd3) begin             // block boundary
              lfsr    <= lfsr_nxt;
              blk_pol <= rand_en ? lfsr_nxt[0] : 1'b0;
            end
          end else begin
            dwell_cnt <= dwell_cnt + {{(NDWELL_W-1){1'b0}},1'b1};
          end
        end
      end
    end
  end

endmodule
