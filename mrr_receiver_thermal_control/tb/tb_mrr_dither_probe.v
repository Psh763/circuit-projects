//============================================================================
// tb_mrr_dither_probe  -  self-checking unit testbench for the Phase-3 probe
//----------------------------------------------------------------------------
// Metric surrogate used here (the full non-linear plant lives in the
// integrated Phase-3 TB):
//
//     metric = M_LOCK  -  KG * detune * s_applied  +  opt_interference
//
// s_applied is taken from the DUT's own dith_offset, never re-derived, so the
// test exercises the real sequence including block-polarity inversion.
// Summed over one ABBA block the signs cancel, hence
//
//     D = sum(s*metric) = -KG * detune * (4*NDWELL)   per block
//
//   detune > 0  (heater ABOVE optimum)  ->  D < 0  ->  drift_dir = 0 (lower)
//   detune < 0  (heater BELOW optimum)  ->  D > 0  ->  drift_dir = 1 (raise)
//   detune = 0                          ->  D = 0  ->  no drift_valid
//
// The optical interference is deliberately locked to the chop fundamental by
// deriving it from phase_o: that is the worst case the behavioural study
// found (14.3x a real 4-code detuning with a fixed chop).
//
// NOTE on Icarus: macro arguments are substituted inside string literals by
// its preprocessor, so macro parameters are named c_/m_ and never s.
//
// Verilog-2001 only.
//============================================================================
`timescale 1ns/1ps

module tb_mrr_dither_probe;

  localparam integer METRIC_W = 16;
  localparam integer DITH_W   = 5;
  localparam integer ACC_W    = 32;
  localparam integer NDW      = 8;
  localparam integer NBW      = 8;
  localparam integer M_LOCK   = 40959;
  localparam integer KG       = 300;     // metric LSB per (code * sign)

  integer pass_n, fail_n;

  `define CHK(c_, m_) \
     begin if (c_) begin pass_n = pass_n + 1; end \
           else begin fail_n = fail_n + 1; \
                      $display("  FAIL  %0s   (t=%0t)", m_, $time); end end

  reg clk, rst_n, enable, campaign_active, rand_en;
  reg metric_valid;
  reg [METRIC_W-1:0] metric_value;
  reg [NDW-1:0] ndwell;
  reg [NBW-1:0] nblk;

  wire signed [DITH_W-1:0] dith_offset;
  wire drift_valid, drift_dir, dith_active, blk_pol, acc_sat;
  wire [ACC_W-1:0] drift_mag;
  wire [1:0] phase_o;
  wire signed [ACC_W-1:0] acc_o;

  mrr_dither_probe #(
    .METRIC_W(METRIC_W), .DITH_W(DITH_W), .DITHER_AMP(2),
    .NDWELL_W(NDW), .NBLK_W(NBW), .ACC_W(ACC_W),
    .DECIDE_THR(20000), .LFSR_SEED(16'hACE1)
  ) dut (
    .clk(clk), .rst_n(rst_n), .enable(enable),
    .campaign_active(campaign_active),
    .metric_valid(metric_valid), .metric_value(metric_value),
    .ndwell(ndwell), .nblk(nblk), .rand_en(rand_en),
    .obs_gap(4'd0), .rearm_n(8'd0), .obs_active(),
    .dith_offset(dith_offset),
    .drift_valid(drift_valid), .drift_dir(drift_dir), .drift_mag(drift_mag),
    .dith_active(dith_active), .phase_o(phase_o), .blk_pol_o(blk_pol),
    .acc_o(acc_o), .acc_sat(acc_sat)
  );

  //-------------------------------------------------------------------------
  // Second instance with a DELIBERATELY NARROW accumulator.  ACC_W = 32 cannot
  // be driven to its rail by any legal metric sequence, so testing the
  // saturation path on the main instance is impossible; a narrow copy of the
  // same RTL exercises the identical overflow logic.  nblk = 255 keeps the
  // accumulator from being cleared before it reaches the rail.
  //-------------------------------------------------------------------------
  localparam integer SACC_W = 20;
  reg  sa_rst_n, sa_en, sa_mv;
  reg  [METRIC_W-1:0] sa_metric;
  wire signed [DITH_W-1:0]  sa_dith;
  wire signed [SACC_W-1:0]  sa_acc;
  wire sa_sat, sa_dv;
  wire [SACC_W-1:0] sa_mag;

  mrr_dither_probe #(
    .METRIC_W(METRIC_W), .DITH_W(DITH_W), .DITHER_AMP(2),
    .NDWELL_W(NDW), .NBLK_W(NBW), .ACC_W(SACC_W),
    .DECIDE_THR(1000), .LFSR_SEED(16'hACE1)
  ) dsat (
    .clk(clk), .rst_n(sa_rst_n), .enable(sa_en),
    .campaign_active(1'b0),
    .metric_valid(sa_mv), .metric_value(sa_metric),
    .ndwell(8'd1), .nblk(8'd255), .rand_en(1'b0),
    .obs_gap(4'd0), .rearm_n(8'd0), .obs_active(),
    .dith_offset(sa_dith),
    .drift_valid(sa_dv), .drift_dir(), .drift_mag(sa_mag),
    .dith_active(), .phase_o(), .blk_pol_o(),
    .acc_o(sa_acc), .acc_sat(sa_sat)
  );

  initial clk = 1'b0;
  always #5 clk = ~clk;

  //---------------------------------------------------------------- capture
  integer dv_count;
  reg     last_dir;
  reg [ACC_W-1:0] last_mag;
  always @(posedge clk) begin
    if (drift_valid) begin
      dv_count <= dv_count + 1;
      last_dir <= drift_dir;
      last_mag <= drift_mag;
    end
  end

  //----------------------------------------------- one metric response pulse
  integer detune_i, opt_i;
  integer sgn_i, base_i, m_i;
  task do_meas;
    begin
      @(negedge clk);
      sgn_i  = (dith_offset > 0) ?  1 : -1;
      base_i = ((phase_o == 2'd0) || (phase_o == 2'd3)) ? 1 : -1;
      m_i    = M_LOCK - KG*detune_i*sgn_i + opt_i*base_i;
      if (m_i < 0)     m_i = 0;
      if (m_i > 65535) m_i = 65535;
      metric_value = m_i[METRIC_W-1:0];
      metric_valid = 1'b1;
      @(negedge clk);
      metric_valid = 1'b0;
      @(negedge clk);          // idle gap: cadence is irrelevant to the probe
    end
  endtask

  task do_n; input integer n_; integer k_;
    begin for (k_=0;k_<n_;k_=k_+1) do_meas; end
  endtask

  task do_reset;
    begin
      rst_n=1'b0; enable=1'b0; campaign_active=1'b0; rand_en=1'b0;
      metric_valid=1'b0; metric_value={METRIC_W{1'b0}};
      ndwell=8'd1; nblk=8'd1; detune_i=0; opt_i=0; dv_count=0;
      repeat (4) @(negedge clk);
      rst_n=1'b1; @(negedge clk);
    end
  endtask

  //---------------------------------------------------------------- phase log
  integer p_seen [0:7];
  integer p_idx;
  always @(posedge clk)
    if (enable && !campaign_active && metric_valid && p_idx < 8) begin
      p_seen[p_idx] <= (dith_offset > 0) ? 1 : -1;
      p_idx <= p_idx + 1;
    end

  // one response on the narrow-accumulator instance; the metric is driven hard
  // one-sided so |acc| grows monotonically toward the rail
  integer sa_m;
  task sa_meas;
    begin
      @(negedge clk);
      sa_m     = (sa_dith > 0) ? 65535 : 0;   // worst case: +FULL, -0 ...
      sa_metric = sa_m[METRIC_W-1:0];
      sa_mv     = 1'b1;
      @(negedge clk);
      sa_mv     = 1'b0;
      @(negedge clk);
    end
  endtask

  integer i, lfsr_a, lfsr_b;
  integer blocks;
  integer mag_fixed, mag_rand;

  initial begin
    pass_n = 0; fail_n = 0; p_idx = 0;
    $display("");
    $display("=== tb_mrr_dither_probe ===============================================");

    //------------------------------------------------------------- T1 reset
    do_reset;
    `CHK(dith_offset === {DITH_W{1'b0}}, "T1.1 reset: dith_offset is 0")
    `CHK(drift_valid === 1'b0,           "T1.2 reset: drift_valid low")
    `CHK(acc_o === {ACC_W{1'b0}},        "T1.3 reset: accumulator cleared")
    `CHK(phase_o === 2'd0,               "T1.4 reset: phase 0")
    `CHK(acc_sat === 1'b0,               "T1.5 reset: acc_sat clear")
    `CHK(dith_active === 1'b0,           "T1.6 reset: not active while disabled")

    //--------------------------------------------- T2 ABBA sequence, Ndwell=1
    do_reset; enable=1'b1; ndwell=8'd1; nblk=8'd8; p_idx=0;
    @(negedge clk);
    `CHK(dith_active === 1'b1, "T2.0 enable: dither active")
    do_n(8);
    `CHK(p_seen[0]==  1, "T2.1 ABBA phase 0 is +")
    `CHK(p_seen[1]== -1, "T2.2 ABBA phase 1 is -")
    `CHK(p_seen[2]== -1, "T2.3 ABBA phase 2 is -")
    `CHK(p_seen[3]==  1, "T2.4 ABBA phase 3 is +")
    `CHK(p_seen[0]+p_seen[1]+p_seen[2]+p_seen[3] == 0,
         "T2.5 signs sum to zero over one block (metric DC cancels)")
    `CHK(p_seen[4]==  1, "T2.6 next block restarts the pattern")

    //-------------------------------------------- T3 programmable Ndwell = 3
    do_reset; enable=1'b1; ndwell=8'd3; nblk=8'd4; p_idx=0;
    @(negedge clk); do_n(6);
    `CHK(p_seen[0]==1 && p_seen[1]==1 && p_seen[2]==1,
         "T3.1 Ndwell=3 holds + for three responses")
    `CHK(p_seen[3]==-1 && p_seen[4]==-1 && p_seen[5]==-1,
         "T3.2 Ndwell=3 then holds - for three responses")

    //--------------------------------------- T4 sign of D, heater ABOVE opt
    do_reset; enable=1'b1; ndwell=8'd2; nblk=8'd4; detune_i = 4;
    @(negedge clk); do_n(4*2*4);
    `CHK(dv_count > 0,       "T4.1 detune +4: a decision was issued")
    `CHK(last_dir === 1'b0,  "T4.2 detune +4 (above optimum) -> drift_dir = lower")
    `CHK(last_mag > 20000,   "T4.3 detune +4: |D| above threshold")

    //--------------------------------------- T5 sign of D, heater BELOW opt
    do_reset; enable=1'b1; ndwell=8'd2; nblk=8'd4; detune_i = -4;
    @(negedge clk); do_n(4*2*4);
    `CHK(dv_count > 0,       "T5.1 detune -4: a decision was issued")
    `CHK(last_dir === 1'b1,  "T5.2 detune -4 (below optimum) -> drift_dir = raise")

    //------------------------------------------- T6 zero crossing at optimum
    do_reset; enable=1'b1; ndwell=8'd2; nblk=8'd8; detune_i = 0;
    @(negedge clk); do_n(4*2*8);
    `CHK(dv_count == 0, "T6.1 detune 0: no drift_valid (D is zero at the optimum)")
    // A broken demodulator that failed to alternate would accumulate 64*M_LOCK
    // here, so this also proves the metric DC term really is being cancelled.
    `CHK(acc_o == 0, "T6.2 detune 0: accumulator back to zero after the decision")
    // sign reversal across the optimum, same magnitude on both sides
    do_reset; enable=1'b1; ndwell=8'd2; nblk=8'd4; detune_i = 6;
    @(negedge clk); do_n(4*2*4);
    mag_fixed = last_mag; `CHK(last_dir === 1'b0, "T6.3 +6 -> lower")
    do_reset; enable=1'b1; ndwell=8'd2; nblk=8'd4; detune_i = -6;
    @(negedge clk); do_n(4*2*4);
    `CHK(last_dir === 1'b1,          "T6.4 -6 -> raise")
    `CHK(last_mag == mag_fixed,
         "T6.5 |D| is odd-symmetric about the optimum (same magnitude, flipped sign)")

    //--------------------------------------------------- T7 threshold gating
    do_reset; enable=1'b1; ndwell=8'd1; nblk=8'd1; detune_i = 1;
    @(negedge clk); do_n(4*4);     // |D| = 300*1*4 = 1200 per block, < 20000
    `CHK(dv_count == 0, "T7.1 small |D| stays below DECIDE_THR: no call")
    do_reset; enable=1'b1; ndwell=8'd1; nblk=8'd8; detune_i = 1;
    @(negedge clk); do_n(4*8);     // 8 blocks accumulated: 9600, still below
    `CHK(dv_count == 0, "T7.2 accumulating 8 blocks of a 1-code detune still below")
    do_reset; enable=1'b1; ndwell=8'd4; nblk=8'd8; detune_i = 2;
    @(negedge clk); do_n(4*4*8);   // 300*2*4*4*8 = 76800 > 20000
    `CHK(dv_count > 0,  "T7.3 longer accumulation crosses DECIDE_THR")
    // a below-threshold decision point must leave dir/mag holding the LAST VALID
    // result, so a consumer sampling them late never reads an unqualified value
    mag_fixed = last_mag;
    ndwell=8'd1; nblk=8'd1; detune_i = 1; dv_count = 0;
    do_n(4*4);                     // four below-threshold decision points
    `CHK(dv_count == 0,       "T7.4 below-threshold points issue no pulse")
    `CHK(drift_mag == mag_fixed,
         "T7.5 below-threshold points do NOT overwrite the held drift_mag")

    //------------------------------------- T8 campaign disables the dither
    do_reset; enable=1'b1; ndwell=8'd2; nblk=8'd4; detune_i = 4;
    @(negedge clk); do_n(5);
    `CHK(acc_o != 0, "T8.1 accumulator non-zero mid-block")
    campaign_active = 1'b1; @(negedge clk); @(negedge clk);
    `CHK(dith_offset === {DITH_W{1'b0}}, "T8.2 campaign: dith_offset forced to 0")
    `CHK(dith_active === 1'b0,           "T8.3 campaign: probe inactive")
    `CHK(acc_o === {ACC_W{1'b0}},        "T8.4 campaign: partial block discarded")
    `CHK(phase_o === 2'd0,               "T8.5 campaign: phase reset")
    dv_count = 0;
    do_n(8);
    `CHK(dv_count == 0, "T8.6 campaign: no accumulation while campaign_active")
    campaign_active = 1'b0; @(negedge clk);
    `CHK(dith_active === 1'b1, "T8.7 campaign end: probe resumes cleanly")

    //------------------------------------------------- T9 no stale drift_valid
    do_reset; enable=1'b1; ndwell=8'd2; nblk=8'd2; detune_i = 8;
    @(negedge clk); do_n(4*2*2);
    `CHK(dv_count == 1, "T9.1 exactly one decision pulse per nblk blocks")
    @(negedge clk); @(negedge clk);
    `CHK(drift_valid === 1'b0, "T9.2 drift_valid is a single-cycle pulse")
    do_n(4*2*2);
    `CHK(dv_count == 2, "T9.3 second decision after the next nblk blocks")

    //------------------------------------ T10 deterministic LFSR, fixed seed
    do_reset; enable=1'b1; ndwell=8'd1; nblk=8'd16; rand_en=1'b1;
    @(negedge clk);
    lfsr_a = 0;
    for (i=0;i<12;i=i+1) begin
      do_n(4);
      lfsr_a = (lfsr_a << 1) | (blk_pol ? 1 : 0);
    end
    do_reset; enable=1'b1; ndwell=8'd1; nblk=8'd16; rand_en=1'b1;
    @(negedge clk);
    lfsr_b = 0;
    for (i=0;i<12;i=i+1) begin
      do_n(4);
      lfsr_b = (lfsr_b << 1) | (blk_pol ? 1 : 0);
    end
    `CHK(lfsr_a === lfsr_b, "T10.1 LFSR is deterministic from a fixed seed")
    `CHK(lfsr_a != 0 && lfsr_a != 12'hFFF,
         "T10.2 LFSR polarity actually toggles (not stuck)")

    //--------------------------- T11 randomisation does NOT hurt the real signal
    do_reset; enable=1'b1; ndwell=8'd2; nblk=8'd8; rand_en=1'b1; detune_i = 4;
    @(negedge clk); do_n(4*2*8);
    `CHK(dv_count > 0,      "T11.1 randomised chop still detects a real detuning")
    `CHK(last_dir === 1'b0, "T11.2 randomised chop keeps the correct direction")

    //------------------- T12 fixed chop: coherent optical tone leaks (blind spot)
    do_reset; enable=1'b1; ndwell=8'd2; nblk=8'd8; rand_en=1'b0;
    detune_i = 0; opt_i = 500;      // tone locked to the chop fundamental
    @(negedge clk); do_n(4*2*8);
    mag_fixed = last_mag;
    `CHK(dv_count > 0,
         "T12.1 FIXED chop: a coherent optical tone produces a FALSE decision")
    `CHK(mag_fixed > 20000,
         "T12.2 FIXED chop: the spurious |D| exceeds the decision threshold")

    //----------------- T13 randomised chop suppresses the same interference
    // Quantitative, not just "below threshold": |acc| is read at a COMPLETE
    // block boundary (an incomplete block leaves the metric DC uncancelled and
    // swamps the measurement), so the comparison is independent of DECIDE_THR.
    //
    // A fixed chop accumulates the coherent tone COHERENTLY: 4*ndwell*opt per
    // block, growing as Nblk.  Randomising the block polarity turns that into a
    // random walk growing as sqrt(Nblk), so the suppression itself improves as
    // sqrt(Nblk).  At 32 blocks expect ~5x; the behavioural study's 0.036x was
    // measured over a far longer accumulation.
    do_reset; enable=1'b1; ndwell=8'd2; nblk=8'd200; rand_en=1'b0;
    detune_i = 0; opt_i = 500;
    @(negedge clk); do_n(4*2*32);        // 32 COMPLETE blocks, no decision yet
    mag_fixed = (acc_o < 0) ? -acc_o : acc_o;
    do_reset; enable=1'b1; ndwell=8'd2; nblk=8'd200; rand_en=1'b1;
    detune_i = 0; opt_i = 500;
    @(negedge clk); do_n(4*2*32);
    mag_rand = (acc_o < 0) ? -acc_o : acc_o;
    $display("  INFO  coherent tone, 32 blocks: fixed |D| = %0d, randomised |D| = %0d  (%0dx down)",
             mag_fixed, mag_rand, (mag_rand==0) ? 999 : mag_fixed/mag_rand);
    `CHK(mag_fixed == 4*2*32*500,
         "T13.1 FIXED chop leakage grows COHERENTLY as 4*ndwell*Nblk*opt")
    `CHK(mag_rand * 3 < mag_fixed,
         "T13.2 randomisation suppresses the coherent leakage by more than 3x")
    // and the end-to-end consequence: no false decision over a full campaign
    do_reset; enable=1'b1; ndwell=8'd2; nblk=8'd8; rand_en=1'b1;
    detune_i = 0; opt_i = 500;
    @(negedge clk); do_n(4*2*8*4);       // four full decisions
    `CHK(dv_count == 0,
         "T13.3 RANDOMISED chop: the same tone triggers no decision at all")

    //------------------------------------------ T14 accumulator saturation
    // T14.1/2: ACC_W = 32 survives the realistic case.  It is NOT an absolute
    // bound: the adversarial bound is 4*255*255*65535 = 1.7e10 > 2^31, which is
    // exactly why the sticky acc_sat flag exists.  With the metric DC cancelling
    // every block the actual excursion stays ~ndwell*metric_swing.
    do_reset; enable=1'b1; ndwell=8'd255; nblk=8'd255; detune_i = 0;
    @(negedge clk);
    `CHK(acc_sat === 1'b0, "T14.1 acc_sat clear before stress")
    detune_i = 12;                 // large real detuning, max dwell
    do_n(600);
    `CHK(acc_sat === 1'b0,
         "T14.2 ACC_W=32 does not saturate over 600 max-dwell responses")
    // T14.3+: the narrow-accumulator twin DOES reach the rail, which is the only
    // way to exercise the overflow clamp itself.
    sa_rst_n = 1'b0; sa_en = 1'b0; sa_mv = 1'b0; sa_metric = {METRIC_W{1'b0}};
    repeat (4) @(negedge clk);
    sa_rst_n = 1'b1; sa_en = 1'b1; @(negedge clk);
    `CHK(sa_sat === 1'b0, "T14.3 narrow twin: acc_sat clear before overflow")
    for (i = 0; i < 40; i = i + 1) sa_meas;
    `CHK(sa_sat === 1'b1, "T14.4 narrow twin: acc_sat asserts on overflow")
    `CHK(sa_acc === {1'b0, {(SACC_W-1){1'b1}}},
         "T14.5 narrow twin: accumulator CLAMPS at +max, it does not wrap")
    `CHK(sa_acc > 0,
         "T14.6 narrow twin: sign is preserved through saturation (no wrap to negative)")
    for (i = 0; i < 20; i = i + 1) sa_meas;
    `CHK(sa_sat === 1'b1, "T14.7 narrow twin: acc_sat is sticky")

    //--------------------------------------------------------------- summary
    $display("-----------------------------------------------------------------------");
    $display("  RESULT: %0d PASS / %0d FAIL", pass_n, fail_n);
    if (fail_n == 0) $display("  TB_STATUS: PASS");
    else             $display("  TB_STATUS: FAIL");
    $display("=======================================================================");
    $display("");
    $finish;
  end

  initial begin
    #20_000_000;
    $display("  FAIL  watchdog: testbench did not finish");
    $finish;
  end

endmodule
