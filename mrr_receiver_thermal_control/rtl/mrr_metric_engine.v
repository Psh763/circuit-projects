//============================================================================
// mrr_metric_engine  -  Phase-2A  ANMEC
//                      (Amplitude-Normalised Margin-Error Counter)
//----------------------------------------------------------------------------
// Produces metric_value / metric_valid for the verified Phase-1 controller
// (rtl/mrr_tcu_ctrl.v, checkpoint 070e670).  NOT integrated yet.
//
// Measurement
//   Two SIMULTANEOUS auxiliary comparators sample the slicer-input node at the
//   CDR sampling instant:   cmp_lo = (v > t_lo),  cmp_hi = (v > t_hi).
//   Because t_lo <= t_hi by construction, (cmp_lo & ~cmp_hi) is exactly
//   "sample inside the margin band", so E is non-negative and ONE counter
//   suffices.  The combination (~cmp_lo & cmp_hi) is physically impossible and
//   is latched into cmp_illegal as a comparator/wiring fault flag.
//
//   E = #{ samples in (t_lo, t_hi] }  over a window of 2^NS_LOG2 samples
//   metric_value = METRIC_FULL - min(METRIC_GAIN*E, METRIC_FULL-METRIC_FLOOR)
//
//   -> HIGHER IS BETTER (matches METRIC_HIGH_IS_BETTER=1)
//   -> never collapses to 0 (METRIC_FLOOR), so Phase-1's relative watchdog
//      (which divides by m_lock) stays defined.  m_lock==0 would permanently
//      inhibit that watchdog, hence also METRIC_RST != 0.
//
// Normalisation
//   t_hi = ctr + (amp*ALPHA_NUM)>>4 ,  t_lo = ctr - (amp*ALPHA_NUM)>>4
//   amp_est/ctr_est are INPUTS in Phase-2A (the estimator itself is Phase-2B).
//   They are snapshotted into amp_hold/ctr_hold and FROZEN while a measurement
//   is in flight or while campaign_active is asserted.  Freezing across a
//   campaign is mandatory: if the normalisation basis moved between the +Delta
//   and -Delta measurements the direction decision would be invalid - the same
//   class of reference corruption fixed in the controller at 070e670.
//
// Handshake
//   measure_req is sampled as a RISING EDGE.  One accepted edge -> at most one
//   response (either one metric_valid pulse, or one metric_timeout abort).
//   Holding measure_req high therefore starts exactly one window (it cannot
//   live-lock the engine); a new edge while busy DISCARDS the in-flight window
//   so an abandoned request can never answer later.  measure_req must return
//   low for >=1 clk between transactions.
//
// Bounded latency
//   A transaction that does not collect 2^NS_LOG2 samples within MAX_LATENCY
//   busy clocks is ABORTED: busy clears, metric_timeout latches, and
//   metric_valid is NEVER asserted for it.  MAX_LATENCY must be set strictly
//   below the controller's T_TIMEOUT so a stale response can never arrive
//   after the controller has already timed out.  That inequality is a
//   system-integration constraint and is NOT checkable inside this module.
//
// Timing contract (cycle 0 = the clk edge at which the request is accepted)
//   metric_busy is high during cycles 1 .. (completion or abort).
//   Samples are counted only while metric_busy is high, so a samp_valid on
//   cycle 0 is not counted.
//   Completion: with samp_valid held high, metric_valid pulses on cycle
//   2^NS_LOG2 + 1.   Abort: metric_busy falls after exactly MAX_LATENCY cycles.
//
// Style: synthesizable Verilog-2001 subset.  No SystemVerilog constructs.
//============================================================================
module mrr_metric_engine #(
  parameter integer METRIC_W     = 16,
  parameter integer NS_LOG2      = 14,     // window = 2^NS_LOG2 samples
  parameter integer AMP_W        = 10,     // amp/ctr estimate width (DAC codes)
  parameter integer ALPHA_NUM    = 8,      // alpha = ALPHA_NUM/16  (8 -> 1/2)
  parameter integer METRIC_GAIN  = 3,
  parameter integer METRIC_FULL  = 65535,
  parameter integer METRIC_FLOOR = 256,
  parameter integer METRIC_RST   = 32768,  // reset value: NOT zero
  // Derived from NS_LOG2 so that a standalone or default instantiation cannot
  // violate the integration contract against the Phase-1 default
  // T_TIMEOUT = 65535.
  //
  //   Ns*SAMP_PERIOD + 2 <= MAX_LATENCY < T_TIMEOUT
  //
  // SAMP_PERIOD = 3 (samp_valid as slow as every 3rd clock) is the default
  // target.  The samp_valid grid can be offset by up to SAMP_PERIOD-1 clocks
  // relative to the request, so the Ns-th sample lands no later than busy
  // cycle Ns*SAMP_PERIOD; +1 for the metric_valid pulse and +1 of margin:
  //
  //   3*Ns + 2 ;  Ns = 16384 -> 49154  <  65535   (16381 clk of headroom)
  //
  // Overriding NS_LOG2 alone re-derives this automatically; an explicit
  // MAX_LATENCY override still wins.
  parameter integer MAX_LATENCY  = 3*(1<<NS_LOG2) + 2
)(
  input  wire                   clk,
  input  wire                   rst_n,
  // --- controller handshake ---
  input  wire                   measure_req,
  output reg                    metric_valid,
  output reg  [METRIC_W-1:0]    metric_value,
  output reg                    metric_busy,
  output reg                    metric_timeout,
  // --- measurement front end ---
  input  wire                   samp_valid,
  input  wire                   cmp_lo,
  input  wire                   cmp_hi,
  // --- normalisation ---
  input  wire [AMP_W-1:0]       amp_est,
  input  wire [AMP_W-1:0]       ctr_est,
  input  wire                   campaign_active,
  output wire [AMP_W:0]         thr_lo,
  output wire [AMP_W:0]         thr_hi,
  output reg                    norm_frozen,
  // --- diagnostics ---
  output reg                    metric_saturated,
  output reg                    cnt_overflow,
  output wire [NS_LOG2:0]       e_count_o,
  output wire [NS_LOG2:0]       n_samp_o
);

  function integer clog2; input integer v; integer i;
    begin clog2 = 1; for (i = v-1; i > 1; i = i >> 1) clog2 = clog2 + 1; end
  endfunction

  localparam integer CNT_W = NS_LOG2 + 1;              // holds 0 .. 2^NS_LOG2
  localparam integer LAT_W = clog2(MAX_LATENCY + 2) + 1;
  localparam integer GE_W  = 32;                       // product width

  // Every parameter-derived constant is given an explicit width so that no
  // expression below mixes a signed 32-bit integer with an unsigned vector
  // (Verilog would then evaluate the whole expression in a context the two
  // simulators are free to disagree about at the edges).
  localparam [CNT_W-1:0] NS_TOTAL  = {1'b1, {NS_LOG2{1'b0}}};   // = 2^NS_LOG2
  localparam [CNT_W-1:0] NS_LAST   = NS_TOTAL - 1'b1;
  localparam [GE_W-1:0]  SAT_LIMIT = METRIC_FULL - METRIC_FLOOR;
  localparam [GE_W-1:0]  GAIN_V    = METRIC_GAIN;
  localparam [METRIC_W-1:0] MFULL_V  = METRIC_FULL;
  localparam [METRIC_W-1:0] MFLOOR_V = METRIC_FLOOR;
  localparam [METRIC_W-1:0] MRST_V   = METRIC_RST;
  localparam [4:0]       ALPHA_V   = ALPHA_NUM;        // 0 .. 16
  localparam [LAT_W-1:0] LAT_MAX   = MAX_LATENCY - 1;

  reg  [CNT_W-1:0] e_cnt, n_samp;
  reg  [LAT_W-1:0] lat;
  reg  [AMP_W-1:0] amp_hold, ctr_hold;
  reg              req_q;
  reg              cmp_illegal;      // sticky comparator-polarity fault flag

  assign e_count_o = e_cnt;
  assign n_samp_o  = n_samp;

  //------------------------------------------------------------- thresholds
  // margin = (amp_hold * ALPHA_NUM) >> 4    (ALPHA_NUM=8 -> a pure shift)
  wire [AMP_W+4:0] margin_full = amp_hold * ALPHA_V;
  wire [AMP_W:0]   margin      = margin_full[AMP_W+4:4];
  assign thr_hi = {1'b0, ctr_hold} + margin;
  assign thr_lo = ({1'b0, ctr_hold} > margin) ? ({1'b0, ctr_hold} - margin)
                                              : {(AMP_W+1){1'b0}};   // clamp at 0

  //--------------------------------------------------- in-band sample event
  // t_lo <= t_hi  =>  cmp_lo is a superset of cmp_hi  =>  in_band is 0 or 1
  wire in_band   = cmp_lo & ~cmp_hi;
  wire req_edge  = measure_req & ~req_q;          // rising-edge handshake
  wire acc_now   = metric_busy & samp_valid;
  wire win_last  = acc_now & (n_samp == NS_LAST);
  wire lat_expire= metric_busy & ~win_last & (lat >= LAT_MAX);

  //----------------------------------------------------- score computation
  wire [GE_W-1:0] e_next  = {{(GE_W-CNT_W){1'b0}}, e_cnt}
                          + {{(GE_W-1){1'b0}}, in_band};
  wire [GE_W-1:0] ge_prod = e_next * GAIN_V;
  wire            sat_hit = (ge_prod >= SAT_LIMIT);
  wire [METRIC_W-1:0] score = sat_hit ? MFLOOR_V
                                      : (MFULL_V - ge_prod[METRIC_W-1:0]);

  //============================================================== sequential
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      e_cnt <= {CNT_W{1'b0}}; n_samp <= {CNT_W{1'b0}}; lat <= {LAT_W{1'b0}};
      metric_busy <= 1'b0; metric_valid <= 1'b0; metric_timeout <= 1'b0;
      metric_value <= MRST_V;
      metric_saturated <= 1'b0; cnt_overflow <= 1'b0;
      amp_hold <= {AMP_W{1'b0}}; ctr_hold <= {AMP_W{1'b0}};
      req_q <= 1'b0; cmp_illegal <= 1'b0;
    end else begin
      metric_valid <= 1'b0;                      // default: 1-cycle pulse
      req_q        <= measure_req;
      if (~cmp_lo & cmp_hi) cmp_illegal <= 1'b1; // impossible => fault, sticky

      //-------- normalisation snapshot / freeze -----------------------------
      // Updated ONLY when idle and no campaign is in progress.
      if (!campaign_active && !metric_busy) begin
        amp_hold <= amp_est;
        ctr_hold <= ctr_est;
      end

      //-------- transaction control ----------------------------------------
      if (req_edge) begin
        // A new accepted request always wins: any in-flight window is
        // discarded, so it can never produce a response later.
        e_cnt <= {CNT_W{1'b0}}; n_samp <= {CNT_W{1'b0}}; lat <= {LAT_W{1'b0}};
        metric_busy    <= 1'b1;
        metric_timeout <= 1'b0;
        cnt_overflow   <= 1'b0;
      end else if (metric_busy) begin
        lat <= lat + 1'b1;
        if (win_last) begin
          // window complete -> emit exactly one metric_valid pulse
          metric_value     <= score;
          metric_saturated <= sat_hit;
          metric_valid     <= 1'b1;
          metric_busy      <= 1'b0;
          e_cnt            <= e_next[CNT_W-1:0];
          n_samp           <= n_samp + 1'b1;
        end else if (lat_expire) begin
          // bounded-latency abort: NO metric_valid for this request, ever
          metric_busy    <= 1'b0;
          metric_timeout <= 1'b1;
        end else if (acc_now) begin
          if (n_samp == NS_TOTAL) cnt_overflow <= 1'b1;   // unreachable guard
          else begin
            e_cnt  <= e_next[CNT_W-1:0];
            n_samp <= n_samp + 1'b1;
          end
        end
      end
    end
  end

  always @(*) norm_frozen = campaign_active | metric_busy;

  //--------------------------------------------- elaboration-time parameter
  // checks (simulation only; ignored by synthesis)
  // synthesis translate_off
  initial begin
    if (METRIC_FLOOR >= METRIC_FULL)
      $display("FATAL mrr_metric_engine: METRIC_FLOOR(%0d) >= METRIC_FULL(%0d)",
               METRIC_FLOOR, METRIC_FULL);
    if (METRIC_FULL >= (1 << METRIC_W))
      $display("FATAL mrr_metric_engine: METRIC_FULL(%0d) does not fit in METRIC_W=%0d",
               METRIC_FULL, METRIC_W);
    if (METRIC_RST == 0)
      $display("FATAL mrr_metric_engine: METRIC_RST==0 would inhibit the Phase-1 watchdog");
    if (ALPHA_NUM > 16)
      $display("FATAL mrr_metric_engine: ALPHA_NUM(%0d) > 16 (alpha > 1)", ALPHA_NUM);
    if (MAX_LATENCY < (1 << NS_LOG2) + 2)
      $display("FATAL mrr_metric_engine: MAX_LATENCY(%0d) < Ns+2 (%0d): even a gapless samp_valid cannot complete one window",
               MAX_LATENCY, (1 << NS_LOG2) + 2);
    else if (MAX_LATENCY < 3*(1 << NS_LOG2) + 2)
      $display("NOTE mrr_metric_engine: MAX_LATENCY(%0d) supports samp_valid only as slow as every %0d clk (Ns=%0d); the derived default 3*Ns+2=%0d supports every 3rd clk",
               MAX_LATENCY, (MAX_LATENCY - 2) / (1 << NS_LOG2), (1 << NS_LOG2),
               3*(1 << NS_LOG2) + 2);
  end
  // synthesis translate_on

endmodule
