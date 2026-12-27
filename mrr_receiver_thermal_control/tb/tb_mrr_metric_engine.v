`timescale 1ns/1ps
//============================================================================
// tb_mrr_metric_engine.v   -  Phase-2A unit TB for rtl/mrr_metric_engine.v
//----------------------------------------------------------------------------
// Self-checking.  Verilog-2001 only (no SystemVerilog constructs) so that
// QuestaSim and VCS compile byte-identical sources.
// Does NOT instantiate or touch mrr_tcu_ctrl: this is a unit TB.
//
// Three DUT instances:
//   dut   NS_LOG2=6   G=3      MAX_LATENCY=400      protocol + arithmetic
//   dsat  NS_LOG2=6   G=2000   MAX_LATENCY=400      saturation / floor
//   dful  NS_LOG2=14  G=3      MAX_LATENCY=3*Ns+2    FROZEN Phase-2A set:
//           checks the metric scale against the Phase-1 watchdog arithmetic
//           |m - m_lock|*2^7 > 10*m_lock   (7.8125 %)
//
// Prints "RESULT: <n> PASS / <m> FAIL" then "TB_STATUS: PASS" or "FAIL".
//============================================================================

// NOTE on the macro parameter names (c_, m_, g_, e_):
// Icarus Verilog's preprocessor substitutes macro parameters INSIDE string
// literals, so a parameter named `s` would corrupt the "%s" in the format
// string below.  QuestaSim and VCS do not do this, but the underscore-suffixed
// names are collision-proof on all three, which lets the same TB be smoke-run
// under iverilog before the QuestaSim/VCS regression.
`define CHK(c_,m_)     begin if (c_) begin npass=npass+1; $display("  PASS  %s",m_); end \
                        else begin nfail=nfail+1; $display("  FAIL  %s",m_); end end
`define CHKE(g_,e_,m_) begin if ((g_)===(e_)) begin npass=npass+1; $display("  PASS  %s",m_); end \
                        else begin nfail=nfail+1; $display("  FAIL  %s   got=%0d exp=%0d",m_,g_,e_); end end

module tb_mrr_metric_engine;

  //--------------------------------------------------------------- constants
  localparam integer NS_A   = 64;        // 2^6   main / sat instances
  localparam integer ML_A   = 400;
  localparam integer NS_F   = 16384;     // 2^14  frozen instance
  localparam integer ML_F   = 3*NS_F + 2;  // 49154 = engine derived default at NS_LOG2=14
  localparam integer M_FULL = 65535;
  localparam integer M_FLR  = 256;
  localparam integer M_RST  = 32768;
  // sized mirrors: part-selecting a `parameter integer` is a portability risk
  localparam [6:0]  NS_A7   = NS_A;
  localparam [15:0] M_RST16 = M_RST;

  integer npass, nfail;
  integer cyc;
  integer t0, v0, n0, i, j;
  integer m_align, m_det, m_lo, m_hi;
  integer mA, mB;

  reg clk, rst_n;

  //----------------------------------------------------------- main instance
  reg  a_req, a_sv, a_lo, a_hi, a_camp;
  reg  [9:0] a_amp, a_ctr;
  wire a_valid, a_busy, a_tmo, a_nf, a_sat, a_ovf;
  wire [15:0] a_val;
  wire [10:0] a_thrlo, a_thrhi;
  wire [6:0]  a_e, a_n;

  //------------------------------------------------------ saturation instance
  reg  s_req, s_sv, s_lo, s_hi;
  wire s_valid, s_busy, s_tmo, s_sat;
  wire [15:0] s_val;
  wire [6:0]  s_e, s_n;

  //---------------------------------------------------------- frozen instance
  reg  f_req, f_sv, f_lo, f_hi;
  wire f_valid, f_busy, f_tmo, f_sat;
  wire [15:0] f_val;
  wire [14:0] f_e, f_n;

  //============================================================ DUT instances
  mrr_metric_engine #(
    .METRIC_W(16), .NS_LOG2(6), .AMP_W(10), .ALPHA_NUM(8),
    .METRIC_GAIN(3), .METRIC_FULL(M_FULL), .METRIC_FLOOR(M_FLR),
    .METRIC_RST(M_RST), .MAX_LATENCY(ML_A)
  ) dut (
    .clk(clk), .rst_n(rst_n),
    .measure_req(a_req), .metric_valid(a_valid), .metric_value(a_val),
    .metric_busy(a_busy), .metric_timeout(a_tmo),
    .samp_valid(a_sv), .cmp_lo(a_lo), .cmp_hi(a_hi),
    .amp_est(a_amp), .ctr_est(a_ctr), .campaign_active(a_camp),
    .thr_lo(a_thrlo), .thr_hi(a_thrhi), .norm_frozen(a_nf),
    .metric_saturated(a_sat), .cnt_overflow(a_ovf),
    .e_count_o(a_e), .n_samp_o(a_n)
  );

  mrr_metric_engine #(
    .METRIC_W(16), .NS_LOG2(6), .AMP_W(10), .ALPHA_NUM(8),
    .METRIC_GAIN(2000), .METRIC_FULL(M_FULL), .METRIC_FLOOR(M_FLR),
    .METRIC_RST(M_RST), .MAX_LATENCY(ML_A)
  ) dsat (
    .clk(clk), .rst_n(rst_n),
    .measure_req(s_req), .metric_valid(s_valid), .metric_value(s_val),
    .metric_busy(s_busy), .metric_timeout(s_tmo),
    .samp_valid(s_sv), .cmp_lo(s_lo), .cmp_hi(s_hi),
    .amp_est(10'd400), .ctr_est(10'd512), .campaign_active(1'b0),
    .thr_lo(), .thr_hi(), .norm_frozen(),
    .metric_saturated(s_sat), .cnt_overflow(),
    .e_count_o(s_e), .n_samp_o(s_n)
  );

  mrr_metric_engine #(
    .METRIC_W(16), .NS_LOG2(14), .AMP_W(10), .ALPHA_NUM(8),
    .METRIC_GAIN(3), .METRIC_FULL(M_FULL), .METRIC_FLOOR(M_FLR),
    .METRIC_RST(M_RST), .MAX_LATENCY(ML_F)
  ) dful (
    .clk(clk), .rst_n(rst_n),
    .measure_req(f_req), .metric_valid(f_valid), .metric_value(f_val),
    .metric_busy(f_busy), .metric_timeout(f_tmo),
    .samp_valid(f_sv), .cmp_lo(f_lo), .cmp_hi(f_hi),
    .amp_est(10'd400), .ctr_est(10'd512), .campaign_active(1'b0),
    .thr_lo(), .thr_hi(), .norm_frozen(),
    .metric_saturated(f_sat), .cnt_overflow(),
    .e_count_o(f_e), .n_samp_o(f_n)
  );

  //==================================================================== clock
  initial clk = 1'b0;
  always #5 clk = ~clk;

  //================================================== continuous invariants /
  //                                                   event capture monitors
  reg a_vq, s_vq, f_vq, a_rq, a_tq;
  integer a_vcnt, a_vcyc, a_rcyc, a_tcyc, a_vlast;
  integer s_vcnt, s_vlast;
  integer f_vcnt, f_vlast;
  reg err_2cyc, err_vb, err_zero, err_ovf, err_cmpill, err_thr, err_x;

  initial begin
    a_vq=0; s_vq=0; f_vq=0; a_rq=0; a_tq=0;
    a_vcnt=0; a_vcyc=0; a_rcyc=0; a_tcyc=0; a_vlast=0;
    s_vcnt=0; s_vlast=0; f_vcnt=0; f_vlast=0;
    err_2cyc=0; err_vb=0; err_zero=0; err_ovf=0;
    err_cmpill=0; err_thr=0; err_x=0;
    cyc=0;
  end

  always @(posedge clk) begin
    cyc <= cyc + 1;
    a_vq <= a_valid;  s_vq <= s_valid;  f_vq <= f_valid;
    a_rq <= a_req;    a_tq <= a_tmo;
    if (rst_n) begin
      // --- main instance event capture
      if (a_valid) begin a_vcnt <= a_vcnt+1; a_vlast <= a_val; a_vcyc <= cyc; end
      if (a_req && !a_rq) a_rcyc <= cyc;              // accepted request edge
      if (a_tmo && !a_tq) a_tcyc <= cyc;              // abort edge
      if (s_valid) begin s_vcnt <= s_vcnt+1; s_vlast <= s_val; end
      if (f_valid) begin f_vcnt <= f_vcnt+1; f_vlast <= f_val; end

      // --- invariants that must hold for EVERY cycle of the whole run
      if (a_valid && a_vq)                err_2cyc   <= 1'b1;  // >1 cycle pulse
      if (s_valid && s_vq)                err_2cyc   <= 1'b1;
      if (f_valid && f_vq)                err_2cyc   <= 1'b1;
      if (a_valid && a_busy)              err_vb     <= 1'b1;  // valid w/ busy
      if (a_val == 16'd0)                 err_zero   <= 1'b1;  // metric hit 0
      if (s_val == 16'd0)                 err_zero   <= 1'b1;
      if (f_val == 16'd0)                 err_zero   <= 1'b1;
      if (a_ovf)                          err_ovf    <= 1'b1;
      if (dut.cmp_illegal | dsat.cmp_illegal | dful.cmp_illegal)
                                          err_cmpill <= 1'b1;
      if (a_thrlo > a_thrhi)              err_thr    <= 1'b1;
      if ((^{a_val,a_valid,a_busy,a_tmo}) === 1'bx) err_x <= 1'b1;
    end
  end

  //===================================================================== tasks
  task do_reset;
    begin
      rst_n = 1'b0;
      a_req=0; a_sv=0; a_lo=0; a_hi=0; a_camp=0; a_amp=10'd400; a_ctr=10'd512;
      s_req=0; s_sv=0; s_lo=0; s_hi=0;
      f_req=0; f_sv=0; f_lo=0; f_hi=0;
      repeat (4) @(negedge clk);
      rst_n = 1'b1;
      @(negedge clk);
    end
  endtask

  // one-cycle measure_req pulse; leaves time just after the negedge that
  // follows the accept posedge, so a feed_* call drives the first busy cycle.
  task req_a; begin @(negedge clk); a_req=1; @(negedge clk); a_req=0; end endtask
  task req_s; begin @(negedge clk); s_req=1; @(negedge clk); s_req=0; end endtask
  task req_f; begin @(negedge clk); f_req=1; @(negedge clk); f_req=0; end endtask

  // nin in-band samples, then nout out-of-band samples, gap idle cycles after
  // each sample.  Out-of-band alternates between "below t_lo" (00) and
  // "above t_hi" (11) so both legal outside encodings are exercised.
  task feed_a;
    input integer nin; input integer nout; input integer gap;
    begin
      for (i=0;i<nin;i=i+1) begin
        a_sv=1; a_lo=1; a_hi=0; @(negedge clk); a_sv=0;
        for (j=0;j<gap;j=j+1) @(negedge clk);
      end
      for (i=0;i<nout;i=i+1) begin
        a_sv=1; a_lo=((i%2)!=0); a_hi=((i%2)!=0); @(negedge clk); a_sv=0;
        for (j=0;j<gap;j=j+1) @(negedge clk);
      end
      a_sv=0; a_lo=0; a_hi=0;
    end
  endtask

  task feed_s;
    input integer nin; input integer nout;
    begin
      for (i=0;i<nin;i=i+1)  begin s_sv=1; s_lo=1; s_hi=0; @(negedge clk); end
      for (i=0;i<nout;i=i+1) begin s_sv=1; s_lo=0; s_hi=0; @(negedge clk); end
      s_sv=0; s_lo=0; s_hi=0;
    end
  endtask

  task feed_f;
    input integer nin; input integer nout;
    begin
      for (i=0;i<nin;i=i+1)  begin f_sv=1; f_lo=1; f_hi=0; @(negedge clk); end
      for (i=0;i<nout;i=i+1) begin f_sv=1; f_lo=0; f_hi=0; @(negedge clk); end
      f_sv=0; f_lo=0; f_hi=0;
    end
  endtask

  task idle_a; input integer n; begin for (j=0;j<n;j=j+1) @(negedge clk); end endtask

  //============================================================ test sequence
  initial begin
    npass=0; nfail=0;
    $display("");
    $display("==========================================================");
    $display(" tb_mrr_metric_engine  -  Phase-2A unit TB");
    $display("==========================================================");

    //------------------------------------------------------------------- T01
    $display("[T01] reset state");
    do_reset;
    `CHKE(a_busy,  1'b0,     "T01.1 metric_busy==0 after reset")
    `CHKE(a_valid, 1'b0,     "T01.2 metric_valid==0 after reset")
    `CHKE(a_tmo,   1'b0,     "T01.3 metric_timeout==0 after reset")
    `CHKE(a_val,   M_RST16, "T01.4 metric_value==METRIC_RST after reset")
    `CHK(a_val != 16'd0,    "T01.5 reset metric_value is NON-zero (watchdog stays defined)")
    `CHKE(a_sat,   1'b0,     "T01.6 metric_saturated==0 after reset")
    `CHKE(a_ovf,   1'b0,     "T01.7 cnt_overflow==0 after reset")
    `CHKE(a_e,     7'd0,     "T01.8 e_count==0 after reset")
    `CHKE(a_n,     7'd0,     "T01.9 n_samp==0 after reset")
    `CHKE(a_nf,    1'b0,     "T01.10 norm_frozen==0 when idle and no campaign")

    //------------------------------------------------------------------- T02
    $display("[T02] one request -> exactly one response, E=0");
    v0 = a_vcnt;
    req_a;
    `CHKE(a_busy, 1'b1, "T02.1 metric_busy asserted after request")
    feed_a(0, NS_A, 0);
    idle_a(4);
    `CHKE(a_vcnt-v0, 1,            "T02.2 exactly ONE metric_valid pulse")
    `CHKE(a_vcyc-a_rcyc, NS_A+1,   "T02.3 valid at accept+2^NS_LOG2+1 cycles")
    `CHKE(a_n, NS_A7,          "T02.4 n_samp == window length")
    `CHKE(a_e, 7'd0,               "T02.5 e_count == 0 (no in-band samples)")
    `CHKE(a_vlast, M_FULL,         "T02.6 metric == METRIC_FULL for E=0")
    `CHKE(a_busy, 1'b0,            "T02.7 metric_busy cleared at response")
    `CHKE(a_tmo,  1'b0,            "T02.8 metric_timeout not set on normal completion")
    `CHKE(a_sat,  1'b0,            "T02.9 metric_saturated==0 for E=0")

    //------------------------------------------------------------------- T03
    $display("[T03] metric_valid is exactly one clock wide");
    `CHKE(a_valid, 1'b0, "T03.1 metric_valid low again after the pulse")
    `CHKE(err_2cyc, 1'b0,"T03.2 metric_valid never high 2 consecutive cycles")

    //------------------------------------------------------------------- T04
    $display("[T04] exact window length: no early and no late valid");
    v0 = a_vcnt;
    req_a;
    feed_a(0, NS_A-1, 0);                      // one sample short
    `CHKE(a_vcnt-v0, 0,      "T04.1 NO valid after 2^NS_LOG2-1 samples")
    `CHKE(a_busy, 1'b1,      "T04.2 still busy one sample short")
    `CHKE(a_n, (NS_A-1),     "T04.3 n_samp == window-1")
    feed_a(0, 1, 0);                           // the last sample
    idle_a(3);
    `CHKE(a_vcnt-v0, 1,      "T04.4 valid exactly on the last sample")
    `CHKE(a_busy, 1'b0,      "T04.5 busy cleared")
    feed_a(0, 20, 0);                          // extra samples after completion
    idle_a(3);
    `CHKE(a_vcnt-v0, 1,      "T04.6 no extra valid from samples after completion")
    `CHKE(a_n, NS_A7,    "T04.7 n_samp unchanged by post-completion samples")

    //------------------------------------------------------------------- T05
    $display("[T05] window counts SAMPLES not cycles (gapped samp_valid)");
    v0 = a_vcnt;  t0 = cyc;
    req_a;
    feed_a(0, NS_A, 3);                        // 4 clocks per sample
    idle_a(4);
    `CHKE(a_vcnt-v0, 1,          "T05.1 one valid with gapped samp_valid")
    `CHKE(a_n, NS_A7,        "T05.2 n_samp == window length")
    `CHK((cyc-t0) > 3*NS_A,     "T05.3 elapsed cycles >> window: sample-counted")
    `CHKE(a_tmo, 1'b0,           "T05.4 no timeout (gapped run still < MAX_LATENCY)")

    //------------------------------------------------------------------- T06
    $display("[T06] counter extreme E = max (all samples in band)");
    v0 = a_vcnt;
    req_a;
    feed_a(NS_A, 0, 0);
    idle_a(3);
    `CHKE(a_vcnt-v0, 1,                    "T06.1 one valid")
    `CHKE(a_e, NS_A7,                  "T06.2 e_count == window length")
    `CHKE(a_vlast, M_FULL-3*NS_A,          "T06.3 metric == FULL-G*E for E=max")
    `CHKE(a_sat, 1'b0,                     "T06.4 not saturated at G=3, Ns=64")
    `CHK(a_vlast > M_FLR,                 "T06.5 metric still above METRIC_FLOOR")

    //------------------------------------------------------------------- T07
    $display("[T07] mid-range E, exact arithmetic and monotonicity");
    v0 = a_vcnt;
    req_a;  feed_a(16, NS_A-16, 0);  idle_a(3);
    m_hi = a_vlast;
    `CHKE(a_e, 7'd16,                "T07.1 e_count == 16")
    `CHKE(a_vlast, M_FULL-3*16,      "T07.2 metric == FULL-G*16")
    req_a;  feed_a(48, NS_A-48, 0);  idle_a(3);
    m_lo = a_vlast;
    `CHKE(a_e, 7'd48,                "T07.3 e_count == 48")
    `CHKE(a_vlast, M_FULL-3*48,      "T07.4 metric == FULL-G*48")
    `CHK(m_hi > m_lo,               "T07.5 more in-band time -> LOWER metric (higher=better)")
    `CHKE(a_vcnt-v0, 2,              "T07.6 exactly two responses for two requests")

    //------------------------------------------------------------------- T08
    $display("[T08] in-band sample order does not matter (counter, not pattern)");
    // 10in+10out +10in+10out +4in+20out = 64 samples, E = 24
    req_a;  feed_a(10,10,0); feed_a(10,10,0); feed_a(4,20,0); idle_a(3);
    `CHKE(a_n, NS_A7,            "T08.1 n_samp == window length")
    `CHKE(a_e, 7'd24,                "T08.2 e_count == 24 across interleaved bursts")
    `CHKE(a_vlast, M_FULL-3*24,      "T08.3 metric == FULL-G*24")

    //------------------------------------------------------------------- T09
    $display("[T09] duplicate measure_req pulses before any sample");
    v0 = a_vcnt;
    req_a;  idle_a(2);  req_a;                 // second pulse restarts
    feed_a(0, NS_A, 0);  idle_a(4);
    `CHKE(a_vcnt-v0, 1,              "T09.1 exactly ONE valid for duplicated request")
    `CHKE(a_n, NS_A7,            "T09.2 n_samp == window length")
    `CHKE(a_vcyc-a_rcyc, NS_A+1,     "T09.3 timing measured from the LAST accepted request")

    //------------------------------------------------------------------- T10
    $display("[T10] measure_req held high: starts exactly one window, no livelock");
    v0 = a_vcnt;
    @(negedge clk); a_req=1;
    idle_a(5);                                 // held high 5+ cycles
    a_req=0; @(negedge clk);
    feed_a(0, NS_A, 0);  idle_a(4);
    `CHKE(a_vcnt-v0, 1,              "T10.1 held-high request yields exactly ONE valid")
    `CHKE(a_n, NS_A7,            "T10.2 n_samp == window length")
    `CHKE(a_tmo, 1'b0,               "T10.3 no timeout from the held request")

    //------------------------------------------------------------------- T11
    $display("[T11] request while busy DISCARDS the in-flight window");
    v0 = a_vcnt;
    req_a;
    feed_a(30, 0, 0);                          // 30 in-band samples, then abandon
    `CHKE(a_e, 7'd30,                "T11.1 30 in-band samples accumulated")
    req_a;                                     // new request mid-window
    `CHKE(a_busy, 1'b1,              "T11.2 still busy after the restart")
    feed_a(0, NS_A, 0);  idle_a(4);
    `CHKE(a_vcnt-v0, 1,              "T11.3 exactly ONE valid (no stale response)")
    `CHKE(a_e, 7'd0,                 "T11.4 discarded in-band samples did NOT leak")
    `CHKE(a_vlast, M_FULL,           "T11.5 metric reflects only the new window")
    `CHKE(a_vcyc-a_rcyc, NS_A+1,     "T11.6 window length measured from the new request")

    //------------------------------------------------------------------- T12
    $display("[T12] internal MAX_LATENCY timeout: abort, never metric_valid");
    v0 = a_vcnt;  n0 = a_vlast;
    req_a;
    feed_a(10, 0, 0);                          // 10 samples then starve the engine
    idle_a(ML_A+20);                           // wait past MAX_LATENCY
    `CHKE(a_tmo,  1'b1,              "T12.1 metric_timeout asserted on expiry")
    `CHKE(a_busy, 1'b0,              "T12.2 metric_busy cleared on expiry")
    `CHKE(a_vcnt-v0, 0,              "T12.3 NO metric_valid for the aborted request")
    `CHKE(a_tcyc-a_rcyc, ML_A+1,     "T12.4 abort after exactly MAX_LATENCY busy clocks")
    `CHKE(a_val, n0[15:0],           "T12.5 metric_value held at the last good value")
    `CHKE(a_n, 7'd10,                "T12.6 n_samp frozen at the partial count")

    //------------------------------------------------------------------- T13
    $display("[T13] late samp_valid after timeout can NEVER produce a response");
    v0 = a_vcnt;
    feed_a(50, 60, 0);                         // > a full window of late samples
    idle_a(10);
    `CHKE(a_vcnt-v0, 0,              "T13.1 no metric_valid from late samples")
    `CHKE(a_n, 7'd10,                "T13.2 n_samp unchanged by late samples")
    `CHKE(a_e, 7'd10,                "T13.3 e_count unchanged by late samples")
    `CHKE(a_tmo, 1'b1,               "T13.4 metric_timeout still latched")
    `CHKE(a_busy, 1'b0,              "T13.5 engine stays idle")

    //------------------------------------------------------------------- T14
    $display("[T14] recovery: next request clears timeout and completes");
    v0 = a_vcnt;
    req_a;
    `CHKE(a_tmo, 1'b0,               "T14.1 new request clears metric_timeout")
    feed_a(20, NS_A-20, 0);  idle_a(3);
    `CHKE(a_vcnt-v0, 1,              "T14.2 one valid after recovery")
    `CHKE(a_e, 7'd20,                "T14.3 e_count correct after recovery")
    `CHKE(a_vlast, M_FULL-3*20,      "T14.4 metric correct after recovery")
    `CHKE(a_tmo, 1'b0,               "T14.5 metric_timeout stays clear")

    //------------------------------------------------------------------- T15
    $display("[T15] normalisation freeze by campaign_active");
    a_camp=0; a_amp=10'd400; a_ctr=10'd512; idle_a(3);
    `CHKE(a_thrhi, 11'd712,          "T15.1 thr_hi = ctr + (amp*8>>4)  (712)")
    `CHKE(a_thrlo, 11'd312,          "T15.2 thr_lo = ctr - (amp*8>>4)  (312)")
    `CHKE(a_nf, 1'b0,                "T15.3 norm_frozen==0 when idle, no campaign")
    @(negedge clk); a_camp=1; idle_a(2);
    `CHKE(a_nf, 1'b1,                "T15.4 norm_frozen==1 while campaign_active")
    a_amp=10'd600; a_ctr=10'd700; idle_a(4);
    `CHKE(a_thrhi, 11'd712,          "T15.5 thr_hi FROZEN during campaign")
    `CHKE(a_thrlo, 11'd312,          "T15.6 thr_lo FROZEN during campaign")
    @(negedge clk); a_camp=0; idle_a(3);
    `CHKE(a_thrhi, 11'd1000,         "T15.7 thr_hi updates once campaign ends")
    `CHKE(a_thrlo, 11'd400,          "T15.8 thr_lo updates once campaign ends")

    //------------------------------------------------------------------- T16
    $display("[T16] normalisation freeze by metric_busy (mid-window change)");
    a_camp=0; a_amp=10'd400; a_ctr=10'd512; idle_a(3);
    req_a;
    `CHKE(a_nf, 1'b1,                "T16.1 norm_frozen==1 while busy")
    feed_a(0, 20, 0);
    a_amp=10'd600; a_ctr=10'd700; idle_a(4);
    `CHKE(a_thrhi, 11'd712,          "T16.2 thr_hi frozen mid-measurement")
    `CHKE(a_thrlo, 11'd312,          "T16.3 thr_lo frozen mid-measurement")
    feed_a(0, NS_A-20, 0);  idle_a(4);      // 20 + 44 = 64 samples
    `CHKE(a_busy, 1'b0,              "T16.4 window completed")
    `CHKE(a_thrhi, 11'd1000,         "T16.5 thr_hi updates once idle")
    `CHKE(a_thrlo, 11'd400,          "T16.6 thr_lo updates once idle")
    a_amp=10'd400; a_ctr=10'd512; idle_a(2);

    //------------------------------------------------------------------- T17
    $display("[T17] threshold arithmetic and the thr_lo underflow clamp");
    a_amp=10'd400; a_ctr=10'd100; idle_a(3);
    `CHKE(a_thrlo, 11'd0,            "T17.1 thr_lo clamps at 0 when margin > ctr")
    `CHKE(a_thrhi, 11'd300,          "T17.2 thr_hi still ctr+margin at the clamp")
    a_amp=10'd1023; a_ctr=10'd1023; idle_a(3);
    `CHKE(a_thrhi, 11'd1534,         "T17.3 thr_hi full-scale (no truncation)")
    `CHKE(a_thrlo, 11'd512,          "T17.4 thr_lo full-scale")
    a_amp=10'd0; a_ctr=10'd512; idle_a(3);
    `CHKE(a_thrhi, 11'd512,          "T17.5 amp=0 -> zero-width band, thr_hi==ctr")
    `CHKE(a_thrlo, 11'd512,          "T17.6 amp=0 -> zero-width band, thr_lo==ctr")

    //------------------------------------------------------------------- T18
    $display("[T18] quasi-static optical scale: margin scales linearly with amp_est");
    a_amp=10'd400; a_ctr=10'd512; idle_a(3);  m_hi = a_thrhi - a_ctr;
    a_amp=10'd520; a_ctr=10'd512; idle_a(3);  m_lo = a_thrhi - a_ctr;
    `CHKE(m_hi, 200,                 "T18.1 margin(amp=400) == 200")
    `CHKE(m_lo, 260,                 "T18.2 margin(amp=520) == 260")
    `CHK(m_lo*400 == m_hi*520,      "T18.3 margin scales EXACTLY with amp_est (x1.30)")
    // identical comparator stream under a scaled normalisation -> identical metric
    a_amp=10'd400; a_ctr=10'd512; idle_a(2);
    req_a;  feed_a(20, NS_A-20, 0);  idle_a(3);  mA = a_vlast;
    a_amp=10'd520; a_ctr=10'd512; idle_a(2);
    req_a;  feed_a(20, NS_A-20, 0);  idle_a(3);  mB = a_vlast;
    `CHKE(mA, mB,                    "T18.4 same comparator stream -> same metric under scaled amp")
    `CHKE(mA, M_FULL-3*20,           "T18.5 and the value is still FULL-G*E")
    a_amp=10'd400; idle_a(2);

    //------------------------------------------------------------------- T19
    $display("[T19] saturation and METRIC_FLOOR (dsat: G=2000)");
    req_s;  feed_s(32, NS_A-32);  idle_a(4);
    `CHKE(s_e, 7'd32,                "T19.1 dsat e_count == 32")
    `CHKE(s_vlast, M_FULL-2000*32,   "T19.2 just below saturation: metric == FULL-G*E (1535)")
    `CHKE(s_sat, 1'b0,               "T19.3 metric_saturated==0 just below the limit")
    req_s;  feed_s(33, NS_A-33);  idle_a(4);
    `CHKE(s_e, 7'd33,                "T19.4 dsat e_count == 33")
    `CHKE(s_vlast, M_FLR,            "T19.5 saturated: metric clamps to METRIC_FLOOR")
    `CHKE(s_sat, 1'b1,               "T19.6 metric_saturated asserted")
    req_s;  feed_s(NS_A, 0);  idle_a(4);
    `CHKE(s_vlast, M_FLR,            "T19.7 fully saturated: still METRIC_FLOOR, never 0")
    `CHK(s_vlast != 0,              "T19.8 saturated metric is NON-zero (watchdog stays defined)")

    //------------------------------------------------------------------- T20
    $display("[T20] FROZEN parameter set (Ns=16384, G=3) vs Phase-1 watchdog");
    req_f;  feed_f(8193, NS_F-8193);  idle_a(4);
    m_align = f_vlast;
    `CHKE(f_e, 15'd8193,             "T20.1 dful e_count == 8193 (alpha=1/2 nominal)")
    `CHKE(m_align, 40956,            "T20.2 metric == 40956, matches the behavioural model")
    `CHKE(f_n, 15'd16384,            "T20.3 dful n_samp == 16384")
    `CHKE(f_sat, 1'b0,               "T20.4 not saturated at the frozen parameters")
    req_f;  feed_f(12000, NS_F-12000);  idle_a(4);
    m_det = f_vlast;
    `CHKE(m_det, 29535,              "T20.5 detuned metric == 29535")
    `CHK((m_align-m_det)*128 > 10*m_align,
                                     "T20.6 detuned drop CROSSES the 7.8125% watchdog")
    // straddle the watchdog boundary: 1 extra in-band sample out of 16384
    req_f;  feed_f(9259, NS_F-9259);  idle_a(4);
    `CHKE(f_vlast, 37758,            "T20.7 E=9259 -> metric 37758 (delta 3198)")
    `CHK(!((m_align-f_vlast)*128 > 10*m_align),
                                     "T20.8 delta 3198 does NOT trip the watchdog")
    req_f;  feed_f(9260, NS_F-9260);  idle_a(4);
    `CHKE(f_vlast, 37755,            "T20.9 E=9260 -> metric 37755 (delta 3201)")
    `CHK((m_align-f_vlast)*128 > 10*m_align,
                                     "T20.10 delta 3201 DOES trip the watchdog")
    `CHKE(f_vcnt, 4,                 "T20.11 four requests -> exactly four responses")

    //------------------------------------------------------------------- T21
    $display("[T21] whole-run invariants");
    `CHKE(err_2cyc,   1'b0, "T21.1 metric_valid was never wider than one clock")
    `CHKE(err_vb,     1'b0, "T21.2 metric_valid never asserted while busy")
    `CHKE(err_zero,   1'b0, "T21.3 metric_value was NEVER 0 on any instance")
    `CHKE(err_ovf,    1'b0, "T21.4 cnt_overflow never asserted")
    `CHKE(err_cmpill, 1'b0, "T21.5 no illegal comparator combination observed")
    `CHKE(err_thr,    1'b0, "T21.6 thr_lo <= thr_hi held for the whole run")
    `CHKE(err_x,      1'b0, "T21.7 no X on any output after reset release")

    //----------------------------------------------------------------- report
    $display("");
    $display("==========================================================");
    $display(" RESULT: %0d PASS / %0d FAIL", npass, nfail);
    if (nfail == 0) $display(" TB_STATUS: PASS");
    else            $display(" TB_STATUS: FAIL");
    $display("==========================================================");
    $display("");
    $finish;
  end

  //-------------------------------------------------- TB hang watchdog
  initial begin
    #20_000_000;
    $display(" RESULT: %0d PASS / %0d FAIL", npass, nfail);
    $display(" TB_STATUS: FAIL (testbench hang - global time limit)");
    $finish;
  end

endmodule
