# Detuning Detection and Adaptive Thermal Control for MRR Optical Receivers

Independent senior capstone design, HPIC Lab, Yonsei University, Sep. – Dec. 2026.
Advisor: Prof. Min-Seong Choo. Graduate mentor: Juyong Lee.

A microring resonator (MRR) selects one wavelength channel in an optical receiver, but its resonance drifts with temperature. This project covers two parts of the receiver:

1. **Digital thermal control:** a Verilog controller that finds the drift from the received electrical signal and moves the ring heater.
2. **Analog front end:** retuning and stabilizing the TIA–CTLE chain of the lab's existing 28-nm receiver.

The two parts were verified separately.

![System overview](figures/system_overview.png)

## Digital thermal controller

![Controller architecture](figures/controller_architecture.png)

| File | Block |
|---|---|
| `rtl/mrr_metric_engine.v` | Counts the samples between two comparator thresholds and turns the count into a 16-bit score |
| `rtl/mrr_tcu_ctrl.v` | 17-state FSM: probes the heater at ±8 codes, moves 4 codes toward the better side, holds inside a dead zone |
| `rtl/mrr_dither_probe.v` | Observer: applies a ±1-code heater dither and correlates the score with it to find slow drift |
| `rtl/mrr_tcu_phase2_top.v` | Wrapper: controller and metric engine |
| `rtl/mrr_tcu_phase3_top.v` | Wrapper: adds the observer, report only |
| `rtl/mrr_tcu_phase4_top.v` | Final top level: observer can request a correction, with rules that keep dither and correction apart |

### Why the observer is needed

The thresholds follow the signal amplitude. When the ring drifts slowly, the thresholds shrink with the eye and the score barely changes (case c).

![Score principle](figures/score_principle.png)

With the observer off, no correction starts and the error reaches 12.00 heater codes. With it on, the final error is 0.99 codes.

![Slow-drift test](figures/slow_drift.png)

### Verification

The ring, heater lag, noise, comparators and amplitude estimator are behavioral models in the testbenches.

| Suite | Testbench | Passed checks (QuestaSim and VCS) |
|---|---|---|
| Controller FSM | `tb_mrr_tcu_ctrl.v` | 62 / 62 |
| Metric engine | `tb_mrr_metric_engine.v` | 125 / 125 |
| Closed loop with ring/heater model | `tb_mrr_tcu_phase2.v` | 86 / 86 |
| Observer unit | `tb_mrr_dither_probe.v` | 56 / 56 |
| Observer in loop | `tb_mrr_tcu_phase3.v` | 46 / 46 |
| Final integration | `tb_mrr_tcu_phase4.v` | 48 / 48 |

- **Mutation testing:** the regressions caught 9 of 14 injected RTL faults. Of the other 5, 3 are argued to be functionally equivalent and 2 are coverage gaps.
- **Restart hazard:** after a restart, the earlier controller could store an old response as its new reference. The fix rejects a response that arrives before the new request could have been answered. The directed test `tb_b4_epoch.v` fails on the earlier RTL and passes on this RTL.

![Restart hazard](figures/restart_hazard.png)

### Run

The suites also run in Icarus Verilog 12 with the same check counts:

```sh
sh scripts/run_iverilog.sh
```

### Pre-layout synthesis (Design Compiler, 0.9 V, 25 °C, 10 ns clock)

| Item | Value |
|---|---|
| Cell area | 2251.87 µm² |
| Flip-flops | 370 |
| Worst setup slack | +3.03 ns |
| Worst hold slack | −0.47 ns (not closed) |

## Analog front end (HSPICE, schematic level)

The original receiver was designed by the lab. My work was done on copies of its TIA and CTLE cells.

- Rebiased the TIA to mid-supply and checked its bias over 45 PVT points and 200 paired mismatch Monte Carlo trials.
- Found a growing oscillation near 56 GHz and traced it to the first CTLE by block isolation and one-element changes.
- Added damping. Gain peaking fell from 30.4 to 5.5 dB, and the 464-Ω low-frequency gain was preserved.
- Confirmed that the response to a current kick decays at 16 selected PVT and input conditions, with two integration methods.

## Limits

- The controller settings were chosen on the behavioral model. They need recalibration for a real front-end signal, ring and heater.
- The score has not been calibrated against eye opening or bit-error rate.
- The analog and digital parts have not been co-simulated.
- Hold timing, layout parasitics and one device-voltage warning in the analog part remain open.

Lab schematics, netlists and process data are not included.
