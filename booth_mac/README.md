# 16x16 Radix-4 Booth Multiply-Accumulate Unit

Sequential signed MUL / MAC / MSUB / CLR unit with a 40-bit saturating result, written in Verilog and taken from RTL to GDS with Yosys/OpenROAD (Nangate45). All datapath adders are built from logic gates: no `*`, and no `+`/`-` in the datapath.

Course project, Digital Electronic Circuits, Yonsei University, Fall 2026.

## Interface

| Signal | Description |
|---|---|
| `op` | `00` MUL, `01` MAC, `10` MSUB, `11` CLR |
| `A`, `B` | 16-bit signed operands |
| `Result` | 40-bit signed, saturating |
| `in_valid` / `out_valid` | request accepted when idle / one-cycle pulse when the result updates |

Latency is 9 cycles and a new request can be accepted every 10 cycles.

## Results

Each revision started from the critical path of the previous one.

| Revision | Main change | Min. period (ns) | fmax (MHz) | Area (um²) |
|---|---|---|---|---|
| 0 | Ripple-carry accumulate and final adder | 1.50 | 667 | 2053 |
| 1 | Carry-save accumulation, Kogge-Stone final adder | 0.45 | 2222 | 2285 |
| 2 | Retiming (pre-registered partial product) | 0.40 | 2500 | 2690 |
| 3 | 4-bit conditional-sum blocks | 0.35 | 2857 | 2701 |
| 4 | Ling/Bedrij blocks, 252 → 197 flip-flops | 0.313 | 3195 | 2221 |
| 5 (final) | Biased 20-bit carry-save frame, 173 flip-flops | 0.316 | 3165 | 2055 |

The final revision trades 0.9 % of fmax for 7.5 % less area. Its fmax/area is 4.7 times that of revision 0. The reported minimum-period runs have no setup or hold violations. Timing uses a false path on `rst_n` and I/O delays of 0.2 x the clock period.

## Verification

The self-checking testbench runs 14,426 result comparisons and 260,007 protocol checks (directed, saturation, reset, busy-input and random tests). Mutation testing with 22 injected bugs confirmed that every one is detected.

## Run

```sh
iverilog -g2012 -o sim tb/tb_booth_mac.v rtl/*.v
vvp sim
```

Expected tail: `PASS 14426  FAIL 0`.

The module ports, FSM outline and testbench harness come from the course skeleton. The golden model, tests and datapath were developed for this project.
