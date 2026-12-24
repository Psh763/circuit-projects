#!/usr/bin/env python3
"""glit69.py CFG LABEL a,b,c,... : full netlist; per transition, MAX of every non-involved WL in [t0, t0+1ns] and value at t0+0.95ns."""
import os, sys, json, re, subprocess
for _p in ('../../05_scripts/arch', '../../05_scripts/layout', '../../05_scripts/verify'):
    if _p not in sys.path: sys.path.insert(0, _p)
sys.argv, args = [sys.argv[0]], sys.argv[1:]
import opt_core as O, fullic
fx, MOD = O.fx, O.MOD
cfg = json.load(open(args[0])); cfg = cfg.get('cfg', cfg); label = args[1]
seq = [int(x) for x in args[2].split(',')]
d = MOD.build(cfg, 'DP'); net = MOD.split_mf(d.netlist(), cfg.get('mf_nm', 0)) if hasattr(MOD, 'split_mf') else d.netlist()
T, warm, te = 1e-9, 0.2e-9, 10e-12
srcs = []
for k in range(8):
    pts = [(0.0, (seq[0] >> k) & 1)]
    for n in range(1, len(seq)):
        a, b = (seq[n-1] >> k) & 1, (seq[n] >> k) & 1
        if a != b: t = warm + (n-1) * T; pts += [(t, a), (t + te, b)]
    srcs.append(f"VA{k} A{k} 0 PWL(" + " ".join(f"{t*1e9:.4f}n {v:.1f}" for t, v in pts) + ")")
meas = []
for n in range(1, len(seq)):
    t0 = warm + (n-1) * T
    for r in range(256):
        if r in (seq[n-1], seq[n]): continue
        meas.append(f".meas tran m{n}_{r} MAX v(WL{r}) FROM={t0*1e9:.4f}n TO={(t0+T)*1e9:.4f}n")
        meas.append(f".meas tran e{n}_{r} FIND v(WL{r}) AT={(t0+0.99e-9)*1e9:.4f}n")
deck = ("* glit\n" + fx.splib.MODELS + ".temp 25\n.options method=gear\n" + net + "\nVdd VDD 0 1.0\n"
        + f"XDUT {' '.join(f'A{k}' for k in range(8))} {' '.join(f'WL{r}' for r in range(256))} VDD 0 DEC_DP\n"
        + "\n".join(f"MLD{r} 0 WL{r} 0 0 NMOS_VTG w=83u l=50n" for r in range(256)) + "\n" + "\n".join(srcs) + "\n"
        + ".save " + " ".join(f"v(WL{r})" for r in range(256)) + "\n" + "\n".join(meas) + "\n"
        + "\n".join(fullic.ic_lines(net, seq[0])) + f"\n.tran 1p {(warm + (len(seq)-1)*T)*1e9:.3f}n uic\n.end\n")
p = fx.WORK / "decks" / f"glit99_{label}.sp"; p.write_text(deck)
o = subprocess.run(["ngspice", "-b", str(p)], capture_output=True, text=True).stdout
v = {k: float(x) for k, x in re.findall(r"^\s*([me]\d+_\d+)\s*=\s*([-+0-9.eE]+)", o, re.M)}
res = []
for n in range(1, len(seq)):
    ms = [(v.get(f"m{n}_{r}", -1), r) for r in range(256) if r not in (seq[n-1], seq[n])]
    es = [(v.get(f"e{n}_{r}", -1), r) for r in range(256) if r not in (seq[n-1], seq[n])]
    mx, mr = max(ms); ex, er = max(es)
    n05 = sum(1 for x, _ in ms if x > 0.5)
    res.append(dict(tr=[seq[n-1], seq[n]], max_glitch=round(mx, 3), row=mr, n_above_0p5=n05, at095_max=round(ex, 4), at095_row=er))
    print(res[-1], flush=True)
json.dump(res, open(f"glit99_{label}.json", "w"), indent=1)
