#!/usr/bin/env python3
"""func69.py CFG.json LABEL a,b,c,... : full-netlist functional check (1 ns/address, 1 ps).
At t0+950 ps of each address, FIND v(WL r) for all 256 rows: selected HIGH >= 0.9 V, others LOW <= 0.1 V. Uses XMOD."""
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
    ts = warm + (n-1) * T + 0.95e-9
    meas += [f".meas tran h{n}_{r} FIND v(WL{r}) AT={ts*1e9:.4f}n" for r in range(256)]
deck = ("* func\n" + fx.splib.MODELS + ".temp 25\n.options method=gear\n" + net + "\nVdd VDD 0 1.0\n"
        + f"XDUT {' '.join(f'A{k}' for k in range(8))} {' '.join(f'WL{r}' for r in range(256))} VDD 0 DEC_DP\n"
        + "\n".join(f"MLD{r} 0 WL{r} 0 0 NMOS_VTG w=83u l=50n" for r in range(256)) + "\n" + "\n".join(srcs) + "\n"
        + ".save " + " ".join(f"v(WL{r})" for r in range(256)) + "\n"
        + "\n".join(meas) + "\n" + "\n".join(fullic.ic_lines(net, seq[0])) + f"\n.tran 1p {(warm + (len(seq)-1)*T)*1e9:.3f}n uic\n.end\n")
p = fx.WORK / "decks" / f"func_{label}.sp"; p.write_text(deck)
o = subprocess.run(["ngspice", "-b", str(p)], capture_output=True, text=True).stdout
v = {k: float(x) for k, x in re.findall(r"^\s*(h\d+_\d+)\s*=\s*([-+0-9.eE]+)", o, re.M)}
res = []
for n in range(1, len(seq)):
    a = seq[n]; vals = [v.get(f"h{n}_{r}") for r in range(256)]
    if any(x is None for x in vals): res.append(dict(addr=a, ok=False, err='meas missing')); continue
    hi = vals[a]; lo = max(x for r, x in enumerate(vals) if r != a); lo_r = max((x, r) for r, x in enumerate(vals) if r != a)[1]
    res.append(dict(addr=a, hi=round(hi, 4), lo_max=round(lo, 4), lo_row=lo_r, ok=(hi >= 0.9 and lo <= 0.1)))
out = dict(label=label, n=len(res), n_ok=sum(r['ok'] for r in res), hi_min=min(r.get('hi', 0) for r in res),
           lo_max=max(r.get('lo_max', 9) for r in res), rows=res)
json.dump(out, open(f"func_{label}.json", "w"), indent=1)
print(json.dumps({k: out[k] for k in ['label', 'n', 'n_ok', 'hi_min', 'lo_max']}))
