#!/usr/bin/env python3
"""red_dip.py -- symmetry-reduced evaluator measuring timing AND WL integrity.
For each transition u->v: g1 = 1 - MIN v(WL[v]) in [t+90ps, t+T-20ps]  (new WL sag after its rise)
                          g2 = max(0, MAX v(WL[u]) in [t+150ps, t+T-20ps] - 0.2)  (old WL bounce)
Rows have the same layout as red_glitch.fast_job_glitch so opt_glitch's penalty machinery is reused (opt_dip.py)."""
import os, sys, re, time, tempfile, subprocess
for _p in ('../../05_scripts/arch', '../../05_scripts/layout', '../../05_scripts/verify'):
    if _p not in sys.path: sys.path.insert(0, _p)
import reduced, splib, fx

RAIL_INV = int(os.environ.get('RAIL_INV', '1'))
def fast_job_dip(args):
    name, net, dk, seq, T, step_ps, warm = args
    lines, nmap, nf0, nf1 = reduced.reduce(net, seq)
    q0, p0 = seq[0] & 15, seq[0] >> 4
    nset = []
    def ns(name, val):
        if name in nmap: nset.append(f".nodeset v({nmap[name]})={val}")
    for i in range(16):
        sp, sq = (i == p0), (i == q0)
        ns(f"P{i}", 0.0 if sp else 1.0); ns(f"Q{i}", 0.0 if sq else 1.0)
        ns(f"RP{i}_l0", 1.0 if sp else 0.0); ns(f"RQ{i}_l0", 1.0 if sq else 0.0)
        ns(f"PR{i}", 0.0 if sp else 1.0); ns(f"QR{i}", 0.0 if sq else 1.0)
        ns(f"FP{i}", 0.0 if sp else 1.0); ns(f"FQ{i}", 0.0 if sq else 1.0)
        if RAIL_INV:
            ns(f"VY{i}", 1.0 if sp else 0.0); ns(f"VZ{i}_0", 1.0 if sq else 0.0)
    for r in range(256):
        ns(f"WL{r}", 1.0 if r == seq[0] else 0.0)
    edge = 10e-12; ns = lambda x: f"{x*1e9:.4f}n"
    srcs = []
    for k in range(8):
        pts = [(0.0, (seq[0] >> k) & 1)]
        for i in range(1, len(seq)):
            x, y = (seq[i-1] >> k) & 1, (seq[i] >> k) & 1
            if x != y:
                t = warm + (i-1)*T; pts += [(t, x), (t+edge, y)]
        srcs.append(f"VA{k} A{k} 0 PWL(" + " ".join(f"{t*1e9:.4f}n {v}" for t, v in pts) + ")")
    meas = []
    for i in range(len(seq)-1):
        u, v = seq[i], seq[i+1]; t = warm + i*T; tm = t + edge/2
        wu, wv = nmap[f'WL{u}'], nmap[f'WL{v}']
        meas.append(f".meas tran r_{i} TRIG AT={ns(tm)} TARG v({wv}) VAL=0.5 RISE=1 TD={ns(t)}")
        meas.append(f".meas tran f_{i} TRIG AT={ns(tm)} TARG v({wu}) VAL=0.5 FALL=1 TD={ns(t)}")
        meas.append(f".meas tran dmin_{i} MIN v({wv}) FROM={ns(t+90e-12)} TO={ns(t+T-20e-12)}")
        meas.append(f".meas tran omax_{i} MAX v({wu}) FROM={ns(t+150e-12)} TO={ns(t+T-20e-12)}")
    tstop = warm + (len(seq)-1)*T + 0.08e-9
    deck = "* rd\n" + splib.MODELS + ".temp 25\n.options method=gear klu\n" \
         + "Vdd VDD 0 1.0\n" + "\n".join(lines) + "\n" + "\n".join(srcs) + "\n" + "\n".join(meas) + "\n" + "\n".join(nset) \
         + f"\n.tran {step_ps}p {tstop*1e9:.4f}n\n.end\n"
    t0 = time.time()
    fd, sp = tempfile.mkstemp(prefix=f"rd_{name}_{dk}_", suffix=".sp", dir="/tmp")
    try:
        with os.fdopen(fd, 'w') as fp: fp.write(deck)
        o = subprocess.run(['ngspice', '-b', sp], capture_output=True, text=True, env=dict(os.environ, OMP_NUM_THREADS='1')).stdout
    finally:
        try: os.unlink(sp)
        except OSError: pass
    vals = {}
    for m in re.finditer(r"^\s*(r|f|dmin|omax)_(\d+)\s*=\s*([-+0-9.eE]+)", o, re.M):
        vals[(m.group(1), int(m.group(2)))] = float(m.group(3))
    rows = []; failed = None
    for i in range(len(seq)-1):
        u, v = seq[i], seq[i+1]
        rp = vals.get(('r', i)); fp = vals.get(('f', i))
        if rp is None or fp is None: failed = 'meas'
        dmin = vals.get(('dmin', i), 0.0); omax = vals.get(('omax', i), 1.0)
        rows.append([dk, i, u, v, (rp*1e12 if rp is not None else None), (fp*1e12 if fp is not None else None),
                     round(1.0 - dmin, 5), round(max(0.0, omax - 0.1), 5)])
    return dict(name=name, tag=dk, failed=failed, rows=rows, sec=round(time.time()-t0, 2), orig_fets=nf0, red_fets=nf1)
