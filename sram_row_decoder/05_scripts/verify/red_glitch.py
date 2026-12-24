#!/usr/bin/env python3
"""red_glitch.py -- Fast exact-symmetry-reduced SPICE evaluator measuring BOTH timing AND WL(P_old,Q_new)/WL(P_new,Q_old) glitches."""
import os, sys, re, time, tempfile, subprocess
for _p in ('../../05_scripts/arch', '../../05_scripts/layout', '../../05_scripts/verify'):
    if _p not in sys.path: sys.path.insert(0, _p)
import reduced, splib, fx

def fast_job_glitch(args):
    name, net, dk, seq, T, step_ps, warm = args
    lines, nmap, nf0, nf1 = reduced.reduce(net, seq)
    edge = 10e-12
    srcs = []
    for k in range(8):
        pts = [(0.0, (seq[0]>>k)&1)]
        for i in range(1, len(seq)):
            x, y = (seq[i-1]>>k)&1, (seq[i]>>k)&1
            if x != y:
                t = warm + (i-1)*T; pts += [(t, x), (t+edge, y)]
        srcs.append(f"VA{k} A{k} 0 PWL(" + " ".join(f"{t*1e9:.4f}n {v}" for t,v in pts) + ")")
    meas = []
    for i in range(len(seq)-1):
        u, v = seq[i], seq[i+1]; t = warm + i*T; tm = t + edge/2
        wu, wv = nmap[f'WL{u}'], nmap[f'WL{v}']
        meas.append(f".meas tran r_{i} TRIG AT={tm*1e9:.4f}n TARG v({wv}) VAL=0.5 RISE=1 TD={t*1e9:.4f}n")
        meas.append(f".meas tran f_{i} TRIG AT={tm*1e9:.4f}n TARG v({wu}) VAL=0.5 FALL=1 TD={t*1e9:.4f}n")
        pu_qv = (u & 0xF0) | (v & 0x0F)
        pv_qu = (v & 0xF0) | (u & 0x0F)
        if pu_qv not in (u, v):
            meas.append(f".meas tran guv_{i} MAX v({nmap[f'WL{pu_qv}']}) FROM={t*1e9:.4f}n TO={(t+T-0.02e-9)*1e9:.4f}n")
        if pv_qu not in (u, v):
            meas.append(f".meas tran gvu_{i} MAX v({nmap[f'WL{pv_qu}']}) FROM={t*1e9:.4f}n TO={(t+T-0.02e-9)*1e9:.4f}n")
    tstop = warm + (len(seq)-1)*T + 0.08e-9
    deck = "* rg\n" + splib.MODELS + ".temp 25\n.options method=gear klu\n" \
         + "Vdd VDD 0 1.0\n" + "\n".join(lines) + "\n" + "\n".join(srcs) + "\n" + "\n".join(meas) \
         + f"\n.tran {step_ps}p {tstop*1e9:.4f}n\n.end\n"
    t0 = time.time()
    fd, sp = tempfile.mkstemp(prefix=f"rg_{name}_{dk}_", suffix=".sp", dir="/tmp")
    try:
        with os.fdopen(fd, 'w') as fp: fp.write(deck)
        o = subprocess.run(['ngspice', '-b', sp], capture_output=True, text=True).stdout
    finally:
        try: os.unlink(sp)
        except OSError: pass
    vals = {}
    for m in re.finditer(r"^\s*([rf]|guv|gvu)_(\d+)\s*=\s*([-+0-9.eE]+)", o, re.M):
        vals[(m.group(1), int(m.group(2)))] = float(m.group(3))
    rows = []; failed = None
    for i in range(len(seq)-1):
        u, v = seq[i], seq[i+1]
        rp = vals.get(('r', i)); fp = vals.get(('f', i))
        if rp is None or fp is None:
            failed = 'meas'
        g1 = vals.get(('guv', i), 0.0); g2 = vals.get(('gvu', i), 0.0)
        rows.append([dk, i, u, v, (rp*1e12 if rp is not None else None), (fp*1e12 if fp is not None else None), round(g1, 5), round(g2, 5)])
    return dict(name=name, tag=dk, failed=failed, rows=rows, sec=round(time.time()-t0, 2), orig_fets=nf0, red_fets=nf1)
