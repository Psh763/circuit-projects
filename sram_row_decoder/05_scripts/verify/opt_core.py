#!/usr/bin/env python3
"""opt_core.py -- Fast exact-symmetry-reduced minimax SLP optimizer for row_cells / xb / xf topologies."""
import os, sys, json, math, time, argparse, importlib
os.environ['DECODER_DELAY_KLU'] = '1'
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import numpy as np

for _p in ('../../05_scripts/arch', '../../05_scripts/layout', '../../05_scripts/verify'):
    if _p not in sys.path: sys.path.insert(0, _p)

import fx, reduced
fx.WORK = Path('/tmp/dec_work')
fx.DECKS = fx.WORK / 'decks'
fx.DECKS.mkdir(parents=True, exist_ok=True)
fx.TOURS.update({
    'xa': [60, 131, 87, 168, 91, 164, 103, 152, 107],
    'xb': [107, 148, 39, 220, 119, 136, 123, 132, 95],
    'xc': [95, 160, 111, 144, 23, 232, 27, 228, 60],
})

MOD = importlib.import_module(os.environ.get('XMOD', 'row_cells'))

ADD = {'.pf': (0.02, 0.15, 0.85), 'pin.s': (0.02, 0.20, 0.85), 'dp.s': (0.02, 0.10, 0.55)}
def bounds(k):
    for suf, v in ADD.items():
        if k.endswith(suf): return ('a',) + v
    if '.i1' in k or k.startswith('ai1.'): return ('m', 0.10, 1.5)
    if '.i2' in k or k.startswith('ai2.'): return ('m', 0.10, 4.0)
    if k in ('f4.ws', 'qf4.ws'): return ('m', 4.0, 96.0)
    if k in ('f4.wq', 'qf4.wq'): return ('m', 2.0, 25.0)
    return ('m', 0.10, 25.0)

def move(cfg, k, alpha, delta):
    c = dict(cfg); kd = bounds(k)
    if kd[0] == 'a': c[k] = min(kd[3], max(kd[2], cfg[k] + alpha * kd[1] * (delta / 0.08)))
    else: c[k] = min(kd[2], max(kd[1], cfg[k] * math.exp(alpha * math.log(1 + delta))))
    c[k] = round(c[k], 4); return c

def evaluate_red(cands, decks, ex, T=0.4e-9, step_ps=1, warm=0.1e-9):
    res, jobs = {}, []
    for tag, cfg in cands:
        try:
            d = MOD.build(cfg, tag)
            au = MOD.audit(d)
        except Exception as e:
            res[tag] = dict(tag=tag, ok=False, errs=[f'build:{e}'], cfg=cfg); continue
        if not au['ok']:
            res[tag] = dict(tag=tag, ok=False, errs=au['errs'], audit=au, cfg=cfg); continue
        res[tag] = dict(tag=tag, ok=True, audit=au, cfg=cfg, rows=[])
        net = MOD.split_mf(d.netlist(), cfg.get('mf_nm', 0)) if hasattr(MOD, 'split_mf') else d.netlist()
        jobs += [(tag, net, dk, fx.TOURS[dk], T, step_ps, warm) for dk in decks]
    t0 = time.time()
    for r in ex.map(reduced.fast_job, jobs):
        o = res[r['name']]
        if r['failed']: o['ok'] = False; o.setdefault('errs', []).append(f"{r['tag']}:{r['failed']}")
        o['rows'] += r['rows']
    for tag, o in res.items():
        if o.get('ok'):
            wr = max(o['rows'], key=lambda x: x[4]); wf = max(o['rows'], key=lambda x: x[5])
            o.update(rise=round(wr[4], 4), fall=round(wf[5], 4), worst=round(max(wr[4], wf[5]), 4), r_case=wr[:4], f_case=wf[:4])
        o['batch_s'] = round(time.time() - t0, 1)
    return [res[t] for t, _ in cands]

def yvec(res):
    rows = sorted(res['rows'], key=lambda x: (x[0], x[1]))
    return np.array([v for x in rows for v in (x[4], x[5])])

def solve_lp(y, J, rho, lo, hi, iters=3000):
    n = J.shape[1]; a = np.zeros(n)
    L, U = np.maximum(lo, -rho), np.minimum(hi, rho)
    best, ba = 1e9, a.copy()
    for it in range(iters):
        beta = 2.0 + 60.0 * it / iters
        z = y + J @ a
        w = np.exp(beta * (z - z.max())); w /= w.sum()
        g = J.T @ w
        a = np.clip(a - (0.25 / (1 + it / 300)) * g / (np.linalg.norm(g) + 1e-12) * rho, L, U)
        v = (y + J @ a).max()
        if v < best: best, ba = v, a.copy()
    return ba, best

if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('name'); ap.add_argument('start')
    ap.add_argument('--workers', type=int, default=16)
    ap.add_argument('--rounds', type=int, default=15)
    ap.add_argument('--delta', type=float, default=0.10)
    ap.add_argument('--decks', default='sb_lo,sb_hi,sb_mid,sb_m2,mb00,mb04,mb07,xa,xb')
    ap.add_argument('--keys', default='')
    ap.add_argument('--T', type=float, default=0.4)
    ap.add_argument('--jstep', type=float, default=2.0)
    ap.add_argument('--broad_decks', default='mb00,mb04,sb_lo,sb_m2,xc')
    ap.add_argument('--broad_every', type=int, default=3)
    a = ap.parse_args()
    cfg = json.load(open(a.start)); cfg = cfg.get('cfg', cfg)
    if a.keys:
        free = [k for k in a.keys.split(',') if k in cfg]
    else:
        skip = {'src_rail', 'src_p', 'src_q', 'rail_inv', 'pin.tot', 'grp', 'ygrp', 'zgrp', 'split_p', 'split_q', 'sepq', 'sepl', 'd2_dir', 'mf_nm', 'dp', 'dp_qr', 'dp_pr', 'no_e2share'}
        free = [k for k in sorted(cfg) if k not in skip and isinstance(cfg[k], (int, float)) and cfg[k] > 0]
    decks = a.decks.split(','); delta = a.delta; T = a.T * 1e-9
    broad_pool = [d for d in a.broad_decks.split(',') if d]
    P = lambda *s: print(*s, flush=True)
    P('free:', len(free), free); P('decks:', decks)
    def valid(c):
        try: return MOD.audit(MOD.build(c, 'v'))['ok']
        except Exception: return False
    with ProcessPoolExecutor(a.workers) as ex:
        base = evaluate_red([(f'{a.name}_b0', cfg)], decks, ex, T)[0]
        P('start', fx.show(base))
        assert base['ok'], base.get('errs')
        json.dump(dict(cfg=cfg, worst=base['worst'], rise=base['rise'], fall=base['fall'], decks=decks, round=0), open(fx.WORK / f'{a.name}_best.json', 'w'), indent=1)
        for rnd in range(1, a.rounds + 1):
            if a.broad_every > 0 and (rnd == 1 or rnd % a.broad_every == 0):
                rem = [d for d in broad_pool if d not in decks]
                if rem:
                    br = evaluate_red([(f'{a.name}_br{rnd}', cfg)], rem, ex, T, 1)[0]
                    if br.get('ok'):
                        byd = {}
                        for rw in br['rows']: byd[rw[0]] = max(byd.get(rw[0], 0.0), rw[4], rw[5])
                        add_d = [d for d in rem if byd.get(d, 0.0) > base['worst'] - 0.8]
                        P(f"[broad] { {d: round(byd[d],2) for d in rem} } active={base['worst']} adding={add_d}")
                        if add_d:
                            decks += add_d
                            base = evaluate_red([(f'{a.name}_reb{rnd}', cfg)], decks, ex, T, 1)[0]
                            P('re-base', fx.show(base))
            t0 = time.time()
            y0 = yvec(base); cands, sgn = [], []; vpos, vneg = [], []
            for k in free:
                cp = move(cfg, k, +1, delta); cn = move(cfg, k, -1, delta)
                okp = (cp[k] != cfg[k]) and valid(cp); okn = (cn[k] != cfg[k]) and valid(cn)
                vpos.append(okp); vneg.append(okn)
                if okp: cands.append((f'{a.name}_r{rnd}_{len(cands)}', cp)); sgn.append(+1)
                else:   cands.append((f'{a.name}_r{rnd}_{len(cands)}', cn)); sgn.append(-1)
            resb = evaluate_red([(f'{a.name}_r{rnd}_jb', cfg)] + cands, decks, ex, T, a.jstep)
            jb, res = resb[0], resb[1:]
            if not jb['ok']: P('jb failed!', jb.get('errs')); break
            yj = yvec(jb)
            J = np.zeros((len(y0), len(free))); lo = np.zeros(len(free)); hi = np.zeros(len(free)); use = []
            for j, (k, r, s) in enumerate(zip(free, res, sgn)):
                if not r.get('ok') or r['cfg'][k] == cfg[k]: continue
                J[:, j] = (yvec(r) - yj) * s; use.append(j)
                kd = bounds(k)
                if kd[0] == 'a': st = kd[1] * (delta / 0.08); lo[j], hi[j] = (kd[2] - cfg[k]) / st, (kd[3] - cfg[k]) / st
                else: st = math.log(1 + delta); lo[j], hi[j] = math.log(kd[1] / cfg[k]) / st, math.log(kd[2] / cfg[k]) / st
                if not vpos[j]: hi[j] = 0.0
                if not vneg[j]: lo[j] = 0.0
            trials = []
            single = sorted((round(float((y0 + J[:, j] * sgn[j]).max()), 3), free[j], j) for j in use)[:3]
            for pv, k, j in single[:2]:
                trials.append((f'{a.name}_s{rnd}_{j}', cands[j][1], pv))
            for rho in (0.5, 1.0, 2.0, 3.5):
                al, pred = solve_lp(y0, J, rho, lo, hi)
                for sc in (1.0, 0.75, 0.5, 0.25, 0.12):
                    c = dict(cfg)
                    for j in use:
                        if abs(al[j]) > 1e-3: c = move(c, free[j], al[j] * sc, delta)
                    if valid(c):
                        p_sc = float((y0 + J @ (al * sc)).max())
                        trials.append((f"{a.name}_t{rnd}_{str(rho).replace('.', 'p')}", c, p_sc))
                        break
            tr = evaluate_red([(t, c) for t, c, _ in trials], decks, ex, T, 1)
            for (t, c, pred), r in zip(trials, tr):
                P(f"   trial {t}: pred={pred:.3f} real={r.get('worst')} (rise={r.get('rise')} fall={r.get('fall')})")
            pool = [r for r in tr if r.get('ok')]
            best = min(pool, key=lambda r: r['worst']) if pool else None
            if best and best['worst'] < base['worst'] - 0.01:
                cfg, base = best['cfg'], best
                json.dump(dict(cfg=cfg, worst=base['worst'], rise=base['rise'], fall=base['fall'], decks=decks, round=rnd), open(fx.WORK / f'{a.name}_best.json', 'w'), indent=1)
                P(f"round {rnd} ACCEPT {fx.show(base)} [{time.time()-t0:.0f}s] top={single[:3]}")
            else:
                delta *= 0.6
                P(f"round {rnd} no gain -> delta={delta:.4f} [{time.time()-t0:.0f}s]")
                if delta < 0.012: break
