#!/usr/bin/env python3
"""opt_glitch.py -- Glitch-constrained minimax SLP optimizer using red_dip.fast_job_dip."""
import os, sys, json, math, time, argparse, importlib
os.environ['DECODER_DELAY_KLU'] = '1'
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import numpy as np

for _p in ('../../05_scripts/arch', '../../05_scripts/layout', '../../05_scripts/verify'):
    if _p not in sys.path: sys.path.insert(0, _p)

import fx, red_glitch, red_dip
fx.WORK = Path('/tmp/dec_work')
fx.DECKS = fx.WORK / 'decks'
fx.DECKS.mkdir(parents=True, exist_ok=True)
fx.TOURS.update({
    'xa': [60, 131, 87, 168, 91, 164, 103, 152, 107],
    'xb': [107, 148, 39, 220, 119, 136, 123, 132, 95],
    'xc': [95, 160, 111, 144, 23, 232, 27, 228, 60],
})

MOD = importlib.import_module(os.environ.get('XMOD', 'n76_arch'))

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

def evaluate_gl(cands, decks, ex, T=0.45e-9, step_ps=1, warm=0.1e-9, glim=0.24, gpen=150.0, anchor=60.0):
    res, jobs = {}, []
    for tag, cfg in cands:
        try:
            d = MOD.build(cfg, tag); au = MOD.audit(d)
        except Exception as e:
            res[tag] = dict(tag=tag, ok=False, errs=[f'build:{e}'], cfg=cfg); continue
        if not au['ok']:
            res[tag] = dict(tag=tag, ok=False, errs=au['errs'], audit=au, cfg=cfg); continue
        res[tag] = dict(tag=tag, ok=True, audit=au, cfg=cfg, rows=[])
        net = MOD.split_mf(d.netlist(), cfg.get('mf_nm', 0)) if hasattr(MOD, 'split_mf') else d.netlist()
        jobs += [(tag, net, dk, fx.TOURS[dk], T, step_ps, warm) for dk in decks]
    t0 = time.time()
    for r in ex.map(red_dip.fast_job_dip, jobs):
        o = res[r['name']]
        if r['failed']: o['ok'] = False; o.setdefault('errs', []).append(f"{r['tag']}:{r['failed']}")
        o['rows'] += r['rows']
    for tag, o in res.items():
        if o.get('ok'):
            wr = max(o['rows'], key=lambda x: x[4]); wf = max(o['rows'], key=lambda x: x[5])
            wg = max(o['rows'], key=lambda x: max(x[6], x[7]))
            mg = max(wg[6], wg[7])
            worst = max(wr[4], wf[5])
            aug = max(worst, anchor + (mg - glim) * gpen)
            o.update(rise=round(wr[4], 4), fall=round(wf[5], 4), worst=round(worst, 4),
                     glitch=round(mg, 4), aug=round(aug, 4),
                     r_case=wr[:4], f_case=wf[:4], g_case=wg[:4])
        o['batch_s'] = round(time.time() - t0, 1)
    return [res[t] for t, _ in cands]

def yvec(res, glim=0.24, gpen=150.0, anchor=60.0):
    rows = sorted(res['rows'], key=lambda x: (x[0], x[1]))
    out = []
    for x in rows:
        mg = max(x[6], x[7])
        out.extend([x[4], x[5], anchor + (mg - glim) * gpen])
    return np.array(out)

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
    ap.add_argument('--workers', type=int, default=24)
    ap.add_argument('--rounds', type=int, default=10)
    ap.add_argument('--delta', type=float, default=0.10)
    ap.add_argument('--decks', default='mb05,mb09,mb07,xb,sb_m2,e00')
    ap.add_argument('--broad_decks', default='mb00,mb01,mb04,mb06,mb10,mb11,xa,xc,sb_lo,sb_hi,sb_mid,e05')
    ap.add_argument('--broad_every', type=int, default=2)
    ap.add_argument('--keys', default='')
    ap.add_argument('--T', type=float, default=0.45)
    ap.add_argument('--jstep', type=float, default=2.0)
    ap.add_argument('--glim', type=float, default=0.24)
    ap.add_argument('--gpen', type=float, default=150.0)
    ap.add_argument('--anchor', type=float, default=60.0)
    a = ap.parse_args()
    cfg = json.load(open(a.start)); cfg = cfg.get('cfg', cfg)
    if a.keys:
        free = [k for k in a.keys.split(',') if k in cfg]
    else:
        skip = {'pin.tot', 'grp', 'ygrp', 'zgrp', 'split_p', 'split_q', 'sepq', 'sepl', 'd2_dir', 'mf_nm', 'dp', 'dp_qr', 'dp_pr', 'no_e2share', 'rail_inv', 'atd', 'src_rail', 'src_p', 'src_q', 'lg', 'fl_q', 'fl_p', 'fl.nd', 'qfl.nd', 'fl_aoi', 'fl_row'}
        free = [k for k in sorted(cfg) if k not in skip and isinstance(cfg[k], (int, float)) and cfg[k] > 0]
    decks = a.decks.split(','); delta = a.delta; T = a.T * 1e-9
    broad_pool = [d for d in a.broad_decks.split(',') if d]
    P = lambda *s: print(*s, flush=True)
    P('free:', len(free), free); P('decks:', decks, f'glim={a.glim}V gpen={a.gpen} anchor={a.anchor}')
    def valid(c):
        try: return MOD.audit(MOD.build(c, 'v'))['ok']
        except Exception: return False
    ev = lambda cands, dks, st: evaluate_gl(cands, dks, ex, T, st, 0.1e-9, a.glim, a.gpen, a.anchor)
    yv = lambda r: yvec(r, a.glim, a.gpen, a.anchor)
    show = lambda r: f"aug={r['aug']:.3f} worst={r['worst']:.3f} (R={r['rise']:.3f} {r['r_case'][0]}:{r['r_case'][2]}->{r['r_case'][3]} | F={r['fall']:.3f} {r['f_case'][0]}:{r['f_case'][2]}->{r['f_case'][3]}) glitch={r['glitch']:.4f}V ({r['g_case'][0]}:{r['g_case'][2]}->{r['g_case'][3]}) rowW={r['audit']['row_w']} min_w={r['audit']['min_w']}"
    with ProcessPoolExecutor(a.workers) as ex:
        base = ev([(f'{a.name}_b0', cfg)], decks, 1)[0]
        P('start', show(base))
        assert base['ok'], base.get('errs')
        json.dump(dict(cfg=cfg, worst=base['worst'], rise=base['rise'], fall=base['fall'], glitch=base['glitch'], aug=base['aug'], decks=decks, round=0), open(fx.WORK / f'{a.name}_best.json', 'w'), indent=1)
        for rnd in range(1, a.rounds + 1):
            if a.broad_every > 0 and (rnd == 1 or rnd % a.broad_every == 0):
                rem = [d for d in broad_pool if d not in decks]
                if rem:
                    br = ev([(f'{a.name}_br{rnd}', cfg)], rem, 1)[0]
                    if br.get('ok'):
                        byd = {}
                        for rw in br['rows']:
                            sc = max(rw[4], rw[5], a.anchor + (max(rw[6], rw[7]) - a.glim) * a.gpen)
                            byd[rw[0]] = max(byd.get(rw[0], 0.0), sc)
                        add_d = [d for d in rem if byd.get(d, 0.0) > base['aug'] - 1.0][:2]
                        P(f"[broad] { {d: round(byd[d],2) for d in rem} } active_aug={base['aug']} adding={add_d}")
                        if add_d:
                            decks += add_d
                            base = ev([(f'{a.name}_reb{rnd}', cfg)], decks, 1)[0]
                            P('re-base', show(base))
            t0 = time.time()
            y0 = yv(base); cands, sgn = [], []; vpos, vneg = [], []
            for k in free:
                cp = move(cfg, k, +1, delta); cn = move(cfg, k, -1, delta)
                okp = (cp[k] != cfg[k]) and valid(cp); okn = (cn[k] != cfg[k]) and valid(cn)
                vpos.append(okp); vneg.append(okn)
                if okp: cands.append((f'{a.name}_r{rnd}_{len(cands)}', cp)); sgn.append(+1)
                else:   cands.append((f'{a.name}_r{rnd}_{len(cands)}', cn)); sgn.append(-1)
            resb = ev([(f'{a.name}_r{rnd}_jb', cfg)] + cands, decks, a.jstep)
            jb, res = resb[0], resb[1:]
            if not jb['ok']: P('jb failed!', jb.get('errs')); break
            yj = yv(jb)
            J = np.zeros((len(y0), len(free))); lo = np.zeros(len(free)); hi = np.zeros(len(free)); use = []
            for j, (k, r, s) in enumerate(zip(free, res, sgn)):
                if not r.get('ok') or r['cfg'][k] == cfg[k]: continue
                J[:, j] = (yv(r) - yj) * s; use.append(j)
                kd = bounds(k)
                if kd[0] == 'a': st = kd[1] * (delta / 0.08); lo[j], hi[j] = (kd[2] - cfg[k]) / st, (kd[3] - cfg[k]) / st
                else: st = math.log(1 + delta); lo[j], hi[j] = math.log(kd[1] / cfg[k]) / st, math.log(kd[2] / cfg[k]) / st
                if not vpos[j]: hi[j] = 0.0
                if not vneg[j]: lo[j] = 0.0
            trials = []
            single = sorted((round(float((y0 + J[:, j] * sgn[j]).max()), 3), free[j], j) for j in use)[:3]
            for pv, k, j in single[:2]:
                trials.append((f'{a.name}_s{rnd}_{j}', cands[j][1], pv))
            for rho in (0.25, 0.5, 1.0, 2.0, 3.5):
                al, pred = solve_lp(y0, J, rho, lo, hi)
                for sc in (1.0, 0.75, 0.5, 0.25):
                    c = dict(cfg)
                    for j in use:
                        if abs(al[j]) > 1e-3: c = move(c, free[j], al[j] * sc, delta)
                    if valid(c):
                        p_sc = float((y0 + J @ (al * sc)).max())
                        trials.append((f"{a.name}_t{rnd}_{str(rho).replace('.', 'p')}", c, p_sc))
                        break
            tr = ev([(t, c) for t, c, _ in trials], decks, 1)
            for (t, c, pred), r in zip(trials, tr):
                P(f"   trial {t}: pred={pred:.3f} aug={r.get('aug')} worst={r.get('worst')} (R={r.get('rise')} F={r.get('fall')}) gl={r.get('glitch')}")
            pool = [r for r in tr if r.get('ok')]
            best = min(pool, key=lambda r: r['aug']) if pool else None
            if best and best['aug'] < base['aug'] - 0.01:
                cfg, base = best['cfg'], best
                json.dump(dict(cfg=cfg, worst=base['worst'], rise=base['rise'], fall=base['fall'], glitch=base['glitch'], aug=base['aug'], decks=decks, round=rnd), open(fx.WORK / f'{a.name}_best.json', 'w'), indent=1)
                P(f"round {rnd} ACCEPT {show(base)} [{time.time()-t0:.0f}s] top={single[:3]}")
            else:
                delta *= 0.6
                P(f"round {rnd} no gain -> delta={delta:.4f} [{time.time()-t0:.0f}s]")
                if delta < 0.012: break
