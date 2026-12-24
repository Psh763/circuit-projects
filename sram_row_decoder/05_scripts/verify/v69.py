#!/usr/bin/env python3
"""v69.py CFGFILE[:variant] LABEL WORKERS [decks] : official-condition check with WL integrity.
All official chunks (fx.OFF, 2,125 transitions), 1 ns per address (first address held 1 ns), 1 ps step, reduced model,
red_dip3 (footer-latch nodeset, OMP 1 thread). Reports worst rise/fall, new-WL minimum after its 50% crossing
([t+90 ps, t+T-20 ps]) and old-WL maximum ([t+150 ps, t+T-20 ps]); writes v68_LABEL.json (all rows)."""
import os, sys, json, time
os.environ.setdefault('XMOD', 'n68'); os.environ.setdefault('TRACKS', '0'); os.environ.setdefault('XMARGIN', '0.9')
os.environ['OMP_NUM_THREADS'] = '1'
for _p in ('../../05_scripts/arch', '../../05_scripts/layout', '../../05_scripts/verify'):
    if _p not in sys.path: sys.path.insert(0, _p)
import opt_dip as O, red_dip3
if os.environ.get('RD5'):
    import red_dip5 as red_dip3
elif os.environ.get('RD4'):
    import red_dip4 as red_dip3
from concurrent.futures import ProcessPoolExecutor, as_completed
src, _, var = sys.argv[1].partition(':'); label = sys.argv[2]; W = int(sys.argv[3])
cfg = json.load(open(src)); cfg = cfg[var] if var else cfg; cfg = cfg.get('cfg', cfg)
names = sys.argv[4].split(',') if len(sys.argv) > 4 else sorted(O.fx.OFF, key=lambda t: (not t.startswith('mb'), t))
d = O.MOD.build(cfg, label); au = O.MOD.audit(d); net = O.MOD.split_mf(d.netlist(), cfg.get('mf_nm', 0)) if hasattr(O.MOD, 'split_mf') else d.netlist()
print('audit', au, flush=True)
jobs = [(label, net, n, O.fx.TOURS[n], 1e-9, 1, 1e-9) for n in names]
rows, failed = [], []; t0 = time.time()
with ProcessPoolExecutor(W) as ex:
    futs = [ex.submit(red_dip3.fast_job_dip, j) for j in jobs]
    for k, f in enumerate(as_completed(futs)):
        r = f.result(); rows += r['rows']
        if r['failed']: failed.append(r['tag'])
        if k % 10 == 0: print(f"  {k+1}/{len(jobs)} done {time.time()-t0:.0f}s failed {failed}", flush=True)
good = [x for x in rows if x[4] is not None and x[5] is not None]
wr = max(good, key=lambda x: x[4]); wf = max(good, key=lambda x: x[5])
dmin = min(good, key=lambda x: 1 - x[6]); omax = max(good, key=lambda x: x[7])
res = dict(label=label, n_rows=len(rows), n_good=len(good), failed_decks=failed, worst=max(wr[4], wf[5]),
           worst_rise=wr, worst_fall=wf, newWL_min=round(1 - dmin[6], 3), newWL_min_at=dmin[:4],
           oldWL_max=round(omax[7] + 0.1, 3), oldWL_max_at=omax[:4],
           n_newWL_below_0p6=sum(1 for x in good if 1 - x[6] < 0.6), n_oldWL_above_0p5=sum(1 for x in good if x[7] + 0.1 > 0.5),
           top=sorted(good, key=lambda x: -max(x[4], x[5]))[:10], audit=au, sec=round(time.time() - t0))
print(json.dumps(res), flush=True)
json.dump(dict(res, rows=rows, cfg=cfg), open(f'../../04_simulation/v69_{label}.json', 'w'))
