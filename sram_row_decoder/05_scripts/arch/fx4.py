#!/usr/bin/env python3
"""fx4.py -- general 4+4 decoder builder on top of fx.py:
  2->4 NAND2 (codes 00 / 01,10 / 11, split input as A5)  ->  4->16 NOR2 (P/Q active high)
  -> nl line inverters in the predecoder (ln0, ln1, ...; may be folded over several predecoder rows)
  -> row gate: NAND2 if the line polarity is active-high (nl even) else NOR2 (lines active-low)
  -> nrb row inverters (rb0..). WL must be active high: NAND2 row -> nrb odd ; NOR2 row -> nrb even (0 allowed: the row
     NOR2 drives the WL directly). Row width <= 30 um with FING parallel fingers for row INVs / parallel row devices
     (env FING, default 1 = current lay_lib)."""
import sys, os, math
from pathlib import Path
for _p in ('../../05_scripts/arch', '../../05_scripts/layout', '../../05_scripts/verify'):
    if _p not in sys.path: sys.path.insert(0, _p)
import fx
fx.WORK = Path('/tmp/dec_work'); fx.DECKS = fx.WORK / "decks"; fx.DECKS.mkdir(parents=True, exist_ok=True)
Cell, Design, _inv, _g2, _pin_inv, nm = fx.Cell, fx.Design, fx._inv, fx._g2, fx._pin_inv, fx.nm
PRE_MAX = 30.0 - 14.240 - 0.380
FING = float(os.environ.get("FING", "1"))

def build(cfg, name="D"):
    d = Design(name); tot = nm(cfg.get("pin.tot", 5.0)); nrb = int(round(cfg.get("nrb", 3))); nl = int(round(cfg.get("nl", 0)))
    assert (nl % 2 == 0 and nrb % 2 == 1) or (nl % 2 == 1 and nrb % 2 == 0), "WL polarity"
    c_in1 = _inv(cfg, "in1")
    tt = int(round(tot * cfg["pin.s"])); c_t = _pin_inv(tt, cfg["in0t.pf"]); c_n = _pin_inv(tot - tt, cfg["in0n.pf"])
    d.in_cells = [c_n, c_t, c_in1]
    for k in range(8): d.add(c_n, [f"A{k}"], f"nA{k}"); d.add(c_t, [f"A{k}"], f"mA{k}"); d.add(c_in1, [f"mA{k}"], f"tA{k}")
    c2 = {0: _g2(cfg, "NAND2", "d2_0", "dec2"), 1: _g2(cfg, "NAND2", "d2_m", "dec2"), 3: _g2(cfg, "NAND2", "d2_3", "dec2")}
    dn = {}
    for hi, lo in ((7, 6), (5, 4), (3, 2), (1, 0)):
        dn[(hi, 0)] = d.add(c2[0], [f"nA{hi}", f"nA{lo}"], f"D{hi}{lo}n0")
        dn[(hi, 1)] = d.add(c2[1], [f"tA{lo}", f"nA{hi}"], f"D{hi}{lo}n1")
        dn[(hi, 2)] = d.add(c2[1], [f"tA{hi}", f"nA{lo}"], f"D{hi}{lo}n2")
        dn[(hi, 3)] = d.add(c2[3], [f"tA{hi}", f"tA{lo}"], f"D{hi}{lo}n3")
    c4 = _g2(cfg, "NOR2", "dec4"); lns = [_inv(cfg, f"ln{i}") for i in range(nl)]; lines = {}
    for g, (h, l) in (("P", (7, 5)), ("Q", (3, 1))):
        for i in range(16):
            x = d.add(c4, [dn[(h, i >> 2)], dn[(l, i & 3)]], f"{g}{i}" if nl == 0 else f"{g}{i}_l0")
            for j, c in enumerate(lns):
                x = d.add(c, [x], f"{g}{i}" if j == nl - 1 else f"{g}{i}_l{j+1}")
            lines[(g, i)] = x
    cr = _g2(cfg, "NAND2" if nl % 2 == 0 else "NOR2", "row0"); rb = [_inv(cfg, f"rb{i}") for i in range(nrb)]
    for r in range(256):
        x = d.add(cr, [lines[("P", r >> 4)], lines[("Q", r & 15)]], f"WL{r}" if nrb == 0 else f"R{r}n")
        for i in range(nrb):
            out = f"WL{r}" if i == nrb - 1 else f"WL{r}_s{i}"
            d.add(rb[i], [x], out); x = out
    d.row_cells = [cr] + rb; d.pre_cells = d.in_cells + list(c2.values()) + [c4] + lns
    return d

def lay_w_f(c, f):
    if c.kind == "INV": return (c.wn + c.wp) / 1000 / f + 0.355 + (0.2 if f > 1 else 0)
    two = (c.t1 > 0) and (c.t2 > 0)
    return (c.pa + c.pbw) / 1000 / f + (max(c.t1, c.b1) + max(c.t2, c.b2)) / 1000 + (1.310 if two else 0.710)

def folds(c):
    for k in range(1, 13):
        w = lay_w_f(c, k)
        if w <= PRE_MAX: return k, round(w + 14.240 + 0.380, 3)
    return 99, 99.0

def audit(d):
    errs = []; mw = min(min(c.widths()) for c in d.cells.values())
    fl = {c.name: folds(c) for c in d.pre_cells}
    mwf = min(min(c.widths()) / fl[c.name][0] for c in d.pre_cells)
    if mw < 100 or mwf < 100: errs.append(f"W<100nm ({mw}, folded {mwf:.0f})")
    pins = sorted({sum(d.pin_load[f"A{k}"]) for k in range(8)})
    if pins[0] < 3000 or pins[-1] > 5000: errs.append(f"pin width sum {pins}")
    row_w = round(9.760 + sum(lay_w_f(c, FING) for c in d.row_cells) + 0.220 * (len(d.row_cells) - 1) + 0.308, 3)
    pre_w = max(v[1] for v in fl.values())
    if row_w > 30.0: errs.append(f"row width {row_w}")
    if pre_w > 30.0: errs.append(f"pre width {pre_w}")
    return dict(ok=not errs, errs=errs, min_w=mw, pin=pins, row_w=row_w, pre_w=pre_w, folds=max(v[0] for v in fl.values()),
                nmos=sum(len(c.widths()) for c in d.cells.values()))

fx.build = build; fx.audit = audit
from fx import *          # noqa
