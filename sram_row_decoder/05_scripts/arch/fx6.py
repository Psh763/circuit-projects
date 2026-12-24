#!/usr/bin/env python3
"""fx6.py -- fx4 topology Z0 (2->4 NAND2 -> 4->16 NOR2 -> line INV -> row NOR2 drives WL) with Lyon-Schediwy sharing:
  ROW level  : row NOR2(Pb_i, Qb_j); the Pb-gated pull-up PMOS is shared by the 16 rows of group i: every row cell holds a
               finger of width rs.w (VDD -> X_i, gate Pb_i); per row: PMOS rq.w (X_i -> WL, gate Qb_j), NMOS row0.wn on each input.
               (only one WL is high at a time, so the shared pull-up never serves two rows; the cell stays a static CMOS NOR2)
  L4 level (optional, cfg["share4"]=1): 4->16 NOR2 P_i = NOR(Dhi, Dlo): the Dhi-gated PMOS is shared by the 4 lines with the
               same Dhi (width s4.w), per line PMOS d4q.w (Z -> P_i, gate Dlo), NMOS dec4.wn each."""
import sys, os
from pathlib import Path
for _p in ('../../05_scripts/arch', '../../05_scripts/layout', '../../05_scripts/verify'):
    if _p not in sys.path: sys.path.insert(0, _p)
import fx4, fx
Design, _inv, _g2, _pin_inv, nm = fx.Design, fx._inv, fx._g2, fx._pin_inv, fx.nm
L = "50n"
class ShareNor:
    """NOR2 with an external shared node X: ports A (shared/top input), B (per-cell input), X, Y. Contains the per-cell finger of the
    shared PMOS (VDD->X, gate A, width ws), the per-cell PMOS (X->Y, gate B, width wq) and NMOS wn on A and B."""
    def __init__(s, wn, ws, wq, tag):
        s.kind = "NOR2LS"; s.wn, s.ws, s.wq = nm(wn), nm(ws), nm(wq); s.t1 = s.t2 = 0
        s.name = f"{tag}_{s.wn}_{s.ws}_{s.wq}"
    def nin(s): return 3
    def widths(s): return [s.wn, s.wn] + ([s.ws] if s.ws > 0 else []) + [s.wq]
    def pin_w(s): return [s.wn + s.ws, s.wn + s.wq, 0]
    def lay_w(s): return (2 * s.wn + s.ws + s.wq) / 1000 + 1.31
    def subckt(s):
        o = [f".subckt {s.name} A B X Y VDD VSS", f"MNA Y A VSS VSS NMOS_VTG w={s.wn}n l={L}", f"MNB Y B VSS VSS NMOS_VTG w={s.wn}n l={L}"]
        if s.ws > 0: o.append(f"MPS X A VDD VDD PMOS_VTG w={s.ws}n l={L}")
        o.append(f"MPQ Y B X VDD PMOS_VTG w={s.wq}n l={L}")
        return "\n".join(o + [".ends"])
class ShareNand:
    """NAND2 with an external shared node Y: ports A (shared, rail side), B (per-cell, output side), Y (node), out.
    per cell: finger of the shared NMOS (Y->VSS, gate A, width ws), NMOS wq (out->Y, gate B), PMOS wp on A and on B."""
    def __init__(s, wp, ws, wq, tag):
        s.kind = "NAND2LS"; s.wp, s.ws, s.wq = nm(wp), nm(ws), nm(wq); s.t1 = s.t2 = 0
        s.name = f"{tag}_{s.wp}_{s.ws}_{s.wq}"
    def nin(s): return 3
    def widths(s): return [s.wp, s.wp, s.ws, s.wq]
    def pin_w(s): return [s.wp + s.ws, s.wp + s.wq, 0]
    def lay_w(s): return (2 * s.wp + s.ws + s.wq) / 1000 + 1.31
    def subckt(s):
        return "\n".join([f".subckt {s.name} A B Y O VDD VSS", f"MPA O A VDD VDD PMOS_VTG w={s.wp}n l={L}",
                          f"MPB O B VDD VDD PMOS_VTG w={s.wp}n l={L}", f"MNS Y A VSS VSS NMOS_VTG w={s.ws}n l={L}",
                          f"MNQ O B Y VSS NMOS_VTG w={s.wq}n l={L}", ".ends"])
def build(cfg, name="D"):
    d = Design(name); tot = nm(cfg.get("pin.tot", 5.0))
    c_in1 = _inv(cfg, "in1")
    tt = int(round(tot * cfg["pin.s"])); c_t = _pin_inv(tt, cfg["in0t.pf"]); c_n = _pin_inv(tot - tt, cfg["in0n.pf"])
    d.in_cells = [c_n, c_t, c_in1]
    for k in range(8): d.add(c_n, [f"A{k}"], f"nA{k}"); d.add(c_t, [f"A{k}"], f"mA{k}"); d.add(c_in1, [f"mA{k}"], f"tA{k}")
    c2 = {0: _g2(cfg, "NAND2", "d2_0", "dec2"), 1: _g2(cfg, "NAND2", "d2_m", "dec2"), 3: _g2(cfg, "NAND2", "d2_3", "dec2")}
    dn = {}
    if int(cfg.get("share2", 0)):
        # codes with the same HIGH-bit literal share that literal's NMOS (rail side); the low literal sits next to the output
        cs = ShareNand(cfg["d2p.w"], cfg["s2.w"] / 2.0, cfg["d2q.w"], "D2LS"); c2 = {0: cs}
        for hi, lo in ((7, 6), (5, 4), (3, 2), (1, 0)):
            for m in range(4):
                lh = f"tA{hi}" if m >> 1 else f"nA{hi}"; ll = f"tA{lo}" if m & 1 else f"nA{lo}"
                dn[(hi, m)] = d.add(cs, [lh, ll, f"Y{hi}_{m >> 1}"], f"D{hi}{lo}n{m}")
    for hi, lo in (((7, 6), (5, 4), (3, 2), (1, 0)) if not int(cfg.get("share2", 0)) else ()):
        dn[(hi, 0)] = d.add(c2[0], [f"nA{hi}", f"nA{lo}"], f"D{hi}{lo}n0")
        dn[(hi, 1)] = d.add(c2[1], [f"tA{lo}", f"nA{hi}"], f"D{hi}{lo}n1")
        dn[(hi, 2)] = d.add(c2[1], [f"tA{hi}", f"nA{lo}"], f"D{hi}{lo}n2")
        dn[(hi, 3)] = d.add(c2[3], [f"tA{hi}", f"tA{lo}"], f"D{hi}{lo}n3")
    share4 = int(cfg.get("share4", 0)); ln = _inv(cfg, "ln0"); lines = {}; pre = [ln]
    if share4:
        c4s = ShareNor(cfg["dec4.wn"], cfg["s4.w"] / 4.0, cfg["d4q.w"], "NOR4LS"); pre.append(c4s)
    else:
        c4 = _g2(cfg, "NOR2", "dec4"); pre.append(c4)
    for g, (h, l) in (("P", (7, 5)), ("Q", (3, 1))):
        for i in range(16):
            if share4: x = d.add(c4s, [dn[(h, i >> 2)], dn[(l, i & 3)], f"Z{g}{i >> 2}"], f"{g}{i}_l0")
            else: x = d.add(c4, [dn[(h, i >> 2)], dn[(l, i & 3)]], f"{g}{i}_l0")
            lines[(g, i)] = d.add(ln, [x], f"{g}{i}")
    rs = cfg["rs.w"]; rc = ShareNor(cfg["row0.wn"], rs, cfg["rq.w"], "ROWLS")
    grp = int(cfg.get("grp", 16))          # rows per shared node (contiguous rows of one P group)
    for r in range(256):
        d.add(rc, [lines[("P", r >> 4)], lines[("Q", r & 15)], f"X{r // grp}"], f"WL{r}")
    d.row_cells = [rc]; d.pre_cells = d.in_cells + list(c2.values()) + pre
    return d
def audit(d):
    errs = []; mw = min(min(c.widths()) for c in d.cells.values())
    if mw < 100: errs.append(f"W<100nm ({mw})")
    pins = sorted({sum(d.pin_load[f"A{k}"]) for k in range(8)})
    if pins[0] < 3000 or pins[-1] > 5000: errs.append(f"pin width sum {pins}")
    row_w = round(9.760 + 0.28 + d.row_cells[0].lay_w() + 0.308, 3)          # +1 M4 track for the X_i group nodes
    if row_w > 30.0: errs.append(f"row width {row_w}")
    return dict(ok=not errs, errs=errs, min_w=mw, pin=pins, row_w=row_w, pre_w=0, nmos=0)
fx.build = build; fx.audit = audit
from fx import *  # noqa
