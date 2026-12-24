#!/usr/bin/env python3
"""xf.py -- FULL self-armed decoder ('FA'): every fan-out point has
   * series (select) network  : Lyon-Schediwy sharing (isolation by the other input)
   * parallel (deselect) network: tiny static keepers + SHARED rail switch per input value + per-output ARMED isolation device
     gated by the output's own delayed state (local INV-INV).  Only the one selected output is armed, so the shared rail
     serves exactly one output -> branching ~1 on the deselect edge, and the deselect devices no longer load the select path.
 levels: literals (S4 split pin) -> 2->4 NAND2 (D, active-low) -> 4->16 NOR2 (P_l0, active-high) -> line INV ln0 -> row (xb.rows, arm=1)
 2->4 keys : f2.ws (shared rail NMOS of the high literal, total per node) f2.wq (per-code NMOS) f2.k (keeper PMOS) f2.ai (armed PMOS)
             f2.vh f2.vl (shared virtual-VDD PMOS switch of the high / low literal) f2.i1n f2.i1p f2.i2n f2.i2p (arm chain)
 4->16 keys: f4.s (shared PMOS of D_hi, total per node) f4.q (per-line PMOS) f4.k (keeper NMOS) f4.ai (armed NMOS) f4.gh f4.gl (shared
             virtual-GND NMOS switches) f4.i1n f4.i1p f4.i2n f4.i2p
 sepq=1: Q group uses keys prefixed 'q'."""
import sys
from pathlib import Path
for _p in ('../../05_scripts/arch', '../../05_scripts/layout', '../../05_scripts/verify'):
    if _p not in sys.path: sys.path.insert(0, _p)
import fx, xb
fx.WORK = Path('/tmp/dec_work'); fx.DECKS = fx.WORK / "decks"
Design, _inv, _pin_inv, nm = fx.Design, fx._inv, fx._pin_inv, fx.nm
L = "50n"
def M(n, d, g, s, b, typ, w): return f"M{n} {d} {g} {s} {b} {typ} w={w}n l={L}"
class D2FA:
    """one 2->4 pair. ports: Th Tl Nh Nl  D0 D1 D2 D3  VDD VSS   (code c = 2*ch + cl ; D active-low)"""
    def __init__(s, cg, tag):
        s.kind = "D2FA"; g = lambda k, d=0.0: nm(cg.get(k, d))
        s.ws, s.wq, s.k, s.ai, s.vh, s.vl = g("f2.ws"), g("f2.wq"), g("f2.k", .12), g("f2.ai"), g("f2.vh"), g("f2.vl")
        s.i1n, s.i1p, s.i2n, s.i2p = g("f2.i1n", .12), g("f2.i1p", .2), g("f2.i2n", .15), g("f2.i2p", .25)
        s.t1 = s.t2 = 0; s.name = f"D2FA_{tag}_" + "_".join(map(str, (s.ws, s.wq, s.k, s.ai, s.vh, s.vl, s.i1n, s.i1p, s.i2n, s.i2p)))
    def widths(s): return [w for w in (s.ws, s.wq, s.k, s.ai, s.vh, s.vl, s.i1n, s.i1p, s.i2n, s.i2p) if w > 0]
    def pin_w(s):
        # Th: rail NMOS of node S1 + VH1 switch + 2 keepers ; Tl: 2 per-code NMOS (codes x1) + VL1 + 2 keepers ; same for N*
        h = s.ws + s.vh + 2 * s.k; l = 2 * s.wq + s.vl + 2 * s.k
        return [h, l, h, l]
    def lay_w(s): return 0
    def subckt(s):
        o = [f".subckt {s.name} Th Tl Nh Nl D0 D1 D2 D3 VDD VSS"]; n = 0
        for ch in (0, 1):
            Lh = "Th" if ch else "Nh"; n += 1; o.append(M(n, f"S{ch}", Lh, "VSS", "VSS", "NMOS_VTG", s.ws))
            if s.vh > 0: n += 1; o.append(M(n, f"VH{ch}", Lh, "VDD", "VDD", "PMOS_VTG", s.vh))
        for cl in (0, 1):
            Ll = "Tl" if cl else "Nl"
            if s.vl > 0: n += 1; o.append(M(n, f"VL{cl}", Ll, "VDD", "VDD", "PMOS_VTG", s.vl))
        for c in range(4):
            ch, cl = c >> 1, c & 1; Lh = "Th" if ch else "Nh"; Ll = "Tl" if cl else "Nl"; D = f"D{c}"
            o += [M(n + 1, D, Ll, f"S{ch}", "VSS", "NMOS_VTG", s.wq), M(n + 2, D, Lh, "VDD", "VDD", "PMOS_VTG", s.k), M(n + 3, D, Ll, "VDD", "VDD", "PMOS_VTG", s.k)]
            n += 3
            if s.ai > 0:
                o += [M(n + 1, f"g1_{c}", D, "VDD", "VDD", "PMOS_VTG", s.i1p), M(n + 2, f"g1_{c}", D, "VSS", "VSS", "NMOS_VTG", s.i1n),
                      M(n + 3, f"G_{c}", f"g1_{c}", "VDD", "VDD", "PMOS_VTG", s.i2p), M(n + 4, f"G_{c}", f"g1_{c}", "VSS", "VSS", "NMOS_VTG", s.i2n)]
                n += 4
                if s.vh > 0: n += 1; o.append(M(n, D, f"G_{c}", f"VH{ch}", "VDD", "PMOS_VTG", s.ai))
                if s.vl > 0: n += 1; o.append(M(n, D, f"G_{c}", f"VL{cl}", "VDD", "PMOS_VTG", s.ai))
        return "\n".join(o + [".ends"])
class D4FA:
    """one 4->16 group. ports: H0..H3 (D lines of the high pair, active-low) L0..L3 (low pair) O0..O15 (P_l0, active-high) VDD VSS"""
    def __init__(s, cg, tag):
        s.kind = "D4FA"; g = lambda k, d=0.0: nm(cg.get(k, d))
        s.s, s.q, s.k, s.ai, s.gh, s.gl = g("f4.s"), g("f4.q"), g("f4.k", .12), g("f4.ai"), g("f4.gh"), g("f4.gl")
        s.i1n, s.i1p, s.i2n, s.i2p = g("f4.i1n", .12), g("f4.i1p", .2), g("f4.i2n", .15), g("f4.i2p", .25)
        s.t1 = s.t2 = 0; s.name = f"D4FA_{tag}_" + "_".join(map(str, (s.s, s.q, s.k, s.ai, s.gh, s.gl, s.i1n, s.i1p, s.i2n, s.i2p)))
    def widths(s): return [w for w in (s.s, s.q, s.k, s.ai, s.gh, s.gl, s.i1n, s.i1p, s.i2n, s.i2p) if w > 0]
    def pin_w(s):
        h = s.s + s.gh + 4 * s.k; l = 4 * s.q + s.gl + 4 * s.k
        return [h] * 4 + [l] * 4
    def lay_w(s): return 0
    def subckt(s):
        o = [f".subckt {s.name} H0 H1 H2 H3 L0 L1 L2 L3 " + " ".join(f"O{i}" for i in range(16)) + " VDD VSS"]; n = 0
        for a in range(4):
            n += 1; o.append(M(n, f"Z{a}", f"H{a}", "VDD", "VDD", "PMOS_VTG", s.s))
            if s.gh > 0: n += 1; o.append(M(n, f"VGH{a}", f"H{a}", "VSS", "VSS", "NMOS_VTG", s.gh))
        for b in range(4):
            if s.gl > 0: n += 1; o.append(M(n, f"VGL{b}", f"L{b}", "VSS", "VSS", "NMOS_VTG", s.gl))
        for i in range(16):
            a, b = i >> 2, i & 3; O = f"O{i}"
            o += [M(n + 1, O, f"L{b}", f"Z{a}", "VDD", "PMOS_VTG", s.q), M(n + 2, O, f"H{a}", "VSS", "VSS", "NMOS_VTG", s.k), M(n + 3, O, f"L{b}", "VSS", "VSS", "NMOS_VTG", s.k)]
            n += 3
            if s.ai > 0:
                o += [M(n + 1, f"h1_{i}", O, "VDD", "VDD", "PMOS_VTG", s.i1p), M(n + 2, f"h1_{i}", O, "VSS", "VSS", "NMOS_VTG", s.i1n),
                      M(n + 3, f"G_{i}", f"h1_{i}", "VDD", "VDD", "PMOS_VTG", s.i2p), M(n + 4, f"G_{i}", f"h1_{i}", "VSS", "VSS", "NMOS_VTG", s.i2n)]
                n += 4
                if s.gh > 0: n += 1; o.append(M(n, O, f"G_{i}", f"VGH{a}", "VSS", "NMOS_VTG", s.ai))
                if s.gl > 0: n += 1; o.append(M(n, O, f"G_{i}", f"VGL{b}", "VSS", "NMOS_VTG", s.ai))
        return "\n".join(o + [".ends"])
def build(cfg, name="D"):
    d = Design(name); tot = nm(cfg.get("pin.tot", 5.0)); sepq = int(cfg.get("sepq", 0))
    c_in1 = _inv(cfg, "in1"); tt = int(round(tot * cfg["pin.s"])); c_t = _pin_inv(tt, cfg["in0t.pf"]); c_n = _pin_inv(tot - tt, cfg["in0n.pf"])
    d.in_cells = [c_n, c_t, c_in1]
    for k in range(8): d.add(c_n, [f"A{k}"], f"nA{k}"); d.add(c_t, [f"A{k}"], f"mA{k}"); d.add(c_in1, [f"mA{k}"], f"tA{k}")
    pre = []; lines = {}
    for G, pairs in (("P", ((7, 6), (5, 4))), ("Q", ((3, 2), (1, 0)))):
        cg = xb.sub(cfg, "q") if (sepq and G == "Q") else cfg
        c2 = D2FA(cg, G); pre.append(c2)
        for hi, lo in pairs:
            d.add(c2, [f"tA{hi}", f"tA{lo}", f"nA{hi}", f"nA{lo}"], " ".join(f"D{hi}{lo}n{m}" for m in range(4)))
        c4 = D4FA(cg, G); pre.append(c4); (h, _), (l, _) = pairs
        hl, ll = {(7,): (7, 6), (3,): (3, 2)}, None
        ph, pl = pairs[0], pairs[1]
        d.add(c4, [f"D{ph[0]}{ph[1]}n{a}" for a in range(4)] + [f"D{pl[0]}{pl[1]}n{b}" for b in range(4)], " ".join(f"{G}{i}_l0" for i in range(16)))
        ln = _inv(cg, "ln0"); pre.append(ln)
        for i in range(16):
            lines[(G, i)] = d.add(ln, [f"{G}{i}_l0"], f"{G}{i}"); lines[(G + "E", i)] = f"{G}{i}_l0"
    xb.rows(d, cfg, lines); d.pre_cells = d.in_cells + pre + d.pre_cells
    return d
audit = xb.audit
fx.build = build; fx.audit = audit
from fx import *  # noqa
