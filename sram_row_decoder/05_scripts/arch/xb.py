#!/usr/bin/env python3
"""xb.py -- x60 builder family on top of fx.py (fast evaluator) and fx6 (S4 Lyon-Schediwy decoder).
New options (all default off -> identical to fx6/S4):
  rdis  : width (um, per row cell) of a finger of a SHARED NMOS that discharges the row LS node X (gate Pb_i): X becomes the
          output of a shared inverter (X = P_i), so the deselected group's X is pulled low instead of draining into the old WL.
  zdis  : same for the 4->16 NOR LS node Z (total width z4d.w over the 4 lines of a group, gate Dhi)
  sepq  : 1 -> the Q-group predecoder uses its own sizes (keys prefixed 'q' : qd2_0.*, qd2_m.*, qd2_3.*, qdec4.wn, qs4.w, qd4q.w,
          qln0.*) ; the P group keeps the original keys.
"""
import sys, os
from pathlib import Path
for _p in ('../../05_scripts/arch', '../../05_scripts/layout', '../../05_scripts/verify'):
    if _p not in sys.path: sys.path.insert(0, _p)
import fx6, fx
fx.WORK = Path('/tmp/dec_work'); fx.DECKS = fx.WORK / "decks"; fx.DECKS.mkdir(parents=True, exist_ok=True)
Design, _inv, _g2, _pin_inv, nm = fx.Design, fx._inv, fx._g2, fx._pin_inv, fx.nm
L = "50n"
class ShareNorD:
    """NOR2 with external shared node X and optional shared discharge finger: ports A (shared input), B (per-cell), X, Y.
    per cell: finger ws of the shared PMOS (VDD->X, gate A), finger wd of the shared NMOS (X->VSS, gate A),
    PMOS wq (X->Y, gate B), NMOS wn on A and wnb on B (Y->VSS)."""
    def __init__(s, wn, ws, wq, tag, wd=0.0, wnb=None):
        s.kind = "NOR2LSD"; s.wn, s.ws, s.wq, s.wd = nm(wn), nm(ws), nm(wq), nm(wd); s.wnb = s.wn if wnb is None else nm(wnb)
        s.t1 = s.t2 = 0; s.name = f"{tag}_{s.wn}_{s.wnb}_{s.ws}_{s.wq}_{s.wd}"
    def nin(s): return 3
    def widths(s): return [s.wn, s.wnb] + [w for w in (s.ws, s.wd) if w > 0] + [s.wq]
    def pin_w(s): return [s.wn + s.ws + s.wd, s.wnb + s.wq, 0]
    def lay_w(s): return (s.wn + s.wnb + s.ws + s.wq + s.wd) / 1000 + 1.31 + (0.6 if s.wd > 0 else 0)
    def subckt(s):
        o = [f".subckt {s.name} A B X Y VDD VSS", f"MNA Y A VSS VSS NMOS_VTG w={s.wn}n l={L}", f"MNB Y B VSS VSS NMOS_VTG w={s.wnb}n l={L}"]
        if s.ws > 0: o.append(f"MPS X A VDD VDD PMOS_VTG w={s.ws}n l={L}")
        if s.wd > 0: o.append(f"MND X A VSS VSS NMOS_VTG w={s.wd}n l={L}")
        o.append(f"MPQ Y B X VDD PMOS_VTG w={s.wq}n l={L}")
        return "\n".join(o + [".ends"])

class ShareNorBi:
    """4->16 NOR2 with Lyon-Schediwy sharing in BOTH input orders (bi4): ports A (Dhi), B (Dlo), X (node shared by the 4 lines
    with the same Dhi), XB (node shared by the 4 lines with the same Dlo), Y. Per line: NMOS wn (A) / wnb (B); finger ws of the
    A-gated header VDD->X, PMOS wq X->Y gate B; finger wbh of the B-gated header VDD->XB, PMOS wba XB->Y gate A."""
    def __init__(s, wn, ws, wq, wbh, wba, tag, wnb=None):
        s.kind = "NOR2BI"; s.wn, s.ws, s.wq, s.wbh, s.wba = nm(wn), nm(ws), nm(wq), nm(wbh), nm(wba); s.wnb = s.wn if wnb is None else nm(wnb)
        s.t1 = s.t2 = 0; s.name = f"{tag}_{s.wn}_{s.wnb}_{s.ws}_{s.wq}_{s.wbh}_{s.wba}"
    def nin(s): return 4
    def widths(s): return [w for w in (s.wn, s.wnb, s.ws, s.wq, s.wbh, s.wba) if w > 0]
    def pin_w(s): return [s.wn + s.ws + s.wba, s.wnb + s.wq + s.wbh, 0, 0]
    def lay_w(s): return sum(s.widths()) / 1000 + 1.31
    def subckt(s):
        return "\n".join([f".subckt {s.name} A B X XB Y VDD VSS", f"MNA Y A VSS VSS NMOS_VTG w={s.wn}n l={L}",
            f"MNB Y B VSS VSS NMOS_VTG w={s.wnb}n l={L}", f"MPS X A VDD VDD PMOS_VTG w={s.ws}n l={L}", f"MPQ Y B X VDD PMOS_VTG w={s.wq}n l={L}",
            f"MPH XB B VDD VDD PMOS_VTG w={s.wbh}n l={L}", f"MPB Y A XB VDD PMOS_VTG w={s.wba}n l={L}", ".ends"])
def g(cfg, key, pre=""):
    return cfg.get(pre + key, cfg[key])
def sub(cfg, pre):
    """cfg view for a group prefix: keys like 'd2_0.wn' -> cfg[pre+'d2_0.wn'] if present"""
    if not pre: return cfg
    c = dict(cfg)
    for k, v in cfg.items():
        if k.startswith(pre) and not k.startswith(pre + pre): c[k[len(pre):]] = v
    return c
def build(cfg, name="D"):
    d = Design(name); tot = nm(cfg.get("pin.tot", 5.0)); sepq = int(cfg.get("sepq", 0))
    direct = int(cfg.get("direct", 0))
    if direct:
        c_n = _pin_inv(nm(cfg["in0n.w"]), cfg["in0n.pf"]); d.in_cells = [c_n]
        for k in range(8): d.add(c_n, [f"A{k}"], f"nA{k}")
        T = lambda k: f"A{k}"
    else:
        c_in1 = _inv(cfg, "in1")
        tt = int(round(tot * cfg["pin.s"])); c_t = _pin_inv(tt, cfg["in0t.pf"]); c_n = _pin_inv(tot - tt, cfg["in0n.pf"])
        d.in_cells = [c_n, c_t, c_in1]
        for k in range(8): d.add(c_n, [f"A{k}"], f"nA{k}"); d.add(c_t, [f"A{k}"], f"mA{k}"); d.add(c_in1, [f"mA{k}"], f"tA{k}")
        T = lambda k: f"tA{k}"
    dn = {}; pre_cells = []; lines = {}
    for G, pairs in (("P", ((7, 6), (5, 4))), ("Q", ((3, 2), (1, 0)))):
        cg = sub(cfg, "q") if (sepq and G == "Q") else cfg
        c2 = {0: _g2(cg, "NAND2", "d2_0", "dec2"), 1: _g2(cg, "NAND2", "d2_m", "dec2"), 3: _g2(cg, "NAND2", "d2_3", "dec2")}
        pre_cells += list(c2.values())
        for hi, lo in pairs:
            dn[(hi, 0)] = d.add(c2[0], [f"nA{hi}", f"nA{lo}"], f"D{hi}{lo}n0")
            dn[(hi, 1)] = d.add(c2[1], [T(lo), f"nA{hi}"], f"D{hi}{lo}n1")
            dn[(hi, 2)] = d.add(c2[1], [T(hi), f"nA{lo}"], f"D{hi}{lo}n2")
            dn[(hi, 3)] = d.add(c2[3], [T(hi), T(lo)], f"D{hi}{lo}n3")
        bi4 = cg.get("s4b.w", 0) > 0
        if bi4: c4s = ShareNorBi(cg["dec4.wn"], cg["s4.w"] / 4.0, cg["d4q.w"], cg["s4b.w"] / 4.0, cg["d4b.w"], f"NOR4B{G}", wnb=cg.get("dec4.wnb"))
        else: c4s = ShareNorD(cg["dec4.wn"], cg["s4.w"] / 4.0, cg["d4q.w"], f"NOR4{G}", wd=cg.get("z4d.w", 0.0) / 4.0, wnb=cg.get("dec4.wnb"))
        ln = _inv(cg, "ln0"); pre_cells += [c4s, ln]
        h, l = pairs[0][0], pairs[1][0]
        for i in range(16):
            ins = [dn[(h, i >> 2)], dn[(l, i & 3)], f"Z{G}{i >> 2}"] + ([f"ZB{G}{i & 3}"] if bi4 else [])
            x = d.add(c4s, ins, f"{G}{i}_l0"); lines[(G, i)] = d.add(ln, [x], f"{G}{i}")
            lines[(G + "E", i)] = x
    rows(d, cfg, lines); d.pre_cells = d.in_cells + pre_cells + d.pre_cells
    return d

class RowArm:
    """S4 row (NOR2 Lyon-Schediwy) + self-armed deselect assist.
    ports: A=Pb_i  B=Qb_j  X (LS pull-up node)  Y (P-group virtual ground)  Z (Q virtual ground line)  WL  VDD VSS
    per row: MNA/MNB NOR NMOS (keepers, row0.wn / row0.wnb), MPS shared PMOS finger (rs.w), MPQ per-row PMOS (rq.w),
             MND finger of a shared NMOS on X (rdis), local INV1 WL->g1 (ai1.wn/wp), INV2 g1->G (ai2.wn/wp),
             MA1 WL->Y gate G (aa.w), MA2 WL->Z gate G (az.w), MNY finger of the shared Y pull-down (gate Pb) ay.w."""
    def __init__(s, cfg):
        s.kind = "ROWARM"; n = lambda k, dflt=0.0: nm(cfg.get(k, dflt))
        s.wn, s.wnb, s.ws, s.wq, s.wd = n("row0.wn"), nm(cfg.get("row0.wnb", cfg["row0.wn"])), n("rs.w"), n("rq.w"), n("rdis")
        s.i1n, s.i1p, s.i2n, s.i2p = n("ai1.wn", 0.2), n("ai1.wp", 0.3), n("ai2.wn", 0.3), n("ai2.wp", 0.4)
        s.aa, s.az, s.ay = n("aa.w"), n("az.w"), n("ay.w")
        s.rb, s.bq, s.wdq = n("rb.w"), n("bq.w"), n("rdq")          # bi-directional LS: per-row PMOS XQ->WL (gate A), finger of shared Q header VDD->XQ (gate B)
        s.armed = bool(s.aa or s.az)
        s.ports = ["A", "B", "X"] + (["Y"] if (s.aa or s.ay) else []) + (["Z"] if s.az else []) + (["XQ"] if s.rb else [])
        s.t1 = s.t2 = 0
        s.name = "ROWARM_" + "_".join(str(x) for x in (s.wn, s.wnb, s.ws, s.wq, s.wd, s.i1n, s.i1p, s.i2n, s.i2p, s.aa, s.az, s.ay, s.rb, s.bq, s.wdq))
    def nin(s): return len(s.ports)
    def widths(s): return [w for w in (s.wn, s.wnb, s.ws, s.wq, s.wd, s.i1n, s.i1p, s.i2n, s.i2p, s.aa, s.az, s.ay, s.rb, s.bq, s.wdq) if w > 0]
    def pin_w(s): return [s.wn + s.ws + s.wd + s.ay + s.rb, s.wnb + s.wq + s.bq + s.wdq] + [0] * (len(s.ports) - 2)
    def lay_w(s): return sum(s.widths()) / 1000 + 1.31 + 0.355 * 2 + 0.6 * (2 if s.armed else 0)
    def subckt(s):
        o = [f".subckt {s.name} {' '.join(s.ports)} WL VDD VSS", f"MNA WL A VSS VSS NMOS_VTG w={s.wn}n l={L}", f"MNB WL B VSS VSS NMOS_VTG w={s.wnb}n l={L}",
             f"MPQ WL B X VDD PMOS_VTG w={s.wq}n l={L}"]
        if s.rb > 0: o.append(f"MPB WL A XQ VDD PMOS_VTG w={s.rb}n l={L}")
        if s.bq > 0: o.append(f"MPH XQ B VDD VDD PMOS_VTG w={s.bq}n l={L}")
        if s.wdq > 0 and s.rb > 0: o.append(f"MNDQ XQ B VSS VSS NMOS_VTG w={s.wdq}n l={L}")
        if s.ws > 0: o.append(f"MPS X A VDD VDD PMOS_VTG w={s.ws}n l={L}")
        if s.wd > 0: o.append(f"MND X A VSS VSS NMOS_VTG w={s.wd}n l={L}")
        if s.aa or s.az:
            o += [f"MI1P g1 WL VDD VDD PMOS_VTG w={s.i1p}n l={L}", f"MI1N g1 WL VSS VSS NMOS_VTG w={s.i1n}n l={L}",
                  f"MI2P G g1 VDD VDD PMOS_VTG w={s.i2p}n l={L}", f"MI2N G g1 VSS VSS NMOS_VTG w={s.i2n}n l={L}"]
        if s.aa > 0: o.append(f"MA1 WL G Y VSS NMOS_VTG w={s.aa}n l={L}")
        if s.az > 0: o.append(f"MA2 WL G Z VSS NMOS_VTG w={s.az}n l={L}")
        if s.ay > 0: o.append(f"MNY Y A VSS VSS NMOS_VTG w={s.ay}n l={L}")
        return "\n".join(o + [".ends"])
class Nsw:
    """single NMOS switch D->VSS with gate G (used as the shared Z_j pull-down at the bottom of each Q line)"""
    def __init__(s, w):
        s.kind = "NSW"; s.w = nm(w); s.t1 = s.t2 = 0; s.name = f"NSW_{s.w}"
    def nin(s): return 1
    def widths(s): return [s.w]
    def pin_w(s): return [s.w]
    def lay_w(s): return s.w / 1000 + 0.5
    def subckt(s): return f".subckt {s.name} G D VDD VSS\nMN D G VSS VSS NMOS_VTG w={s.w}n l={L}\n.ends"

class RowArmE:
    """S4 row + EARLY-trigger self-armed deselect assist (all gates are INV / NOR2 / NOR2-LS(or NOR3-LS) ):
    ports: A=Pb_i  B=Qb_j  X  PE=P_i(active-high, NOR4 output, one stage earlier than Pb)  QE=Q_j  UP (group node of shared PE PMOS)  WL
      Gb   = INV(WL)                          (ae.i1n/ae.i1p)
      FP   = NOR2(PE, Gb)  : PU = PMOS(PE) [shared over egrp rows, finger ae.ps] -> UP -> PMOS(Gb, ae.pg) -> FP ; PD = NMOS(Gb, ae.ng) || NMOS(PE, ae.pk)
      FQ   = NOR2(QE, Gb)  : PU = PMOS(QE, ae.qs) -> uq -> PMOS(Gb, ae.pg) -> FQ ; PD = NMOS(Gb, ae.ng) || NMOS(QE, ae.pk)      (if earlyQ)
      WL   = NOR2-LS(Pb, Qb) + assist NMOS(FP, ae.an) and NMOS(FQ, ae.an) ; nor3=1 puts PMOS(FP, ae.fpu) in series in the pull-up (true NOR3)"""
    def __init__(s, cfg):
        s.kind = "ROWARME"; n = lambda k, dflt=0.0: nm(cfg.get(k, dflt))
        s.eq, s.n3 = int(cfg.get("earlyQ", 1)), int(cfg.get("nor3", 0))
        s.wn, s.wnb, s.ws, s.wq, s.wd = n("row0.wn"), nm(cfg.get("row0.wnb", cfg["row0.wn"])), n("rs.w"), n("rq.w"), n("rdis")
        s.i1n, s.i1p, s.ps, s.qs, s.pg, s.ng, s.pk, s.an, s.fpu = (n("ae.i1n", .2), n("ae.i1p", .3), n("ae.ps", .5), n("ae.qs", .5), n("ae.pg", .6),
                                                               n("ae.ng", .2), n("ae.pk", .12), n("ae.an", 2.), n("ae.fpu", 4.))
        s.t1 = s.t2 = 0
        s.name = "ROWAE_" + "_".join(str(x) for x in (s.eq, s.n3, s.wn, s.wnb, s.ws, s.wq, s.wd, s.i1n, s.i1p, s.ps, s.qs, s.pg, s.ng, s.pk, s.an, s.fpu))
    def nin(s): return 8
    def widths(s):
        w = [s.wn, s.wnb, s.ws, s.wq, s.wd, s.i1n, s.i1p, s.ps, s.pg, s.ng, s.pk, s.an]
        if s.eq: w += [s.qs, s.pg, s.ng, s.pk, s.an]
        if s.n3: w += [s.fpu]
        return [x for x in w if x > 0]
    def pin_w(s): return [s.wn + s.ws + s.wd, s.wnb + s.wq, 0, s.ps + s.pk, (s.qs + s.pk) if s.eq else 0, 0, 0, 0]
    def lay_w(s): return sum(s.widths()) / 1000 + 1.31 + 0.355 + 0.9 * (2 if s.eq else 1)
    def subckt(s):
        top = "X"
        o = [f".subckt {s.name} A B X PE QE UP FP Gb WL VDD VSS", f"MNA WL A VSS VSS NMOS_VTG w={s.wn}n l={L}", f"MNB WL B VSS VSS NMOS_VTG w={s.wnb}n l={L}"]
        if s.n3:
            o += [f"MPF xf FP X VDD PMOS_VTG w={s.fpu}n l={L}", f"MPQ WL B xf VDD PMOS_VTG w={s.wq}n l={L}"]
        else:
            o.append(f"MPQ WL B X VDD PMOS_VTG w={s.wq}n l={L}")
        if s.ws > 0: o.append(f"MPS X A VDD VDD PMOS_VTG w={s.ws}n l={L}")
        if s.wd > 0: o.append(f"MND X A VSS VSS NMOS_VTG w={s.wd}n l={L}")
        o += [f"MI1P Gb WL VDD VDD PMOS_VTG w={s.i1p}n l={L}", f"MI1N Gb WL VSS VSS NMOS_VTG w={s.i1n}n l={L}",
              f"MPE UP PE VDD VDD PMOS_VTG w={s.ps}n l={L}", f"MPG FP Gb UP VDD PMOS_VTG w={s.pg}n l={L}",
              f"MNG FP Gb VSS VSS NMOS_VTG w={s.ng}n l={L}", f"MNK FP PE VSS VSS NMOS_VTG w={s.pk}n l={L}",
              f"MAP WL FP VSS VSS NMOS_VTG w={s.an}n l={L}"]
        if s.eq:
            o += [f"MQE uq QE VDD VDD PMOS_VTG w={s.qs}n l={L}", f"MQG FQ Gb uq VDD PMOS_VTG w={s.pg}n l={L}",
                  f"MQN FQ Gb VSS VSS NMOS_VTG w={s.ng}n l={L}", f"MQK FQ QE VSS VSS NMOS_VTG w={s.pk}n l={L}",
                  f"MAQ WL FQ VSS VSS NMOS_VTG w={s.an}n l={L}"]
        return "\n".join(o + [".ends"])

class RowSC:
    """source-coupled NOR row (Amrutur thesis 3.2.2.2 / Sasaki 1988 style): the P-group TRUE line PS_i is the SOURCE of the row PMOS.
    ports: A = Pb_i (keeper gate)  B = Qb_j  S = PS_i (active-high P line used as the pull-up supply)  WL
      MPS  WL <- PMOS(gate Qb_j, source PS_i)    rq.w      (select for P and Q events; P-deselect discharges WL through it)
      MNB  WL -> NMOS(gate Qb_j)                 row0.wnb  (Q deselect)
      MNA  WL -> NMOS(gate Pb_i)                 row0.wn   (keeper: full low level when PS_i is low)"""
    def __init__(s, cfg):
        s.kind = "ROWSC"; s.wq, s.wnb, s.wn = nm(cfg["rq.w"]), nm(cfg.get("row0.wnb", cfg["row0.wn"])), nm(cfg["row0.wn"])
        s.t1 = s.t2 = 0; s.name = f"ROWSC_{s.wq}_{s.wnb}_{s.wn}"
    def nin(s): return 3
    def widths(s): return [s.wq, s.wnb, s.wn]
    def pin_w(s): return [s.wn, s.wq + s.wnb, 0]
    def lay_w(s): return (s.wq + s.wnb + s.wn) / 1000 + 1.0
    def subckt(s):
        return "\n".join([f".subckt {s.name} A B S WL VDD VSS", f"MPS WL B S VDD PMOS_VTG w={s.wq}n l={L}",
                          f"MNB WL B VSS VSS NMOS_VTG w={s.wnb}n l={L}", f"MNA WL A VSS VSS NMOS_VTG w={s.wn}n l={L}", ".ends"])
def rows(d, cfg, lines):
    grp = int(cfg.get("grp", 4)); d.pre_cells = []
    sc = cfg.get("sc", "")
    if sc:
        rc = RowSC(cfg)
        if sc == "a":                                   # PS = INV(Pb) : strong extra line driver
            lp = _inv(cfg, "lnP"); d.pre_cells.append(lp)
            for i in range(16): lines[("PS", i)] = d.add(lp, [lines[("P", i)]], f"PS{i}")
        else:                                           # 'b': PS = P_l0 (NOR4 output drives the supply line directly)
            for i in range(16): lines[("PS", i)] = lines[("PE", i)]
        for r in range(256):
            d.add(rc, [lines[("P", r >> 4)], lines[("Q", r & 15)], lines[("PS", r >> 4)]], f"WL{r}")
        d.row_cells = [rc]; return
    if int(cfg.get("armE", 0)):
        rc = RowArmE(cfg); egrp = int(cfg.get("egrp", 1))
        for r in range(256):
            up = f"UPG{r // egrp}" if egrp > 1 else f"UPR{r}"
            d.add(rc, [lines[("P", r >> 4)], lines[("Q", r & 15)], f"X{r // grp}", lines[("PE", r >> 4)], lines[("QE", r & 15)], up, f"FPR{r}", f"GBR{r}"], f"WL{r}")
    elif int(cfg.get("arm", 0)) or cfg.get("rb.w", 0) > 0:
        rc = RowArm(cfg); ygrp = int(cfg.get("ygrp", 16)); qgrp = int(cfg.get("qgrp", 4))
        if cfg.get("nz.w", 0) > 0 and rc.az:
            cz = Nsw(cfg["nz.w"]); d.pre_cells.append(cz)
            for j in range(16): d.add(cz, [lines[("Q", j)]], f"VZ{j}")   # Z_j pulled down when Qb_j is high
        for r in range(256):
            nm_ = {"A": lines[("P", r >> 4)], "B": lines[("Q", r & 15)], "X": f"X{r // grp}", "Y": f"VY{r // ygrp}",
                   "Z": f"VZ{r & 15}", "XQ": f"XQ{r & 15}_{(r >> 4) // qgrp}"}
            d.add(rc, [nm_[p] for p in rc.ports], f"WL{r}")
    else:
        rc = ShareNorD(cfg["row0.wn"], cfg["rs.w"], cfg["rq.w"], "ROWLS", wd=cfg.get("rdis", 0.0), wnb=cfg.get("row0.wnb"))
        for r in range(256):
            d.add(rc, [lines[("P", r >> 4)], lines[("Q", r & 15)], f"X{r // grp}"], f"WL{r}")
    d.row_cells = [rc]
def audit(d):
    errs = []; mw = min(min(c.widths()) for c in d.cells.values())
    if mw < 100: errs.append(f"W<100nm ({mw})")
    pins = sorted({sum(d.pin_load[f"A{k}"]) for k in range(8)})
    if pins[0] < 3000 or pins[-1] > 5000: errs.append(f"pin width sum {pins}")
    rc = d.row_cells[0]; ports = getattr(rc, "ports", [])
    tracks = 16 * (("Z" in ports) + ("XQ" in ports)) + ("Y" in ports)     # extra vertical M-tracks (VZ_j / XQ_j lines, VY)
    row_w = round(9.760 + 0.28 + rc.lay_w() + 0.308 + 0.28 * tracks, 3)
    if row_w > 30.0: errs.append(f"row width {row_w}")
    return dict(ok=not errs, errs=errs, min_w=mw, pin=pins, row_w=row_w, pre_w=0, nmos=0)
fx.build = build; fx.audit = audit
fx.TOURS.update({"xa": [60, 131, 87, 168, 91, 164, 103, 152, 107], "xb": [107, 148, 39, 220, 119, 136, 123, 132, 95],
                 "xc": [95, 160, 111, 144, 23, 232, 27, 228, 60]})
from fx import *  # noqa
