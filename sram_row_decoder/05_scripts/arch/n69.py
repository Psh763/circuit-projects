#!/usr/bin/env python3
"""n4fa_mod.py -- 5/4-stage N4 + Lyon-Schediwy 2->4 NOR2-LS + 4->16 NAND2-LS (optional armed PMOS) + RowArm,
PLUS optional predecoder-only R-tree ('dp=1') that pulls up armed PS/QS & pulls down NZ via skewed Reset tree!"""
import sys, re, os
from pathlib import Path
for _p in ('../../05_scripts/arch', '../../05_scripts/layout', '../../05_scripts/verify'):
    if _p not in sys.path: sys.path.insert(0, _p)
import fx, xb, row_cells, reduced
nm = fx.nm
L = '50n'
M = row_cells.M

class ShareNandArm:
    """4->16 NAND2-LS (NMOS shared Z, per-line NMOS wq, keepers wpa/wpb) + optional armed PMOS (ai, vh, vl, + ext reset R_l0!)."""
    def __init__(s, cg, tag, has_ext=False):
        s.kind = 'NAND2LA'; g = lambda k, d=0.0: nm(cg.get(k, d))
        s.ws, s.wq = g('f4.ws'), g('f4.wq')
        s.wpa = g('f4.wpa', cg.get('f4.wp', 2.0))
        s.wpb = g('f4.wpb', cg.get('f4.wp', 2.0))
        s.ai, s.vh, s.vl = g('f4.ai', 0.0), g('f4.vh', 0.0), g('f4.vl', 0.0)
        s.rext = g('f4.rext', 0.0) if has_ext else 0
        s.i1n, s.i1p, s.i2n, s.i2p = g('f4.i1n', 0.15), g('f4.i1p', 0.15), g('f4.i2n', 0.6), g('f4.i2p', 0.9)
        s.has_ext = has_ext
        s.name = f"N2LA_{tag}_{int(has_ext)}_" + "_".join(map(str, (s.ws, s.wq, s.wpa, s.wpb, s.ai, s.vh, s.vl, s.rext)))
    def widths(s):
        return [w for w in (s.ws, s.wq, s.wpa, s.wpb, s.ai, s.vh, s.vl, s.rext, s.i1n, s.i1p, s.i2n, s.i2p) if w > 0]
    def pin_w(s):
        return [s.ws//4 + s.vh + s.wpa]*4 + [s.wq + s.vl + s.wpb]*4 + ([0]*16 if s.has_ext else [])
    def lay_w(s): return 0
    def subckt(s):
        rports = (" " + " ".join(f"R{i}" for i in range(16))) if s.has_ext else ""
        o = [f".subckt {s.name} H0 H1 H2 H3 L0 L1 L2 L3{rports} " + " ".join(f"O{i}" for i in range(16)) + " VDD VSS"]
        n = 0
        for a in range(4):
            n += 1; o.append(M(n, f"Z{a}", f"H{a}", 'VSS', 'VSS', 'NMOS_VTG', s.ws//4))
            if s.ai > 0 and s.vh > 0: n += 1; o.append(M(n, f"VH{a}", f"H{a}", 'VDD', 'VDD', 'PMOS_VTG', s.vh))
        for b in range(4):
            if s.ai > 0 and s.vl > 0: n += 1; o.append(M(n, f"VL{b}", f"L{b}", 'VDD', 'VDD', 'PMOS_VTG', s.vl))
        for i in range(16):
            a, b = i >> 2, i & 3; O = f"O{i}"
            o += [M(n+1, O, f"L{b}", f"Z{a}", 'VSS', 'NMOS_VTG', s.wq),
                  M(n+2, O, f"H{a}", 'VDD', 'VDD', 'PMOS_VTG', s.wpa),
                  M(n+3, O, f"L{b}", 'VDD', 'VDD', 'PMOS_VTG', s.wpb)]
            n += 3
            if s.ai > 0 or s.rext > 0:
                o += [M(n+1, f"g1_{i}", O, 'VDD', 'VDD', 'PMOS_VTG', s.i1p),
                      M(n+2, f"g1_{i}", O, 'VSS', 'VSS', 'NMOS_VTG', s.i1n),
                      M(n+3, f"G_{i}", f"g1_{i}", 'VDD', 'VDD', 'PMOS_VTG', s.i2p),
                      M(n+4, f"G_{i}", f"g1_{i}", 'VSS', 'VSS', 'NMOS_VTG', s.i2n)]
                n += 4
                if s.ai > 0 and s.vh > 0: n += 1; o.append(M(n, O, f"G_{i}", f"VH{a}", 'VDD', 'PMOS_VTG', s.ai))
                if s.ai > 0 and s.vl > 0: n += 1; o.append(M(n, O, f"G_{i}", f"VL{b}", 'VDD', 'PMOS_VTG', s.ai))
                if s.rext > 0:
                    # Armed pull-up via shared R{i} switch: VDD -> XR{i} (gate R{i}) -> O{i} (gate G_{i})
                    # Wait: O{i} is active LOW -> G_{i} is 0 ONLY when O{i} is selected; R{i} falls 1->0 when deselected!
                    o.append(M(n+1, f"xr_{i}", f"R{i}", 'VDD', 'VDD', 'PMOS_VTG', s.rext))
                    o.append(M(n+2, O, f"G_{i}", f"xr_{i}", 'VDD', 'PMOS_VTG', s.rext))
                    n += 2
        return "\n".join(o + [".ends"])

class ShareNorNoZ:
    """Plain Lo-skew 2-input NOR (no series PMOS sharing needed since PMOS is tiny!) for R-tree 4->16."""
    def __init__(s, wna, wnb, wpa, wpb, tag='NR'):
        s.kind = 'NOR2R'
        s.wna, s.wnb, s.wpa, s.wpb = nm(wna), nm(wnb), nm(wpa), nm(wpb)
        s.name = f"{tag}_{s.wna}_{s.wnb}_{s.wpa}_{s.wpb}"
    def pin_w(s): return [s.wna + s.wpa, s.wnb + s.wpb]
    def widths(s): return [s.wna, s.wnb, s.wpa, s.wpb]
    def lay_w(s): return 0
    def subckt(s):
        return "\n".join([
            f".subckt {s.name} A B Y VDD VSS",
            M(1, 'Y', 'A', 'VSS', 'VSS', 'NMOS_VTG', s.wna),
            M(2, 'Y', 'B', 'VSS', 'VSS', 'NMOS_VTG', s.wnb),
            M(3, 'vp', 'A', 'VDD', 'VDD', 'PMOS_VTG', s.wpa),
            M(4, 'Y', 'B', 'vp', 'VDD', 'PMOS_VTG', s.wpb),
            ".ends"
        ])


class Nand4:
    """plain static NAND4 (inputs A B C D)"""
    def __init__(s, wn, wp, tag='N4'):
        s.kind = 'NAND4'; s.wn, s.wp = nm(wn), nm(wp); s.name = f"{tag}_{s.wn}_{s.wp}"
    def nin(s): return 4
    def widths(s): return [s.wn, s.wp]
    def pin_w(s): return [s.wn + s.wp] * 4
    def lay_w(s): return 0
    def subckt(s):
        o = [f".subckt {s.name} A B C D Y VDD VSS"]
        nets = ['Y', 'n1', 'n2', 'n3', 'VSS']
        for q, g in enumerate('ABCD'):
            o.append(M(2 * q + 1, nets[q], g, nets[q + 1], 'VSS', 'NMOS_VTG', s.wn))
            o.append(M(2 * q + 2, 'Y', g, 'VDD', 'VDD', 'PMOS_VTG', s.wp))
        return "\n".join(o + [".ends"])

def build_atd(d, cfg, pre):
    """Address-transition detector built from INV/NAND/NOR only. Per bit: delayed copies of the R-tree literals,
    e_k = XOR(A, A(t-tau)) = NAND(NAND(a, dn), NAND(an, d)); ATD = NAND4(NOR2(e0,e1),...) ; two INV buffers -> 'ATDB'.
    Returns the buffered active-high pulse net."""
    g = lambda k, dflt: cfg.get(k, dflt)
    dinv = fx.Cell("INV", g('atd.dn', 0.12), g('atd.dp', 0.12)); pre.append(dinv)
    nd = int(g('atd.nd', 2))                       # number of INV PAIRS in the delay chain
    c_inv1 = fx.Cell("INV", g('atd.i1n', 0.3), g('atd.i1p', 0.4)); pre.append(c_inv1)
    c_x = fx.Cell("NAND2", g('atd.xn', 0.6), g('atd.xp', 0.4)); pre.append(c_x)
    c_e = fx.Cell("NAND2", g('atd.en', 0.8), g('atd.ep', 0.8)); pre.append(c_e)
    c_o = fx.Cell("NOR2", g('atd.on', 0.6), g('atd.op', 1.2)); pre.append(c_o)
    c_4 = Nand4(g('atd.qn', 2.0), g('atd.qp', 1.0), 'ATDN4'); pre.append(c_4)
    c_b1 = fx.Cell("INV", g('atd.b1n', 2.0), g('atd.b1p', 3.0)); pre.append(c_b1)
    c_b2 = fx.Cell("INV", g('atd.b2n', 6.0), g('atd.b2p', 9.0)); pre.append(c_b2)
    es = []
    for k in range(8):
        x = f"rnA{k}"
        for q in range(2 * nd):
            x = d.add(dinv, [x], f"ATDd{k}_{q}")
        dn = x                                     # = rnA delayed (complement, delayed)
        dd = d.add(c_inv1, [dn], f"ATDt{k}")       # = true, delayed
        x1 = d.add(c_x, [f"rtA{k}", dn], f"ATDx{k}a")
        x2 = d.add(c_x, [f"rnA{k}", dd], f"ATDx{k}b")
        es.append(d.add(c_e, [x1, x2], f"ATDe{k}"))
    ys = [d.add(c_o, [es[2 * j], es[2 * j + 1]], f"ATDy{j}") for j in range(4)]
    z = d.add(c_4, ys, "ATDz")
    b1 = d.add(c_b1, [z], "ATDb1")
    return d.add(c_b2, [b1], "ATDB")

class Psw:
    """single PMOS switch VDD->D with gate G (release assist on the R-tree outputs)"""
    def __init__(s, w):
        s.kind = "PSW"; s.w = nm(w); s.t1 = s.t2 = 0; s.name = f"PSW_{s.w}"
    def nin(s): return 1
    def widths(s): return [s.w]
    def pin_w(s): return [s.w]
    def lay_w(s): return s.w / 1000 + 0.5
    def subckt(s): return f".subckt {s.name} G D VDD VSS\nMP D G VDD VDD PMOS_VTG w={s.w}n l=50n\n.ends"

class FootLatch:
    """footer-gate latch: ports R S F VDD VSS (see mk68.py)"""
    def __init__(s, cg, tag):
        g = lambda k, d: nm(cg.get(k, d))
        s.wp, s.wn = g('fl.wp', 8.0), g('fl.wn', 2.0)
        s.sbn, s.sbp = g('fl.sbn', 0.3), g('fl.sbp', 0.6)
        s.dn, s.dp = g('fl.dn', 0.15), g('fl.dp', 0.3)
        s.kin, s.kip = g('fl.kin', 0.0), g('fl.kip', 0.0)
        s.kn, s.kp = g('fl.kn', 0.0), g('fl.kp', 0.0)
        s.aoi = int(cg.get('fl_aoi', 0))
        s.sp = g('fl.sp', 1.0)   # static set when deselected (S high & R low) -> DC-determined latch
        s.nd = int(cg.get('fl.nd', 5)) | 1
        s.kind = 'FLATCH'
        s.name = f"FL_{tag}_" + "_".join(map(str, (s.wp, s.wn, s.sbn, s.sbp, s.dn, s.dp, s.kin, s.kip, s.kn, s.kp, s.nd, s.sp, s.aoi)))
    def nin(s): return 2
    def widths(s): return [w for w in (s.sp, s.sp, s.wp, s.wp, s.wn, s.wn, s.wn, s.sbn, s.sbp, s.dn, s.dp, s.kin, s.kip, s.kn, s.kp) if w > 0]
    def pin_w(s): return [s.wp + s.wn + s.sp + s.dn + s.dp, s.sbn + s.sbp]
    def lay_w(s): return max(s.wp, s.wn) / 1000 + 1.2
    def subckt(s):
        o = [f".subckt {s.name} R S F VDD VSS"]
        o += [M(1, 'sb', 'S', 'VDD', 'VDD', 'PMOS_VTG', s.sbp), M(2, 'sb', 'S', 'VSS', 'VSS', 'NMOS_VTG', s.sbn)]
        prev, n = 'R', 2
        for k in range(s.nd):
            out = 'xd' if k == s.nd - 1 else f'x{k}'
            o += [M(n+1, out, prev, 'VDD', 'VDD', 'PMOS_VTG', s.dp), M(n+2, out, prev, 'VSS', 'VSS', 'NMOS_VTG', s.dn)]
            n += 2; prev = out
        o += [M(n+1, 'pu', 'xd', 'VDD', 'VDD', 'PMOS_VTG', s.wp), M(n+2, 'F', 'R', 'pu', 'VDD', 'PMOS_VTG', s.wp),
              M(n+3, 'F', 'sb', 'pd', 'VSS', 'NMOS_VTG', s.wn), M(n+4, 'pd', 'xd', 'VSS', 'VSS', 'NMOS_VTG', s.wn), M(n+9, 'pd', 'R', 'VSS', 'VSS', 'NMOS_VTG', s.wn), 
              ]
        if s.aoi: o.append(M(n+10, 'F', 'sb', 'VDD', 'VDD', 'PMOS_VTG', s.sp))   # F = AOI21(Sb; R, Xd): fully complementary
        else: o += [M(n+10, 'su', 'sb', 'VDD', 'VDD', 'PMOS_VTG', s.sp), M(n+11, 'F', 'R', 'su', 'VDD', 'PMOS_VTG', s.sp)]
        if s.kp > 0 and s.kn > 0:
            o += [M(n+5, 'fb', 'F', 'VDD', 'VDD', 'PMOS_VTG', s.kip), M(n+6, 'fb', 'F', 'VSS', 'VSS', 'NMOS_VTG', s.kin),
                  M(n+7, 'F', 'fb', 'VDD', 'VDD', 'PMOS_VTG', s.kp), M(n+8, 'F', 'fb', 'VSS', 'VSS', 'NMOS_VTG', s.kn)]
        return "\n".join(o + [".ends"])

def build(cfg, name='N4FA'):
    d = fx.Design(name); tot = nm(cfg.get('pin.tot', 5.0)); sepq = int(cfg.get('sepq', 1))
    dp = int(cfg.get('dp', 0))
    d.in_cells = []; pre = []
    # Pin distribution
    for k in range(8):
        cg = xb.sub(cfg, 'q') if (sepq and k < 4) else cfg
        # Optional L-group override for A[5:4] / A[1:0] (which drive 2x heavier F4 L-inputs!)
        is_lo = (k in (0, 1, 4, 5)) and int(cfg.get('sepl', 0))
        ck = xb.sub(cg, 'l') if is_lo else cg
        if dp:
            rs = int(round(tot * ck.get('dp.s', cg.get('dp.s', 0.40))))  # share to R-tree
            ss = tot - rs
            # S-tree pin
            tt = int(round(ss * ck['pin.s']))
            ct = fx._pin_inv(tt, ck['in0t.pf']); cn = fx._pin_inv(ss - tt, ck['in0n.pf']); c1 = fx._inv(ck, 'in1')
            d.add(cn, [f"A{k}"], f"nA{k}"); d.add(ct, [f"A{k}"], f"mA{k}"); d.add(c1, [f"mA{k}"], f"tA{k}")
            d.in_cells += [cn, ct, c1]
            # R-tree pin (opposite skew! nA_R Lo-skew 1->0; tA_R: mA_R Hi-skew 0->1 -> tA_R Lo-skew 1->0)
            rtt = int(round(rs * ck.get('rpin.s', cg.get('rpin.s', 0.50))))
            rct = fx._pin_inv(rtt, ck.get('rin0t.pf', cg.get('rin0t.pf', 0.80)))
            rcn = fx._pin_inv(rs - rtt, ck.get('rin0n.pf', cg.get('rin0n.pf', 0.20)))
            rc1 = fx._inv(ck, 'rin1') if 'lin1.wn' in ck or not is_lo else fx._inv(cg, 'rin1')
            d.add(rcn, [f"A{k}"], f"rnA{k}"); d.add(rct, [f"A{k}"], f"rmA{k}"); d.add(rc1, [f"rmA{k}"], f"rtA{k}")
            d.in_cells += [rcn, rct, rc1]
        else:
            tt = int(round(tot * ck['pin.s']))
            ct = fx._pin_inv(tt, ck['in0t.pf']); cn = fx._pin_inv(tot - tt, ck['in0n.pf']); c1 = fx._inv(ck, 'in1')
            d.add(cn, [f"A{k}"], f"nA{k}"); d.add(ct, [f"A{k}"], f"mA{k}"); d.add(c1, [f"mA{k}"], f"tA{k}")
            d.in_cells += [cn, ct, c1]

    lines_s = {}; lines_r = {}; r_l0_nets = {}
    for G, pairs in (('P', ((7, 6), (5, 4))), ('Q', ((3, 2), (1, 0)))):
        cg = xb.sub(cfg, 'q') if (sepq and G == 'Q') else cfg
        # Optional R-tree predecode first so its outputs R{i}_l0 feed S-tree's ShareNandArm or NY/NZ!
        if dp:
            r2 = {0: row_cells.PinNand2Sym(cg['rd2.wp'], cg['rd2.wn'], f"R{G}0"),
                  1: row_cells.PinNand2(cg['rd2.wp'], cg['rd2.wp'], cg['rd2.wn'], cg['rd2.wn'], f"R{G}m"),
                  3: row_cells.PinNand2Sym(cg['rd2.wp'], cg['rd2.wn'], f"R{G}3")}
            r4 = ShareNorNoZ(cg['rf4.wn'], cg['rf4.wn'], cg['rf4.wp'], cg['rf4.wp'], f"R4{G}")
            pre += list(r2.values()) + [r4]
            rdn = {}
            for hi, lo in pairs:
                rdn[(hi, 0)] = d.add(r2[0], [f"rnA{hi}", f"rnA{lo}"], f"RD{hi}{lo}n0")
                rdn[(hi, 1)] = d.add(r2[1], [f"rtA{lo}", f"rnA{hi}"], f"RD{hi}{lo}n1")
                rdn[(hi, 2)] = d.add(r2[1], [f"rtA{hi}", f"rnA{lo}"], f"RD{hi}{lo}n2")
                rdn[(hi, 3)] = d.add(r2[3], [f"rtA{hi}", f"rtA{lo}"], f"RD{hi}{lo}n3")
            ph, pl = pairs[0], pairs[1]
            for i in range(16):
                r_l0_nets[(G, i)] = d.add(r4, [rdn[(ph[0], i>>2)], rdn[(pl[0], i&3)]], f"R{G}{i}_l0")
        # S-tree N4 (optional L-pair E2 override if sepl=1!)
        sepl = int(cfg.get('sepl', 0))
        no_e2s = int(cfg.get('no_e2share', 0))
        if no_e2s:
            def mk_e2_pair(c_g, lbl):
                return {
                    0: ShareNorNoZ(c_g['e2_0.wn'], c_g.get('e2_0.wnb', c_g['e2_0.wn']), c_g['e2_0.ws']/2.0, c_g['e2_0.wq'], f"E2{lbl}0"),
                    1: ShareNorNoZ(c_g['e2_1.wn'], c_g.get('e2_1.wnb', c_g['e2_1.wn']), c_g['e2_1.ws']/2.0, c_g['e2_1.wq'], f"E2{lbl}1"),
                }
            c2h = mk_e2_pair(cg, f"{G}H"); pre += list(c2h.values())
            c2l = mk_e2_pair(xb.sub(cg, 'l'), f"{G}L") if sepl else c2h
            if sepl: pre += list(c2l.values())
            dn = {}
            for p_idx, (hi, lo) in enumerate(pairs):
                c2 = c2h if p_idx == 0 else c2l
                dn[(hi, 0)] = d.add(c2[0], [f"tA{hi}", f"tA{lo}"], f"D{hi}{lo}n0")
                dn[(hi, 1)] = d.add(c2[0], [f"nA{lo}", f"tA{hi}"], f"D{hi}{lo}n1")  # fast nA_lo on VDD-side, slow tA_hi on out-side!
                dn[(hi, 2)] = d.add(c2[1], [f"nA{hi}", f"tA{lo}"], f"D{hi}{lo}n2")  # fast nA_hi on VDD-side, slow tA_lo on out-side!
                dn[(hi, 3)] = d.add(c2[1], [f"nA{hi}", f"nA{lo}"], f"D{hi}{lo}n3")
        else:
            c2h = {ch: xb.ShareNorD(cg[f'e2_{ch}.wn'], cg[f'e2_{ch}.ws']/2.0, cg[f'e2_{ch}.wq'], f"E2{G}H{ch}", wnb=cg.get(f'e2_{ch}.wnb')) for ch in (0, 1)}
            pre += list(c2h.values())
            if sepl:
                cl_g = xb.sub(cg, 'l')
                c2l = {ch: xb.ShareNorD(cl_g[f'e2_{ch}.wn'], cl_g[f'e2_{ch}.ws']/2.0, cl_g[f'e2_{ch}.wq'], f"E2{G}L{ch}", wnb=cl_g.get(f'e2_{ch}.wnb')) for ch in (0, 1)}
                pre += list(c2l.values())
            else:
                c2l = c2h
            dn = {}
            for p_idx, (hi, lo) in enumerate(pairs):
                c2 = c2h if p_idx == 0 else c2l
                for m in range(4):
                    ch, cl = m >> 1, m & 1
                    lh = f"tA{hi}" if ch == 0 else f"nA{hi}"
                    ll = f"tA{lo}" if cl == 0 else f"nA{lo}"
                    dn[(hi, m)] = d.add(c2[ch], [lh, ll, f"Y{G}{hi}_{ch}"], f"D{hi}{lo}n{m}")
        ph, pl = pairs[0], pairs[1]
        use_ext = bool(dp and cg.get('f4.rext', 0) > 0)
        c4 = ShareNandArm(cg, G, has_ext=use_ext); pre.append(c4)
        ins4 = [dn[(ph[0], a)] for a in range(4)] + [dn[(pl[0], b)] for b in range(4)]
        if use_ext: ins4 += [r_l0_nets[(G, i)] for i in range(16)]
        d.add(c4, ins4, " ".join(f"{G}{i}" for i in range(16)))
        if dp and cg.get('ras.w', 0) > 0:
            cra = Psw(cg['ras.w']); pre.append(cra)
            for i in range(16): d.add(cra, [f"{G}{i}"], f"R{G}{i}_l0")
        if dp and G == 'Q' and int(cfg.get('dp_qr', 1)) and not (int(cfg.get('src_rail', 0)) or int(cfg.get('src_q', 0))):
            split_q = int(cfg.get('split_q', 0))
            if int(cfg.get('fl_q', 0)):
                cfl = FootLatch(cg, 'Q'); pre.append(cfl)
                for i in range(16):
                    lines_s[(G, i)] = f"{G}{i}"
                    lines_r[('QZ', i)] = d.add(cfl, [r_l0_nets[(G, i)], f"{G}{i}"], f"FQ{i}")
                    # fl_row: rows take the latch output F directly (static WL pull-down + per-row armed footer nzr), no VZ rail
                    lines_r[(G, i)] = lines_r[('QZ', i)] if int(cfg.get('fl_row', 0)) else f"{G}{i}"
            lnr_q = fx._inv(cg, 'rlnq')
            if not int(cfg.get('fl_q', 0)): pre.append(lnr_q)
            for i in range(16 if not int(cfg.get('fl_q', 0)) else 0):
                lines_s[(G, i)] = f"{G}{i}"
                qr = d.add(lnr_q, [r_l0_nets[(G, i)]], f"QR{i}")
                lines_r[('QZ', i)] = qr
                lines_r[(G, i)] = qr if split_q else f"{G}{i}"
        elif dp and G == 'P' and int(cfg.get('dp_pr', 0)) and not (int(cfg.get('src_rail', 0)) or int(cfg.get('src_p', 0))):
            split_p = int(cfg.get('split_p', 0))
            if int(cfg.get('fl_p', 0)):
                cflp = FootLatch(cfg, 'P'); pre.append(cflp)
                for i in range(16):
                    lines_s[(G, i)] = f"{G}{i}"
                    lines_r[('PY', i)] = d.add(cflp, [r_l0_nets[(G, i)], f"{G}{i}"], f"FP{i}")
                    lines_r[(G, i)] = f"{G}{i}"
            lnr_p = fx._inv(cfg, 'rlnp')
            if not int(cfg.get('fl_p', 0)): pre.append(lnr_p)
            for i in range(16 if not int(cfg.get('fl_p', 0)) else 0):
                lines_s[(G, i)] = f"{G}{i}"
                pr = d.add(lnr_p, [r_l0_nets[(G, i)]], f"PR{i}")
                lines_r[('PY', i)] = pr
                lines_r[(G, i)] = pr if split_p else f"{G}{i}"
        else:
            for i in range(16):
                lines_s[(G, i)] = f"{G}{i}"; lines_r[(G, i)] = f"{G}{i}"

    rc = row_cells.RowArmSplit(cfg)
    grp = int(cfg.get('grp', 4)); ygrp = int(cfg.get('ygrp', 16))
    srcp = int(cfg.get('src_rail', 0)) or int(cfg.get('src_p', 0))
    srcq = int(cfg.get('src_rail', 0)) or int(cfg.get('src_q', 0))
    # source-coupled armed rails: the armed pull-downs of P group i discharge into the R-tree 4->16 NOR output RP{i}_l0
    # (high while i is selected, pulled low by the NOR's NMOS on deselect); Q side into RQ{j}_l0. No footer switch ->
    # the row cell's gate signals are only P_i, Q_j and its own state G.
    if srcp: vy = lambda r: r_l0_nets[('P', r >> 4)]
    else:
        if int(cfg.get('atd', 0)):
            # ATD rail: every P-group rail VY{hi} = INV(global buffered address-transition pulse): low during the pulse.
            atdb = build_atd(d, cfg, pre)
            cy = fx.Cell("INV", cfg.get('ny.w', 8.0), cfg.get('nyp.w', 1.0)); pre.append(cy)
            for hi in range(16): d.add(cy, [atdb], f"VY{hi}")
        elif cfg.get('ny.w', 0) > 0:
            # rail_inv=1: the P-group rail VY is the OUTPUT of an inverter (NMOS ny.w = the old footer, + PMOS nyp.w pull-up),
            # i.e. a controlled rail driven by its own INV gate; rows only touch it with transistor sources.
            cy = fx.Cell("INV", cfg['ny.w'], cfg.get('nyp.w', 1.0)) if int(cfg.get('rail_inv', 0)) else xb.Nsw(cfg['ny.w']); pre.append(cy)
            for hi in range(16): d.add(cy, [lines_r.get(('PY', hi), lines_r[('P', hi)])], f"VY{hi}")
        vy = lambda r: f"VY{r // ygrp}"
    if srcq: vz = lambda r: r_l0_nets[('Q', r & 15)]
    else:
        if cfg.get('nz.w', 0) > 0:
            cz = fx.Cell("INV", cfg['nz.w'], cfg.get('nzp.w', 1.0)) if int(cfg.get('rail_inv', 0)) else xb.Nsw(cfg['nz.w']); pre.append(cz)
            for j in range(16): d.add(cz, [lines_r.get(('QZ', j), lines_r[('Q', j)])], f"VZ{j}_0")
        vz = lambda r: f"VZ{r & 15}_0"
    for r in range(256):
        hi, lo = r >> 4, r & 15
        d.add(rc, [lines_s[('P', hi)], lines_r[('P', hi)], lines_s[('Q', lo)], lines_r[('Q', lo)],
                   f"X{r // grp}", vy(r) if (rc.aa > 0 or rc.ay > 0) else 'VSS', vz(r) if (rc.az > 0 and rc.nzr == 0) else 'VSS'], f"WL{r}")
    d.row_cells = [rc]; d.pre_cells = d.in_cells + pre
    d.mf_nm = int(cfg.get('mf_nm', 0)); d.cfg_ = cfg
    return d

split_mf = row_cells.split_mf
def audit(d):
    """row_cells.audit + honest row width: +16 vertical tracks for the Q-side armed rails (one per Q line, full height)
    and +16 tracks for the P-group rail or its footer gate PR_p (driven from the predecoder, runs up to its group)."""
    a = row_cells.audit(d); rc = d.row_cells[0]
    c = getattr(d, 'cfg_', {}); lgp = int(c.get('dp_pr', 0)) == 0 and c.get('ny.w', 0) > 0 and not int(c.get('rail_inv', 0))
    on = os.environ.get('TRACKS', '1') == '1'
    tracks = ((16 if (rc.az > 0 and rc.nzr == 0) else 0) + ((1 if lgp else 16) if rc.aa > 0 else 0)) if on else 0
    extra = (c.get('ny.w', 0) / 16.0) if (on and lgp and rc.aa > 0) else 0.0
    a['row_w'] = round(a['row_w'] + 0.28 * tracks + extra + float(os.environ.get('XMARGIN', '0')), 3); a['tracks'] = tracks; a['lg'] = int(lgp)
    a['errs'] = [e for e in a['errs'] if not e.startswith('row width')]
    if a['row_w'] > 30.0: a['errs'].append(f"row width {a['row_w']}")
    a['ok'] = not a['errs']
    return a
