#!/usr/bin/env python3
"""row_cells.py -- Flexible modular exploration builder on top of exact-symmetry reduction (reduced.py).
Tests combinations that previous searches skipped:
1. Per-code 2->4 NAND2 sizing + optional direct A[k] bypass on d2_3 and/or d2_m (0-stage tA!).
2. Select/Reset split rails at ln0 (ln0s lo-skew for PMOS pullup, ln0r hi-skew for NMOS pulldown) — without overloading P_l0!
3. FA0-style tiny keepers on select path + clean non-armed/direct 4->16 vs armed 4->16 + ygrp/zgrp granularity (2,4,8,16).
4. Optional multi-finger splitting (mf_nm) for layout/BSIM4 rgatemod=1 characterization.
5. Also includes 5+3 and Z0-LS (NAND2-LS + Hi-skew WL INV) variants.
"""
import sys, re, json, math, os
from pathlib import Path
for _p in ('../../05_scripts/arch', '../../05_scripts/layout', '../../05_scripts/verify'):
    if _p not in sys.path: sys.path.insert(0, _p)
import fx, xb, xf
fx.WORK = Path('/tmp/dec_work')
fx.DECKS = fx.WORK / 'decks'
fx.DECKS.mkdir(parents=True, exist_ok=True)
L = '50n'
nm = fx.nm

def M(n, d, g, s, b, typ, w):
    return f"M{n} {d} {g} {s} {b} {typ} w={w}n l={L}"

class PinNand2:
    """Flexible asymmetric NAND2 with optional per-pin keeper PMOS (wpa, wpb) and tapered stack (wt=out side, wb=rail side)."""
    def __init__(s, wpa, wpb, wt, wb, tag):
        s.kind = 'NAND2A'
        s.wpa, s.wpb, s.wt, s.wb = nm(wpa), nm(wpb), nm(wt), nm(wb)
        s.name = f"N2A_{tag}_{s.wpa}_{s.wpb}_{s.wt}_{s.wb}"
    def nin(s): return 2
    def widths(s): return [s.wpa, s.wpb, s.wt, s.wb]
    def pin_w(s): return [s.wpa + s.wt, s.wpb + s.wb]
    def lay_w(s): return (s.wpa + s.wpb + max(s.wt, s.wb)) / 1000 + 0.71
    def subckt(s):
        return "\n".join([
            f".subckt {s.name} A B Y VDD VSS",
            M(1, 'Y', 'A', 'VDD', 'VDD', 'PMOS_VTG', s.wpa),
            M(2, 'Y', 'B', 'VDD', 'VDD', 'PMOS_VTG', s.wpb),
            M(3, 'Y', 'A', 'n0', 'VSS', 'NMOS_VTG', s.wt),
            M(4, 'n0', 'B', 'VSS', 'VSS', 'NMOS_VTG', s.wb),
            ".ends"
        ])

class PinNand2Sym:
    """Symmetric NAND2 with independent total NMOS w_n and total PMOS w_p per pin."""
    def __init__(s, wp, wn, tag):
        s.kind = 'NAND2S'
        s.wp, s.wn = nm(wp), nm(wn)
        s.hn = max(100, s.wn // 2)
        s.name = f"N2S_{tag}_{s.wp}_{s.hn}"
    def nin(s): return 2
    def widths(s): return [s.wp, s.wp, s.hn, s.hn, s.hn, s.hn]
    def pin_w(s): return [s.wp + 2 * s.hn, s.wp + 2 * s.hn]
    def lay_w(s): return (2 * s.wp + 2 * s.hn) / 1000 + 1.31
    def subckt(s):
        return "\n".join([
            f".subckt {s.name} A B Y VDD VSS",
            M(1, 'Y', 'A', 'VDD', 'VDD', 'PMOS_VTG', s.wp),
            M(2, 'Y', 'B', 'VDD', 'VDD', 'PMOS_VTG', s.wp),
            M(3, 'Y', 'A', 'n0', 'VSS', 'NMOS_VTG', s.hn),
            M(4, 'n0', 'B', 'VSS', 'VSS', 'NMOS_VTG', s.hn),
            M(5, 'Y', 'B', 'n1', 'VSS', 'NMOS_VTG', s.hn),
            M(6, 'n1', 'A', 'VSS', 'VSS', 'NMOS_VTG', s.hn),
            ".ends"
        ])

class D4Hybrid:
    """4->16 NOR2-LS with selectable direct pulldown (wna/wnb) and/or optional armed pulldown (ai/gh/gl)."""
    def __init__(s, cg, tag, pfx='f4.'):
        s.kind = 'D4H'
        g = lambda k, d=0.0: nm(cg.get(pfx + k, d))
        s.s, s.q = g('s'), g('q')
        s.wna = g('wna', cg.get(pfx + 'k', 0.15))
        s.wnb = g('wnb', cg.get(pfx + 'k', 0.15))
        s.ai, s.gh, s.gl = g('ai', 0.0), g('gh', 0.0), g('gl', 0.0)
        s.i1n, s.i1p, s.i2n, s.i2p = g('i1n', 0.12), g('i1p', 0.12), g('i2n', 0.6), g('i2p', 0.9)
        s.name = f"D4H_{tag}_" + "_".join(map(str, (s.s, s.q, s.wna, s.wnb, s.ai, s.gh, s.gl, s.i1n, s.i1p, s.i2n, s.i2p)))
    def widths(s):
        return [w for w in (s.s, s.q, s.wna, s.wnb, s.ai, s.gh, s.gl, s.i1n, s.i1p, s.i2n, s.i2p) if w > 0]
    def pin_w(s):
        h = s.s + s.gh + 4 * s.wna
        l = 4 * s.q + s.gl + 4 * s.wnb
        return [h] * 4 + [l] * 4
    def lay_w(s): return 0
    def subckt(s):
        o = [f".subckt {s.name} H0 H1 H2 H3 L0 L1 L2 L3 " + " ".join(f"O{i}" for i in range(16)) + " VDD VSS"]
        n = 0
        for a in range(4):
            n += 1; o.append(M(n, f"Z{a}", f"H{a}", 'VDD', 'VDD', 'PMOS_VTG', s.s))
            if s.ai > 0 and s.gh > 0:
                n += 1; o.append(M(n, f"VGH{a}", f"H{a}", 'VSS', 'VSS', 'NMOS_VTG', s.gh))
        for b in range(4):
            if s.ai > 0 and s.gl > 0:
                n += 1; o.append(M(n, f"VGL{b}", f"L{b}", 'VSS', 'VSS', 'NMOS_VTG', s.gl))
        for i in range(16):
            a, b = i >> 2, i & 3; O = f"O{i}"
            o.append(M(n+1, O, f"L{b}", f"Z{a}", 'VDD', 'PMOS_VTG', s.q))
            o.append(M(n+2, O, f"H{a}", 'VSS', 'VSS', 'NMOS_VTG', s.wna))
            o.append(M(n+3, O, f"L{b}", 'VSS', 'VSS', 'NMOS_VTG', s.wnb))
            n += 3
            if s.ai > 0:
                o += [M(n+1, f"h1_{i}", O, 'VDD', 'VDD', 'PMOS_VTG', s.i1p),
                      M(n+2, f"h1_{i}", O, 'VSS', 'VSS', 'NMOS_VTG', s.i1n),
                      M(n+3, f"G_{i}", f"h1_{i}", 'VDD', 'VDD', 'PMOS_VTG', s.i2p),
                      M(n+4, f"G_{i}", f"h1_{i}", 'VSS', 'VSS', 'NMOS_VTG', s.i2n)]
                n += 4
                if s.gh > 0: n += 1; o.append(M(n, O, f"G_{i}", f"VGH{a}", 'VSS', 'NMOS_VTG', s.ai))
                if s.gl > 0: n += 1; o.append(M(n, O, f"G_{i}", f"VGL{b}", 'VSS', 'NMOS_VTG', s.ai))
        return "\n".join(o + [".ends"])

class RowArmSplit:
    """Row NOR2-LS with optional separate Select/Reset rails (PS/PR, QS/QR) + optional self-armed Y/Z pulldowns."""
    def __init__(s, cfg):
        s.kind = 'ROWAS'
        g = lambda k, d=0.0: nm(cfg.get(k, d))
        s.wn = g('row0.wn', 0.2)
        s.wnb = g('row0.wnb', cfg.get('row0.wn', 0.2))
        s.ws = g('rs.w')
        s.wq = g('rq.w')
        s.wd = g('rdis', 0.0)
        s.aa = g('aa.w', 0.0)
        s.az = g('az.w', 0.0)
        s.ay = g('ay.w', 0.0)
        s.i1n, s.i1p = g('ai1.wn', 0.1), g('ai1.wp', 0.1)
        s.i2n, s.i2p = g('ai2.wn', 0.6), g('ai2.wp', 0.9)
        s.split_p = int(cfg.get('split_p', 0))
        s.split_q = int(cfg.get('split_q', 0))
        s.nzr = g('nzr.w', 0.0)      # qloc: per-row Q footer (az source -> zq -> NMOS gated by the Q line -> VSS), no shared VZ rail
        s.name = "ROWAS_" + "_".join(map(str, (s.split_p, s.split_q, s.wn, s.wnb, s.ws, s.wq, s.wd, s.aa, s.az, s.ay, s.i1n, s.i1p, s.i2n, s.i2p, s.nzr)))
    def nin(s): return 5
    def widths(s):
        return [w for w in (s.wn, s.wnb, s.ws, s.wq, s.wd, s.aa, s.az, s.ay, s.i1n, s.i1p, s.i2n, s.i2p, s.nzr) if w > 0]
    def pin_w(s):
        # ports: PS PR QS QR X Y Z WL
        if s.split_p and s.split_q:
            return [s.ws + s.wd, s.wn + s.ay, s.wq, s.wnb, 0, 0, 0]
        elif s.split_p:
            return [s.ws + s.wd, s.wn + s.ay, s.wnb + s.wq, 0, 0, 0, 0]
        return [s.wn + s.ws + s.wd + s.ay, 0, s.wnb + s.wq, 0, 0, 0, 0]
    def lay_w(s):
        # 9.760 + 0.28 + lay_w + 0.308: subtract 0.28 overlap if needed; extra M4 tracks only for split_p/q (0.28 * 16 each if unshared)
        # Note: in S4, 32 rails take 8.96 um inside 9.760; split_p adds 16 tracks = +4.48 um. Row cell can fold up to 3 poly rows in layout,
        # here use single-row width check for consistency with xb/splitrails.
        extra_tr = (16 if s.split_p else 0) * 0.28 + (16 if s.split_q else 0) * 0.28
        return sum(s.widths()) / 1000 + 1.31 + 0.355 * 2 + 0.6 * (2 if (s.aa or s.az) else 0) + extra_tr
    def subckt(s):
        # ports: PS PR QS QR X Y Z WL VDD VSS
        o = [f".subckt {s.name} PS PR QS QR X Y Z WL VDD VSS"]
        o.append(M(1, 'WL', 'PR', 'VSS', 'VSS', 'NMOS_VTG', s.wn))
        o.append(M(2, 'WL', 'QR', 'VSS', 'VSS', 'NMOS_VTG', s.wnb))
        o.append(M(3, 'WL', 'QS', 'X', 'VDD', 'PMOS_VTG', s.wq))
        n = 3
        if s.ws > 0: n += 1; o.append(M(n, 'X', 'PS', 'VDD', 'VDD', 'PMOS_VTG', s.ws))
        if s.wd > 0: n += 1; o.append(M(n, 'X', 'PS', 'VSS', 'VSS', 'NMOS_VTG', s.wd))
        if s.aa > 0 or s.az > 0:
            o += [M(n+1, 'g1', 'WL', 'VDD', 'VDD', 'PMOS_VTG', s.i1p),
                  M(n+2, 'g1', 'WL', 'VSS', 'VSS', 'NMOS_VTG', s.i1n),
                  M(n+3, 'G', 'g1', 'VDD', 'VDD', 'PMOS_VTG', s.i2p),
                  M(n+4, 'G', 'g1', 'VSS', 'VSS', 'NMOS_VTG', s.i2n)]
            n += 4
        if s.aa > 0: n += 1; o.append(M(n, 'WL', 'G', 'Y', 'VSS', 'NMOS_VTG', s.aa))
        if s.az > 0 and s.nzr > 0:
            n += 1; o.append(M(n, 'WL', 'G', 'zq', 'VSS', 'NMOS_VTG', s.az)); n += 1; o.append(M(n, 'zq', 'QR', 'VSS', 'VSS', 'NMOS_VTG', s.nzr))
        elif s.az > 0: n += 1; o.append(M(n, 'WL', 'G', 'Z', 'VSS', 'NMOS_VTG', s.az))
        if s.ay > 0: n += 1; o.append(M(n, 'Y', 'PR', 'VSS', 'VSS', 'NMOS_VTG', s.ay))
        return "\n".join(o + [".ends"])

def split_mf(net, max_w_nm=500):
    if not max_w_nm: return net
    out = []
    for line in net.splitlines():
        if line.startswith('M') and 'l=50n' in line:
            m = re.search(r'\bw=(\d+)n\b', line)
            if m and int(m.group(1)) > max_w_nm:
                w = int(m.group(1))
                k = max(2, (w + max_w_nm - 1) // max_w_nm)
                bw, rem = divmod(w, k)
                toks = line.split()
                for idx in range(k):
                    wi = bw + (1 if idx < rem else 0)
                    nt = list(toks); nt[0] = f"{toks[0]}_{idx}"
                    out.append(re.sub(r'\bw=\d+n\b', f'w={wi}n', ' '.join(nt)))
                continue
        out.append(line)
    return "\n".join(out)

def build(cfg, name='D'):
    d = fx.Design(name)
    tot = nm(cfg.get('pin.tot', 5.0))
    sepq = int(cfg.get('sepq', 0))
    d2_dir = int(cfg.get('d2_dir', 0))   # 1: direct A on d2_m and d2_3; 2: direct A on d2_3 only!
    d.in_cells = []
    # Compute direct pin widths if d2_dir > 0
    for k in range(8):
        cg = xb.sub(cfg, 'q') if (sepq and k < 4) else cfg
        dir_w = 0
        if d2_dir == 1:
            # 1 code d2_m (pin A: d2m.wt + d2m.wpa) + 1 code d2_3
            w3 = (nm(cg['d23.wp']) + nm(cg['d23.wn'])) if 'd23.wp' in cg else (nm(cg['d23.wt']) + nm(cg['d23.wpa']))
            dir_w = nm(cg['d2m.wt']) + nm(cg['d2m.wpa']) + w3
        elif d2_dir == 2:
            dir_w = (nm(cg['d23.wp']) + nm(cg['d23.wn'])) if 'd23.wp' in cg else (nm(cg['d23.wt']) + nm(cg['d23.wpa']))
        rem = tot - dir_w
        if d2_dir == 1:
            c_n = fx._pin_inv(rem, cg['in0n.pf'])
            d.add(c_n, [f"A{k}"], f"nA{k}")
            d.in_cells.append(c_n)
        else:
            tt = int(round(rem * cg['pin.s']))
            c_t = fx._pin_inv(tt, cg['in0t.pf'])
            c_n = fx._pin_inv(rem - tt, cg['in0n.pf'])
            c_in1 = fx._inv(cg, 'in1')
            d.add(c_n, [f"A{k}"], f"nA{k}")
            d.add(c_t, [f"A{k}"], f"mA{k}")
            d.add(c_in1, [f"mA{k}"], f"tA{k}")
            d.in_cells += [c_n, c_t, c_in1]
    pre = []; lines_s = {}; lines_r = {}
    for G, pairs in (('P', ((7, 6), (5, 4))), ('Q', ((3, 2), (1, 0)))):
        cg = xb.sub(cfg, 'q') if (sepq and G == 'Q') else cfg
        c2_0 = PinNand2Sym(cg['d20.wp'], cg['d20.wn'], f"{G}0")
        c2_m = PinNand2(cg['d2m.wpa'], cg['d2m.wpb'], cg['d2m.wt'], cg['d2m.wb'], f"{G}m")
        c2_3 = PinNand2Sym(cg['d23.wp'], cg['d23.wn'], f"{G}3") if 'd23.wp' in cg else PinNand2(cg['d23.wpa'], cg['d23.wpa'], cg['d23.wt'], cg['d23.wt'], f"{G}3")
        pre += [c2_0, c2_m, c2_3]
        dn = {}
        T_m = lambda k: f"A{k}" if d2_dir == 1 else f"tA{k}"
        T_3 = lambda k: f"A{k}" if d2_dir in (1, 2) else f"tA{k}"
        for hi, lo in pairs:
            dn[(hi, 0)] = d.add(c2_0, [f"nA{hi}", f"nA{lo}"], f"D{hi}{lo}n0")
            dn[(hi, 1)] = d.add(c2_m, [T_m(lo), f"nA{hi}"], f"D{hi}{lo}n1")
            dn[(hi, 2)] = d.add(c2_m, [T_m(hi), f"nA{lo}"], f"D{hi}{lo}n2")
            dn[(hi, 3)] = d.add(c2_3, [T_3(hi), T_3(lo)], f"D{hi}{lo}n3")
        do_split = int(cfg.get('split_p', 0)) if G == 'P' else int(cfg.get('split_q', 0))
        do_416 = int(cfg.get('split416', 0)) if G == 'P' else int(cfg.get('qsplit416', 0))
        ph, pl = pairs[0], pairs[1]
        if do_split and do_416:
            c4s = D4Hybrid(cg, G + 'S', 'f4.'); c4r = D4Hybrid(cg, G + 'R', 'f4r.')
            lns = fx._inv(cg, 'lns'); lnr = fx._inv(cg, 'lnr')
            pre += [c4s, c4r, lns, lnr]
            d.add(c4s, [dn[(ph[0], a)] for a in range(4)] + [dn[(pl[0], b)] for b in range(4)], " ".join(f"{G}S{i}_l0" for i in range(16)))
            d.add(c4r, [dn[(ph[0], a)] for a in range(4)] + [dn[(pl[0], b)] for b in range(4)], " ".join(f"{G}R{i}_l0" for i in range(16)))
            for i in range(16):
                lines_s[(G, i)] = d.add(lns, [f"{G}S{i}_l0"], f"{G}S{i}")
                lines_r[(G, i)] = d.add(lnr, [f"{G}R{i}_l0"], f"{G}R{i}")
        else:
            c4 = D4Hybrid(cg, G); pre.append(c4)
            d.add(c4, [dn[(ph[0], a)] for a in range(4)] + [dn[(pl[0], b)] for b in range(4)], " ".join(f"{G}{i}_l0" for i in range(16)))
            if do_split:
                lns = fx._inv(cg, 'lns'); lnr = fx._inv(cg, 'lnr'); pre += [lns, lnr]
                for i in range(16):
                    lines_s[(G, i)] = d.add(lns, [f"{G}{i}_l0"], f"{G}S{i}")
                    lines_r[(G, i)] = d.add(lnr, [f"{G}{i}_l0"], f"{G}R{i}")
            else:
                ln = fx._inv(cg, 'ln0'); pre.append(ln)
                for i in range(16):
                    nd = d.add(ln, [f"{G}{i}_l0"], f"{G}{i}")
                    lines_s[(G, i)] = nd; lines_r[(G, i)] = nd
    # Rows
    rc = RowArmSplit(cfg)
    grp = int(cfg.get('grp', 4)); ygrp = int(cfg.get('ygrp', 4)); zgrp = int(cfg.get('zgrp', 16))
    if cfg.get('nz.w', 0) > 0:
        cz = xb.Nsw(cfg['nz.w']); pre.append(cz)
        for j in range(16):
            for zb in range(0, 16, zgrp):
                d.add(cz, [lines_r[('Q', j)]], f"VZ{j}_{zb}")
    for r in range(256):
        hi, lo = r >> 4, r & 15
        d.add(rc, [lines_s[('P', hi)], lines_r[('P', hi)], lines_s[('Q', lo)], lines_r[('Q', lo)],
                   f"X{r // grp}", f"VY{r // ygrp}", f"VZ{lo}_{hi // zgrp * zgrp}"], f"WL{r}")
    d.row_cells = [rc]; d.pre_cells = d.in_cells + pre
    d.mf_nm = int(cfg.get('mf_nm', 0))
    return d

def audit(d):
    errs = []
    # Exact pin load from netlist directly for total accuracy!
    net = d.netlist()
    # sum widths per A{k} gate from flattened modules
    import sys
    import reduced
    fets = reduced.flatten(net)
    pins = {}
    mw = 1e9
    for (dr, gt, sr, bd), sizing in fets:
        if '83u' in sizing: continue
        m = re.search(r'w=(\d+)n', ' '.join(sizing))
        if m:
            w = int(m.group(1))
            mw = min(mw, w)
            if gt.startswith('A') and len(gt) == 2 and gt[1].isdigit():
                pins[gt] = pins.get(gt, 0) + w
    pvals = sorted(pins.get(f"A{k}", 0) for k in range(8))
    if mw < 100: errs.append(f"W<100nm ({mw})")
    if pvals[0] < 3000 or pvals[-1] > 5000: errs.append(f"pin width sum {pvals}")
    row_w = round(9.760 + 0.28 + d.row_cells[0].lay_w() + 0.308, 3)
    if row_w > 30.0: errs.append(f"row width {row_w}")
    return dict(ok=not errs, errs=errs, min_w=mw, pin=pvals, row_w=row_w)
