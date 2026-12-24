#!/usr/bin/env python3
"""n74_hyb.py -- Combined "n71 Unified-Pin Rise + n69 AOI21 FootLatch Fall" hybrid decoder.

Supports three front-end R-tree extraction modes via cfg['rmode']:
  - 'mini_rtree' : Minimal R-tree pin share (dp.s / qdp.s ~ 0.14..0.29) + E2 S-tree (generalizes n69/n73_fl).
  - 'shared_lit' : 100% of 5.0um pin goes to S-tree in0n/in0t; R-tree shares literals (nA, tA or rin1(mA)).
  - 's_tap'      : 100% of 5.0um pin goes to S-tree E2; R{G}_l0 tapped from D via lean R4b(NAND2)->INV.

Fall / rail control:
  - Q-side: n69 AOI21 FootLatch (fl_q=1, qfl.*) -> VZ = INV(FQ), plus R-gated f4.rext.
  - P-side: selectable AOI21 FootLatch (fl_p=1, dp_pr=1, fl.*) -> VY = INV(FP) OR direct P -> VY (fl_p=0).
  - Expanded RowArmSplit(cfg) (TRACKS=0 XMARGIN=0.9 bbox <= 30.0 um).
"""
import os
import sys

for _p in ('../../05_scripts/arch', '../../05_scripts/layout', '../../05_scripts/verify'):
    if _p not in sys.path: sys.path.insert(0, _p)

import fx
import xb
import row_cells
import n69

nm = fx.nm
split_mf = row_cells.split_mf


def _pin_inv_safe(tot_nm, pf, min_w=100):
    wp = max(min_w, min(tot_nm - min_w, int(round(tot_nm * pf))))
    return fx.Cell("INV", (tot_nm - wp) / 1000.0, wp / 1000.0)


class FootNor:
    """NAND/NOR/INV-only footer control: ports R S Z VDD VSS (Z = rail VZ/VY)"""
    def __init__(s, cg, tag, nz_w, nzp_w):
        g = lambda k, d: n69.nm(cg.get(k, d))
        s.wp, s.wn = g('fl.wp', 8.0), g('fl.wn', 2.0)
        s.sbn, s.sbp = g('fl.sbn', 0.3), g('fl.sbp', 0.6)
        s.s2n, s.s2p = g('fln.s2n', 0.6), g('fln.s2p', 1.2)
        s.dn, s.dp = g('fl.dn', 0.15), g('fl.dp', 0.3)
        s.zn = n69.nm(nz_w); s.sn = g('fln.sn', 2.0); s.pp = g('fln.pp', 2.0 * nzp_w)
        s.nd = int(cg.get('fl.nd', 5)) | 1
        s.kind = 'FLATCH'
        s.name = f"FN_{tag}_" + "_".join(map(str, (s.wp, s.wn, s.sbn, s.sbp, s.s2n, s.s2p, s.dn, s.dp, s.zn, s.sn, s.pp, s.nd)))
    def nin(s): return 2
    def widths(s): return [s.wp, s.wp, s.wn, s.wn, s.sbn, s.sbp, s.s2n, s.s2p, s.dn, s.dp, s.zn, s.sn, s.pp, s.pp]
    def pin_w(s): return [s.wp + s.wn + s.dn + s.dp, s.sbn + s.sbp]
    def lay_w(s): return max(s.wp, s.wn, s.zn) / 1000 + 1.2
    def subckt(s):
        M = n69.M
        o = [f".subckt {s.name} R S Z VDD VSS"]
        o += [M(1, 'sb', 'S', 'VDD', 'VDD', 'PMOS_VTG', s.sbp), M(2, 'sb', 'S', 'VSS', 'VSS', 'NMOS_VTG', s.sbn),
              M(3, 's2', 'sb', 'VDD', 'VDD', 'PMOS_VTG', s.s2p), M(4, 's2', 'sb', 'VSS', 'VSS', 'NMOS_VTG', s.s2n)]
        prev, n = 'R', 4
        for k in range(s.nd):
            out = 'xd' if k == s.nd - 1 else f'x{k}'
            o += [M(n+1, out, prev, 'VDD', 'VDD', 'PMOS_VTG', s.dp), M(n+2, out, prev, 'VSS', 'VSS', 'NMOS_VTG', s.dn)]
            n += 2; prev = out
        # N = NOR2(R, xd)
        o += [M(n+1, 'pu', 'xd', 'VDD', 'VDD', 'PMOS_VTG', s.wp), M(n+2, 'N', 'R', 'pu', 'VDD', 'PMOS_VTG', s.wp),
              M(n+3, 'N', 'R', 'VSS', 'VSS', 'NMOS_VTG', s.wn), M(n+4, 'N', 'xd', 'VSS', 'VSS', 'NMOS_VTG', s.wn)]
        # Z = NOR2(s2, N)
        o += [M(n+5, 'zu', 's2', 'VDD', 'VDD', 'PMOS_VTG', s.pp), M(n+6, 'Z', 'N', 'zu', 'VDD', 'PMOS_VTG', s.pp),
              M(n+7, 'Z', 'N', 'VSS', 'VSS', 'NMOS_VTG', s.zn), M(n+8, 'Z', 's2', 'VSS', 'VSS', 'NMOS_VTG', s.sn)]
        return "\n".join(o + [".ends"])

def build(cfg, name='HYB'):
    direct_y, direct_z = set(), set()
    d = fx.Design(name)
    tot = nm(cfg.get('pin.tot', 5.0))
    sepq = int(cfg.get('sepq', 1))
    sepl = int(cfg.get('sepl', 1))
    rmode = cfg.get('rmode', 'mini_rtree')
    split_in1 = int(cfg.get('split_in1', 1))
    d.in_cells = []
    pre = []

    # 1) Pin distribution & input literals
    for k in range(8):
        cg = xb.sub(cfg, 'q') if (sepq and k < 4) else cfg
        is_lo = (k in (0, 1, 4, 5)) and sepl
        ck = xb.sub(cg, 'l') if is_lo else cg

        if rmode == 'mini_rtree':
            rs = max(400, min(tot - 600, int(round(tot * ck.get('dp.s', cg.get('dp.s', 0.25))))))
            ss = tot - rs
        else:
            rs = 0
            ss = tot

        tt = max(200, min(ss - 200, int(round(ss * ck['pin.s']))))
        ct = _pin_inv_safe(tt, ck['in0t.pf'])
        cn = _pin_inv_safe(ss - tt, ck['in0n.pf'])
        c1 = fx._inv(ck, 'in1')
        d.add(cn, [f"A{k}"], f"nA{k}")
        d.add(ct, [f"A{k}"], f"mA{k}")
        d.add(c1, [f"mA{k}"], f"tA{k}")
        d.in_cells += [cn, ct, c1]

        if rmode == 'mini_rtree':
            rtt = max(200, min(rs - 200, int(round(rs * ck.get('rpin.s', cg.get('rpin.s', 0.45))))))
            rct = _pin_inv_safe(rtt, ck.get('rin0t.pf', cg.get('rin0t.pf', 0.80)))
            rcn = _pin_inv_safe(rs - rtt, ck.get('rin0n.pf', cg.get('rin0n.pf', 0.20)))
            rc1 = fx._inv(ck, 'rin1') if ('lin1.wn' in ck or not is_lo) else fx._inv(cg, 'rin1')
            d.add(rcn, [f"A{k}"], f"rnA{k}")
            d.add(rct, [f"A{k}"], f"rmA{k}")
            d.add(rc1, [f"rmA{k}"], f"rtA{k}")
            d.in_cells += [rcn, rct, rc1]
        elif rmode == 'shared_lit' and split_in1:
            rc1 = fx._inv(ck, 'rin1') if ('rin1.wn' in ck) else fx._inv(cg, 'rin1')
            d.add(rc1, [f"mA{k}"], f"rtA{k}")
            pre.append(rc1)

    # 2) Predecode 2->4 & 4->16 + R_l0 + FootLatch
    lines_s, lines_r, r_l0_nets = {}, {}, {}
    for G, pairs in (('P', ((7, 6), (5, 4))), ('Q', ((3, 2), (1, 0)))):
        cg = xb.sub(cfg, 'q') if (sepq and G == 'Q') else cfg
        ph, pl = pairs[0], pairs[1]

        # S-tree E2 (ShareNorNoZ)
        def mk_e2_pair(c_g, lbl):
            return {
                0: n69.ShareNorNoZ(c_g['e2_0.wn'], c_g.get('e2_0.wnb', c_g['e2_0.wn']),
                                   c_g['e2_0.ws'] / 2.0, c_g['e2_0.wq'], f"E2{lbl}0"),
                1: n69.ShareNorNoZ(c_g['e2_1.wn'], c_g.get('e2_1.wnb', c_g['e2_1.wn']),
                                   c_g['e2_1.ws'] / 2.0, c_g['e2_1.wq'], f"E2{lbl}1"),
            }

        c2h = mk_e2_pair(cg, f"{G}H")
        pre += list(c2h.values())
        c2l = mk_e2_pair(xb.sub(cg, 'l'), f"{G}L") if sepl else c2h
        if sepl:
            pre += list(c2l.values())
        dn = {}
        for p_idx, (hi, lo) in enumerate(pairs):
            c2 = c2h if p_idx == 0 else c2l
            dn[(hi, 0)] = d.add(c2[0], [f"tA{hi}", f"tA{lo}"], f"D{hi}{lo}n0")
            dn[(hi, 1)] = d.add(c2[0], [f"nA{lo}", f"tA{hi}"], f"D{hi}{lo}n1")
            dn[(hi, 2)] = d.add(c2[1], [f"nA{hi}", f"tA{lo}"], f"D{hi}{lo}n2")
            dn[(hi, 3)] = d.add(c2[1], [f"nA{hi}", f"nA{lo}"], f"D{hi}{lo}n3")

        # R_l0 generation (active-HIGH when selected, fast-FALL when deselected)
        if rmode in ('mini_rtree', 'shared_lit'):
            r2 = {
                0: row_cells.PinNand2Sym(cg['rd2.wp'], cg['rd2.wn'], f"R{G}0"),
                1: row_cells.PinNand2(cg['rd2.wp'], cg['rd2.wp'], cg['rd2.wn'], cg['rd2.wn'], f"R{G}m"),
                3: row_cells.PinNand2Sym(cg['rd2.wp'], cg['rd2.wn'], f"R{G}3"),
            }
            r4 = n69.ShareNorNoZ(cg['rf4.wn'], cg['rf4.wn'], cg['rf4.wp'], cg['rf4.wp'], f"R4{G}")
            pre += list(r2.values()) + [r4]
            rdn = {}
            for hi, lo in pairs:
                na_hi = f"rnA{hi}" if rmode == 'mini_rtree' else f"nA{hi}"
                na_lo = f"rnA{lo}" if rmode == 'mini_rtree' else f"nA{lo}"
                ta_hi = f"rtA{hi}" if (rmode == 'mini_rtree' or split_in1) else f"tA{hi}"
                ta_lo = f"rtA{lo}" if (rmode == 'mini_rtree' or split_in1) else f"tA{lo}"
                rdn[(hi, 0)] = d.add(r2[0], [na_hi, na_lo], f"RD{hi}{lo}n0")
                rdn[(hi, 1)] = d.add(r2[1], [ta_lo, na_hi], f"RD{hi}{lo}n1")
                rdn[(hi, 2)] = d.add(r2[1], [ta_hi, na_lo], f"RD{hi}{lo}n2")
                rdn[(hi, 3)] = d.add(r2[3], [ta_hi, ta_lo], f"RD{hi}{lo}n3")
            for i in range(16):
                r_l0_nets[(G, i)] = d.add(r4, [rdn[(ph[0], i >> 2)], rdn[(pl[0], i & 3)]], f"R{G}{i}_l0")
        elif rmode == 's_tap':
            r4b = row_cells.PinNand2(cg['r4b.wp'], cg['r4b.wp'], cg['r4b.wn'], cg['r4b.wn'], f"R4b{G}")
            rinv = fx.Cell("INV", cg['rinv.wn'], cg['rinv.wp'])
            pre += [r4b, rinv]
            for i in range(16):
                rb = d.add(r4b, [dn[(ph[0], i >> 2)], dn[(pl[0], i & 3)]], f"R4b{G}{i}")
                r_l0_nets[(G, i)] = d.add(rinv, [rb], f"R{G}{i}_l0")
        else:
            raise ValueError(f"Unknown rmode={rmode}")

        # 4->16 F4 ShareNandArm (S-tree with R-gated rext)
        use_ext = float(cg.get('f4.rext', 0.0)) > 0.0
        c4 = n69.ShareNandArm(cg, G, has_ext=use_ext)
        pre.append(c4)
        ins4 = [dn[(ph[0], a)] for a in range(4)] + [dn[(pl[0], b)] for b in range(4)]
        if use_ext:
            ins4 += [r_l0_nets[(G, i)] for i in range(16)]
        d.add(c4, ins4, " ".join(f"{G}{i}" for i in range(16)))

        # Footer / Rail Control
        if G == 'Q' and int(cfg.get('dp_qr', 1)):
            if int(cfg.get('fl_q', 1)) and int(cfg.get('fl_nor', 0)):
                cfl = FootNor(cg, 'Q', cfg['nz.w'], cfg.get('nzp.w', 1.0))
                pre.append(cfl)
                for i in range(16):
                    lines_s[(G, i)] = f"{G}{i}"
                    d.add(cfl, [r_l0_nets[(G, i)], f"{G}{i}"], f"VZ{i}_0"); direct_z.add(i)
                    lines_r[(G, i)] = f"{G}{i}"
            elif int(cfg.get('fl_q', 1)):
                cfl = n69.FootLatch(cg, 'Q')
                pre.append(cfl)
                for i in range(16):
                    lines_s[(G, i)] = f"{G}{i}"
                    lines_r[('QZ', i)] = d.add(cfl, [r_l0_nets[(G, i)], f"{G}{i}"], f"FQ{i}")
                    lines_r[(G, i)] = f"{G}{i}"
            else:
                lnr_q = fx._inv(cg, 'rlnq')
                pre.append(lnr_q)
                for i in range(16):
                    lines_s[(G, i)] = f"{G}{i}"
                    lines_r[('QZ', i)] = d.add(lnr_q, [r_l0_nets[(G, i)]], f"QR{i}")
                    lines_r[(G, i)] = f"{G}{i}"
        elif G == 'P' and int(cfg.get('dp_pr', 0)):
            if int(cfg.get('fl_p', 0)) and int(cfg.get('fl_nor', 0)):
                cflp = FootNor(cg, 'P', cfg['ny.w'], cfg.get('nyp.w', 1.0))
                pre.append(cflp)
                for i in range(16):
                    lines_s[(G, i)] = f"{G}{i}"
                    d.add(cflp, [r_l0_nets[(G, i)], f"{G}{i}"], f"VY{i}"); direct_y.add(i)
                    lines_r[(G, i)] = f"{G}{i}"
            elif int(cfg.get('fl_p', 0)):
                cflp = n69.FootLatch(cg, 'P')
                pre.append(cflp)
                for i in range(16):
                    lines_s[(G, i)] = f"{G}{i}"
                    lines_r[('PY', i)] = d.add(cflp, [r_l0_nets[(G, i)], f"{G}{i}"], f"FP{i}")
                    lines_r[(G, i)] = f"{G}{i}"
            else:
                lnr_p = fx._inv(cg, 'rlnp')
                pre.append(lnr_p)
                for i in range(16):
                    lines_s[(G, i)] = f"{G}{i}"
                    lines_r[('PY', i)] = d.add(lnr_p, [r_l0_nets[(G, i)]], f"PR{i}")
                    lines_r[(G, i)] = f"{G}{i}"
        else:
            for i in range(16):
                lines_s[(G, i)] = f"{G}{i}"
                lines_r[(G, i)] = f"{G}{i}"

    # 3) Rail-to-rail VY/VZ + RowArmSplit
    cy = fx.Cell("INV", cfg['ny.w'], cfg.get('nyp.w', 1.0))
    cz = fx.Cell("INV", cfg['nz.w'], cfg.get('nzp.w', 1.0))
    pre += [cy, cz]
    for hi in range(16):
        if hi not in direct_y: d.add(cy, [lines_r.get(('PY', hi), lines_r[('P', hi)])], f"VY{hi}")
    for j in range(16):
        if j not in direct_z: d.add(cz, [lines_r.get(('QZ', j), lines_r[('Q', j)])], f"VZ{j}_0")

    rc = row_cells.RowArmSplit(cfg)
    grp = int(cfg.get('grp', 4))
    ygrp = int(cfg.get('ygrp', 16))
    for r in range(256):
        hi, lo = r >> 4, r & 15
        d.add(rc, [
            lines_s[('P', hi)], lines_r[('P', hi)],
            lines_s[('Q', lo)], lines_r[('Q', lo)],
            f"X{r // grp}",
            f"VY{r // ygrp}" if (rc.aa > 0 or rc.ay > 0) else 'VSS',
            f"VZ{lo}_0" if (rc.az > 0 and rc.nzr == 0) else 'VSS',
        ], f"WL{r}")

    d.row_cells = [rc]
    d.pre_cells = d.in_cells + pre
    d.mf_nm = int(cfg.get('mf_nm', 500))
    d.cfg_ = cfg
    return d


def audit(d):
    a = row_cells.audit(d)
    rc = d.row_cells[0]
    base_row_w = a['row_w']
    strict_tracks = (16 if (rc.az > 0 and rc.nzr == 0) else 0) + (16 if rc.aa > 0 else 0)
    a['row_w_strict'] = round(base_row_w + 0.28 * strict_tracks, 3)

    on = os.environ.get('TRACKS', '0') == '1'
    xmargin = float(os.environ.get('XMARGIN', '0.9'))
    tracks = strict_tracks if on else 0
    a['row_w'] = round(base_row_w + 0.28 * tracks + xmargin, 3)
    a['tracks'] = tracks
    a['errs'] = [e for e in a['errs'] if not e.startswith('row width')]
    row_max = float(os.environ.get('ROW_MAX', '29.5'))
    if a['row_w'] > row_max:
        a['errs'].append(f"row width {a['row_w']} > {row_max}")
    a['ok'] = not a['errs']
    return a
