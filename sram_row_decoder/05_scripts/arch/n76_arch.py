#!/usr/bin/env python3
"""n76_arch.py -- Pure CMOS (NAND/NOR/INV + VTG) architectural exploration module.

Supports:
  - arch='hyb'    : Extends n74_hyb with e2_mode='nand_inv' (direct A / single-INV nA -> NAND2 -> INV),
                    r_tap=1 (NOR2(DB_h, DB_l) directly from S-tree NAND2 outputs, 100% pin to S-tree),
                    f4_legs in (4, 8, 16) (reduced/zero shared Z drain cap in 4->16),
                    and f4_hl_swap (swap H and L stack order inside F4).
  - arch='C_RINV' : 4->16 active-HIGH P/Q + Row = ShareNAND2(P,Q) -> HI-skew INV(WL) (zero 2-PMOS in row).
  - arch='D_332'  : 2+3+3 predecode (4+8+8 = 20 M4 rails) + Row = ShareNAND3(S,M,L) -> HI-skew INV(WL).
"""
import os
import re
import sys

for _p in ('../../05_scripts/arch', '../../05_scripts/layout', '../../05_scripts/verify'):
    if _p not in sys.path: sys.path.insert(0, _p)

import fx
import n69
import n74_hyb
import reduced
import row_cells
import xb

nm = fx.nm
M = n69.M
split_mf = row_cells.split_mf


def _inv_pin(tot_nm, pf, tag='IN0', min_w=100):
    wp = max(min_w, min(tot_nm - min_w, int(round(tot_nm * pf))))
    return fx.Cell('INV', (tot_nm - wp) / 1000.0, wp / 1000.0)


class PinNand2Asym:
    """2-input NAND2 with distinct PMOS/NMOS widths on input A vs B (for direct-pin sizing control)."""
    def __init__(s, wpa, wpb, wna, wnb, tag='ND2'):
        s.kind = 'NAND2'
        s.wpa, s.wpb, s.wna, s.wnb = nm(wpa), nm(wpb), nm(wna), nm(wnb)
        s.name = f"{tag}_{s.wpa}_{s.wpb}_{s.wna}_{s.wnb}"
    def nin(s): return 2
    def pin_w(s): return [s.wpa + s.wna, s.wpb + s.wnb]
    def widths(s): return [s.wpa, s.wpb, s.wna, s.wnb]
    def lay_w(s): return 0
    def subckt(s):
        return "\n".join([
            f".subckt {s.name} A B Y VDD VSS",
            M(1, 'Y', 'A', 'VDD', 'VDD', 'PMOS_VTG', s.wpa),
            M(2, 'Y', 'B', 'VDD', 'VDD', 'PMOS_VTG', s.wpb),
            M(3, 'n1', 'A', 'VSS', 'VSS', 'NMOS_VTG', s.wna),
            M(4, 'Y', 'B', 'n1', 'VSS', 'NMOS_VTG', s.wnb),
            ".ends",
        ])


class PinNand3:
    """3-input NAND3 (A=bottom/earliest, B=mid, C=top) with per-input PMOS/NMOS widths."""
    def __init__(s, wpa, wpb, wpc, wna, wnb, wnc, tag='ND3'):
        s.kind = 'NAND3'
        s.wpa, s.wpb, s.wpc = nm(wpa), nm(wpb), nm(wpc)
        s.wna, s.wnb, s.wnc = nm(wna), nm(wnb), nm(wnc)
        s.name = f"{tag}_{s.wpa}_{s.wpb}_{s.wpc}_{s.wna}_{s.wnb}_{s.wnc}"
    def nin(s): return 3
    def pin_w(s): return [s.wpa + s.wna, s.wpb + s.wnb, s.wpc + s.wnc]
    def widths(s): return [s.wpa, s.wpb, s.wpc, s.wna, s.wnb, s.wnc]
    def lay_w(s): return 0
    def subckt(s):
        return "\n".join([
            f".subckt {s.name} A B C Y VDD VSS",
            M(1, 'Y', 'A', 'VDD', 'VDD', 'PMOS_VTG', s.wpa),
            M(2, 'Y', 'B', 'VDD', 'VDD', 'PMOS_VTG', s.wpb),
            M(3, 'Y', 'C', 'VDD', 'VDD', 'PMOS_VTG', s.wpc),
            M(4, 'n1', 'A', 'VSS', 'VSS', 'NMOS_VTG', s.wna),
            M(5, 'n2', 'B', 'n1', 'VSS', 'NMOS_VTG', s.wnb),
            M(6, 'Y', 'C', 'n2', 'VSS', 'NMOS_VTG', s.wnc),
            ".ends",
        ])


class FootNorAsym:
    """NAND/NOR/INV-only asymmetric-sized footer control: ports R S Z VDD VSS."""
    def __init__(s, cg, tag, nz_w, nzp_w):
        g = lambda k, d: nm(cg.get(k, d))
        s.wp = g('fl.wp', 8.0)
        s.wpx = g('fl.wpx', cg.get('fl.wp', 8.0) * 2.8)
        s.wn = g('fl.wn', 2.0)
        s.wnr = max(100, g('fl.wnr', 0.25))
        s.sbn, s.sbp = g('fl.sbn', 0.3), g('fl.sbp', 0.6)
        s.s2n, s.s2p = g('fln.s2n', 0.6), g('fln.s2p', 1.2)
        s.dn, s.dp = g('fl.dn', 0.15), g('fl.dp', 0.3)
        s.dn_last = g('fl.dn_last', 1.0)
        s.dp_last = g('fl.dp_last', 2.0)
        s.zn = nm(nz_w)
        s.sn = g('fln.sn', 2.0)
        pp_def = cg.get('fln.pp', 2.0 * float(nzp_w))
        s.pp_s = g('fln.pp_s', pp_def * 1.45)
        s.pp_n = g('fln.pp_n', pp_def * 0.65)
        s.nd = int(cg.get('fl.nd', 5)) | 1
        s.kind = 'FLATCH'
        s.name = (f"FNA_{tag}_" + "_".join(map(str, (
            s.wp, s.wpx, s.wn, s.wnr, s.sbn, s.sbp, s.s2n, s.s2p,
            s.dn, s.dp, s.dn_last, s.dp_last, s.zn, s.sn, s.pp_s, s.pp_n, s.nd))))

    def nin(s): return 2

    def widths(s):
        return [s.wpx, s.wp, s.wnr, s.wn, s.sbn, s.sbp, s.s2n, s.s2p,
                s.dn, s.dp, s.dn_last, s.dp_last, s.zn, s.sn, s.pp_s, s.pp_n]

    def pin_w(s):
        return [s.wp + s.wnr + s.dn + s.dp, s.sbn + s.sbp]

    def lay_w(s):
        return max(s.wpx, s.wp, s.wn, s.zn) / 1000.0 + 1.2

    def _body(s):
        o = [
            M(1, 'sb', 'S', 'VDD', 'VDD', 'PMOS_VTG', s.sbp),
            M(2, 'sb', 'S', 'VSS', 'VSS', 'NMOS_VTG', s.sbn),
            M(3, 's2', 'sb', 'VDD', 'VDD', 'PMOS_VTG', s.s2p),
            M(4, 's2', 'sb', 'VSS', 'VSS', 'NMOS_VTG', s.s2n),
        ]
        prev, n = 'R', 4
        for k in range(s.nd):
            out = 'xd' if k == s.nd - 1 else f'x{k}'
            cdp = s.dp_last if k == s.nd - 1 else s.dp
            cdn = s.dn_last if k == s.nd - 1 else s.dn
            o += [
                M(n+1, out, prev, 'VDD', 'VDD', 'PMOS_VTG', cdp),
                M(n+2, out, prev, 'VSS', 'VSS', 'NMOS_VTG', cdn),
            ]
            n += 2
            prev = out
        # N = NOR2(R, xd): wide xd PMOS (pu) + fast R PMOS -> N, minimal R NMOS load on N
        o += [
            M(n+1, 'pu', 'xd', 'VDD', 'VDD', 'PMOS_VTG', s.wpx),
            M(n+2, 'N', 'R', 'pu', 'VDD', 'PMOS_VTG', s.wp),
            M(n+3, 'N', 'R', 'VSS', 'VSS', 'NMOS_VTG', s.wnr),
            M(n+4, 'N', 'xd', 'VSS', 'VSS', 'NMOS_VTG', s.wn),
        ]
        # Z = NOR2(s2, N): fast N pull-down (zn), lighter N PMOS (pp_n), stronger s2 recovery (pp_s)
        o += [
            M(n+5, 'zu', 's2', 'VDD', 'VDD', 'PMOS_VTG', s.pp_s),
            M(n+6, 'Z', 'N', 'zu', 'VDD', 'PMOS_VTG', s.pp_n),
            M(n+7, 'Z', 'N', 'VSS', 'VSS', 'NMOS_VTG', s.zn),
            M(n+8, 'Z', 's2', 'VSS', 'VSS', 'NMOS_VTG', s.sn),
        ]
        return o, n + 8

    def subckt(s):
        body, _ = s._body()
        return "\n".join([f".subckt {s.name} R S Z VDD VSS"] + body + [".ends"])


class FootNorAsymX(FootNorAsym):
    """Footer + integrated NOR2(S, N) shared-X driver for P-group (replaces RowArmSplit rs.w)."""
    def __init__(s, cg, tag, nz_w, nzp_w):
        super().__init__(cg, tag, nz_w, nzp_w)
        g = lambda k, d: nm(cg.get(k, d))
        s.x_grp = int(cg.get('x_grp', 16))
        if s.x_grp not in (8, 16):
            raise ValueError(f"Unsupported x_grp={s.x_grp}")
        s.x_wpn = g('x.wpn', 40.0)
        s.x_wps = g('x.wps', 18.0)
        s.x_wnn = g('x.wnn', 20.0)
        s.x_wns = g('x.wns', 3.0)
        s.name = s.name.replace(f"FNA_{tag}_", f"FNAX{s.x_grp}_{tag}_", 1) + f"_x_{s.x_wpn}_{s.x_wps}_{s.x_wnn}_{s.x_wns}"

    def _xports(s):
        return ['X'] if s.x_grp == 16 else ['X0', 'X1']

    def nin(s):
        return 2

    def widths(s):
        return super().widths() + [s.x_wpn, s.x_wps, s.x_wnn, s.x_wns] * len(s._xports())

    def pin_w(s):
        pw = super().pin_w()
        return [pw[0], pw[1] + len(s._xports()) * (s.x_wps + s.x_wns)]

    def lay_w(s):
        return max(s.wpx, s.wp, s.wn, s.zn, s.x_wpn, s.x_wps, s.x_wnn) / 1000.0 + 1.5

    def subckt(s):
        xps = s._xports()
        body, n = s._body()
        o = [f".subckt {s.name} R S Z {' '.join(xps)} VDD VSS"] + body
        for xo in xps:
            o += [
                M(n+1, f"xu_{xo}", 'N', 'VDD', 'VDD', 'PMOS_VTG', s.x_wpn),
                M(n+2, xo, 'S', f"xu_{xo}", 'VDD', 'PMOS_VTG', s.x_wps),
                M(n+3, xo, 'N', 'VSS', 'VSS', 'NMOS_VTG', s.x_wnn),
                M(n+4, xo, 'S', 'VSS', 'VSS', 'NMOS_VTG', s.x_wns),
            ]
            n += 4
        return "\n".join(o + [".ends"])


class F4Flex:
    """Configurable 4->16 NAND2 block with legs in (4, 8, 16) + optional H/L swap + R-gated rext."""
    def __init__(s, cg, tag, legs=8, hl_swap=0, has_ext=False):
        s.kind = 'NAND2LA'
        s.legs = legs
        s.hl_swap = hl_swap
        s.has_ext = has_ext
        g = lambda k, d=0.0: nm(cg.get(k, d))
        s.ws = g('f4.ws')        # total pull-down width for shared legs (e.g. 48-60um split over legs)
        s.wq = g('f4.wq')
        s.wpa = g('f4.wpa', 0.5)
        s.wpb = g('f4.wpb', 0.5)
        s.rext = g('f4.rext', 0.0) if has_ext else 0.0
        s.i1n, s.i1p = g('f4.i1n', 0.1), g('f4.i1p', 0.1)
        s.i2n, s.i2p = g('f4.i2n', 10.0), g('f4.i2p', 10.0)
        sfx = f"_{s.i1n}_{s.i1p}_{s.i2n}_{s.i2p}" if (s.i1n, s.i1p, s.i2n, s.i2p) != (100, 100, 10000, 10000) else ""
        s.name = f"F4X_{tag}_{legs}_{hl_swap}_{s.ws}_{s.wq}_{s.wpa}_{s.wpb}_{s.rext}{sfx}"

    def nin(s):
        return 24 if s.has_ext else 8

    def pin_w(s):
        w = [s.ws / 4.0 + 4 * s.wpa] * 4 + [4 * (s.wq + s.wpb)] * 4
        return (w + [s.rext] * 16) if s.has_ext else w

    def widths(s):
        ws_leg = max(100, int(round(s.ws / s.legs)))
        w = [ws_leg] * s.legs + [s.wq, s.wpa, s.wpb] * 16
        if s.has_ext and s.rext > 0:
            w += [s.i1n, s.i1p, s.i2n, s.i2p, s.rext, s.rext] * 16
        return w

    def lay_w(s):
        return 0

    def subckt(s):
        hdr = [f".subckt {s.name}"] + [f"H{k}" for k in range(4)] + [f"L{k}" for k in range(4)]
        if s.has_ext:
            hdr += [f"R{k}" for k in range(16)]
        hdr += [f"O{k}" for k in range(16)] + ["VDD", "VSS"]
        o = [" ".join(hdr)]
        ws_leg = max(100, int(round(s.ws / s.legs)))
        n = 0
        if s.legs == 4:
            for a in range(4):
                n += 1
                bot = f"L{a}" if s.hl_swap else f"H{a}"
                o.append(M(n, f"Z{a}", bot, 'VSS', 'VSS', 'NMOS_VTG', ws_leg))
        elif s.legs == 8:
            # 2 independent legs per H (or L) bit -> 2 outputs per leg instead of 4 (halves Z drain cap)
            for a in range(4):
                bot = f"L{a}" if s.hl_swap else f"H{a}"
                for half in (0, 1):
                    n += 1
                    o.append(M(n, f"Z{a}_{half}", bot, 'VSS', 'VSS', 'NMOS_VTG', ws_leg))
        elif s.legs == 16:
            # 16 unshared NAND2s -> zero shared internal drain capacitance
            pass
        else:
            raise ValueError(f"Unsupported legs={s.legs}")

        for i in range(16):
            a, b = i >> 2, i & 3
            if s.hl_swap:
                a_sig, b_sig = f"L{a}", f"H{b}"
            else:
                a_sig, b_sig = f"H{a}", f"L{b}"
            O = f"O{i}"
            if s.legs == 16:
                o += [
                    M(n+1, f"Z{i}", a_sig, 'VSS', 'VSS', 'NMOS_VTG', ws_leg),
                    M(n+2, O, b_sig, f"Z{i}", 'VSS', 'NMOS_VTG', s.wq),
                    M(n+3, O, a_sig, 'VDD', 'VDD', 'PMOS_VTG', s.wpa),
                    M(n+4, O, b_sig, 'VDD', 'VDD', 'PMOS_VTG', s.wpb),
                ]
                n += 4
            else:
                znode = f"Z{a}" if s.legs == 4 else f"Z{a}_{b >> 1}"
                o += [
                    M(n+1, O, b_sig, znode, 'VSS', 'NMOS_VTG', s.wq),
                    M(n+2, O, a_sig, 'VDD', 'VDD', 'PMOS_VTG', s.wpa),
                    M(n+3, O, b_sig, 'VDD', 'VDD', 'PMOS_VTG', s.wpb),
                ]
                n += 3
            if s.has_ext and s.rext > 0:
                o += [
                    M(n+1, f"g1_{i}", O, 'VDD', 'VDD', 'PMOS_VTG', s.i1p),
                    M(n+2, f"g1_{i}", O, 'VSS', 'VSS', 'NMOS_VTG', s.i1n),
                    M(n+3, f"G_{i}", f"g1_{i}", 'VDD', 'VDD', 'PMOS_VTG', s.i2p),
                    M(n+4, f"G_{i}", f"g1_{i}", 'VSS', 'VSS', 'NMOS_VTG', s.i2n),
                    M(n+5, f"xr_{i}", f"R{i}", 'VDD', 'VDD', 'PMOS_VTG', s.rext),
                    M(n+6, O, f"G_{i}", f"xr_{i}", 'VDD', 'PMOS_VTG', s.rext),
                ]
                n += 6
        return "\n".join(o + [".ends"])


class RowNandInv:
    """Row = ShareNAND2(P, Q) -> HI-skew INV(WL) + optional armed fall VZ/VY."""
    def __init__(s, cfg):
        s.kind = 'ROWNINV'
        g = lambda k, d=0.0: nm(cfg.get(k, d))
        s.wn = g('row_np', 1.8)      # shared bottom NMOS per row equivalent
        s.wnq = g('row_nq', 2.4)     # per-row top NMOS (Q)
        s.wpp = g('row_pp', 0.35)    # PMOS pullup on P
        s.wpq = g('row_pq', 0.35)    # PMOS pullup on Q
        s.wlp = g('row_wlp', 7.5)    # HI-skew WL output PMOS
        s.wln = g('row_wln', 2.6)    # WL output NMOS
        s.kp = g('row_kp', 0.1)      # optional WL keeper NMOS driven by PR/QR
        s.az = g('az.w', 0.0)
        s.i1n, s.i1p = g('ai1.wn', 0.1), g('ai1.wp', 0.1)
        s.i2n, s.i2p = g('ai2.wn', 0.7), g('ai2.wp', 1.0)
        s.name = f"RWNI_{s.wn}_{s.wnq}_{s.wpp}_{s.wpq}_{s.wlp}_{s.wln}_{s.kp}_{s.az}"

    def nin(s):
        return 7

    def pin_w(s):
        return [s.wn + s.wpp, s.kp, s.wnq + s.wpq, s.kp, 0, 0, 0]

    def widths(s):
        w = [s.wn, s.wnq, s.wpp, s.wpq, s.wlp, s.wln]
        if s.kp > 0:
            w += [s.kp, s.kp]
        if s.az > 0:
            w += [s.i1n, s.i1p, s.i2n, s.i2p, s.az]
        return w

    def lay_w(s):
        return sum(s.widths()) / 1000.0 + 3.2

    def subckt(s):
        o = [f".subckt {s.name} PS PR QS QR X Y Z WL VDD VSS"]
        o += [
            M(1, 'X', 'PS', 'VSS', 'VSS', 'NMOS_VTG', s.wn),
            M(2, 'wlb', 'QS', 'X', 'VSS', 'NMOS_VTG', s.wnq),
            M(3, 'wlb', 'PS', 'VDD', 'VDD', 'PMOS_VTG', s.wpp),
            M(4, 'wlb', 'QS', 'VDD', 'VDD', 'PMOS_VTG', s.wpq),
            M(5, 'WL', 'wlb', 'VDD', 'VDD', 'PMOS_VTG', s.wlp),
            M(6, 'WL', 'wlb', 'VSS', 'VSS', 'NMOS_VTG', s.wln),
        ]
        n = 6
        if s.kp > 0:
            o += [
                M(n+1, 'wlb', 'PR', 'VDD', 'VDD', 'PMOS_VTG', s.kp),
                M(n+2, 'wlb', 'QR', 'VDD', 'VDD', 'PMOS_VTG', s.kp),
            ]
            n += 2
        if s.az > 0:
            o += [
                M(n+1, 'g1', 'WL', 'VDD', 'VDD', 'PMOS_VTG', s.i1p),
                M(n+2, 'g1', 'WL', 'VSS', 'VSS', 'NMOS_VTG', s.i1n),
                M(n+3, 'G', 'g1', 'VDD', 'VDD', 'PMOS_VTG', s.i2p),
                M(n+4, 'G', 'g1', 'VSS', 'VSS', 'NMOS_VTG', s.i2n),
                M(n+5, 'WL', 'G', 'Z', 'VSS', 'NMOS_VTG', s.az),
            ]
        return "\n".join(o + [".ends"])


class ShareNor4:
    """PMOS-shared 4->16 NOR2 block (legs in 4/8/16): active-HIGH outputs from active-LOW 2->4 inputs."""
    def __init__(s, cg, tag, legs=4):
        s.kind = 'NOR2LA'
        s.legs = int(legs)
        g = lambda k, d=0.0: nm(cg.get(k, d))
        s.ws = g('sn4.ws', 28.0)     # shared VDD->Zp PMOS width split across `legs` legs
        s.wq = g('sn4.wq', 4.5)      # per-output Zp->O PMOS width
        s.wna = g('sn4.wna', cg.get('sn4.wn', 2.0))
        s.wnb = g('sn4.wnb', cg.get('sn4.wn', 2.0))
        s.name = f"SN4_{tag}_{s.legs}_{s.ws}_{s.wq}_{s.wna}_{s.wnb}"

    def nin(s):
        return 8

    def pin_w(s):
        return [s.ws / 4.0 + 4 * s.wna] * 4 + [4 * (s.wq + s.wnb)] * 4

    def widths(s):
        ws_leg = max(100, int(round(s.ws / s.legs)))
        return [ws_leg] * s.legs + [s.wq, s.wna, s.wnb] * 16

    def lay_w(s):
        return 0

    def subckt(s):
        hdr = [f".subckt {s.name}"] + [f"H{k}" for k in range(4)] + [f"L{k}" for k in range(4)] + [f"O{k}" for k in range(16)] + ["VDD", "VSS"]
        o = [" ".join(hdr)]
        ws_leg = max(100, int(round(s.ws / s.legs)))
        n = 0
        if s.legs == 4:
            for a in range(4):
                n += 1
                o.append(M(n, f"Zp{a}", f"H{a}", 'VDD', 'VDD', 'PMOS_VTG', ws_leg))
        elif s.legs == 8:
            for a in range(4):
                for half in (0, 1):
                    n += 1
                    o.append(M(n, f"Zp{a}_{half}", f"H{a}", 'VDD', 'VDD', 'PMOS_VTG', ws_leg))
        elif s.legs != 16:
            raise ValueError(f"Unsupported legs={s.legs}")

        for i in range(16):
            a, b = i >> 2, i & 3
            O = f"O{i}"
            if s.legs == 16:
                o += [
                    M(n+1, f"Zp{i}", f"H{a}", 'VDD', 'VDD', 'PMOS_VTG', ws_leg),
                    M(n+2, O, f"L{b}", f"Zp{i}", 'VDD', 'PMOS_VTG', s.wq),
                    M(n+3, O, f"H{a}", 'VSS', 'VSS', 'NMOS_VTG', s.wna),
                    M(n+4, O, f"L{b}", 'VSS', 'VSS', 'NMOS_VTG', s.wnb),
                ]
                n += 4
            else:
                zp = f"Zp{a}" if s.legs == 4 else f"Zp{a}_{b >> 1}"
                o += [
                    M(n+1, O, f"L{b}", zp, 'VDD', 'PMOS_VTG', s.wq),
                    M(n+2, O, f"H{a}", 'VSS', 'VSS', 'NMOS_VTG', s.wna),
                    M(n+3, O, f"L{b}", 'VSS', 'VSS', 'NMOS_VTG', s.wnb),
                ]
                n += 3
        return "\n".join(o + [".ends"])


class RowNand3Inv:
    """3+3+2 Row: ShareNAND3(S, M, L) -> HI-skew INV(WL). 20 M4 tracks left channel."""
    def __init__(s, cfg):
        s.kind = 'RWN3'
        g = lambda k, d=0.0: nm(cfg.get(k, d))
        s.wns = g('r3_ns', 2.2)      # bottom shared NMOS (S) per row equiv
        s.wnm = g('r3_nm', 2.4)      # mid shared NMOS (M) per row equiv
        s.wnl = g('r3_nl', 2.6)      # top per-row NMOS (L)
        s.wps = g('r3_ps', 0.3)
        s.wpm = g('r3_pm', 0.35)
        s.wpl = g('r3_pl', 0.4)
        s.wlp = g('r3_wlp', 9.5)     # huge single PMOS WL pull-up
        s.wln = g('r3_wln', 3.0)     # single NMOS WL pull-down
        s.name = f"RWN3_{s.wns}_{s.wnm}_{s.wnl}_{s.wps}_{s.wpm}_{s.wpl}_{s.wlp}_{s.wln}"

    def nin(s):
        return 5

    def pin_w(s):
        return [s.wns + s.wps, s.wnm + s.wpm, s.wnl + s.wpl, 0, 0]

    def widths(s):
        return [s.wns, s.wnm, s.wnl, s.wps, s.wpm, s.wpl, s.wlp, s.wln]

    def lay_w(s):
        return sum(s.widths()) / 1000.0 + 3.0

    def subckt(s):
        o = [f".subckt {s.name} S M L XS XM WL VDD VSS"]
        o += [
            M(1, 'XS', 'S', 'VSS', 'VSS', 'NMOS_VTG', s.wns),
            M(2, 'XM', 'M', 'XS', 'VSS', 'NMOS_VTG', s.wnm),
            M(3, 'wlb', 'L', 'XM', 'VSS', 'NMOS_VTG', s.wnl),
            M(4, 'wlb', 'S', 'VDD', 'VDD', 'PMOS_VTG', s.wps),
            M(5, 'wlb', 'M', 'VDD', 'VDD', 'PMOS_VTG', s.wpm),
            M(6, 'wlb', 'L', 'VDD', 'VDD', 'PMOS_VTG', s.wpl),
            M(7, 'WL', 'wlb', 'VDD', 'VDD', 'PMOS_VTG', s.wlp),
            M(8, 'WL', 'wlb', 'VSS', 'VSS', 'NMOS_VTG', s.wln),
        ]
        return "\n".join(o + [".ends"])


def build(cfg, name='HYB5'):
    arch = cfg.get('arch', 'hyb')
    if arch == 'D_332':
        return _build_d332(cfg, name)
    if arch == 'E_SNOR':
        return _build_esnor(cfg, name)
    if arch == 'C_RINV':
        return _build_crinv(cfg, name)
    return _build_hyb_ext(cfg, name)


def _build_2to4_nand_inv(d, cfg, cg, pairs, tag_g, direct_in_tot, make_inv=True):
    """Build 2->4 via direct A{k} + single HI-skew INV(nA{k}) -> NAND2(DB) -> optional HI-skew INV(D).
    Early direct A{k} is always placed on bottom NMOS (pin A) of asymmetric NAND2s.
    Returns (dn dict, dbn dict, cells list)."""
    wna_d = cg.get('nd2.wna_d', 0.90)   # um (idx 1,2 direct pin)
    wpa_d = cg.get('nd2.wpa_d', 0.25)   # um
    wna_3 = cg.get('nd2.wna_3', wna_d)  # um (idx 3 A,A direct pin; has extra slack)
    wpa_3 = cg.get('nd2.wpa_3', wpa_d)  # um
    wnd_p = cg.get('nd2.wn', 1.20)      # um (on late nA inputs)
    wpd_p = cg.get('nd2.wp', 0.30)      # um
    pin_inv_nm = direct_in_tot - nm(wna_d + wpa_d) - nm(wna_3 + wpa_3)
    assert pin_inv_nm >= 400, f"direct A pin overflow: rem={pin_inv_nm}"
    na_pf = float(cg.get('na.pf', 0.72))

    c_na = _inv_pin(pin_inv_nm, na_pf, f"NA{tag_g}")
    g0 = PinNand2Asym(wpd_p, wpd_p, wnd_p, wnd_p, f"ND{tag_g}0")
    g2 = PinNand2Asym(wpa_d, wpd_p, wna_d, wnd_p, f"ND{tag_g}2")  # pin A = early direct A, pin B = late nA
    g3 = PinNand2Asym(wpa_3, wpa_3, wna_3, wna_3, f"ND{tag_g}3")  # both inputs direct A
    cells = [c_na, g0, g2, g3]
    if make_inv:
        c_einv = fx.Cell('INV', cg.get('e2i.wn', 0.8), cg.get('e2i.wp', 4.5))
        cells.insert(1, c_einv)

    dn, dbn = {}, {}
    for hi, lo in pairs:
        for b in (hi, lo):
            d.add(c_na, [f"A{b}"], f"nA{b}")
        for idx, (ga, gb, gcell) in enumerate([
            (f"nA{hi}", f"nA{lo}", g0),
            (f"A{lo}", f"nA{hi}", g2),   # early A{lo} on bottom (pin A)
            (f"A{hi}", f"nA{lo}", g2),   # early A{hi} on bottom (pin A)
            (f"A{hi}", f"A{lo}", g3),
        ]):
            db = d.add(gcell, [ga, gb], f"DB{hi}{lo}n{idx}")
            dbn[(hi, idx)] = db
            if make_inv:
                dn[(hi, idx)] = d.add(c_einv, [db], f"D{hi}{lo}n{idx}")
    return dn, dbn, cells


def _build_hyb_ext(cfg, name):
    e2_mode = cfg.get('e2_mode', 'nor')
    f4_legs = int(cfg.get('f4_legs', 4))
    f4_hl_swap = int(cfg.get('f4_hl_swap', 0))
    r_tap = int(cfg.get('r_tap', 0))
    fl_asym = int(cfg.get('fl_asym', 0))
    x_nor = int(cfg.get('x_nor', 0))
    x_grp = int(cfg.get('x_grp', 16))
    no_e2s = int(cfg.get('no_e2share', 1))
    qno_e2s = int(cfg.get('qno_e2share', no_e2s))
    e23_sc = float(cfg.get('e2_3.sc', 1.0))

    if (e2_mode == 'nor' and f4_legs == 4 and f4_hl_swap == 0 and r_tap == 0
            and fl_asym == 0 and x_nor == 0 and no_e2s == 1 and qno_e2s == 1
            and float(cfg.get('e2.wd', 0.0)) == 0.0 and float(cfg.get('qe2.wd', 0.0)) == 0.0
            and abs(e23_sc - 1.0) < 1e-9):
        return n74_hyb.build(cfg, name)

    direct_y, direct_z = set(), set()
    d = fx.Design(name)
    d.in_cells, pre = [], []
    sepq = int(cfg.get('sepq', 1))
    sepl = int(cfg.get('sepl', 1))
    tot = nm(cfg.get('pin.tot', 5.0))
    rmode = cfg.get('rmode', 'mini_rtree')

    lines_s, lines_r, r_l0_nets = {}, {}, {}

    if e2_mode == 'nor':
        # Reuse n74_hyb front-end literals + E2, swap F4Flex when requested
        split_in1 = int(cfg.get('split_in1', 1))
        for k in range(8):
            cg = xb.sub(cfg, 'q') if (sepq and k < 4) else cfg
            is_lo = (k in (0, 1, 4, 5)) and sepl
            ck = xb.sub(cg, 'l') if is_lo else cg
            rs = max(400, min(tot - 600, int(round(tot * ck.get('dp.s', cg.get('dp.s', 0.25)))))) if rmode == 'mini_rtree' else 0
            ss = tot - rs
            tt = max(200, min(ss - 200, int(round(ss * ck['pin.s']))))
            ct = n74_hyb._pin_inv_safe(tt, ck['in0t.pf'])
            cn = n74_hyb._pin_inv_safe(ss - tt, ck['in0n.pf'])
            c1 = fx._inv(ck, 'in1')
            d.add(cn, [f"A{k}"], f"nA{k}")
            d.add(ct, [f"A{k}"], f"mA{k}")
            d.add(c1, [f"mA{k}"], f"tA{k}")
            d.in_cells += [cn, ct, c1]
            if rmode == 'mini_rtree':
                rtt = max(200, min(rs - 200, int(round(rs * ck.get('rpin.s', cg.get('rpin.s', 0.45))))))
                rct = n74_hyb._pin_inv_safe(rtt, ck.get('rin0t.pf', cg.get('rin0t.pf', 0.80)))
                rcn = n74_hyb._pin_inv_safe(rs - rtt, ck.get('rin0n.pf', cg.get('rin0n.pf', 0.20)))
                rc1 = fx._inv(ck, 'rin1') if ('lin1.wn' in ck or not is_lo) else fx._inv(cg, 'rin1')
                d.add(rcn, [f"A{k}"], f"rnA{k}")
                d.add(rct, [f"A{k}"], f"rmA{k}")
                d.add(rc1, [f"rmA{k}"], f"rtA{k}")
                d.in_cells += [rcn, rct, rc1]

    for G, pairs in (('P', ((7, 6), (5, 4))), ('Q', ((3, 2), (1, 0)))):
        cg = xb.sub(cfg, 'q') if (sepq and G == 'Q') else cfg
        ph, pl = pairs[0], pairs[1]

        if e2_mode == 'nand_inv':
            if r_tap:
                dn, dbn, e_cells = _build_2to4_nand_inv(d, cfg, cg, pairs, G, tot)
                d.in_cells.append(e_cells[0])
                pre += e_cells[1:]
                # R_l0 via NOR2(DB_h, DB_l) directly when r_tap=1
                r4 = n69.ShareNorNoZ(cg.get('rf4.wn', 3.0), cg.get('rf4.wn', 3.0),
                                       cg.get('rf4.wp', 0.6), cg.get('rf4.wp', 0.6), f"R4{G}")
                pre.append(r4)
                for i in range(16):
                    r_l0_nets[(G, i)] = d.add(r4, [dbn[(ph[0], i >> 2)], dbn[(pl[0], i & 3)]], f"R{G}{i}_l0")
            elif rmode == 'mini_rtree':
                # Hybrid winning combination: HY3's 4-stage Logical-Effort mini_rtree + nand_inv S-tree with sepl=1!
                dn, rdn = {}, {}
                for p_idx, (hi, lo) in enumerate(pairs):
                    ck = xb.sub(cg, 'l') if (sepl and p_idx == 1) else cg
                    rs = max(400, min(tot - 1200, int(round(tot * ck.get('dp.s', cg.get('dp.s', 0.25))))))
                    ss = tot - rs

                    # R-tree front-end (mini_rtree)
                    rtt = max(200, min(rs - 200, int(round(rs * ck.get('rpin.s', cg.get('rpin.s', 0.45))))))
                    rct = n74_hyb._pin_inv_safe(rtt, ck.get('rin0t.pf', cg.get('rin0t.pf', 0.80)))
                    rcn = n74_hyb._pin_inv_safe(rs - rtt, ck.get('rin0n.pf', cg.get('rin0n.pf', 0.20)))
                    rc1 = fx._inv(ck, 'rin1')
                    d.in_cells += [rcn, rct, rc1]
                    for b in (hi, lo):
                        d.add(rcn, [f"A{b}"], f"rnA{b}")
                        d.add(rct, [f"A{b}"], f"rmA{b}")
                        d.add(rc1, [f"rmA{b}"], f"rtA{b}")

                    hl_lbl = 'L' if p_idx else 'H'
                    r2_0 = row_cells.PinNand2Sym(ck['rd2.wp'], ck['rd2.wn'], f"R{G}{hl_lbl}0")
                    r2_m = row_cells.PinNand2(ck['rd2.wp'], ck['rd2.wp'], ck['rd2.wn'], ck['rd2.wn'], f"R{G}{hl_lbl}m")
                    r2_3 = row_cells.PinNand2Sym(ck['rd2.wp'], ck['rd2.wn'], f"R{G}{hl_lbl}3")
                    pre += [r2_0, r2_m, r2_3]
                    rdn[(hi, 0)] = d.add(r2_0, [f"rnA{hi}", f"rnA{lo}"], f"RD{hi}{lo}n0")
                    rdn[(hi, 1)] = d.add(r2_m, [f"rtA{lo}", f"rnA{hi}"], f"RD{hi}{lo}n1")
                    rdn[(hi, 2)] = d.add(r2_m, [f"rtA{hi}", f"rnA{lo}"], f"RD{hi}{lo}n2")
                    rdn[(hi, 3)] = d.add(r2_3, [f"rtA{hi}", f"rtA{lo}"], f"RD{hi}{lo}n3")

                    # S-tree front-end (nand_inv)
                    dn_p, _, e_cells = _build_2to4_nand_inv(d, cfg, ck, [(hi, lo)], f"{G}{hl_lbl}", ss, make_inv=True)
                    dn.update(dn_p)
                    d.in_cells.append(e_cells[0])
                    pre += e_cells[1:]

                r4 = n69.ShareNorNoZ(cg['rf4.wn'], cg['rf4.wn'], cg['rf4.wp'], cg['rf4.wp'], f"R4{G}")
                pre.append(r4)
                for i in range(16):
                    r_l0_nets[(G, i)] = d.add(r4, [rdn[(ph[0], i >> 2)], rdn[(pl[0], i & 3)]], f"R{G}{i}_l0")
            else:
                # rmode='direct_rtree': direct A / single LO-skew INV(rnA) -> RD(PinNand2Asym) -> R4(ShareNorNoZ)
                pin_r_nm = max(600, min(tot - 1200, nm(cg.get('pin_r', 1.35))))
                pin_s_nm = tot - pin_r_nm
                dn, dbn, e_cells = _build_2to4_nand_inv(d, cfg, cg, pairs, G, pin_s_nm)
                d.in_cells.append(e_cells[0])
                pre += e_cells[1:]

                rd_wpa_d = cg.get('rd.wpa_d', 0.32)
                rd_wna_d = cg.get('rd.wna_d', 0.10)
                rd_wpa_3 = cg.get('rd.wpa_3', rd_wpa_d)
                rd_wna_3 = cg.get('rd.wna_3', rd_wna_d)
                rd_wp = cg.get('rd.wp', 1.15)
                rd_wn = cg.get('rd.wn', 0.20)
                pin_rna = pin_r_nm - nm(rd_wpa_d + rd_wna_d) - nm(rd_wpa_3 + rd_wna_3)
                assert pin_rna >= 400, f"direct R pin overflow: {pin_rna}"
                r_na = _inv_pin(pin_rna, float(cg.get('rin0n.pf', 0.15)), f"RNA{G}")
                rg0 = PinNand2Asym(rd_wp, rd_wp, rd_wn, rd_wn, f"RD{G}0")
                rg2 = PinNand2Asym(rd_wpa_d, rd_wp, rd_wna_d, rd_wn, f"RD{G}2")
                rg3 = PinNand2Asym(rd_wpa_3, rd_wpa_3, rd_wna_3, rd_wna_3, f"RD{G}3")
                r4 = n69.ShareNorNoZ(cg.get('rf4.wn', 3.0), cg.get('rf4.wn', 3.0),
                                       cg.get('rf4.wp', 0.6), cg.get('rf4.wp', 0.6), f"R4{G}")
                d.in_cells.append(r_na)
                pre += [rg0, rg2, rg3, r4]
                rdn = {}
                for hi, lo in pairs:
                    for b in (hi, lo):
                        d.add(r_na, [f"A{b}"], f"rnA{b}")
                    for idx, (ga, gb, gcell) in enumerate([
                        (f"rnA{hi}", f"rnA{lo}", rg0),
                        (f"A{lo}", f"rnA{hi}", rg2),
                        (f"A{hi}", f"rnA{lo}", rg2),
                        (f"A{hi}", f"A{lo}", rg3),
                    ]):
                        rdn[(hi, idx)] = d.add(gcell, [ga, gb], f"RD{hi}{lo}n{idx}")
                for i in range(16):
                    r_l0_nets[(G, i)] = d.add(r4, [rdn[(ph[0], i >> 2)], rdn[(pl[0], i & 3)]], f"R{G}{i}_l0")
        else:
            no_e2s_g = int(cg.get('no_e2share', 1))
            e2_wd = float(cg.get('e2.wd', 0.0))
            if not no_e2s_g:
                c2h = {ch: xb.ShareNorD(cg[f'e2_{ch}.wn'], cg[f'e2_{ch}.ws'] / 2.0, cg[f'e2_{ch}.wq'],
                                        f"E2{G}H{ch}", wd=e2_wd, wnb=cg.get(f'e2_{ch}.wnb')) for ch in (0, 1)}
                pre += list(c2h.values())
                if sepl:
                    cl_g = xb.sub(cg, 'l')
                    cl_wd = float(cl_g.get('e2.wd', e2_wd))
                    c2l = {ch: xb.ShareNorD(cl_g[f'e2_{ch}.wn'], cl_g[f'e2_{ch}.ws'] / 2.0, cl_g[f'e2_{ch}.wq'],
                                            f"E2{G}L{ch}", wd=cl_wd, wnb=cl_g.get(f'e2_{ch}.wnb')) for ch in (0, 1)}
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
            else:
                def mk_e2_pair(c_g, lbl):
                    p = {
                        0: n69.ShareNorNoZ(c_g['e2_0.wn'], c_g.get('e2_0.wnb', c_g['e2_0.wn']),
                                           c_g['e2_0.ws'] / 2.0, c_g['e2_0.wq'], f"E2{lbl}0"),
                        1: n69.ShareNorNoZ(c_g['e2_1.wn'], c_g.get('e2_1.wnb', c_g['e2_1.wn']),
                                           c_g['e2_1.ws'] / 2.0, c_g['e2_1.wq'], f"E2{lbl}1"),
                    }
                    if abs(e23_sc - 1.0) >= 1e-9:
                        wn1 = c_g['e2_1.wn']
                        wnb1 = c_g.get('e2_1.wnb', wn1)
                        p[3] = n69.ShareNorNoZ(
                            max(0.1, round(wn1 * e23_sc, 4)),
                            max(0.1, round(wnb1 * e23_sc, 4)),
                            max(0.1, round((c_g['e2_1.ws'] / 2.0) * e23_sc, 4)),
                            max(0.1, round(c_g['e2_1.wq'] * e23_sc, 4)),
                            f"E2{lbl}3",
                        )
                    return p
                c2h = mk_e2_pair(cg, f"{G}H"); pre += list(c2h.values())
                c2l = mk_e2_pair(xb.sub(cg, 'l'), f"{G}L") if sepl else c2h
                if sepl: pre += list(c2l.values())
                dn = {}
                for p_idx, (hi, lo) in enumerate(pairs):
                    c2 = c2h if p_idx == 0 else c2l
                    dn[(hi, 0)] = d.add(c2[0], [f"tA{hi}", f"tA{lo}"], f"D{hi}{lo}n0")
                    dn[(hi, 1)] = d.add(c2[0], [f"nA{lo}", f"tA{hi}"], f"D{hi}{lo}n1")
                    dn[(hi, 2)] = d.add(c2[1], [f"nA{hi}", f"tA{lo}"], f"D{hi}{lo}n2")
                    dn[(hi, 3)] = d.add(c2.get(3, c2[1]), [f"nA{hi}", f"nA{lo}"], f"D{hi}{lo}n3")
            r2 = {
                0: row_cells.PinNand2Sym(cg['rd2.wp'], cg['rd2.wn'], f"R{G}0"),
                1: row_cells.PinNand2(cg['rd2.wp'], cg['rd2.wp'], cg['rd2.wn'], cg['rd2.wn'], f"R{G}m"),
                3: row_cells.PinNand2Sym(cg['rd2.wp'], cg['rd2.wn'], f"R{G}3"),
            }
            r4 = n69.ShareNorNoZ(cg['rf4.wn'], cg['rf4.wn'], cg['rf4.wp'], cg['rf4.wp'], f"R4{G}")
            pre += list(r2.values()) + [r4]
            rdn = {}
            for hi, lo in pairs:
                na_hi, na_lo = (f"rnA{hi}", f"rnA{lo}") if rmode == 'mini_rtree' else (f"nA{hi}", f"nA{lo}")
                ta_hi, ta_lo = (f"rtA{hi}", f"rtA{lo}") if rmode == 'mini_rtree' else (f"tA{hi}", f"tA{lo}")
                rdn[(hi, 0)] = d.add(r2[0], [na_hi, na_lo], f"RD{hi}{lo}n0")
                rdn[(hi, 1)] = d.add(r2[1], [ta_lo, na_hi], f"RD{hi}{lo}n1")
                rdn[(hi, 2)] = d.add(r2[1], [ta_hi, na_lo], f"RD{hi}{lo}n2")
                rdn[(hi, 3)] = d.add(r2[3], [ta_hi, ta_lo], f"RD{hi}{lo}n3")
            for i in range(16):
                r_l0_nets[(G, i)] = d.add(r4, [rdn[(ph[0], i >> 2)], rdn[(pl[0], i & 3)]], f"R{G}{i}_l0")

        use_ext = float(cg.get('f4.rext', 0.0)) > 0.0
        c4 = F4Flex(cg, G, legs=f4_legs, hl_swap=f4_hl_swap, has_ext=use_ext)
        pre.append(c4)
        ins4 = [dn[(ph[0], a)] for a in range(4)] + [dn[(pl[0], b)] for b in range(4)]
        if use_ext:
            ins4 += [r_l0_nets[(G, i)] for i in range(16)]
        d.add(c4, ins4, " ".join(f"{G}{i}" for i in range(16)))

        if x_nor == 1 and G == 'P':
            cfl = FootNorAsymX(cg, G, cfg['ny.w'], cfg.get('nyp.w', 1.8))
            pre.append(cfl)
            for i in range(16):
                lines_s[(G, i)] = f"{G}{i}"
                lines_r[(G, i)] = f"{G}{i}"
                outs = f"VY{i} XP{i}" if x_grp == 16 else f"VY{i} XP{i}_0 XP{i}_1"
                d.add(cfl, [r_l0_nets[(G, i)], f"{G}{i}"], outs)
                direct_y.add(i)
        else:
            cfl = (FootNorAsym if fl_asym else n74_hyb.FootNor)(
                cg, G, cfg['nz.w'] if G == 'Q' else cfg['ny.w'],
                cfg.get('nzp.w', 1.4) if G == 'Q' else cfg.get('nyp.w', 1.8)
            )
            pre.append(cfl)
            for i in range(16):
                lines_s[(G, i)] = f"{G}{i}"
                lines_r[(G, i)] = f"{G}{i}"
                rail = f"VZ{i}_0" if G == 'Q' else f"VY{i}"
                d.add(cfl, [r_l0_nets[(G, i)], f"{G}{i}"], rail)
                (direct_z if G == 'Q' else direct_y).add(i)

    rc = row_cells.RowArmSplit(cfg)
    grp = int(cfg.get('grp', 4))
    ygrp = int(cfg.get('ygrp', 16))
    for r in range(256):
        hi, lo = r >> 4, r & 15
        x_net = (f"XP{hi}" if x_grp == 16 else f"XP{hi}_{(r >> 3) & 1}") if x_nor == 1 else f"X{r // grp}"
        d.add(rc, [
            lines_s[('P', hi)], lines_r[('P', hi)],
            lines_s[('Q', lo)], lines_r[('Q', lo)],
            x_net,
            f"VY{r // ygrp}" if (rc.aa > 0 or rc.ay > 0) else 'VSS',
            f"VZ{lo}_0" if (rc.az > 0 and rc.nzr == 0) else 'VSS',
        ], f"WL{r}")

    d.row_cells = [rc]
    d.pre_cells = d.in_cells + pre
    d.mf_nm = int(cfg.get('mf_nm', 500))
    d.cfg_ = cfg
    d.rail_tracks = 32
    return d


def _build_esnor(cfg, name):
    """Pure static 5-stage CMOS decoder: A/nA -> NAND2(DB) -> ShareNor4(P/Q active-HIGH) -> Row ShareNAND2 -> HI-skew INV(WL).
    Uses 16 left M4 tracks (no VY/VZ/FootNor)."""
    d = fx.Design(name)
    d.in_cells, pre = [], []
    sepq = int(cfg.get('sepq', 1))
    tot = nm(cfg.get('pin.tot', 5.0))
    f4_legs = int(cfg.get('f4_legs', 4))

    for G, pairs in (('P', ((7, 6), (5, 4))), ('Q', ((3, 2), (1, 0)))):
        cg = xb.sub(cfg, 'q') if (sepq and G == 'Q') else cfg
        ph, pl = pairs[0], pairs[1]
        _, dbn, e_cells = _build_2to4_nand_inv(d, cfg, cg, pairs, G, tot, make_inv=False)
        d.in_cells.append(e_cells[0])
        pre += e_cells[1:]

        c4 = ShareNor4(cg, G, legs=f4_legs)
        pre.append(c4)
        ins4 = [dbn[(ph[0], a)] for a in range(4)] + [dbn[(pl[0], b)] for b in range(4)]
        d.add(c4, ins4, " ".join(f"{G}{i}" for i in range(16)))

    rc_cfg = dict(cfg)
    rc_cfg['row_kp'] = 0.0
    rc_cfg['az.w'] = 0.0
    rc = RowNandInv(rc_cfg)
    grp = int(cfg.get('grp', 4))
    for r in range(256):
        hi, lo = r >> 4, r & 15
        d.add(rc, [f"P{hi}", 'VSS', f"Q{lo}", 'VSS', f"X{r // grp}", 'VSS', 'VSS'], f"WL{r}")

    d.row_cells = [rc]
    d.pre_cells = d.in_cells + pre
    d.mf_nm = int(cfg.get('mf_nm', 500))
    d.cfg_ = cfg
    d.rail_tracks = 16
    return d


def _build_crinv(cfg, name):
    """Row = ShareNAND2(P, Q) -> HI-skew INV(WL) with active-HIGH P/Q (+ optional FootNor armed fall)."""
    d = fx.Design(name)
    d.in_cells, pre = [], []
    sepq = int(cfg.get('sepq', 1))
    tot = nm(cfg.get('pin.tot', 5.0))
    has_fn = int(cfg.get('c_has_fn', 1))
    f4_legs = int(cfg.get('f4_legs', 4))

    lines_r = {}
    for G, pairs in (('P', ((7, 6), (5, 4))), ('Q', ((3, 2), (1, 0)))):
        cg = xb.sub(cfg, 'q') if (sepq and G == 'Q') else cfg
        ph, pl = pairs[0], pairs[1]
        dn, dbn, e_cells = _build_2to4_nand_inv(d, cfg, cg, pairs, G, tot)
        d.in_cells.append(e_cells[0])
        pre += e_cells[1:]

        r4 = n69.ShareNorNoZ(cg.get('rf4.wn', 3.0), cg.get('rf4.wn', 3.0),
                               cg.get('rf4.wp', 0.6), cg.get('rf4.wp', 0.6), f"R4{G}")
        pre.append(r4)
        r_nets = [d.add(r4, [dbn[(ph[0], i >> 2)], dbn[(pl[0], i & 3)]], f"R{G}{i}_l0") for i in range(16)]
        lines_r[G] = r_nets

        c4 = F4Flex(cg, G, legs=f4_legs, hl_swap=0, has_ext=False)
        cp_drv = fx.Cell('INV', cg.get('pq_inv.wn', 1.2), cg.get('pq_inv.wp', 6.0))
        pre += [c4, cp_drv]
        ins4 = [dn[(ph[0], a)] for a in range(4)] + [dn[(pl[0], b)] for b in range(4)]
        pbs = [f"{G}b{i}" for i in range(16)]
        d.add(c4, ins4, " ".join(pbs))
        for i in range(16):
            d.add(cp_drv, [pbs[i]], f"{G}{i}")

        if has_fn:
            # S is active-HIGH {G}{i} here -> wait: FootNor expects S active-LOW!
            # So pass active-LOW {G}b{i} as S into FootNor! (Exact same polarity!)
            cfl = n74_hyb.FootNor(cg, G, cfg.get('nz.w', 16.0) if G == 'Q' else cfg.get('ny.w', 12.0),
                                  cfg.get('nzp.w', 1.4) if G == 'Q' else cfg.get('nyp.w', 1.8))
            pre.append(cfl)
            for i in range(16):
                rail = f"VZ{i}_0" if G == 'Q' else f"VY{i}"
                d.add(cfl, [r_nets[i], pbs[i]], rail)

    rc = RowNandInv(cfg)
    grp = int(cfg.get('grp', 4))
    ygrp = int(cfg.get('ygrp', 16))
    for r in range(256):
        hi, lo = r >> 4, r & 15
        d.add(rc, [
            f"P{hi}", lines_r['P'][hi],
            f"Q{lo}", lines_r['Q'][lo],
            f"X{r // grp}",
            f"VY{r // ygrp}" if has_fn else 'VSS',
            f"VZ{lo}_0" if has_fn else 'VSS',
        ], f"WL{r}")

    d.row_cells = [rc]
    d.pre_cells = d.in_cells + pre
    d.mf_nm = int(cfg.get('mf_nm', 500))
    d.cfg_ = cfg
    d.rail_tracks = 32
    return d


def _build_d332(cfg, name):
    """2+3+3 pure NAND+INV pipeline (4+8+8 = 20 M4 tracks) + Row NAND3 -> HI-skew INV(WL)."""
    d = fx.Design(name)
    d.in_cells, pre = [], []
    tot = nm(cfg.get('pin.tot', 5.0))
    na_pf = float(cfg.get('d3_na.pf', 0.72))

    # Bank S: A7,A6 (each feeds 1 g2 + 1 g3 NAND2 + S_NA inverter)
    s_wna = cfg.get('d3_s.wna', 0.90)
    s_wpa = cfg.get('d3_s.wpa', 0.25)
    s_wna3 = cfg.get('d3_s.wna3', s_wna)
    s_wpa3 = cfg.get('d3_s.wpa3', s_wpa)
    ml_wna = cfg.get('d3_ml.wna', 0.75)
    ml_wpa = cfg.get('d3_ml.wpa', 0.18)
    ml_wna3 = cfg.get('d3_ml.wna3', ml_wna)
    ml_wpa3 = cfg.get('d3_ml.wpa3', ml_wpa)

    # A7, A6
    pin_s_inv = tot - nm(s_wna + s_wpa) - nm(s_wna3 + s_wpa3)
    assert pin_s_inv >= 400, f"D332 S pin overflow: {pin_s_inv}"
    cs_na = _inv_pin(pin_s_inv, na_pf, "S_NA")
    # S NAND2 -> S_INV (early direct A always on bottom pin A!)
    cs_einv = fx.Cell('INV', cfg.get('d3_si.wn', 1.0), cfg.get('d3_si.wp', 5.5))
    gs0 = PinNand2Asym(cfg.get('d3_s.wp', 0.30), cfg.get('d3_s.wp', 0.30), cfg.get('d3_s.wn', 1.20), cfg.get('d3_s.wn', 1.20), "SD0")
    gs2 = PinNand2Asym(s_wpa, cfg.get('d3_s.wp', 0.30), s_wna, cfg.get('d3_s.wn', 1.20), "SD2")
    gs3 = PinNand2Asym(s_wpa3, s_wpa3, s_wna3, s_wna3, "SD3")
    d.in_cells.append(cs_na)
    pre += [cs_einv, gs0, gs2, gs3]
    for b in (7, 6):
        d.add(cs_na, [f"A{b}"], f"nA{b}")
    for i, (ga, gb, gc) in enumerate([
        ("nA7", "nA6", gs0),
        ("A6", "nA7", gs2),
        ("A7", "nA6", gs2),
        ("A7", "A6", gs3),
    ]):
        sb = d.add(gc, [ga, gb], f"Sb{i}")
        d.add(cs_einv, [sb], f"S{i}")

    # M (A5,A4,A3) & L (A2,A1,A0)
    pin_ml_inv = tot - 3 * nm(ml_wna + ml_wpa) - nm(ml_wna3 + ml_wpa3)
    assert pin_ml_inv >= 400, f"D332 ML pin overflow: {pin_ml_inv}"
    cml_na = _inv_pin(pin_ml_inv, na_pf, "ML_NA")
    cm_inv = fx.Cell('INV', cfg.get('d3_mi.wn', 1.2), cfg.get('d3_mi.wp', 7.0))
    cl_inv = fx.Cell('INV', cfg.get('d3_li.wn', 1.4), cfg.get('d3_li.wp', 8.5))
    d.in_cells.append(cml_na)
    pre += [cm_inv, cl_inv]

    wn_n3 = cfg.get('d3_ml.wn', 1.30)
    wp_n3 = cfg.get('d3_ml.wp', 0.30)
    # 4 NAND3 gate templates sorted by number of direct-A inputs (0, 1, 2, 3): direct-A always bottom!
    n3_cells = {
        0: PinNand3(wp_n3, wp_n3, wp_n3, wn_n3, wn_n3, wn_n3, "N3D0"),
        1: PinNand3(ml_wpa, wp_n3, wp_n3, ml_wna, wn_n3, wn_n3, "N3D1"),
        2: PinNand3(ml_wpa, ml_wpa, wp_n3, ml_wna, ml_wna, wn_n3, "N3D2"),
        3: PinNand3(ml_wpa3, ml_wpa3, ml_wpa3, ml_wna3, ml_wna3, ml_wna3, "N3D3"),
    }
    pre += [n3_cells[k] for k in range(4)]

    for b in range(6):
        d.add(cml_na, [f"A{b}"], f"nA{b}")
    for p in range(8):
        dirs_m = [f"A{5 - k}" for k in range(3) if ((p >> (2 - k)) & 1)]
        invs_m = [f"nA{5 - k}" for k in range(3) if not ((p >> (2 - k)) & 1)]
        mb = d.add(n3_cells[len(dirs_m)], dirs_m + invs_m, f"Mb{p}")
        d.add(cm_inv, [mb], f"M{p}")

        dirs_l = [f"A{2 - k}" for k in range(3) if ((p >> (2 - k)) & 1)]
        invs_l = [f"nA{2 - k}" for k in range(3) if not ((p >> (2 - k)) & 1)]
        lb = d.add(n3_cells[len(dirs_l)], dirs_l + invs_l, f"Lb{p}")
        d.add(cl_inv, [lb], f"L{p}")

    rc = RowNand3Inv(cfg)
    grp_sm = int(cfg.get('d3_grp', 8))
    for r in range(256):
        s_i = r >> 6
        m_i = (r >> 3) & 7
        l_i = r & 7
        d.add(rc, [f"S{s_i}", f"M{m_i}", f"L{l_i}", f"XS{r // grp_sm}", f"XM{r // grp_sm}"], f"WL{r}")

    d.row_cells = [rc]
    d.pre_cells = d.in_cells + pre
    d.mf_nm = int(cfg.get('mf_nm', 500))
    d.cfg_ = cfg
    d.rail_tracks = 20
    return d


def audit(d):
    errs = []
    net = d.netlist()
    fets = reduced.flatten(net)
    pins = {}
    mw = 1e9
    for (dr, gt, sr, bd), sizing in fets:
        if '83u' in sizing:
            continue
        m = re.search(r'w=(\d+)n', ' '.join(sizing))
        if m:
            w = int(m.group(1))
            mw = min(mw, w)
            if gt.startswith('A') and len(gt) == 2 and gt[1].isdigit():
                pins[gt] = pins.get(gt, 0) + w
    pvals = [pins.get(f"A{k}", 0) for k in range(8)]
    if mw < 100:
        errs.append(f"W<100nm ({mw})")
    if min(pvals) < 3000 or max(pvals) > 5000:
        errs.append(f"pin width sum {pvals}")

    # Honest row width accounting consistent with row_cells + n74_hyb
    n_left = getattr(d, 'rail_tracks', 32)
    left_ch = 9.760 if n_left == 32 else (0.30 + n_left * 0.28 + 0.50)
    xmargin = float(os.environ.get('XMARGIN', '0.9'))
    row_w = round(left_ch + 0.28 + d.row_cells[0].lay_w() + 0.308 + xmargin, 3)
    row_max = float(os.environ.get('ROW_MAX', '29.5'))
    if row_w > row_max:
        errs.append(f"row width {row_w} > {row_max}")
    return dict(ok=not errs, errs=errs, min_w=mw, pin=pvals, row_w=row_w, left_rails=n_left)
