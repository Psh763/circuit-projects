#!/usr/bin/env python3
"""Parametric Top-Level KLayout Generator & Verifier for n74_hyb 256-row WL Decoder.

Supports:
  klayout -b -r lay_n74_full.py -rd MODE=test_blocks -rd CFG=<cfg.json> -rd NAME=<TAG>
  klayout -b -r lay_n74_full.py -rd MODE=full        -rd CFG=<cfg.json> -rd NAME=<TAG>
"""
import json
import math
import os
import subprocess
import sys

import pya

for _p in ('../../05_scripts/arch', '../../05_scripts/layout', '../../05_scripts/verify'):
    if _p not in sys.path: sys.path.insert(0, _p)

import lay_lib as L
import n76_arch as n74_hyb

M4_X0 = 300
M4_W = 140
M4_PITCH = 280
GAP_SAME = 480  # >= 480: allows centered gate pad (x1+205..x1+275) with >=140nm poly space to both active edges
T3 = (560, 630)

XJ_GND_X0 = 28000
XJ_GND_X1 = 28140
XJ_VDD_X0 = 28240
XJ_VDD_X1 = 28380
ROW_RIGHT_X = 28415

DRC_SCRIPT = '../../drc_run.sh'
LVS_STD = '../../05_scripts/layout/lvs_dec.lvs'
LVS_MF = '../../05_scripts/layout/lvs_dec_mf.lvs'


def m4_rect(tr):
    x0 = M4_X0 + tr * M4_PITCH
    return x0, x0 + M4_W


def m4_cx(tr):
    return M4_X0 + tr * M4_PITCH + M4_W // 2


def split_int(total, k):
    q, r = divmod(total, k)
    return [q + (1 if i < r else 0) for i in range(k)]


def split_int_min(total, k, min_w=100, mf_nm=500):
    if total <= 0 or k <= 1:
        return [total] if k <= 1 else [total] + [0] * (k - 1)
    if total >= k * min_w:
        return split_int(total, k)
    k_act = 1 if total <= mf_nm else min(k, max(1, total // min_w))
    part = split_int(total, k_act)
    return part + [0] * (k - len(part))


def col_center(c):
    return (c['x0'] + c['x1']) // 2


def run_drc(gds_path, top_cell, out_dir):
    base = os.path.splitext(os.path.basename(gds_path))[0]
    lyrdb = os.path.join(out_dir, f'{base}.lyrdb')
    log_p = os.path.join(out_dir, f'{base}_drc.log')
    cmd = ['bash', DRC_SCRIPT, gds_path, lyrdb, log_p, top_cell]
    r = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
    items = 0
    if os.path.exists(lyrdb):
        with open(lyrdb) as f:
            items = f.read().count('<item>')
    return items, lyrdb, log_p, (r.stdout or '') + (r.stderr or '')


def run_lvs(gds_path, top_cell, ref_sp, out_dir, tag='mf', lvs_script=LVS_MF):
    base = os.path.splitext(os.path.basename(gds_path))[0]
    lvsdb = os.path.join(out_dir, f'{base}_{tag}.lvsdb')
    ext = os.path.join(out_dir, f'{base}_{tag}_extracted.cir')
    env = dict(os.environ)
    env['LVS_GDS'] = gds_path
    env['LVS_TOP'] = top_cell
    env['LVS_DB'] = lvsdb
    env['LVS_EXT'] = ext
    env['LVS_REF'] = ref_sp
    r = subprocess.run(['klayout', '-b', '-r', lvs_script], env=env,
                       stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
    out = (r.stdout or '') + '\n' + (r.stderr or '')
    ok = 'LVS_COMPARE_RESULT: true' in out
    return ok, out, lvsdb, ext


def add_v1_m2_m3_pad(rb, cx, y_m1_row, yr_m3, extend_m1_to=None, m2_y_span=None):
    """Connect M1 bar (CT/CB/PADC) via 65x65 V1 -> M2 -> 70x70 V2 -> M3 at center cx."""
    rb.box('v1', cx - 32, y_m1_row[0], cx + 33, y_m1_row[1])
    if extend_m1_to is not None:
        x_a, x_b = extend_m1_to
        rb.box('m1', x_a, y_m1_row[0], x_b, y_m1_row[1])
    ym3 = (yr_m3[0] + yr_m3[1]) // 2
    v2h = L.V2 // 2
    m2_bot = min(y_m1_row[0] - 35, ym3 - v2h - 35)
    m2_top = max(y_m1_row[1] + 35, ym3 + v2h + 35)
    if m2_y_span is not None:
        m2_bot = min(m2_bot, m2_y_span[0])
        m2_top = max(m2_top, m2_y_span[1])
    rb.box('m2', cx - 70, m2_bot, cx + 70, m2_top)
    rb.box('v2', cx - v2h, ym3 - v2h, cx + v2h, ym3 + v2h)
    rb.box('m3', cx - 70, yr_m3[0], cx + 70, yr_m3[1])


def add_gate_pad(rb, cols_to_connect, cx, yr_m3, m2_y_span=None):
    """Create poly->cont->M1->V1->M2->V2->M3 gate landing centered at cx."""
    xl = cx - 37
    rb.pad('S', xl)  # draws poly [xl..xl+75, 348..423], cont [xl+5..xl+70, 353..418], m1 [xl-30..xl+105, 353..418]
    for c in cols_to_connect:
        if cx < c['x0']:
            rb.box('poly', cx - 37, L.GY['S'][0], c['x0'], L.GY['S'][1])
        elif cx > c['x1']:
            rb.box('poly', c['x1'], L.GY['S'][0], cx + 38, L.GY['S'][1])
    # V1 on M1 pad (cx - 32 .. cx + 33 matches cont!)
    add_v1_m2_m3_pad(rb, cx, L.PADC['S'], yr_m3, extend_m1_to=(cx - 70, cx + 70), m2_y_span=m2_y_span)


class CustomRB:
    """Wrapper over lay_lib.RB allowing custom gaps, fixed X positions across folds, and continuous wells."""

    def __init__(self, ly, cell, x0=14400):
        self.rb = L.RB(ly, cell, x0=x0)
        self.ly = ly
        self.cell = cell
        self.cols = []

    def add_col(self, kind, W, gates, top_net=None, bot_net=None, gap_override=None, fixed_x0=None):
        if fixed_x0 is not None:
            self.rb.x = fixed_x0
        elif self.cols:
            prev = self.cols[-1]
            g = gap_override if gap_override is not None else (GAP_SAME if prev['kind'] == kind else L.GAP_PN)
            self.rb.x = prev['x1'] + g
        col = self.rb.column(kind, W, gates, top_net=top_net, bot_net=bot_net)
        self.cols.append(col)
        return col

    def finalize_wells(self, well_bounds=None):
        if well_bounds is not None:
            well_meta = []
            for kind, wx0, wx1 in well_bounds:
                if kind == 'P':
                    self.rb.box('nwell', wx0, 0, wx1, L.ROW)
                    self.rb.box('pplus', wx0, 0, wx1, L.ROW)
                else:
                    self.rb.box('pwell', wx0, 0, wx1, L.ROW)
                    self.rb.box('nplus', wx0, 0, wx1, L.ROW)
                well_meta.append((kind, wx0, wx1, []))
            return well_meta
        if not self.cols:
            return []
        blocks = []
        cur_kind = self.cols[0]['kind']
        bx0 = self.cols[0]['x0'] - L.NWM
        bx1 = self.cols[0]['x1'] + L.NWM
        clist = [self.cols[0]]
        for c in self.cols[1:]:
            if c['kind'] == cur_kind:
                bx1 = c['x1'] + L.NWM
                clist.append(c)
            else:
                blocks.append((cur_kind, bx0, bx1, clist))
                cur_kind = c['kind']
                bx0 = c['x0'] - L.NWM
                bx1 = c['x1'] + L.NWM
                clist = [c]
        blocks.append((cur_kind, bx0, bx1, clist))

        n_b = len(blocks)
        bounds = []
        for idx, (kind, x0, x1, cl) in enumerate(blocks):
            lx = x0 if idx == 0 else bounds[-1][1]
            if idx + 1 < n_b:
                rx = (cl[-1]['x1'] + blocks[idx + 1][3][0]['x0']) // 2
            else:
                rx = x1
            bounds.append((lx, rx))

        well_meta = []
        for (kind, _, _, cl), (wx0, wx1) in zip(blocks, bounds):
            if kind == 'P':
                self.rb.box('nwell', wx0, 0, wx1, L.ROW)
                self.rb.box('pplus', wx0, 0, wx1, L.ROW)
            else:
                self.rb.box('pwell', wx0, 0, wx1, L.ROW)
                self.rb.box('nplus', wx0, 0, wx1, L.ROW)
            well_meta.append((kind, wx0, wx1, cl))
        return well_meta


def make_tap_cell(ly, cname, well_meta, xj_gnd_x=None, xj_vdd_x=None, right_x=None):
    if xj_gnd_x is None:
        xj_gnd_x = (XJ_GND_X0, XJ_GND_X1)
    if xj_vdd_x is None:
        xj_vdd_x = (XJ_VDD_X0, XJ_VDD_X1)
    if right_x is None:
        right_x = ROW_RIGHT_X
    cell = ly.create_cell(cname)
    rb = L.RB(ly, cell, x0=0)
    min_x = well_meta[0][1]
    has_gnd = False
    has_vdd = False

    for kind, wx0, wx1, clist in well_meta:
        if kind == 'P':
            rb.box('nwell', wx0, 0, wx1, L.ROW)
            rb.box('nplus', wx0, 0, wx1, L.ROW)
        else:
            rb.box('pwell', wx0, 0, wx1, L.ROW)
            rb.box('pplus', wx0, 0, wx1, L.ROW)

        act_ranges = []
        for c in clist:
            cx = col_center(c)
            ax0 = max(wx0 + 80, min(c['x0'] + 30, cx - 100))
            ax1 = min(wx1 - 80, max(c['x1'] - 30, cx + 100))
            if ax1 - ax0 < 140:
                ax0 = max(wx0 + 80, cx - 80)
                ax1 = min(wx1 - 80, cx + 80)
            if ax1 >= ax0 + 135:
                rb.box('active', ax0, L.ACT[0], ax1, L.ACT[1])
                rb.box('m1', ax0, L.MID[0], ax1, L.MID[1])
                c0 = ax0 + 35
                while c0 + L.CW <= ax1 - 35:
                    rb.box('cont', c0, L.MID[0], c0 + L.CW, L.MID[1])
                    c0 += L.CW + L.CSP
                act_ranges.append((ax0, ax1))

            if c['bot_net'] is not None:
                rb.box('m1', min(ax0, cx - 70), L.MID[0], max(ax1, cx + 70), L.MID[1])
                rb.box('v1', cx - 32, L.MID[0], cx + 33, L.MID[1])
                rb.box('m2', cx - 70, 0, cx + 70, L.ROW)
                if kind == 'N':
                    has_gnd = True
                    rb.box('v2', cx - 35, 95, cx + 35, 165)
                else:
                    has_vdd = True
                    rb.box('v2', cx - 35, 605, cx + 35, 675)

        if len(act_ranges) > 1:
            rb.box('m1', act_ranges[0][0], L.MID[0], act_ranges[-1][1], L.MID[1])

    if has_gnd or any(k == 'N' for k, _, _, _ in well_meta):
        rb.box('m3', min_x, 60, right_x, 200)
        xg0, xg1 = xj_gnd_x
        xgc = (xg0 + xg1) // 2
        rb.box('v2', xgc - 35, 95, xgc + 35, 165)
        rb.box('m2', xg0, 0, xg1, L.ROW)
    if has_vdd or any(k == 'P' for k, _, _, _ in well_meta):
        rb.box('m3', min_x, 570, right_x, 710)
        xv0, xv1 = xj_vdd_x
        xvc = (xv0 + xv1) // 2
        rb.box('v2', xvc - 35, 605, xvc + 35, 675)
        rb.box('m2', xv0, 0, xv1, L.ROW)
    return cell


def build_inv_block(ly, cell_prefix, wn, wp, xdev=14400, max_w=5500):
    """Build 1 or k folded rows for INV (A Y VDD VSS)."""
    k = max(1, math.ceil(max(wn, wp) / max_w))
    wns = split_int(wn, k)
    wps = split_int(wp, k)
    x0_p = xdev
    x0_n = xdev + max(wps) + L.GAP_PN
    x_in = (x0_p + max(wps) + x0_n) // 2
    x_out = max(x0_n + max(wns) + 60, x0_n + max(wns) // 2 + 230)

    rows = []
    wm_ref = None
    pin_info = {}
    for r in range(k):
        rc = ly.create_cell(f'{cell_prefix}_R{r}')
        crb = CustomRB(ly, rc, x0=xdev)
        rb = crb.rb
        c_p = crb.add_col('P', wps[r], ['S'], top_net='Y', bot_net='VDD', fixed_x0=x0_p)
        c_n = crb.add_col('N', wns[r], ['S'], top_net='Y', bot_net='GND', fixed_x0=x0_n)
        wm = crb.finalize_wells()
        if r == 0:
            wm_ref = wm

        rb.box('m1', c_p['top'][0], L.CT[0], c_n['top'][1], L.CT[1])
        add_gate_pad(rb, [c_p, c_n], x_in, L.T1,
                     m2_y_span=(0 if (k > 1 and r > 0) else 225, L.ROW if (k > 1 and r + 1 < k) else 453))

        rb.box('m1', c_n['top'][0], L.CT[0], x_out + 70, L.CT[1])
        m2_span = (0 if (k > 1 and r > 0) else 405, L.ROW if (k > 1 and r + 1 < k) else 610)
        add_v1_m2_m3_pad(rb, x_out, L.CT, L.T2, m2_y_span=m2_span)

        rows.append((rc, wm_ref))
        if r == 0:
            pin_info = {
                'A': (x_in, L.T1),
                'Y': (x_out, L.T2),
                'well_meta': wm_ref,
                'right_x': x_out + 120,
            }
    return rows, pin_info


def build_nor2r_block(ly, cell_prefix, wna, wnb, wpa, wpb, xdev=14400, max_w=3600):
    """Build 1 or k folded rows for NOR2R (A B Y VDD VSS): [N_B, N_A, P_A, P_B]."""
    k = max(1, math.ceil(max(wna, wnb, wpa, wpb) / max_w))
    unas = split_int_min(wna, k, min_w=100)
    unbs = split_int_min(wnb, k, min_w=100)
    upas = split_int_min(wpa, k, min_w=100)
    upbs = split_int_min(wpb, k, min_w=100)

    x0_nb = xdev
    x0_na = x0_nb + max(unbs) + GAP_SAME
    x0_pa = x0_na + max(unas) + L.GAP_PN
    x0_pb = x0_pa + max(upas) + GAP_SAME
    x_pad_a = (x0_na + max(unas) + x0_pa) // 2
    x_pad_bl = x0_nb - 205
    x_pad_br = (x0_pa + max(upas) + x0_pb) // 2
    x_yn = (x0_nb + max(unbs) + x0_na) // 2
    x_yp = x0_pb + max(100, max(upbs) // 2)
    x_vp = max(x0_pb + max(upbs) + 150, x_yp + 230)

    last_nb = max(i for i, w in enumerate(unbs) if w > 0)
    last_na = max(i for i, w in enumerate(unas) if w > 0)
    last_pa = max(i for i, w in enumerate(upas) if w > 0)
    last_pb = max(i for i, w in enumerate(upbs) if w > 0)
    last_y = max(last_nb, last_na, last_pb)
    last_vp = max(last_pa, last_pb)
    last_a = max(last_na, last_pa)

    rows = []
    wm_ref = None
    wbounds_ref = None
    pin_info = {}
    sup_m2_x = {}
    for r in range(k):
        rc = ly.create_cell(f'{cell_prefix}_R{r}')
        crb = CustomRB(ly, rc, x0=xdev)
        rb = crb.rb
        c_nb = crb.add_col('N', unbs[r], ['S'], top_net='Y', bot_net='GND', fixed_x0=x0_nb) if unbs[r] > 0 else None
        c_na = crb.add_col('N', unas[r], ['S'], top_net='Y', bot_net='GND', fixed_x0=x0_na) if unas[r] > 0 else None
        c_pa = crb.add_col('P', upas[r], ['S'], top_net='vp', bot_net='VDD', fixed_x0=x0_pa) if upas[r] > 0 else None
        c_pb = crb.add_col('P', upbs[r], ['S'], top_net='vp', bot_net=None, fixed_x0=x0_pb) if upbs[r] > 0 else None
        for sk, scol in (('nb', c_nb), ('na', c_na), ('pa', c_pa)):
            if scol is not None:
                sup_m2_x.setdefault(sk, (scol['bot'][0] + scol['bot'][1]) // 2)
            elif sk in sup_m2_x:
                sx = sup_m2_x[sk]
                rb.box('m2', sx - 70, 0, sx + 70, L.ROW)
        if r == 0:
            wm_ref = crb.finalize_wells()
            wbounds_ref = [(kind, wx0, wx1) for kind, wx0, wx1, _ in wm_ref]
        else:
            crb.finalize_wells(well_bounds=wbounds_ref)

        if c_nb or c_na:
            xs_n = [c['top'][0] for c in (c_nb, c_na) if c] + [c['top'][1] for c in (c_nb, c_na) if c] + [x_yn - 70, x_yn + 70]
            rb.box('m1', min(xs_n), L.CT[0], max(xs_n), L.CT[1])
        if c_pa or c_pb:
            xs_vp = [c['top'][0] for c in (c_pa, c_pb) if c] + [c['top'][1] for c in (c_pa, c_pb) if c] + [x_vp - 70, x_vp + 70]
            rb.box('m1', min(xs_vp), L.CT[0], max(xs_vp), L.CT[1])

        cols_a = [c for c in (c_na, c_pa) if c is not None]
        if cols_a:
            add_gate_pad(rb, cols_a, x_pad_a, L.T1,
                         m2_y_span=(0 if r > 0 else 225, L.ROW if r < last_a else 453))
        elif r < last_a:
            rb.box('m2', x_pad_a - 70, 0, x_pad_a + 70, L.ROW)

        if c_nb is not None:
            add_gate_pad(rb, [c_nb], x_pad_bl, L.T2,
                         m2_y_span=(0 if r > 0 else 318, L.ROW if r < last_nb else 475))
        if c_pb is not None:
            add_gate_pad(rb, [c_pb], x_pad_br, L.T2,
                         m2_y_span=(0 if r > 0 else 318, L.ROW if r < last_pb else 475))
        if c_nb is not None and c_pb is not None:
            rb.box('m3', x_pad_bl - 70, L.T2[0], x_pad_br + 70, L.T2[1])

        if c_pb is not None:
            add_v1_m2_m3_pad(
                rb, x_yp, L.CB, T3,
                extend_m1_to=(min(c_pb['bot'][0], x_yp - 70), max(c_pb['bot'][1], x_yp + 70)),
                m2_y_span=(0 if r > 0 else 170, L.ROW if r < last_y else 630),
            )
        elif r <= last_y and (c_nb or c_na):
            rb.box('m2', x_yp - 70, 0 if r > 0 else 535, x_yp + 70, L.ROW if r < last_y else 630)
            rb.box('v2', x_yp - 35, T3[0], x_yp + 35, T3[1])
            rb.box('m3', x_yp - 70, T3[0], x_yp + 70, T3[1])

        if c_nb or c_na:
            add_v1_m2_m3_pad(rb, x_yn, L.CT, T3, m2_y_span=(535, 630))
            rb.box('m3', x_yn - 70, T3[0], x_yp + 70, T3[1])

        if c_pa or c_pb:
            rb.box('v1', x_vp - 32, L.CT[0], x_vp + 33, L.CT[1])
            rb.box('m2', x_vp - 70, 0 if r > 0 else (L.CT[0] - 35), x_vp + 70,
                   L.ROW if r < last_vp else (L.CT[1] + 35))

        rows.append((rc, wm_ref))
        if r == 0:
            pin_info = {
                'A': (x_pad_a, L.T1),
                'B': (x_pad_bl, L.T2),
                'Y': (x_yn, T3),
                'X_m2_x': x_vp,
                'well_meta': wm_ref,
                'right_x': x_vp + 120,
            }
    return rows, pin_info


def build_nor2lsd_block(ly, cell_prefix, sc, xdev=14400, max_w=3600):
    """Build 1 or k folded rows for NOR2LSD (A B X Y VDD VSS), wd=0 only."""
    assert getattr(sc, 'wd', 0) == 0, f'e2.wd > 0 not supported in n77 layout yet (wd={sc.wd})'
    return build_nor2r_block(ly, cell_prefix, sc.wn, sc.wnb, sc.ws, sc.wq, xdev=xdev, max_w=max_w)


def build_nand2a_block(ly, cell_prefix, wt, wb, wpa, wpb, xdev=14400, max_w=3600):
    """Build 1 or k folded rows for NAND2A (A B Y VDD VSS): [P_A, N_A(bot=n0,top=Y), N_B(bot=GND,top=n0), P_B]."""
    k = max(1, math.ceil(max(wt, wb, wpa, wpb) / max_w))
    wts = split_int(wt, k)
    wbs = split_int(wb, k)
    wpas = split_int(wpa, k)
    wpbs = split_int(wpb, k)

    x0_pa = xdev
    x0_na = x0_pa + max(wpas) + L.GAP_PN
    x0_nb = x0_na + max(wts) + 560
    x0_pb = x0_nb + max(wbs) + L.GAP_PN
    x_pad_a = (x0_pa + max(wpas) + x0_na) // 2
    x_pad_b = (x0_nb + max(wbs) + x0_pb) // 2
    x_n0 = x0_na + max(wts) + 185
    x_ypa = x0_pa - 210
    x_yna = x0_na + max(1, max(wts) // 2)
    x_ypb = max(x0_pb + max(wpbs) + 60, x0_pb + max(wpbs) // 2 + 230)

    rows = []
    wm_ref = None
    pin_info = {}
    for r in range(k):
        rc = ly.create_cell(f'{cell_prefix}_R{r}')
        crb = CustomRB(ly, rc, x0=xdev)
        rb = crb.rb
        c_pa = crb.add_col('P', wpas[r], ['S'], top_net='Y', bot_net='VDD', fixed_x0=x0_pa)
        c_na = crb.add_col('N', wts[r], ['S'], top_net='Y', bot_net=None, fixed_x0=x0_na)
        c_nb = crb.add_col('N', wbs[r], ['S'], top_net='n0', bot_net='GND', fixed_x0=x0_nb)
        c_pb = crb.add_col('P', wpbs[r], ['S'], top_net='Y', bot_net='VDD', fixed_x0=x0_pb)
        wm = crb.finalize_wells()
        if r == 0:
            wm_ref = wm

        add_gate_pad(rb, [c_pa, c_na], x_pad_a, L.T1,
                     m2_y_span=(0 if (k > 1 and r > 0) else 225, L.ROW if (k > 1 and r + 1 < k) else 453))
        add_gate_pad(rb, [c_nb, c_pb], x_pad_b, L.T2,
                     m2_y_span=(0 if (k > 1 and r > 0) else 318, L.ROW if (k > 1 and r + 1 < k) else 475))

        rb.box('m1', c_na['bot'][0], L.CB[0], x_n0 + 70, L.CB[1])
        rb.box('m1', x_n0 - 70, L.CT[0], c_nb['top'][1], L.CT[1])
        rb.box('v1', x_n0 - 32, L.CB[0], x_n0 + 33, L.CB[1])
        rb.box('v1', x_n0 - 32, L.CT[0], x_n0 + 33, L.CT[1])
        rb.box('m2', x_n0 - 70, 0 if (k > 1 and r > 0) else 170, x_n0 + 70, L.ROW if (k > 1 and r + 1 < k) else 600)

        add_v1_m2_m3_pad(rb, x_ypa, L.CT, T3, extend_m1_to=(x_ypa - 70, c_pa['top'][1]))
        add_v1_m2_m3_pad(rb, x_yna, L.CT, T3, extend_m1_to=(min(c_na['top'][0], x_yna - 70), max(c_na['top'][1], x_yna + 70)))
        add_v1_m2_m3_pad(rb, x_ypb, L.CT, T3, extend_m1_to=(c_pb['top'][0], x_ypb + 70),
                         m2_y_span=(0 if (k > 1 and r > 0) else 500, L.ROW if (k > 1 and r + 1 < k) else 665))
        rb.box('m3', x_ypa - 70, T3[0], x_ypb + 70, T3[1])

        rows.append((rc, wm_ref))
        if r == 0:
            pin_info = {
                'A': (x_pad_a, L.T1),
                'B': (x_pad_b, L.T2),
                'Y': (x_ypa, T3),
                'well_meta': wm_ref,
                'right_x': x_ypb + 120,
            }
    return rows, pin_info


def build_nand2s_block(ly, cell_prefix, wp, hn, xdev=14400, max_w=3600):
    """Build 1 or k folded rows for NAND2S (A B Y VDD VSS): 6 FETs [P_A, N1t, N1b, N2b, N2t, P_B]."""
    k = max(1, math.ceil(max(wp, hn) / max_w))
    wps = split_int(wp, k)
    hns = split_int(hn, k)

    x0_pa = xdev
    x0_n1t = x0_pa + max(wps) + L.GAP_PN
    x0_n1b = x0_n1t + max(hns) + 760
    x0_n2b = x0_n1b + max(hns) + 520
    x0_n2t = x0_n2b + max(hns) + 760
    x0_pb = x0_n2t + max(hns) + L.GAP_PN

    x_a1 = (x0_pa + max(wps) + x0_n1t) // 2
    x_n0 = x0_n1t + max(hns) + 200
    x_b1 = x0_n1b - 205
    x_a2 = x0_n2b - 205
    x_n1 = x0_n2t - 200
    x_b2 = (x0_n2t + max(hns) + x0_pb) // 2

    x_ypa = x0_pa - 210
    x_yn1t = x0_n1t + max(1, max(hns) // 2)
    x_yn2t = x0_n2t + max(1, max(hns) // 2)
    x_ypb = max(x0_pb + max(wps) + 60, x0_pb + max(wps) // 2 + 230)

    rows = []
    wm_ref = None
    pin_info = {}
    for r in range(k):
        rc = ly.create_cell(f'{cell_prefix}_R{r}')
        crb = CustomRB(ly, rc, x0=xdev)
        rb = crb.rb
        c_pa = crb.add_col('P', wps[r], ['S'], top_net='Y', bot_net='VDD', fixed_x0=x0_pa)
        c_n1t = crb.add_col('N', hns[r], ['S'], top_net='Y', bot_net=None, fixed_x0=x0_n1t)
        c_n1b = crb.add_col('N', hns[r], ['S'], top_net='n0', bot_net='GND', fixed_x0=x0_n1b)
        c_n2b = crb.add_col('N', hns[r], ['S'], top_net='n1', bot_net='GND', fixed_x0=x0_n2b)
        c_n2t = crb.add_col('N', hns[r], ['S'], top_net='Y', bot_net=None, fixed_x0=x0_n2t)
        c_pb = crb.add_col('P', wps[r], ['S'], top_net='Y', bot_net='VDD', fixed_x0=x0_pb)
        wm = crb.finalize_wells()
        if r == 0:
            wm_ref = wm

        add_gate_pad(rb, [c_pa, c_n1t], x_a1, L.T1,
                     m2_y_span=(0 if (k > 1 and r > 0) else 225, L.ROW if (k > 1 and r + 1 < k) else 453))
        add_gate_pad(rb, [c_n2b], x_a2, L.T1,
                     m2_y_span=(0 if (k > 1 and r > 0) else 225, L.ROW if (k > 1 and r + 1 < k) else 453))
        rb.box('m3', x_a1 - 70, L.T1[0], x_a2 + 70, L.T1[1])

        add_gate_pad(rb, [c_n1b], x_b1, L.T2,
                     m2_y_span=(0 if (k > 1 and r > 0) else 318, L.ROW if (k > 1 and r + 1 < k) else 475))
        add_gate_pad(rb, [c_n2t, c_pb], x_b2, L.T2,
                     m2_y_span=(0 if (k > 1 and r > 0) else 318, L.ROW if (k > 1 and r + 1 < k) else 475))
        rb.box('m3', x_b1 - 70, L.T2[0], x_b2 + 70, L.T2[1])

        rb.box('m1', c_n1t['bot'][0], L.CB[0], x_n0 + 70, L.CB[1])
        rb.box('m1', x_n0 - 70, L.CT[0], c_n1b['top'][1], L.CT[1])
        rb.box('v1', x_n0 - 32, L.CB[0], x_n0 + 33, L.CB[1])
        rb.box('v1', x_n0 - 32, L.CT[0], x_n0 + 33, L.CT[1])
        rb.box('m2', x_n0 - 70, 0 if (k > 1 and r > 0) else 170, x_n0 + 70, L.ROW if (k > 1 and r + 1 < k) else 600)

        rb.box('m1', c_n2b['top'][0], L.CT[0], x_n1 + 70, L.CT[1])
        rb.box('m1', x_n1 - 70, L.CB[0], c_n2t['bot'][1], L.CB[1])
        rb.box('v1', x_n1 - 32, L.CT[0], x_n1 + 33, L.CT[1])
        rb.box('v1', x_n1 - 32, L.CB[0], x_n1 + 33, L.CB[1])
        rb.box('m2', x_n1 - 70, 0 if (k > 1 and r > 0) else 170, x_n1 + 70, L.ROW if (k > 1 and r + 1 < k) else 600)

        add_v1_m2_m3_pad(rb, x_ypa, L.CT, T3, extend_m1_to=(x_ypa - 70, c_pa['top'][1]))
        add_v1_m2_m3_pad(rb, x_yn1t, L.CT, T3, extend_m1_to=(min(c_n1t['top'][0], x_yn1t - 70), max(c_n1t['top'][1], x_yn1t + 70)))
        add_v1_m2_m3_pad(rb, x_yn2t, L.CT, T3, extend_m1_to=(min(c_n2t['top'][0], x_yn2t - 70), max(c_n2t['top'][1], x_yn2t + 70)))
        add_v1_m2_m3_pad(rb, x_ypb, L.CT, T3, extend_m1_to=(c_pb['top'][0], x_ypb + 70),
                         m2_y_span=(0 if (k > 1 and r > 0) else 500, L.ROW if (k > 1 and r + 1 < k) else 665))
        rb.box('m3', x_ypa - 70, T3[0], x_ypb + 70, T3[1])

        rows.append((rc, wm_ref))
        if r == 0:
            pin_info = {
                'A': (x_a1, L.T1),
                'B': (x_b1, L.T2),
                'Y': (x_ypa, T3),
                'well_meta': wm_ref,
                'right_x': x_ypb + 120,
            }
    return rows, pin_info


def build_flatch_block(ly, cell_prefix, sc, xdev=14400):
    """Build AOI21 FootLatch sub-blocks (CTL row + AOI row + kp PU rows) with 18 exact FETs."""
    X_F = 13600
    X_SB = 13960
    X_R = 25200
    X_XD = 25480
    X_PU = 25760

    # --- 1. CTL Row ---
    c_ctl = ly.create_cell(f'{cell_prefix}_CTL')
    crb = CustomRB(ly, c_ctl, x0=xdev)
    rb = crb.rb
    c_sbp = crb.add_col('P', sc.sbp, ['S'], top_net='sb', bot_net='VDD')
    c_sbn = crb.add_col('N', sc.sbn, ['S'], top_net='sb', bot_net='GND')
    d_cols = []
    for st in range(sc.nd):
        cdp = getattr(sc, 'dp_last', sc.dp) if st == sc.nd - 1 else sc.dp
        cdn = getattr(sc, 'dn_last', sc.dn) if st == sc.nd - 1 else sc.dn
        cp = crb.add_col('P', cdp, ['S'], top_net=f'd{st}', bot_net='VDD')
        cn = crb.add_col('N', cdn, ['S'], top_net=f'd{st}', bot_net='GND')
        d_cols.append((cp, cn))
    wm_ctl = crb.finalize_wells()

    x_s_in = (c_sbp['x1'] + c_sbn['x0']) // 2
    add_gate_pad(rb, [c_sbp, c_sbn], x_s_in, L.T2)

    rb.box('m1', c_sbp['top'][0], L.CT[0], c_sbn['top'][1], L.CT[1])
    x_sb_c = c_sbp['x0'] - 140
    add_v1_m2_m3_pad(rb, x_sb_c, L.CT, T3, extend_m1_to=(x_sb_c - 70, c_sbp['top'][1]), m2_y_span=(535, 630))
    rb.box('m3', X_SB - 70, T3[0], x_sb_c + 70, T3[1])

    x_r_ctl = None
    x_xd_c = None
    for st, (cp, cn) in enumerate(d_cols):
        rb.box('m1', cp['top'][0], L.CT[0], cn['top'][1], L.CT[1])
        x_in = (cp['x1'] + cn['x0']) // 2
        if st == 0:
            add_gate_pad(rb, [cp, cn], x_in, L.T1)
            x_r_ctl = x_in
        else:
            add_gate_pad(rb, [cp, cn], x_in, L.T2)

        if st + 1 < sc.nd:
            nxt_p = d_cols[st + 1][0]
            x_drn = (cn['x1'] + nxt_p['x0']) // 2
            add_v1_m2_m3_pad(rb, x_drn, L.CT, L.T2, extend_m1_to=(cn['top'][0], x_drn + 70), m2_y_span=(405, 600))
            nxt_in = (nxt_p['x1'] + d_cols[st + 1][1]['x0']) // 2
            rb.box('m3', x_drn - 70, L.T2[0], nxt_in + 70, L.T2[1])
        else:
            x_xd_c = max(cn['x1'] + 80, col_center(cn) + 230)
            add_v1_m2_m3_pad(rb, x_xd_c, L.CT, L.T2, extend_m1_to=(cn['top'][0], x_xd_c + 70), m2_y_span=(405, 600))

    # --- 2. AOI Row: [P_22(sb), N_15(sb), N_21(R), N_16(xd)] ---
    c_aoi = ly.create_cell(f'{cell_prefix}_AOI')
    crb_a = CustomRB(ly, c_aoi, x0=xdev)
    rba = crb_a.rb
    c_p22 = crb_a.add_col('P', sc.sp, ['S'], top_net='F', bot_net='VDD')
    c_n15 = crb_a.add_col('N', sc.wn, ['S'], top_net='F', bot_net=None)
    c_n21 = crb_a.add_col('N', sc.wn, ['S'], top_net='pd', bot_net='GND')
    c_n16 = crb_a.add_col('N', sc.wn, ['S'], top_net='pd', bot_net='GND')
    wm_aoi = crb_a.finalize_wells()

    x_sb_a = (c_p22['x1'] + c_n15['x0']) // 2
    add_gate_pad(rba, [c_p22, c_n15], x_sb_a, L.T1)
    rba.box('m3', X_SB - 70, L.T1[0], x_sb_a + 70, L.T1[1])

    x_r_a = (c_n15['x1'] + c_n21['x0']) // 2
    add_gate_pad(rba, [c_n21], x_r_a, L.T2)
    rba.box('m3', x_r_a - 70, L.T2[0], X_R + 70, L.T2[1])

    x_xd_a = (c_n21['x1'] + c_n16['x0']) // 2
    add_gate_pad(rba, [c_n16], x_xd_a, L.T1)
    rba.box('m3', x_xd_a - 70, L.T1[0], X_XD + 70, L.T1[1])

    rba.box('m1', c_p22['top'][0], L.CT[0], c_n15['top'][1], L.CT[1])
    x_f_aoi = c_p22['x0'] - 140
    add_v1_m2_m3_pad(rba, x_f_aoi, L.CT, T3, extend_m1_to=(x_f_aoi - 70, c_p22['top'][1]), m2_y_span=(535, 630))
    rba.box('m3', X_F - 70, T3[0], x_f_aoi + 70, T3[1])

    rba.box('m1', c_n21['top'][0], L.CT[0], c_n16['top'][1], L.CT[1])
    x_pd_b = col_center(c_n15)
    x_pd_t = max(c_n16['x1'] + 80, col_center(c_n16) + 230)
    add_v1_m2_m3_pad(rba, x_pd_b, L.CB, T3, m2_y_span=(170, 630))
    add_v1_m2_m3_pad(rba, x_pd_t, L.CT, T3, extend_m1_to=(c_n16['top'][0], x_pd_t + 70), m2_y_span=(535, 630))
    rba.box('m3', x_pd_b - 70, T3[0], x_pd_t + 70, T3[1])

    # --- 3. PU Rows: [P_14(R, bot=pu, top=F), P_13(xd, bot=VDD, top=pu)] ---
    kp = max(1, math.ceil(sc.wp / 3500))
    wps = split_int(sc.wp, kp)
    x0_p14 = xdev
    x0_p13 = x0_p14 + max(wps) + 480
    x_f_pu = x0_p14 + 120
    x_pub = max(x_f_pu + 280, x0_p14 + max(wps) - 120)
    x_r_pu = (x0_p14 + max(wps) + x0_p13) // 2
    x_xd_pu = x0_p13 + max(wps) + 205
    x_put = max(x_xd_pu + 230, x0_p13 + max(wps) // 2 + 230)

    pu_rows = []
    wm_pu_ref = None
    for r in range(kp):
        rp = ly.create_cell(f'{cell_prefix}_PU{r}')
        crbp = CustomRB(ly, rp, x0=xdev)
        rbp = crbp.rb
        cp14 = crbp.add_col('P', wps[r], ['S'], top_net='F', bot_net=None, fixed_x0=x0_p14)
        cp13 = crbp.add_col('P', wps[r], ['S'], top_net='pu', bot_net='VDD', fixed_x0=x0_p13)
        wm_p = crbp.finalize_wells()
        if r == 0:
            wm_pu_ref = wm_p

        add_v1_m2_m3_pad(rbp, x_f_pu, L.CT, T3, extend_m1_to=(cp14['top'][0], max(cp14['top'][1], x_f_pu + 70)), m2_y_span=(535, 630))
        rbp.box('m3', X_F - 70, T3[0], x_f_pu + 70, T3[1])

        add_v1_m2_m3_pad(rbp, x_pub, L.CB, T3, extend_m1_to=(cp14['bot'][0], max(cp14['bot'][1], x_pub + 70)), m2_y_span=(170, 630))
        add_v1_m2_m3_pad(rbp, x_put, L.CT, T3, extend_m1_to=(cp13['top'][0], x_put + 70), m2_y_span=(535, 630))
        rbp.box('m3', x_pub - 70, T3[0], X_PU + 70, T3[1])

        add_gate_pad(rbp, [cp14], x_r_pu, L.T1)
        rbp.box('m3', x_r_pu - 70, L.T1[0], X_R + 70, L.T1[1])

        add_gate_pad(rbp, [cp13], x_xd_pu, L.T2)
        rbp.box('m3', x_xd_pu - 70, L.T2[0], X_XD + 70, L.T2[1])

        pu_rows.append((rp, wm_pu_ref))

    return {
        'ctl': (c_ctl, wm_ctl),
        'aoi': (c_aoi, wm_aoi),
        'pu': pu_rows,
        'slots': {'F': X_F, 'sb': X_SB, 'R': X_R, 'xd': X_XD, 'pu': X_PU},
        'pins': {'S': (x_s_in, L.T2), 'R': (x_r_ctl, L.T1), 'F_m2_x': X_F},
    }


def build_fnor_block(ly, cell_prefix, sc, xdev=14400):
    """Build NAND/NOR/INV-only FootNor (22 FETs): CTL(sb+s2+xd) + N_NOR2(R,xd) + Z_NOR2(s2,N)."""
    X_S2 = 13600
    X_N = 13960
    X_R = 25200
    X_XD = 25480

    # --- 1. CTL Row: sb=INV(S), s2=INV(sb), xd=INV^nd(R) ---
    c_ctl = ly.create_cell(f'{cell_prefix}_CTL')
    crb = CustomRB(ly, c_ctl, x0=xdev)
    rb = crb.rb
    c_sbp = crb.add_col('P', sc.sbp, ['S'], top_net='sb', bot_net='VDD')
    c_sbn = crb.add_col('N', sc.sbn, ['S'], top_net='sb', bot_net='GND')
    c_s2p = crb.add_col('P', sc.s2p, ['S'], top_net='s2', bot_net='VDD', fixed_x0=c_sbn['x1'] + 640)
    c_s2n = crb.add_col('N', sc.s2n, ['S'], top_net='s2', bot_net='GND')
    d_cols = []
    for st in range(sc.nd):
        cdp = getattr(sc, 'dp_last', sc.dp) if st == sc.nd - 1 else sc.dp
        cdn = getattr(sc, 'dn_last', sc.dn) if st == sc.nd - 1 else sc.dn
        cp = crb.add_col('P', cdp, ['S'], top_net=f'd{st}', bot_net='VDD')
        cn = crb.add_col('N', cdn, ['S'], top_net=f'd{st}', bot_net='GND')
        d_cols.append((cp, cn))
    wm_ctl = crb.finalize_wells()

    x_s_in = (c_sbp['x1'] + c_sbn['x0']) // 2
    add_gate_pad(rb, [c_sbp, c_sbn], x_s_in, L.T2)

    rb.box('m1', c_sbp['top'][0], L.CT[0], c_sbn['top'][1], L.CT[1])
    x_sb_c = c_sbn['x1'] + 140
    add_v1_m2_m3_pad(rb, x_sb_c, L.CT, L.T2, extend_m1_to=(c_sbn['top'][0], x_sb_c + 70), m2_y_span=(405, 630))
    x_s2_in = (c_s2p['x1'] + c_s2n['x0']) // 2
    add_gate_pad(rb, [c_s2p, c_s2n], x_s2_in, L.T2)
    rb.box('m3', x_sb_c - 70, L.T2[0], x_s2_in + 70, L.T2[1])

    rb.box('m1', c_s2p['top'][0], L.CT[0], c_s2n['top'][1], L.CT[1])
    x_s2_c = c_s2p['x0'] - 140
    add_v1_m2_m3_pad(rb, x_s2_c, L.CT, T3, extend_m1_to=(x_s2_c - 70, c_s2p['top'][1]), m2_y_span=(535, 630))
    rb.box('m3', X_S2 - 70, T3[0], x_s2_c + 70, T3[1])

    x_r_ctl = None
    x_xd_c = None
    for st, (cp, cn) in enumerate(d_cols):
        rb.box('m1', cp['top'][0], L.CT[0], cn['top'][1], L.CT[1])
        x_in = (cp['x1'] + cn['x0']) // 2
        if st == 0:
            add_gate_pad(rb, [cp, cn], x_in, L.T1)
            x_r_ctl = x_in
        else:
            add_gate_pad(rb, [cp, cn], x_in, L.T2)

        if st + 1 < sc.nd:
            nxt_p = d_cols[st + 1][0]
            x_drn = (cn['x1'] + nxt_p['x0']) // 2
            add_v1_m2_m3_pad(rb, x_drn, L.CT, L.T2, extend_m1_to=(cn['top'][0], x_drn + 70), m2_y_span=(405, 600))
            nxt_in = (nxt_p['x1'] + d_cols[st + 1][1]['x0']) // 2
            rb.box('m3', x_drn - 70, L.T2[0], nxt_in + 70, L.T2[1])
        else:
            x_xd_c = max(cn['x1'] + 80, col_center(cn) + 230)
            add_v1_m2_m3_pad(rb, x_xd_c, L.CT, L.T2, extend_m1_to=(cn['top'][0], x_xd_c + 70), m2_y_span=(405, 600))

    # --- 2. N = NOR2(R, xd): A=xd (T1->X_XD), B=R (T2->X_R), Y=N (T3->X_N) ---
    n_wna = sc.wn
    n_wnb = getattr(sc, 'wnr', sc.wn)
    n_wpa = getattr(sc, 'wpx', sc.wp)
    n_wpb = sc.wp
    n_rows, n_pins = build_nor2r_block(ly, f'{cell_prefix}_N', n_wna, n_wnb, n_wpa, n_wpb, xdev=xdev, max_w=3500)

    # --- 3. Z = NOR2(s2, N): A=s2 (T1->X_S2), B=N (T2->X_N), Y=Z (T3) ---
    z_pp_s = getattr(sc, 'pp_s', getattr(sc, 'pp', 0))
    z_pp_n = getattr(sc, 'pp_n', getattr(sc, 'pp', 0))
    z_rows, z_pins = build_nor2r_block(ly, f'{cell_prefix}_Z', sc.sn, sc.zn, z_pp_s, z_pp_n, xdev=xdev, max_w=3600)

    # Dynamically place X_R / X_XD past the widest device row so varying cfg sizes never collide
    ctl_right = d_cols[-1][1]['x1'] + 350
    max_right = max(ctl_right, n_pins['right_x'], z_pins['right_x'])
    X_R = max(25200, max_right + 200)
    X_XD = X_R + 280

    # Finish CTL M3 extensions to dynamic X_R / X_XD
    rb.box('m3', x_r_ctl - 70, L.T1[0], X_R + 70, L.T1[1])
    rb.box('m3', x_xd_c - 70, L.T2[0], X_XD + 70, L.T2[1])

    return {
        'ctl': (c_ctl, wm_ctl),
        'n_rows': n_rows,
        'n_pins': n_pins,
        'z_rows': z_rows,
        'z_pins': z_pins,
        'slots': {'S2': X_S2, 'N': X_N, 'R': X_R, 'XD': X_XD},
        'pins': {'S': (x_s_in, L.T2), 'R': (x_r_ctl, L.T1), 'Z': z_pins['Y']},
    }


def build_n2la_blocks(ly, cell_prefix, sc, xdev=14400):
    """Build parameterized N2LA (148 FETs): 4 Z_a legs + 16 slices (OCORE + I1 + I2 + REXT)."""
    w_leg = max(100, int(round(sc.ws / getattr(sc, 'legs', 4)))) if sc.name.startswith('F4X_') else (sc.ws // 4)
    kz = max(1, math.ceil(w_leg / 5500))
    wzs = split_int(w_leg, kz)
    z_rows = []
    wm_z = None
    x_hz = xdev - 205
    x_zz = xdev + max(wzs) + 60
    for r in range(kz):
        rz = ly.create_cell(f'{cell_prefix}_Z_R{r}')
        crb = CustomRB(ly, rz, x0=xdev)
        rb = crb.rb
        cn = crb.add_col('N', wzs[r], ['S'], top_net='Z', bot_net='GND', fixed_x0=xdev)
        wm = crb.finalize_wells()
        if r == 0:
            wm_z = wm
        add_gate_pad(rb, [cn], x_hz, L.T1,
                     m2_y_span=(0 if (kz > 1 and r > 0) else 225, L.ROW if (kz > 1 and r + 1 < kz) else 453))
        add_v1_m2_m3_pad(rb, x_zz, L.CT, L.T2, extend_m1_to=(cn['top'][0], x_zz + 70),
                         m2_y_span=(0 if (kz > 1 and r > 0) else 405, L.ROW if (kz > 1 and r + 1 < kz) else 610))
        z_rows.append((rz, wm_z))

    kq = max(1, math.ceil(max(sc.wq, sc.wpa, sc.wpb) / 3600))
    wqs = split_int(sc.wq, kq)
    wpas = split_int(sc.wpa, kq)
    wpbs = split_int(sc.wpb, kq)
    x0_pa = xdev
    x0_nq = x0_pa + max(wpas) + L.GAP_PN
    x0_pb = x0_nq + max(wqs) + L.GAP_PN
    x_ha = x0_pa - 205
    x_lb = (x0_nq + max(wqs) + x0_pb) // 2
    x_za_oc = x0_nq + max(wqs) - 120
    x_o_oc = x0_nq + 120
    if x_za_oc - x_o_oc < 250:
        x_za_oc = x0_nq + max(1, max(wqs) // 2)
        x_o_oc = x0_pa - 390
    oc_rows = []
    wm_oc = None
    for r in range(kq):
        ro = ly.create_cell(f'{cell_prefix}_OC_R{r}')
        crb = CustomRB(ly, ro, x0=xdev)
        rb = crb.rb
        cpa = crb.add_col('P', wpas[r], ['S'], top_net='O', bot_net='VDD', fixed_x0=x0_pa)
        cnq = crb.add_col('N', wqs[r], ['S'], top_net='O', bot_net=None, fixed_x0=x0_nq)
        cpb = crb.add_col('P', wpbs[r], ['S'], top_net='O', bot_net='VDD', fixed_x0=x0_pb)
        wm = crb.finalize_wells()
        if r == 0:
            wm_oc = wm

        add_gate_pad(rb, [cpa], x_ha, L.T2,
                     m2_y_span=(0 if (kq > 1 and r > 0) else 318, L.ROW if (kq > 1 and r + 1 < kq) else 475))
        add_gate_pad(rb, [cnq, cpb], x_lb, T3,
                     m2_y_span=(0 if (kq > 1 and r > 0) else 318, L.ROW if (kq > 1 and r + 1 < kq) else 630))

        add_v1_m2_m3_pad(rb, x_za_oc, L.CB, L.T1, extend_m1_to=(min(cnq['bot'][0], x_za_oc - 70), max(cnq['bot'][1], x_za_oc + 70)),
                         m2_y_span=(0 if (kq > 1 and r > 0) else 170, L.ROW if (kq > 1 and r + 1 < kq) else 295))

        rb.box('m1', cpa['top'][0], L.CT[0], cpb['top'][1], L.CT[1])
        add_v1_m2_m3_pad(rb, x_o_oc, L.CT, T3, extend_m1_to=(min(cpa['top'][0], x_o_oc - 70), cpb['top'][1]),
                         m2_y_span=(0 if (kq > 1 and r > 0) else 500, L.ROW if (kq > 1 and r + 1 < kq) else 630))
        oc_rows.append((ro, wm_oc))

    X_G1 = 25200
    X_GG = 25480

    i1_rows, i1_pins = build_inv_block(ly, f'{cell_prefix}_I1', sc.i1n, sc.i1p, xdev=xdev, max_w=5000)
    i2_rows, i2_pins = build_inv_block(ly, f'{cell_prefix}_I2', sc.i2n, sc.i2p, xdev=xdev, max_w=5000)

    xdev_rext = 18200
    kr = max(1, math.ceil(sc.rext / 3000))
    wrs = split_int(sc.rext, kr)
    x0_r12 = xdev_rext
    x0_r13 = x0_r12 + max(wrs) + GAP_SAME
    x_r_rext = x0_r12 - 205
    x_xr_12 = x0_r12 + 120
    if abs(x_xr_12 - (x0_r12 + max(wrs) // 2)) < 220:
        x_xr_12 = x0_r12 - 390
    x_xr_13 = x0_r13 + 120
    x_o_13 = max(x_xr_13 + 250, x0_r13 + max(wrs) - 120)
    x_g_rext = max(x0_r13 + max(wrs) + 205, x_o_13 + 230)

    rext_rows = []
    wm_rext = None
    for r in range(kr):
        rr = ly.create_cell(f'{cell_prefix}_RX_R{r}')
        crb = CustomRB(ly, rr, x0=xdev_rext)
        rb = crb.rb
        cp12 = crb.add_col('P', wrs[r], ['S'], top_net='xr', bot_net='VDD', fixed_x0=x0_r12)
        cp13 = crb.add_col('P', wrs[r], ['S'], top_net='O', bot_net=None, fixed_x0=x0_r13)
        wm = crb.finalize_wells()
        if r == 0:
            wm_rext = wm

        add_gate_pad(rb, [cp12], x_r_rext, L.T1,
                     m2_y_span=(0 if (kr > 1 and r > 0) else 225, L.ROW if (kr > 1 and r + 1 < kr) else 453))
        add_gate_pad(rb, [cp13], x_g_rext, L.T2,
                     m2_y_span=(0 if (kr > 1 and r > 0) else 318, L.ROW if (kr > 1 and r + 1 < kr) else 475))

        add_v1_m2_m3_pad(rb, x_xr_12, L.CT, L.T2, extend_m1_to=(min(cp12['top'][0], x_xr_12 - 70), cp12['top'][1]), m2_y_span=(405, 600))
        add_v1_m2_m3_pad(rb, x_xr_13, L.CB, L.T2, extend_m1_to=(cp13['bot'][0], max(cp13['bot'][1], x_xr_13 + 70)),
                         m2_y_span=(0 if (kr > 1 and r > 0) else 170, L.ROW if (kr > 1 and r + 1 < kr) else 475))
        rb.box('m3', x_xr_12 - 70, L.T2[0], x_xr_13 + 70, L.T2[1])

        add_v1_m2_m3_pad(rb, x_o_13, L.CT, T3, extend_m1_to=(cp13['top'][0], max(cp13['top'][1], x_o_13 + 70)),
                         m2_y_span=(0 if (kr > 1 and r > 0) else 500, L.ROW if (kr > 1 and r + 1 < kr) else 665))
        rext_rows.append((rr, wm_rext))

    return {
        'z_rows': z_rows,
        'oc_rows': oc_rows,
        'i1_rows': i1_rows, 'i1_pins': i1_pins,
        'i2_rows': i2_rows, 'i2_pins': i2_pins,
        'rext_rows': rext_rows,
        'pins': {
            'Z_H': (x_hz, L.T1), 'Z_Z': (x_zz, L.T2),
            'OC_H': (x_ha, L.T2), 'OC_L': (x_lb, T3), 'OC_Z': (x_za_oc, L.T1), 'OC_O': (x_o_oc, T3),
            'I1_O': i1_pins['A'], 'I1_g1': i1_pins['Y'],
            'I2_g1': i2_pins['A'], 'I2_G': i2_pins['Y'],
            'RX_R': (x_r_rext, L.T1), 'RX_G': (x_g_rext, L.T2), 'RX_O': (x_o_13, T3),
        },
        'slots': {'g1': X_G1, 'G': X_GG},
    }


def place_block_rows(ly, top_cell, rows_wm, y_cur, tap_name, xj_gnd=None, xj_vdd=None):
    ys = []
    for cell, _wm in rows_wm:
        top_cell.insert(pya.CellInstArray(cell.cell_index(), pya.Trans(pya.Point(0, y_cur))))
        ys.append(y_cur)
        y_cur += L.ROW
    wm0 = rows_wm[0][1]
    tap = make_tap_cell(ly, tap_name, wm0, xj_gnd_x=xj_gnd or (XJ_GND_X0, XJ_GND_X1), xj_vdd_x=xj_vdd or (XJ_VDD_X0, XJ_VDD_X1))
    top_cell.insert(pya.CellInstArray(tap.cell_index(), pya.Trans(pya.Point(0, y_cur))))
    y_tap = y_cur
    y_cur += L.ROW
    return y_cur, ys, y_tap


def label_pin_m3(ly, cell, net, cx, yr, label_layer=(7, 1)):
    m3_li = ly.layer(*L.LY['m3'])
    lbl_li = ly.layer(*label_layer)
    ym = (yr[0] + yr[1]) // 2
    cell.shapes(m3_li).insert(pya.Box(cx - 70, yr[0], cx + 70, yr[1]))
    cell.shapes(lbl_li).insert(pya.Text(net, pya.Trans(pya.Point(cx, ym))))


def add_xj_trunks(ly, top_cell, y_bot, y_top, label=True):
    m2_li = ly.layer(*L.LY['m2'])
    lbl_li = ly.layer(*L.LY['m2lbl'])
    top_cell.shapes(m2_li).insert(pya.Box(XJ_GND_X0, y_bot, XJ_GND_X1, y_top))
    top_cell.shapes(m2_li).insert(pya.Box(XJ_VDD_X0, y_bot, XJ_VDD_X1, y_top))
    if label:
        top_cell.shapes(lbl_li).insert(pya.Text('GND', pya.Trans(pya.Point((XJ_GND_X0 + XJ_GND_X1) // 2, (y_bot + y_top) // 2))))
        top_cell.shapes(lbl_li).insert(pya.Text('VDD', pya.Trans(pya.Point((XJ_VDD_X0 + XJ_VDD_X1) // 2, (y_bot + y_top) // 2))))


def test_single_cell_drc_lvs(ly, name, ref_spice, out_dir, build_fn):
    top = ly.create_cell(name)
    build_fn(ly, top)
    gds_p = os.path.join(out_dir, f'BLK_{name}.gds')
    ref_p = os.path.join(out_dir, f'BLK_{name}_ref.spice')
    ly.write(gds_p)
    with open(ref_p, 'w') as f:
        f.write(ref_spice)
    drc, lyrdb, _, _ = run_drc(gds_p, name, out_dir)
    ok_std, out_std, _, _ = run_lvs(gds_p, name, ref_p, out_dir, tag='std', lvs_script=LVS_STD)
    ref_split_p = os.path.join(out_dir, f'BLK_{name}_ref_split.spice')
    with open(ref_split_p, 'w') as f:
        f.write(n74_hyb.split_mf(ref_spice, 500))
    ok_mf, out_mf, _, _ = run_lvs(gds_p, name, ref_split_p, out_dir, tag='mf', lvs_script=LVS_MF)
    print(f'BLOCK TEST {name}: DRC={drc}, LVS_std={ok_std}, LVS_mf={ok_mf}, bbox={top.bbox()}')
    if drc != 0 or not ok_std or not ok_mf:
        print('  STD_OUT:', out_std[-400:])
        print('  MF_OUT:', out_mf[-400:])
        if drc != 0 and os.path.exists(lyrdb):
            with open(lyrdb) as lf:
                import re
                cats = re.findall(r'<category>(.*?)</category>', lf.read())
                from collections import Counter
                print('  DRC cats:', Counter(cats))
    return drc == 0 and ok_std and ok_mf


def run_test_blocks(cfg_path, out_dir):
    os.makedirs(out_dir, exist_ok=True)
    with open(cfg_path) as f:
        cfg = json.load(f)
    cfg = cfg.get('cfg', cfg)
    d = n74_hyb.build(cfg, 'TEST')

    results = {}

    for cname in ['INV_107_312', 'INV_2986_2679']:
        sc = d.cells[cname]
        ly = pya.Layout(); ly.dbu = 0.001
        def _b_inv(l, top, sc=sc):
            rows, pinfo = build_inv_block(l, 'T', sc.wn, sc.wp, xdev=14400)
            y_end, ys, _ = place_block_rows(l, top, rows, 0, 'TAP')
            add_xj_trunks(l, top, 0, y_end)
            label_pin_m3(l, top, 'A', pinfo['A'][0], (ys[0] + pinfo['A'][1][0], ys[0] + pinfo['A'][1][1]))
            label_pin_m3(l, top, 'Y', pinfo['Y'][0], (ys[0] + pinfo['Y'][1][0], ys[0] + pinfo['Y'][1][1]))
        results[cname] = test_single_cell_drc_lvs(ly, cname, sc.subckt().replace('VSS', 'GND'), out_dir, _b_inv)

    for cname in ['E2PL1_1287_1287_5209_5692', 'R4P_3048_3048_782_782']:
        sc = d.cells[cname]
        ly = pya.Layout(); ly.dbu = 0.001
        def _b_nor(l, top, sc=sc):
            rows, pinfo = build_nor2r_block(l, 'T', sc.wna, sc.wnb, sc.wpa, sc.wpb, xdev=14400)
            y_end, ys, _ = place_block_rows(l, top, rows, 0, 'TAP')
            add_xj_trunks(l, top, 0, y_end)
            for pn in ('A', 'B', 'Y'):
                px, yr = pinfo[pn]
                label_pin_m3(l, top, pn, px, (ys[0] + yr[0], ys[0] + yr[1]))
        results[cname] = test_single_cell_drc_lvs(ly, cname, sc.subckt().replace('VSS', 'GND'), out_dir, _b_nor)

    cname = 'N2A_RPm_3171_3171_270_270'
    sc = d.cells[cname]
    ly = pya.Layout(); ly.dbu = 0.001
    def _b_n2a(l, top, sc=sc):
        rows, pinfo = build_nand2a_block(l, 'T', sc.wt, sc.wb, sc.wpa, sc.wpb, xdev=14400)
        y_end, ys, _ = place_block_rows(l, top, rows, 0, 'TAP')
        add_xj_trunks(l, top, 0, y_end)
        for pn in ('A', 'B', 'Y'):
            px, yr = pinfo[pn]
            label_pin_m3(l, top, pn, px, (ys[0] + yr[0], ys[0] + yr[1]))
    results[cname] = test_single_cell_drc_lvs(ly, cname, sc.subckt().replace('VSS', 'GND'), out_dir, _b_n2a)

    cname = 'N2S_RP0_3171_135'
    sc = d.cells[cname]
    ly = pya.Layout(); ly.dbu = 0.001
    def _b_n2s(l, top, sc=sc):
        rows, pinfo = build_nand2s_block(l, 'T', sc.wp, sc.hn, xdev=14400)
        y_end, ys, _ = place_block_rows(l, top, rows, 0, 'TAP')
        add_xj_trunks(l, top, 0, y_end)
        for pn in ('A', 'B', 'Y'):
            px, yr = pinfo[pn]
            label_pin_m3(l, top, pn, px, (ys[0] + yr[0], ys[0] + yr[1]))
    results[cname] = test_single_cell_drc_lvs(ly, cname, sc.subckt().replace('VSS', 'GND'), out_dir, _b_n2s)

    fl_cands = [k for k in d.cells if k.startswith(('FL_Q', 'FN_Q', 'FNA_Q'))]
    cname = fl_cands[0]
    sc = d.cells[cname]
    ly = pya.Layout(); ly.dbu = 0.001
    if cname.startswith(('FN_', 'FNA_')):
        def _b_fn(l, top, sc=sc):
            blk = build_fnor_block(l, 'T', sc, xdev=14400)
            m2_li = l.layer(*L.LY['m2']); m3_li = l.layer(*L.LY['m3']); v2_li = l.layer(*L.LY['v2'])
            y_c, ys_c, _ = place_block_rows(l, top, [blk['ctl']], 0, 'TAP_CTL')
            y_c += L.ROW
            y_n, ys_n, _ = place_block_rows(l, top, blk['n_rows'], y_c, 'TAP_N')
            y_n += L.ROW
            y_z, ys_z, _ = place_block_rows(l, top, blk['z_rows'], y_n, 'TAP_Z')
            add_xj_trunks(l, top, 0, y_z)
            sl = blk['slots']
            # Vertical M2 slots
            top.shapes(m2_li).insert(pya.Box(sl['R'] - 70, ys_c[0] + L.T1[0], sl['R'] + 70, ys_n[0] + L.T2[1]))
            top.shapes(m2_li).insert(pya.Box(sl['XD'] - 70, ys_c[0] + L.T2[0], sl['XD'] + 70, ys_n[0] + L.T1[1]))
            top.shapes(m2_li).insert(pya.Box(sl['S2'] - 70, ys_c[0] + T3[0], sl['S2'] + 70, ys_z[0] + L.T1[1]))
            top.shapes(m2_li).insert(pya.Box(sl['N'] - 70, ys_n[0] + T3[0], sl['N'] + 70, ys_z[0] + L.T2[1]))
            # N_NOR2 row-0 M3 bridges to slots
            np_xd_x, np_xd_yr = blk['n_pins']['A']
            np_r_x, np_r_yr = blk['n_pins']['B']
            np_y_x, np_y_yr = blk['n_pins']['Y']
            top.shapes(m3_li).insert(pya.Box(np_xd_x - 70, ys_n[0] + np_xd_yr[0], sl['XD'] + 70, ys_n[0] + np_xd_yr[1]))
            top.shapes(m3_li).insert(pya.Box(np_r_x - 70, ys_n[0] + np_r_yr[0], sl['R'] + 70, ys_n[0] + np_r_yr[1]))
            top.shapes(m3_li).insert(pya.Box(sl['N'] - 70, ys_n[0] + np_y_yr[0], np_y_x + 70, ys_n[0] + np_y_yr[1]))
            # Z_NOR2 row-0 M3 bridges to slots
            zp_s2_x, zp_s2_yr = blk['z_pins']['A']
            zp_n_x, zp_n_yr = blk['z_pins']['B']
            top.shapes(m3_li).insert(pya.Box(sl['S2'] - 70, ys_z[0] + zp_s2_yr[0], zp_s2_x + 70, ys_z[0] + zp_s2_yr[1]))
            top.shapes(m3_li).insert(pya.Box(sl['N'] - 70, ys_z[0] + zp_n_yr[0], zp_n_x + 70, ys_z[0] + zp_n_yr[1]))
            for x, y_rng in [(sl['R'], (ys_c[0] + L.T1[0], ys_c[0] + L.T1[1])),
                             (sl['R'], (ys_n[0] + np_r_yr[0], ys_n[0] + np_r_yr[1])),
                             (sl['XD'], (ys_c[0] + L.T2[0], ys_c[0] + L.T2[1])),
                             (sl['XD'], (ys_n[0] + np_xd_yr[0], ys_n[0] + np_xd_yr[1])),
                             (sl['S2'], (ys_c[0] + T3[0], ys_c[0] + T3[1])),
                             (sl['S2'], (ys_z[0] + zp_s2_yr[0], ys_z[0] + zp_s2_yr[1])),
                             (sl['N'], (ys_n[0] + np_y_yr[0], ys_n[0] + np_y_yr[1])),
                             (sl['N'], (ys_z[0] + zp_n_yr[0], ys_z[0] + zp_n_yr[1]))]:
                ym = (y_rng[0] + y_rng[1]) // 2
                top.shapes(v2_li).insert(pya.Box(x - 35, ym - 35, x + 35, ym + 35))
            sx, syr = blk['pins']['S']
            rx, ryr = blk['pins']['R']
            zx, zyr = blk['pins']['Z']
            label_pin_m3(l, top, 'S', sx, (ys_c[0] + syr[0], ys_c[0] + syr[1]))
            label_pin_m3(l, top, 'R', rx, (ys_c[0] + ryr[0], ys_c[0] + ryr[1]))
            label_pin_m3(l, top, 'Z', zx, (ys_z[0] + zyr[0], ys_z[0] + zyr[1]))
        results[cname] = test_single_cell_drc_lvs(ly, cname, sc.subckt().replace('VSS', 'GND'), out_dir, _b_fn)
    else:
        def _b_fl(l, top, sc=sc):
            blk = build_flatch_block(l, 'T', sc, xdev=14400)
            m2_li = l.layer(*L.LY['m2']); v2_li = l.layer(*L.LY['v2'])
            y_c, ys_c, _ = place_block_rows(l, top, [blk['ctl']], 0, 'TAP_CTL')
            y_c += L.ROW
            y_a, ys_a, _ = place_block_rows(l, top, [blk['aoi']], y_c, 'TAP_AOI')
            y_a += L.ROW
            y_p, ys_p, _ = place_block_rows(l, top, blk['pu'], y_a, 'TAP_PU')
            add_xj_trunks(l, top, 0, y_p)
            sl = blk['slots']
            top.shapes(m2_li).insert(pya.Box(sl['sb'] - 70, ys_c[0] + T3[0], sl['sb'] + 70, ys_a[0] + L.T1[1]))
            top.shapes(m2_li).insert(pya.Box(sl['R'] - 70, ys_c[0] + L.T1[0], sl['R'] + 70, ys_p[-1] + L.T1[1]))
            top.shapes(m2_li).insert(pya.Box(sl['xd'] - 70, ys_c[0] + L.T2[0], sl['xd'] + 70, ys_p[-1] + L.T2[1]))
            top.shapes(m2_li).insert(pya.Box(sl['F'] - 70, ys_a[0] + T3[0], sl['F'] + 70, ys_p[-1] + T3[1]))
            top.shapes(m2_li).insert(pya.Box(sl['pu'] - 70, ys_p[0] + T3[0], sl['pu'] + 70, ys_p[-1] + T3[1]))
            for x, y_rng in [(sl['sb'], (ys_c[0] + T3[0], ys_c[0] + T3[1])),
                             (sl['sb'], (ys_a[0] + L.T1[0], ys_a[0] + L.T1[1])),
                             (sl['R'], (ys_c[0] + L.T1[0], ys_c[0] + L.T1[1])),
                             (sl['R'], (ys_a[0] + L.T2[0], ys_a[0] + L.T2[1])),
                             (sl['xd'], (ys_c[0] + L.T2[0], ys_c[0] + L.T2[1])),
                             (sl['xd'], (ys_a[0] + L.T1[0], ys_a[0] + L.T1[1])),
                             (sl['F'], (ys_a[0] + T3[0], ys_a[0] + T3[1]))]:
                ym = (y_rng[0] + y_rng[1]) // 2
                top.shapes(v2_li).insert(pya.Box(x - 35, ym - 35, x + 35, ym + 35))
            for yp in ys_p:
                for x, yr in [(sl['R'], L.T1), (sl['xd'], L.T2), (sl['F'], T3), (sl['pu'], T3)]:
                    ym = yp + (yr[0] + yr[1]) // 2
                    top.shapes(v2_li).insert(pya.Box(x - 35, ym - 35, x + 35, ym + 35))
            sx, syr = blk['pins']['S']
            rx, ryr = blk['pins']['R']
            label_pin_m3(l, top, 'S', sx, (ys_c[0] + syr[0], ys_c[0] + syr[1]))
            label_pin_m3(l, top, 'R', rx, (ys_c[0] + ryr[0], ys_c[0] + ryr[1]))
            label_pin_m3(l, top, 'F', sl['F'], (ys_p[0] + T3[0], ys_p[0] + T3[1]))
        results[cname] = test_single_cell_drc_lvs(ly, cname, sc.subckt().replace('VSS', 'GND'), out_dir, _b_fl)

    cname = [k for k in d.cells if k.startswith('N2LA_P')][0]
    sc = d.cells[cname]
    ly = pya.Layout(); ly.dbu = 0.001
    def _b_n2la(l, top, sc=sc):
        blk = build_n2la_blocks(l, 'T', sc, xdev=14400)
        m2_li = l.layer(*L.LY['m2']); v2_li = l.layer(*L.LY['v2'])
        m3_li = l.layer(*L.LY['m3']); v3_li = l.layer(*L.LY['v3']); m4_li = l.layer(*L.LY['m4'])
        p = blk['pins']; sl = blk['slots']
        y = 0
        z_ys = []
        for a in range(4):
            y, ys, _ = place_block_rows(l, top, blk['z_rows'], y, f'TAP_Z{a}')
            z_ys.append(ys); y += L.ROW
        oc_ys, i1_ys, i2_ys, rx_ys = [], [], [], []
        for i in range(16):
            y, ys_o, _ = place_block_rows(l, top, blk['oc_rows'], y, f'TAP_OC{i}')
            oc_ys.append(ys_o); y += L.ROW
            y, ys_1, _ = place_block_rows(l, top, blk['i1_rows'], y, f'TAP_I1{i}')
            i1_ys.append(ys_1); y += L.ROW
            y, ys_2, _ = place_block_rows(l, top, blk['i2_rows'], y, f'TAP_I2{i}')
            i2_ys.append(ys_2); y += L.ROW
            y, ys_r, _ = place_block_rows(l, top, blk['rext_rows'], y, f'TAP_RX{i}')
            rx_ys.append(ys_r); y += L.ROW
        add_xj_trunks(l, top, 0, y - L.ROW)

        def conn_m3_m4(tr, cx, yc, yr):
            mx0, mx1 = m4_rect(tr); mcx = m4_cx(tr)
            lo = min(cx - 70, mx0); hi = max(cx + 70, mx1)
            ym = yc + (yr[0] + yr[1]) // 2
            top.shapes(m3_li).insert(pya.Box(lo, yc + yr[0], hi, yc + yr[1]))
            top.shapes(v3_li).insert(pya.Box(mcx - 35, ym - 35, mcx + 35, ym + 35))
            return ym

        z_y_spans = {a: [z_ys[a][0] + p['Z_Z'][1][0], 0] for a in range(4)}
        h_y_spans = {a: [z_ys[a][0] + p['Z_H'][1][0], 0] for a in range(4)}
        for a in range(4):
            conn_m3_m4(66 + a, p['Z_H'][0], z_ys[a][0], p['Z_H'][1])
            conn_m3_m4(82 + a, p['Z_Z'][0], z_ys[a][0], p['Z_Z'][1])
            label_pin_m3(l, top, f'H{a}', p['Z_H'][0], (z_ys[a][0] + p['Z_H'][1][0], z_ys[a][0] + p['Z_H'][1][1]))

        l_y_spans = {b: [10**9, 0] for b in range(4)}
        for i in range(16):
            a, b = i >> 2, i & 3
            yh = conn_m3_m4(66 + a, p['OC_H'][0], oc_ys[i][0], p['OC_H'][1])
            h_y_spans[a][1] = max(h_y_spans[a][1], yh + 70)
            yl = conn_m3_m4(70 + b, p['OC_L'][0], oc_ys[i][0], p['OC_L'][1])
            l_y_spans[b][0] = min(l_y_spans[b][0], yl - 70)
            l_y_spans[b][1] = max(l_y_spans[b][1], yl + 70)
            yz = conn_m3_m4(82 + a, p['OC_Z'][0], oc_ys[i][0], p['OC_Z'][1])
            z_y_spans[a][1] = max(z_y_spans[a][1], yz + 70)
            yo_oc = conn_m3_m4(i, p['OC_O'][0], oc_ys[i][0], p['OC_O'][1])

            conn_m3_m4(i, p['I1_O'][0], i1_ys[i][0], p['I1_O'][1])
            gx = sl['g1']
            gx0 = p['I1_g1'][0]; gy0 = i1_ys[i][0]
            top.shapes(m3_li).insert(pya.Box(gx0 - 70, gy0 + p['I1_g1'][1][0], gx + 70, gy0 + p['I1_g1'][1][1]))
            top.shapes(v2_li).insert(pya.Box(gx - 35, gy0 + (p['I1_g1'][1][0] + p['I1_g1'][1][1]) // 2 - 35,
                                             gx + 35, gy0 + (p['I1_g1'][1][0] + p['I1_g1'][1][1]) // 2 + 35))
            g2x0 = p['I2_g1'][0]; g2y = i2_ys[i][0]
            top.shapes(m3_li).insert(pya.Box(g2x0 - 70, g2y + p['I2_g1'][1][0], gx + 70, g2y + p['I2_g1'][1][1]))
            top.shapes(v2_li).insert(pya.Box(gx - 35, g2y + (p['I2_g1'][1][0] + p['I2_g1'][1][1]) // 2 - 35,
                                             gx + 35, g2y + (p['I2_g1'][1][0] + p['I2_g1'][1][1]) // 2 + 35))
            top.shapes(m2_li).insert(pya.Box(gx - 70, gy0 + p['I1_g1'][1][0], gx + 70, g2y + p['I2_g1'][1][1]))

            ggx = sl['G']
            i2yx, i2y0 = p['I2_G'][0], i2_ys[i][0]
            top.shapes(m3_li).insert(pya.Box(i2yx - 70, i2y0 + p['I2_G'][1][0], ggx + 70, i2y0 + p['I2_G'][1][1]))
            top.shapes(v2_li).insert(pya.Box(ggx - 35, i2y0 + (p['I2_G'][1][0] + p['I2_G'][1][1]) // 2 - 35,
                                             ggx + 35, i2y0 + (p['I2_G'][1][0] + p['I2_G'][1][1]) // 2 + 35))
            rxg, rxy = p['RX_G'][0], rx_ys[i][0]
            top.shapes(m3_li).insert(pya.Box(rxg - 70, rxy + p['RX_G'][1][0], ggx + 70, rxy + p['RX_G'][1][1]))
            top.shapes(v2_li).insert(pya.Box(ggx - 35, rxy + (p['RX_G'][1][0] + p['RX_G'][1][1]) // 2 - 35,
                                             ggx + 35, rxy + (p['RX_G'][1][0] + p['RX_G'][1][1]) // 2 + 35))
            top.shapes(m2_li).insert(pya.Box(ggx - 70, i2y0 + p['I2_G'][1][0], ggx + 70, rxy + p['RX_G'][1][1]))

            conn_m3_m4(32 + i, p['RX_R'][0], rx_ys[i][0], p['RX_R'][1])
            yo_rx = conn_m3_m4(i, p['RX_O'][0], rx_ys[i][0], p['RX_O'][1])
            ox0, ox1 = m4_rect(i)
            top.shapes(m4_li).insert(pya.Box(ox0, yo_oc - 70, ox1, yo_rx + 70))
            label_pin_m3(l, top, f'O{i}', p['OC_O'][0], (oc_ys[i][0] + p['OC_O'][1][0], oc_ys[i][0] + p['OC_O'][1][1]))
            label_pin_m3(l, top, f'R{i}', p['RX_R'][0], (rx_ys[i][0] + p['RX_R'][1][0], rx_ys[i][0] + p['RX_R'][1][1]))
            rx0, rx1 = m4_rect(32 + i)
            top.shapes(m4_li).insert(pya.Box(rx0, rxy + p['RX_R'][1][0] - 50, rx1, rxy + p['RX_R'][1][1] + 50))

        for a in range(4):
            hx0, hx1 = m4_rect(66 + a); top.shapes(m4_li).insert(pya.Box(hx0, h_y_spans[a][0], hx1, h_y_spans[a][1]))
            zx0, zx1 = m4_rect(82 + a); top.shapes(m4_li).insert(pya.Box(zx0, z_y_spans[a][0], zx1, z_y_spans[a][1]))
        for b in range(4):
            lx0, lx1 = m4_rect(70 + b); top.shapes(m4_li).insert(pya.Box(lx0, l_y_spans[b][0], lx1, l_y_spans[b][1]))
            label_pin_m3(l, top, f'L{b}', p['OC_L'][0], (oc_ys[b][0] + p['OC_L'][1][0], oc_ys[b][0] + p['OC_L'][1][1]))

    results[cname] = test_single_cell_drc_lvs(ly, cname, sc.subckt().replace('VSS', 'GND'), out_dir, _b_n2la)
    print('ALL BLOCK TESTS SUMMARY:', results)
    assert all(results.values()), f'Some block tests failed: {results}'


class M4Router:
    """Enforce strictly disjoint vertical M4 intervals (gap >= 140nm) across tracks 0..97."""

    def __init__(self):
        self.spans = {}  # tr -> list of (net, y0, y1)

    def tap(self, tr, net, y0, y1):
        assert 0 <= tr <= 125, f'Track out of 0..125: {tr}'
        self.spans.setdefault(tr, []).append((net, min(y0, y1), max(y0, y1)))

    def emit(self, ly, top_cell):
        m4_li = ly.layer(*L.LY['m4'])
        for tr, items in self.spans.items():
            # Group contiguous identical nets
            by_net = {}
            for net, y0, y1 in items:
                if net not in by_net:
                    by_net[net] = [y0, y1]
                else:
                    by_net[net][0] = min(by_net[net][0], y0)
                    by_net[net][1] = max(by_net[net][1], y1)
            intervals = sorted((ys[0], ys[1], net) for net, ys in by_net.items())
            for k in range(len(intervals)):
                y0, y1, net = intervals[k]
                if y1 - y0 < 160:
                    mid = (y0 + y1) // 2
                    y0, y1 = mid - 80, mid + 80
                if k > 0:
                    prev_y0, prev_y1, prev_net = intervals[k - 1]
                    if prev_y1 - prev_y0 < 160:
                        pmid = (prev_y0 + prev_y1) // 2
                        prev_y1 = pmid + 80
                    gap = y0 - prev_y1
                    assert gap >= 140, f'M4 collision on track {tr}: {prev_net} [{prev_y0},{prev_y1}] vs {net} [{y0},{y1}] gap={gap}'
                mx0, mx1 = m4_rect(tr)
                top_cell.shapes(m4_li).insert(pya.Box(mx0, y0, mx1, y1))


class M3Checker:
    """Catch any same-row horizontal M3 overlap across different nets before DRC/LVS."""

    def __init__(self, ly, top_cell):
        self.m3_li = ly.layer(*L.LY['m3'])
        self.v3_li = ly.layer(*L.LY['v3'])
        self.used = {}  # (y0, y1) -> list of (x0, x1, net)

    def add_m3_to_m4(self, router, tr, net, x_pin, yc, yr):
        mx0, mx1 = m4_rect(tr)
        mcx = m4_cx(tr)
        x0 = min(x_pin - 70, mx0)
        x1 = max(x_pin + 70, mx1)
        y0 = yc + yr[0]
        y1 = yc + yr[1]
        ym = (y0 + y1) // 2
        self._check_insert(net, x0, y0, x1, y1)
        self.v3_li_insert(mcx, ym)
        router.tap(tr, net, y0, y1)
        return y0, y1

    def add_m3_span(self, net, x0, y0, x1, y1):
        self._check_insert(net, x0, y0, x1, y1)

    def v3_li_insert(self, cx, cy):
        pass

    def _check_insert(self, net, x0, y0, x1, y1):
        key = (y0, y1)
        for ox0, ox1, onet in self.used.get(key, []):
            if onet != net:
                # Required M3 spacing >= 70 nm
                assert x1 + 70 <= ox0 or ox1 + 70 <= x0, (
                    f'M3 overlap at y={key}: {net} [{x0},{x1}] vs {onet} [{ox0},{ox1}]'
                )
        self.used.setdefault(key, []).append((x0, x1, net))


def build_full_decoder(cfg_path, name, out_dir):
    """Assemble full DEC_<NAME>.gds (PRE + ARR + M4 + XJ) and verify DRC=0 & full LVS=true."""
    os.makedirs(out_dir, exist_ok=True)
    with open(cfg_path) as f:
        raw = json.load(f)
    cfg = raw.get('cfg', raw)
    mf_nm = int(cfg.get('mf_nm', 500))
    d = n74_hyb.build(cfg, name)

    # Ensure ARR_<NAME>_overcell_locx.gds exists (generate via lay_n69_row.py for this cfg & name)
    arr_gds = f'../../02_layout/row_cells/ARR_{name}_overcell_locx.gds'
    row_gds = f'../../02_layout/row_cells/ROW_{name}_overcell_locx.gds'
    if not os.path.exists(arr_gds):
        cmd = [
            'klayout', '-b', '-r', '../../05_scripts/layout/lay_row.py',
            '-rd', 'MODE=overcell_locx', '-rd', 'XMOD=n76_arch',
            '-rd', f'CFG={cfg_path}', '-rd', f'NAME={name}',
        ]
        r = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
        assert r.returncode == 0 and os.path.exists(arr_gds), f'lay_n69_row failed:\n{r.stdout}\n{r.stderr}'

    # Read ARR GDS as base Layout so ROWCORE, TAP_ARR, ARR cell indices are preserved verbatim
    ly = pya.Layout()
    ly.read(arr_gds)
    arr_cell = ly.top_cell()
    top_name = f'DEC_{name}'
    top = ly.create_cell(top_name)

    m2_li = ly.layer(*L.LY['m2'])
    # Sync XJ power trunk X coordinates dynamically to match ARR's continuous vertical M2 trunks
    global XJ_GND_X0, XJ_GND_X1, XJ_VDD_X0, XJ_VDD_X1, ROW_RIGHT_X
    xj_m2 = sorted(
        [(sh.box.left, sh.box.right) for sh in arr_cell.shapes(m2_li).each() if sh.box.top - sh.box.bottom > 100000]
    )
    if len(xj_m2) >= 2:
        XJ_GND_X0, XJ_GND_X1 = xj_m2[0]
        XJ_VDD_X0, XJ_VDD_X1 = xj_m2[1]
        ROW_RIGHT_X = max(arr_cell.bbox().right, XJ_VDD_X1 + 35)
    v2_li = ly.layer(*L.LY['v2'])
    m3_li = ly.layer(*L.LY['m3'])
    v3_li = ly.layer(*L.LY['v3'])
    m1lbl_li = ly.layer(*L.LY['m1lbl'])
    m2lbl_li = ly.layer(*L.LY['m2lbl'])
    m3lbl_li = ly.layer(*L.LY['m3lbl'])

    router = M4Router()
    m3c = M3Checker(ly, top)

    def m3_m4_connect(tr, net, x_pin, yc, yr):
        mx0, mx1 = m4_rect(tr)
        mcx = m4_cx(tr)
        x0 = min(x_pin - 70, mx0)
        x1 = max(x_pin + 70, mx1)
        y0 = yc + yr[0]
        y1 = yc + yr[1]
        ym = (y0 + y1) // 2
        m3c.add_m3_span(net, x0, y0, x1, y1)
        top.shapes(m3_li).insert(pya.Box(x0, y0, x1, y1))
        top.shapes(v3_li).insert(pya.Box(mcx - 35, ym - 35, mcx + 35, ym + 35))
        router.tap(tr, net, y0, y1)
        return y0, y1

    def m3_bridge(net, x0, y0, x1, y1):
        m3c.add_m3_span(net, x0, y0, x1, y1)
        top.shapes(m3_li).insert(pya.Box(x0, y0, x1, y1))

    # Parse all 178 PRE instances by role
    insts_parsed = []
    for inst in d.inst:
        toks = inst.split()
        iname, cname, nets = toks[0], toks[-1], toks[1:-1]
        sc = d.cells[cname]
        if sc.kind != 'ROWAS':
            insts_parsed.append((iname, cname, sc, nets))

    def find_inst(pred):
        return [x for x in insts_parsed if pred(*x)]

    # Group PRE instances into exact Zones:
    in_r_rn = find_inst(lambda i, c, s, n: s.kind == 'INV' and n[1].startswith('rnA'))
    in_r_rm = find_inst(lambda i, c, s, n: s.kind == 'INV' and n[1].startswith('rmA'))
    in_r_rt = find_inst(lambda i, c, s, n: s.kind == 'INV' and n[1].startswith('rtA'))
    r2_insts = find_inst(lambda i, c, s, n: s.kind in ('NAND2S', 'NAND2A'))
    r4_insts = find_inst(lambda i, c, s, n: s.kind == 'NOR2R' and n[2].endswith('_l0'))

    in_s_na = find_inst(lambda i, c, s, n: s.kind == 'INV' and n[1].startswith('nA'))
    in_s_ma = find_inst(lambda i, c, s, n: s.kind == 'INV' and n[1].startswith('mA'))
    in_s_ta = find_inst(lambda i, c, s, n: s.kind == 'INV' and n[1].startswith('tA'))
    e2_insts = find_inst(
        lambda i, c, s, n: (s.kind == 'NOR2R' and n[2].startswith(('D76', 'D54', 'D32', 'D10')))
                           or (s.kind == 'NOR2LSD' and len(n) >= 4 and n[3].startswith(('D76', 'D54', 'D32', 'D10')))
    )

    n2la_p = find_inst(lambda i, c, s, n: s.kind == 'NAND2LA' and n[0].startswith('D76'))[0]
    n2la_q = find_inst(lambda i, c, s, n: s.kind == 'NAND2LA' and n[0].startswith('D32'))[0]

    fl_p = find_inst(lambda i, c, s, n: s.kind == 'FLATCH' and (n[2].startswith('FP') or n[2].startswith('VY')))
    ny_insts = find_inst(lambda i, c, s, n: s.kind == 'INV' and n[1].startswith('VY'))
    fl_q = find_inst(lambda i, c, s, n: s.kind == 'FLATCH' and (n[2].startswith('FQ') or n[2].startswith('VZ')))
    nz_insts = find_inst(lambda i, c, s, n: s.kind == 'INV' and n[1].startswith('VZ'))

    # Sort slice-indexed lists deterministically 0..15 / 0..7
    bit_idx = lambda s: int(''.join(ch for ch in s if ch.isdigit()))
    in_r_rn.sort(key=lambda x: bit_idx(x[3][1]))
    in_r_rm.sort(key=lambda x: bit_idx(x[3][1]))
    in_r_rt.sort(key=lambda x: bit_idx(x[3][1]))
    in_s_na.sort(key=lambda x: bit_idx(x[3][1]))
    in_s_ma.sort(key=lambda x: bit_idx(x[3][1]))
    in_s_ta.sort(key=lambda x: bit_idx(x[3][1]))
    fl_p.sort(key=lambda x: int(x[3][2].split('_')[0][2:]))
    ny_insts.sort(key=lambda x: int(x[3][1][2:]))
    fl_q.sort(key=lambda x: int(x[3][2].split('_')[0][2:]))
    nz_insts.sort(key=lambda x: int(x[3][1][2:]))
    assert len(in_r_rn) == 8 and len(r2_insts) == 16 and len(r4_insts) == 32
    assert len(in_s_na) == 8 and len(e2_insts) == 16 and len(fl_p) == 16 and len(fl_q) == 16

    # Caches so identical transistor-width cells reuse one GDS cell template
    inv_cache = {}
    nor_cache = {}
    nor_lsd_cache = {}
    n2a_cache = {}
    n2s_cache = {}
    fl_cache = {}
    fn_cache = {}

    def get_inv(cname, sc):
        if cname not in inv_cache:
            inv_cache[cname] = build_inv_block(ly, f'C_{cname}', sc.wn, sc.wp, xdev=14400)
        return inv_cache[cname]

    def get_nor(cname, sc):
        if cname not in nor_cache:
            nor_cache[cname] = build_nor2r_block(ly, f'C_{cname}', sc.wna, sc.wnb, sc.wpa, sc.wpb, xdev=14400)
        return nor_cache[cname]

    def get_nor_lsd(cname, sc):
        if cname not in nor_lsd_cache:
            nor_lsd_cache[cname] = build_nor2lsd_block(ly, f'C_{cname}', sc, xdev=14400)
        return nor_lsd_cache[cname]

    def get_n2a(cname, sc):
        if cname not in n2a_cache:
            n2a_cache[cname] = build_nand2a_block(ly, f'C_{cname}', sc.wt, sc.wb, sc.wpa, sc.wpb, xdev=14400)
        return n2a_cache[cname]

    def get_n2s(cname, sc):
        if cname not in n2s_cache:
            n2s_cache[cname] = build_nand2s_block(ly, f'C_{cname}', sc.wp, sc.hn, xdev=14400)
        return n2s_cache[cname]

    def get_fl(cname, sc):
        if cname not in fl_cache:
            fl_cache[cname] = build_flatch_block(ly, f'C_{cname}', sc, xdev=14400)
        return fl_cache[cname]

    def get_fn(cname, sc):
        if cname not in fn_cache:
            fn_cache[cname] = build_fnor_block(ly, f'C_{cname}', sc, xdev=14400)
        return fn_cache[cname]

    # Dynamically sync VZ_TR / VY_TR from ARR's 16 tall VZ M4 rails (>= 18000 nm)
    m4_li_tmp = ly.layer(*L.LY['m4'])
    it_vz = arr_cell.begin_shapes_rec(m4_li_tmp)
    vz_xs = set()
    while not it_vz.at_end():
        sh = it_vz.shape()
        if sh.is_box():
            b = it_vz.trans() * sh.box
            if b.top - b.bottom > 100000 and b.left >= 18000:
                vz_xs.add(b.left)
        it_vz.next()
    vz_xs = sorted(vz_xs)[-16:]
    assert len(vz_xs) == 16 and all(vz_xs[i+1] - vz_xs[i] == M4_PITCH for i in range(15)), (
        f'Unexpected VZ M4 rails in ARR: {vz_xs}'
    )
    vz_t0 = (vz_xs[0] - M4_X0) // M4_PITCH
    vy_t0 = vz_t0 - 16
    end_tr = vz_t0 + 15

    # Track maps (overflow RQ tracks beyond vy_t0 placed right after VZ_TR, below XJ_GND)
    A_TR = {f'A{k}': 82 + k for k in range(8)}
    P_TR = {f'P{i}': i for i in range(16)}
    Q_TR = {f'Q{j}': 16 + j for j in range(16)}
    RP_TR = {f'RP{i}_l0': 32 + i for i in range(16)}
    RQ_TR = {}
    next_ovf_tr = end_tr + 1
    for j in range(16):
        tr_cand = 48 + j
        if tr_cand < vy_t0:
            RQ_TR[f'RQ{j}_l0'] = tr_cand
        else:
            while next_ovf_tr in range(82, 90):
                next_ovf_tr += 1
            RQ_TR[f'RQ{j}_l0'] = next_ovf_tr
            next_ovf_tr += 1
    VY_TR = {f'VY{i}': vy_t0 + i for i in range(16)}
    VZ_TR = {f'VZ{j}_0': vz_t0 + j for j in range(16)}

    # Zone 1A local nets
    Z1A_TR = {}
    for k in range(8):
        Z1A_TR[f'rnA{k}'] = k
        Z1A_TR[f'rmA{k}'] = 8 + k
        Z1A_TR[f'rtA{k}'] = 16 + k
    rd_names = (
        [f'RD76n{k}' for k in range(4)] + [f'RD54n{k}' for k in range(4)] +
        [f'RD32n{k}' for k in range(4)] + [f'RD10n{k}' for k in range(4)]
    )
    for idx, nm in enumerate(rd_names):
        Z1A_TR[nm] = 64 + idx
    Z1A_TR.update(A_TR); Z1A_TR.update(RP_TR); Z1A_TR.update(RQ_TR)

    # Zone 1B local nets
    Z1B_TR = {}
    for k in range(8):
        Z1B_TR[f'nA{k}'] = k
        Z1B_TR[f'mA{k}'] = 8 + k
        Z1B_TR[f'tA{k}'] = 16 + k
    e2_p_names = [f'D76n{k}' for k in range(4)] + [f'D54n{k}' for k in range(4)]
    e2_q_names = [f'D32n{k}' for k in range(4)] + [f'D10n{k}' for k in range(4)]
    for idx, nm in enumerate(e2_p_names):
        Z1B_TR[nm] = 66 + idx
    for idx, nm in enumerate(e2_q_names):
        Z1B_TR[nm] = 74 + idx
    Z1B_TR.update(A_TR); Z1B_TR.update(RP_TR); Z1B_TR.update(RQ_TR)

    y = 0
    tap_idx = 0
    a_pin_coords = {}

    def next_tap(tag):
        nonlocal tap_idx
        tap_idx += 1
        return f'TAP_{tag}_{tap_idx}'

    def place_std_gate_list(items, block_getter, port_names, tr_map, record_a_pins=False):
        """Place consecutive identical-cell gates sharing a TAP row cleanly (or 1 TAP per distinct cell)."""
        nonlocal y
        # Partition into runs of identical cname
        runs = []
        for it in items:
            if not runs or runs[-1][0] != it[1] or len(runs[-1][1]) >= 8:
                runs.append((it[1], [it]))
            else:
                runs[-1][1].append(it)
        for cname, grp in runs:
            rows_wm, pinfo = block_getter(cname, grp[0][2])
            for iname, _c, _s, nets in grp:
                ys = []
                for rc, _wm in rows_wm:
                    top.insert(pya.CellInstArray(rc.cell_index(), pya.Trans(pya.Point(0, y))))
                    ys.append(y)
                    y += L.ROW
                for pn, net in zip(port_names, nets):
                    px, yr = pinfo[pn]
                    y0, y1 = m3_m4_connect(tr_map[net], net, px, ys[0], yr)
                    if record_a_pins and net in A_TR and net not in a_pin_coords:
                        a_pin_coords[net] = (m4_cx(tr_map[net]), (y0 + y1) // 2)
            # One TAP at end of contiguous identical-column run!
            tap = make_tap_cell(ly, next_tap(cname), rows_wm[0][1])
            top.insert(pya.CellInstArray(tap.cell_index(), pya.Trans(pya.Point(0, y))))
            y += L.ROW
            y += L.ROW  # 770nm well/M2 isolation spacer

    # === ZONE 1A: IN_R + R2 + R4 ===
    place_std_gate_list(in_r_rn + in_r_rm + in_r_rt, get_inv, ['A', 'Y'], Z1A_TR, record_a_pins=True)
    for it in r2_insts:
        iname, cname, sc, nets = it
        getter = get_n2s if sc.kind == 'NAND2S' else get_n2a
        place_std_gate_list([it], getter, ['A', 'B', 'Y'], Z1A_TR)
    place_std_gate_list(r4_insts, get_nor, ['A', 'B', 'Y'], Z1A_TR)

    # Stamp A0..A7 top-level M3 labels at their bottommost Zone 1A connection
    for bit in range(8):
        anet = f'A{bit}'
        cx, ym = a_pin_coords[anet]
        top.shapes(m3lbl_li).insert(pya.Text(anet, pya.Trans(pya.Point(cx, ym))))

    def place_e2_nor2lsd(items, tr_map):
        """Method A: place NOR2LSD pairs sharing X back-to-back vertically and strap X via M2."""
        nonlocal y
        groups = {}
        order = []
        for it in items:
            x_net = it[3][2]
            if x_net not in groups:
                groups[x_net] = []
                order.append(x_net)
            groups[x_net].append(it)
        for x_net in order:
            grp = groups[x_net]
            assert len(grp) == 2, f'Expected 2 instances sharing {x_net}, got {len(grp)}'
            cname = grp[0][1]
            assert grp[1][1] == cname, f'Cell mismatch for shared {x_net}: {grp[0][1]} vs {grp[1][1]}'
            rows_wm, pinfo = get_nor_lsd(cname, grp[0][2])
            all_ys = []
            for _iname, _c, _s, nets in grp:
                ys = []
                for rc, _wm in rows_wm:
                    top.insert(pya.CellInstArray(rc.cell_index(), pya.Trans(pya.Point(0, y))))
                    ys.append(y)
                    y += L.ROW
                all_ys.extend(ys)
                for pn, net in (('A', nets[0]), ('B', nets[1]), ('Y', nets[3])):
                    px, yr = pinfo[pn]
                    m3_m4_connect(tr_map[net], net, px, ys[0], yr)
            xv = pinfo['X_m2_x']
            top.shapes(m2_li).insert(pya.Box(xv - 70, all_ys[0] + L.CT[0] - 35, xv + 70, all_ys[-1] + L.CT[1] + 35))
            tap = make_tap_cell(ly, next_tap(cname), rows_wm[0][1])
            top.insert(pya.CellInstArray(tap.cell_index(), pya.Trans(pya.Point(0, y))))
            y += L.ROW
            y += L.ROW  # 770nm well/M2 isolation spacer

    # === ZONE 1B: IN_S + E2P + E2Q ===
    place_std_gate_list(in_s_na + in_s_ma + in_s_ta, get_inv, ['A', 'Y'], Z1B_TR)
    if e2_insts[0][2].kind == 'NOR2LSD':
        place_e2_nor2lsd(e2_insts, Z1B_TR)
    else:
        place_std_gate_list(e2_insts, get_nor, ['A', 'B', 'Y'], Z1B_TR)

    # === ZONE 2A & 2B: N2LA_P & N2LA_Q ===
    def place_n2la(tag, inst_tuple, h_trs, l_trs, z_trs, r_trs, o_trs):
        nonlocal y
        _in, cname, sc, nets = inst_tuple
        h_nets = nets[0:4]
        l_nets = nets[4:8]
        r_nets = nets[8:24]
        o_nets = nets[24:40]
        blk = build_n2la_blocks(ly, f'N2LA_{tag}', sc, xdev=14400)
        p = blk['pins']; sl = blk['slots']

        z_ys = []
        for a in range(4):
            y, ys, _ = place_block_rows(ly, top, blk['z_rows'], y, next_tap(f'{tag}_Z{a}'))
            z_ys.append(ys); y += L.ROW
            m3_m4_connect(h_trs[a], h_nets[a], p['Z_H'][0], ys[0], p['Z_H'][1])
            m3_m4_connect(z_trs[a], f'{tag}_Z{a}', p['Z_Z'][0], ys[0], p['Z_Z'][1])

        for i in range(16):
            a, b = i >> 2, i & 3
            y, ys_o, _ = place_block_rows(ly, top, blk['oc_rows'], y, next_tap(f'{tag}_OC{i}'))
            y += L.ROW
            y, ys_1, _ = place_block_rows(ly, top, blk['i1_rows'], y, next_tap(f'{tag}_I1{i}'))
            y += L.ROW
            y, ys_2, _ = place_block_rows(ly, top, blk['i2_rows'], y, next_tap(f'{tag}_I2{i}'))
            y += L.ROW
            y, ys_r, _ = place_block_rows(ly, top, blk['rext_rows'], y, next_tap(f'{tag}_RX{i}'))
            y += L.ROW

            m3_m4_connect(h_trs[a], h_nets[a], p['OC_H'][0], ys_o[0], p['OC_H'][1])
            m3_m4_connect(l_trs[b], l_nets[b], p['OC_L'][0], ys_o[0], p['OC_L'][1])
            m3_m4_connect(z_trs[a], f'{tag}_Z{a}', p['OC_Z'][0], ys_o[0], p['OC_Z'][1])
            m3_m4_connect(o_trs[i], o_nets[i], p['OC_O'][0], ys_o[0], p['OC_O'][1])

            m3_m4_connect(o_trs[i], o_nets[i], p['I1_O'][0], ys_1[0], p['I1_O'][1])
            # Internal g1 M2 jumper
            gx = sl['g1']
            gx0, gy0 = p['I1_g1'][0], ys_1[0]
            g2x0, g2y = p['I2_g1'][0], ys_2[0]
            m3_bridge(f'{tag}_g1_{i}', gx0 - 70, gy0 + p['I1_g1'][1][0], gx + 70, gy0 + p['I1_g1'][1][1])
            top.shapes(m3_li).insert(pya.Box(gx0 - 70, gy0 + p['I1_g1'][1][0], gx + 70, gy0 + p['I1_g1'][1][1]))
            top.shapes(v2_li).insert(pya.Box(gx - 35, gy0 + (p['I1_g1'][1][0] + p['I1_g1'][1][1]) // 2 - 35,
                                             gx + 35, gy0 + (p['I1_g1'][1][0] + p['I1_g1'][1][1]) // 2 + 35))
            m3_bridge(f'{tag}_g1_{i}', g2x0 - 70, g2y + p['I2_g1'][1][0], gx + 70, g2y + p['I2_g1'][1][1])
            top.shapes(m3_li).insert(pya.Box(g2x0 - 70, g2y + p['I2_g1'][1][0], gx + 70, g2y + p['I2_g1'][1][1]))
            top.shapes(v2_li).insert(pya.Box(gx - 35, g2y + (p['I2_g1'][1][0] + p['I2_g1'][1][1]) // 2 - 35,
                                             gx + 35, g2y + (p['I2_g1'][1][0] + p['I2_g1'][1][1]) // 2 + 35))
            top.shapes(m2_li).insert(pya.Box(gx - 70, gy0 + p['I1_g1'][1][0], gx + 70, g2y + p['I2_g1'][1][1]))

            # Internal G M2 jumper
            ggx = sl['G']
            i2yx, i2y0 = p['I2_G'][0], ys_2[0]
            rxg, rxy = p['RX_G'][0], ys_r[0]
            m3_bridge(f'{tag}_G_{i}', i2yx - 70, i2y0 + p['I2_G'][1][0], ggx + 70, i2y0 + p['I2_G'][1][1])
            top.shapes(m3_li).insert(pya.Box(i2yx - 70, i2y0 + p['I2_G'][1][0], ggx + 70, i2y0 + p['I2_G'][1][1]))
            top.shapes(v2_li).insert(pya.Box(ggx - 35, i2y0 + (p['I2_G'][1][0] + p['I2_G'][1][1]) // 2 - 35,
                                             ggx + 35, i2y0 + (p['I2_G'][1][0] + p['I2_G'][1][1]) // 2 + 35))
            m3_bridge(f'{tag}_G_{i}', rxg - 70, rxy + p['RX_G'][1][0], ggx + 70, rxy + p['RX_G'][1][1])
            top.shapes(m3_li).insert(pya.Box(rxg - 70, rxy + p['RX_G'][1][0], ggx + 70, rxy + p['RX_G'][1][1]))
            top.shapes(v2_li).insert(pya.Box(ggx - 35, rxy + (p['RX_G'][1][0] + p['RX_G'][1][1]) // 2 - 35,
                                             ggx + 35, rxy + (p['RX_G'][1][0] + p['RX_G'][1][1]) // 2 + 35))
            top.shapes(m2_li).insert(pya.Box(ggx - 70, i2y0 + p['I2_G'][1][0], ggx + 70, rxy + p['RX_G'][1][1]))

            m3_m4_connect(r_trs[i], r_nets[i], p['RX_R'][0], ys_r[0], p['RX_R'][1])
            m3_m4_connect(o_trs[i], o_nets[i], p['RX_O'][0], ys_r[0], p['RX_O'][1])

    place_n2la('P', n2la_p, [66, 67, 68, 69], [70, 71, 72, 73], [82, 83, 84, 85],
               [32 + i for i in range(16)], [i for i in range(16)])
    place_n2la('Q', n2la_q, [74, 75, 76, 77], [78, 79, 80, 81], [82, 83, 84, 85],
               [RQ_TR[f'RQ{j}_l0'] for j in range(16)], [16 + j for j in range(16)])

    # === ZONE 3A & 3B: 16 x (FL_P + NY) and 16 x (FL_Q + NZ) ===
    def place_fl_plus_inv(fl_list, inv_list, r_map, s_map, out_map, tag):
        nonlocal y
        for idx, ((_fi, fc, fsc, fnets), (_ii, ic, isc, inets)) in enumerate(zip(fl_list, inv_list)):
            blk = get_fl(fc, fsc)
            inv_rows, inv_p = get_inv(ic, isc)
            sl = blk['slots']

            y, ys_c, _ = place_block_rows(ly, top, [blk['ctl']], y, next_tap(f'{tag}{idx}_CTL'))
            y += L.ROW
            y, ys_a, _ = place_block_rows(ly, top, [blk['aoi']], y, next_tap(f'{tag}{idx}_AOI'))
            y += L.ROW
            y, ys_p, _ = place_block_rows(ly, top, blk['pu'], y, next_tap(f'{tag}{idx}_PU'))
            y += L.ROW
            y, ys_i, _ = place_block_rows(ly, top, inv_rows, y, next_tap(f'{tag}{idx}_INV'))
            y += L.ROW

            # Internal FLATCH M2 jumpers + V2
            top.shapes(m2_li).insert(pya.Box(sl['sb'] - 70, ys_c[0] + T3[0], sl['sb'] + 70, ys_a[0] + L.T1[1]))
            top.shapes(m2_li).insert(pya.Box(sl['R'] - 70, ys_c[0] + L.T1[0], sl['R'] + 70, ys_p[-1] + L.T1[1]))
            top.shapes(m2_li).insert(pya.Box(sl['xd'] - 70, ys_c[0] + L.T2[0], sl['xd'] + 70, ys_p[-1] + L.T2[1]))
            top.shapes(m2_li).insert(pya.Box(sl['pu'] - 70, ys_p[0] + T3[0], sl['pu'] + 70, ys_p[-1] + T3[1]))
            for x, y_rng in [(sl['sb'], (ys_c[0] + T3[0], ys_c[0] + T3[1])),
                             (sl['sb'], (ys_a[0] + L.T1[0], ys_a[0] + L.T1[1])),
                             (sl['R'], (ys_c[0] + L.T1[0], ys_c[0] + L.T1[1])),
                             (sl['R'], (ys_a[0] + L.T2[0], ys_a[0] + L.T2[1])),
                             (sl['xd'], (ys_c[0] + L.T2[0], ys_c[0] + L.T2[1])),
                             (sl['xd'], (ys_a[0] + L.T1[0], ys_a[0] + L.T1[1])),
                             (sl['F'], (ys_a[0] + T3[0], ys_a[0] + T3[1]))]:
                ym = (y_rng[0] + y_rng[1]) // 2
                top.shapes(v2_li).insert(pya.Box(x - 35, ym - 35, x + 35, ym + 35))
            for yp in ys_p:
                for x, yr in [(sl['R'], L.T1), (sl['xd'], L.T2), (sl['F'], T3), (sl['pu'], T3)]:
                    ym = yp + (yr[0] + yr[1]) // 2
                    top.shapes(v2_li).insert(pya.Box(x - 35, ym - 35, x + 35, ym + 35))

            # Connect FLATCH inputs R -> M4[r_map], S -> M4[s_map]
            r_net, s_net, f_net = fnets[0], fnets[1], fnets[2]
            rx_ctl, r_yr = blk['pins']['R']
            sx_ctl, s_yr = blk['pins']['S']
            m3_m4_connect(r_map[r_net], r_net, rx_ctl, ys_c[0], r_yr)
            m3_m4_connect(s_map[s_net], s_net, sx_ctl, ys_c[0], s_yr)

            # Connect F vertically via M2 X_F straight up from AOI -> PU[-1] -> INV[0] T1!
            inv_ax, inv_ayr = inv_p['A']
            top.shapes(m2_li).insert(pya.Box(sl['F'] - 70, ys_a[0] + T3[0], sl['F'] + 70, ys_i[0] + inv_ayr[1]))
            m3_bridge(f_net, sl['F'] - 70, ys_i[0] + inv_ayr[0], inv_ax + 70, ys_i[0] + inv_ayr[1])
            top.shapes(m3_li).insert(pya.Box(sl['F'] - 70, ys_i[0] + inv_ayr[0], inv_ax + 70, ys_i[0] + inv_ayr[1]))
            ym_inv_f = ys_i[0] + (inv_ayr[0] + inv_ayr[1]) // 2
            top.shapes(v2_li).insert(pya.Box(sl['F'] - 35, ym_inv_f - 35, sl['F'] + 35, ym_inv_f + 35))

            # Connect INV output Y -> M4[out_map] (VY or VZ)
            inv_out_net = inets[1]
            inv_yx, inv_yyr = inv_p['Y']
            m3_m4_connect(out_map[inv_out_net], inv_out_net, inv_yx, ys_i[0], inv_yyr)

    def place_fnor(fn_list, r_map, s_map, out_map, tag):
        nonlocal y
        for idx, (_fi, fc, fsc, fnets) in enumerate(fn_list):
            blk = get_fn(fc, fsc)
            sl = blk['slots']

            y, ys_c, _ = place_block_rows(ly, top, [blk['ctl']], y, next_tap(f'{tag}{idx}_CTL'))
            y += L.ROW
            y, ys_n, _ = place_block_rows(ly, top, blk['n_rows'], y, next_tap(f'{tag}{idx}_N'))
            y += L.ROW
            y, ys_z, _ = place_block_rows(ly, top, blk['z_rows'], y, next_tap(f'{tag}{idx}_Z'))
            y += L.ROW

            # Vertical M2 slots
            top.shapes(m2_li).insert(pya.Box(sl['R'] - 70, ys_c[0] + L.T1[0], sl['R'] + 70, ys_n[0] + L.T2[1]))
            top.shapes(m2_li).insert(pya.Box(sl['XD'] - 70, ys_c[0] + L.T2[0], sl['XD'] + 70, ys_n[0] + L.T1[1]))
            top.shapes(m2_li).insert(pya.Box(sl['S2'] - 70, ys_c[0] + T3[0], sl['S2'] + 70, ys_z[0] + L.T1[1]))
            top.shapes(m2_li).insert(pya.Box(sl['N'] - 70, ys_n[0] + T3[0], sl['N'] + 70, ys_z[0] + L.T2[1]))

            # N_NOR2 row-0 M3 bridges to slots
            np_xd_x, np_xd_yr = blk['n_pins']['A']
            np_r_x, np_r_yr = blk['n_pins']['B']
            np_y_x, np_y_yr = blk['n_pins']['Y']
            top.shapes(m3_li).insert(pya.Box(np_xd_x - 70, ys_n[0] + np_xd_yr[0], sl['XD'] + 70, ys_n[0] + np_xd_yr[1]))
            top.shapes(m3_li).insert(pya.Box(np_r_x - 70, ys_n[0] + np_r_yr[0], sl['R'] + 70, ys_n[0] + np_r_yr[1]))
            top.shapes(m3_li).insert(pya.Box(sl['N'] - 70, ys_n[0] + np_y_yr[0], np_y_x + 70, ys_n[0] + np_y_yr[1]))

            # Z_NOR2 row-0 M3 bridges to slots
            zp_s2_x, zp_s2_yr = blk['z_pins']['A']
            zp_n_x, zp_n_yr = blk['z_pins']['B']
            top.shapes(m3_li).insert(pya.Box(sl['S2'] - 70, ys_z[0] + zp_s2_yr[0], zp_s2_x + 70, ys_z[0] + zp_s2_yr[1]))
            top.shapes(m3_li).insert(pya.Box(sl['N'] - 70, ys_z[0] + zp_n_yr[0], zp_n_x + 70, ys_z[0] + zp_n_yr[1]))

            for x, y_rng in [(sl['R'], (ys_c[0] + L.T1[0], ys_c[0] + L.T1[1])),
                             (sl['R'], (ys_n[0] + np_r_yr[0], ys_n[0] + np_r_yr[1])),
                             (sl['XD'], (ys_c[0] + L.T2[0], ys_c[0] + L.T2[1])),
                             (sl['XD'], (ys_n[0] + np_xd_yr[0], ys_n[0] + np_xd_yr[1])),
                             (sl['S2'], (ys_c[0] + T3[0], ys_c[0] + T3[1])),
                             (sl['S2'], (ys_z[0] + zp_s2_yr[0], ys_z[0] + zp_s2_yr[1])),
                             (sl['N'], (ys_n[0] + np_y_yr[0], ys_n[0] + np_y_yr[1])),
                             (sl['N'], (ys_z[0] + zp_n_yr[0], ys_z[0] + zp_n_yr[1]))]:
                ym = (y_rng[0] + y_rng[1]) // 2
                top.shapes(v2_li).insert(pya.Box(x - 35, ym - 35, x + 35, ym + 35))

            # Connect FootNor inputs R -> M4[r_map], S -> M4[s_map], output Z -> M4[out_map]
            r_net, s_net, z_net = fnets[0], fnets[1], fnets[2]
            rx_ctl, r_yr = blk['pins']['R']
            sx_ctl, s_yr = blk['pins']['S']
            zx_z, z_yr = blk['pins']['Z']
            m3_m4_connect(r_map[r_net], r_net, rx_ctl, ys_c[0], r_yr)
            m3_m4_connect(s_map[s_net], s_net, sx_ctl, ys_c[0], s_yr)
            m3_m4_connect(out_map[z_net], z_net, zx_z, ys_z[0], z_yr)

    if fl_p[0][1].startswith(('FN_', 'FNA_')):
        place_fnor(fl_p, RP_TR, P_TR, VY_TR, 'P')
    else:
        place_fl_plus_inv(fl_p, ny_insts, RP_TR, P_TR, VY_TR, 'P')
    if fl_q[0][1].startswith(('FN_', 'FNA_')):
        place_fnor(fl_q, RQ_TR, Q_TR, VZ_TR, 'Q')
    else:
        place_fl_plus_inv(fl_q, nz_insts, RQ_TR, Q_TR, VZ_TR, 'Q')

    # === ZONE 4: ARR (shifted up by dy = y) ===
    dy = y  # Wait: last place_fl_plus_inv ALREADY ended with y += L.ROW (770nm spacer)!
    # Connect P0..15, Q0..15, VY0..15, VZ0..15_0 into ARR M4 bottom (ARR starts M4 at dy - 35!)
    for tr_map in (P_TR, Q_TR, VY_TR, VZ_TR):
        for net, tr in tr_map.items():
            router.tap(tr, net, dy - 35, dy + 140)

    # Instantiate ARR inside top
    top.insert(pya.CellInstArray(arr_cell.cell_index(), pya.Trans(pya.Point(0, dy))))

    # Move WL0..255 (3/1) texts cleanly onto top so top-level ports are explicit on DEC_<NAME>
    arr_wl_shapes = arr_cell.shapes(m1lbl_li)
    to_move = []
    for sh in arr_wl_shapes.each():
        if sh.is_text():
            to_move.append((sh.text.string, sh.text.x, sh.text.y))
    arr_wl_shapes.clear()
    for s, tx, ty in to_move:
        top.shapes(m1lbl_li).insert(pya.Text(s, pya.Trans(pya.Point(tx, ty + dy))))

    # Emit all M4 tracks (verifies zero collisions)
    router.emit(ly, top)

    # Continuous XJ power trunks across PRE + ARR
    arr_bbox = arr_cell.bbox()
    y_dec_top = dy + arr_bbox.top
    add_xj_trunks(ly, top, 0, y_dec_top, label=True)

    gds_out = os.path.join(out_dir, f'{top_name}.gds')
    ly.write(gds_out)
    tb = top.bbox()
    bbox_um = [round(tb.left / 1000.0, 4), round(tb.bottom / 1000.0, 4),
               round(tb.right / 1000.0, 4), round(tb.top / 1000.0, 4)]
    bbox_w_um = round((tb.right - tb.left) / 1000.0, 4)
    print(f'Wrote {gds_out}: bbox_um={bbox_um}, bbox_W={bbox_w_um} um (<=29.5: {bbox_w_um <= 29.5}, <=29.7: {bbox_w_um <= 29.7}, <=30.0: {bbox_w_um <= 30.0})')
    max_bbox = float(os.environ.get('MAX_BBOX_UM', '30.5'))
    assert bbox_w_um <= max_bbox, f'Bbox width {bbox_w_um} > {max_bbox} um!'

    # Run full-chip DRC
    drc_cnt, lyrdb, drc_log, _ = run_drc(gds_out, top_name, out_dir)
    print(f'TOP DRC ({top_name}): violations={drc_cnt}')
    if drc_cnt > 0 and os.path.exists(lyrdb):
        with open(lyrdb) as lf:
            import re
            from collections import Counter
            cats = re.findall(r'<category>(.*?)</category>', lf.read())
            print('TOP DRC categories:', Counter(cats))

    # Run full-chip LVS against xschem_BEST60 (split_mf AND unsplit) + design netlist
    xs_dir = f'../../03_schematic/{name}'
    xs_split_sp = os.path.join(xs_dir, f'DEC_{name}_lvsref_split.spice')
    xs_std_sp = os.path.join(xs_dir, f'DEC_{name}_lvsref.spice')
    des_split_sp = os.path.join(out_dir, f'DEC_{name}_design_split.spice')
    with open(des_split_sp, 'w') as f:
        f.write(n74_hyb.split_mf(d.netlist().replace('VSS', 'GND'), mf_nm))

    lvs_results = {}
    if os.path.exists(xs_split_sp):
        ok_xs_mf, out_xs_mf, db1, _ = run_lvs(gds_out, top_name, xs_split_sp, out_dir, tag='xschem_mf', lvs_script=LVS_MF)
        lvs_results['xschem_split_mf'] = ok_xs_mf
        print(f'TOP LVS vs xschem split_mf: {ok_xs_mf}')
        if not ok_xs_mf:
            print(out_xs_mf[-600:])
    if os.path.exists(xs_std_sp):
        ok_xs_std, out_xs_std, db2, _ = run_lvs(gds_out, top_name, xs_std_sp, out_dir, tag='xschem_unsplit', lvs_script=LVS_MF)
        lvs_results['xschem_unsplit_simplify'] = ok_xs_std
        print(f'TOP LVS vs xschem unsplit (schematic.simplify): {ok_xs_std}')
        if not ok_xs_std:
            print(out_xs_std[-600:])

    ok_des_mf, out_des_mf, db3, _ = run_lvs(gds_out, top_name, des_split_sp, out_dir, tag='design_mf', lvs_script=LVS_MF)
    lvs_results['design_split_mf'] = ok_des_mf
    print(f'TOP LVS vs design split_mf: {ok_des_mf}')

    row_sum_p = f'../../02_layout/row_cells/summary_{name}_overcell_locx.json'
    row_meta = json.load(open(row_sum_p)) if os.path.exists(row_sum_p) else {}
    xdev_arr_um = float(row_meta.get('real_xdev_um', 9.6))
    rcore_um = float(row_meta.get('real_cell_right_um', bbox_w_um))

    summary = {
        'name': name,
        'cfg_path': cfg_path,
        'gds': gds_out,
        'lyrdb': lyrdb,
        'drc_log': drc_log,
        'bbox_um': bbox_um,
        'bbox_w_um': bbox_w_um,
        'row_core_width_um': round(rcore_um, 4),
        'pre_height_um': round((dy - L.ROW) / 1000.0, 4),
        'arr_base_y_um': round(dy / 1000.0, 4),
        'arr_first_row_y_um': round((dy + L.ROW) / 1000.0, 4),
        'xdev_arr_um': round(xdev_arr_um, 4),
        'xdev_pre_um': 14.4,
        'pass_29p5um': bbox_w_um <= 29.5,
        'pass_29p7um': bbox_w_um <= 29.7,
        'pass_30um': bbox_w_um <= 30.0,
        'drc_violations': drc_cnt,
        'lvs': lvs_results,
    }
    with open(os.path.join(out_dir, f'DEC_{name}_summary.json'), 'w') as f:
        json.dump(summary, f, indent=2)
    with open(f'{gds_out}.json', 'w') as f:
        json.dump(summary, f, indent=2)
    assert drc_cnt == 0, f'TOP DRC failed: {drc_cnt}'
    assert all(lvs_results.values()), f'TOP LVS failed: {lvs_results}'
    return summary


if __name__ == '__main__':
    mode = globals().get('MODE', os.environ.get('MODE', 'test_blocks'))
    cfg_p = globals().get('CFG', os.environ.get('CFG', '../../01_config/CAND_S1E2_r2.json'))
    name = globals().get('NAME', os.environ.get('NAME', 'BEST60'))
    out_dir = globals().get('OUTDIR', os.environ.get('OUTDIR', f'../../02_layout/{name}'))
    if mode == 'test_blocks':
        run_test_blocks(cfg_p, out_dir)
    elif mode == 'full':
        build_full_decoder(cfg_p, name, out_dir)
    else:
        raise ValueError(f'Unknown MODE={mode}')
