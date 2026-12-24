#!/usr/bin/env python3
"""Parametric KLayout Row & Array Generator for n69 / n74_hyb (ROWAS 10-FET Dual-Precharge Armed Row).

Generates single-row block (ROW_<NAME>_<MODE>.gds + _ref.spice + DRC + LVS) and
256-row array block (ARR_<NAME>_<MODE>.gds + DRC), checking 2D bbox <= 30.0 um.

Modes:
  overcell_locx : P/Q in left M4 channel (0..31); VY/VZ (32..63) placed cleanly over cell right half.
  side          : All 64 M4 tracks in left channel (for unoverlapped reference).

Usage:
  klayout -b -r lay_n69_row.py -rd CFG=<json> -rd NAME=HYB -rd MODE=overcell_locx -rd XMOD=n74_hyb -rd OUTDIR=<dir>
"""
import sys, os, json, math, subprocess, re, collections

for _p in ('../../05_scripts/arch', '../../05_scripts/layout', '../../05_scripts/verify'):
    if _p not in sys.path: sys.path.insert(0, _p)

import pya
from lay_lib import *


def load_cfg(path):
    raw = json.load(open(path))
    return raw['cfg'] if 'cfg' in raw else raw


def get_rowas_params(cfg, xmod_name='n76_arch'):
    os.environ['TRACKS'] = '0'
    os.environ['XMARGIN'] = '0.9'
    if xmod_name == 'n76_arch' or 'n76' in xmod_name or int(cfg.get('fl_asym', 0)) == 1 or cfg.get('arch', '') != '':
        import n76_arch as mod
    elif xmod_name == 'n74_hyb' or int(cfg.get('fl_p', 0)) == 1 or 'n74' in xmod_name:
        import n74_hyb as mod
    else:
        import n69 as mod
    d = mod.build(cfg, 'LAY')
    au = mod.audit(d)
    rc = d.row_cells[0]
    return rc, au, d


def add_row_transistors(rb, rc, mode='overcell_locx', xdev_nm=9760):
    """Place exact 10-FET ROWAS subcircuit left-to-right:
       M4(rs, P, X) -> M3(rq, Q, X/WL) -> M1(wn, P, WL) -> M2(wnb, Q, WL)
       -> i1(N/P, WL->g1) -> i2(P/N, g1->G) -> M9(aa, G, Y/WL) -> M10(az, G, Z/WL)
    """
    rb.x = xdev_nm
    # Clear channel margins: P/Q pads carefully placed so M2/M1/POLY spacing holds.
    # M4 (PS): P column, BOT=VDD, TOP=X. Put PS pad on LEFT in open channel margin (>= 250 nm from Q31).
    M4 = rb.column("P", rc.ws, "S", bot_net="VDD")
    pad_ps = rb.stub_pad("S", M4, "L")  # x_cont = XDEV - 140 - 70; M1 left >= XDEV - 245

    rb.x += GAP_PN  # 355 nm between M4 and M3 (same nwell!)
    # M3 (QS): P column, BOT=WL (bot_net=None), TOP=X
    M3 = rb.column("P", rc.wq, "S", bot_net=None)
    pad_qs = rb.stub_pad("S", M3, "R")  # M1 right <= M3.x1 + 140 + 5 + 65 + 35 = M3.x1 + 245

    # X node: TOP M1 bridge between M4 and M3
    rb.m1_top_bridge(M4["top"][0], M3["top"][1])
    x_mid_X = (M4["x1"] + M3["x0"]) // 2

    # Leave space past QS pad for PR pad on LEFT of M1? Wait: place PR pad between M1 and M2, QR right of M2!
    # Poly endcap of QS pad stops at M3.x1 + 215. M1 active starts after poly-to-poly space (140 + 55 endcap + 140 = 335).
    rb.x = M3["x1"] + 430
    M1 = rb.column("N", rc.wn, "S", bot_net="GND")
    pad_pr = rb.stub_pad("S", M1, "R")  # M1+140 -> poly right <= M1.x1 + 215
    # Place QR well clear of PR: gap = 540 nm
    rb.x = M1["x1"] + 540
    M2 = rb.column("N", rc.wnb, "S", bot_net="GND")
    pad_qr = rb.stub_pad("S", M2, "R")

    # Connect M1["top"] and M2["top"] to WL M1, plus tap up onto T3 M3 (560..630)
    rb.m1_top_bridge(M1["top"][0], M2["top"][1])
    cx_wl3 = (M3["bot"][0] + M3["bot"][1]) // 2
    rb.box("v1", cx_wl3 - 32, CB[0], cx_wl3 + 33, CB[1])
    rb.box("m2", cx_wl3 - 70, CB[0] - 35, cx_wl3 + 70, 665)
    rb.box("v2", cx_wl3 - 35, 560, cx_wl3 + 35, 630)

    wl_tap_x = M2["x1"] + 400
    rb.box("m1", M2["top"][1] - 10, CT[0], wl_tap_x + 70, CT[1])
    rb.box("v1", wl_tap_x - 32, CT[0], wl_tap_x + 33, CT[1])
    rb.box("m2", wl_tap_x - 70, CT[0] - 35, wl_tap_x + 70, 665)
    rb.box("v2", wl_tap_x - 35, 560, wl_tap_x + 35, 630)

    # i1: [N, P] sharing gate WL (so i1n stays in M1/M2 pwell!)
    rb.x = wl_tap_x + 230
    i1n = rb.column("N", rc.i1n, "S", bot_net="GND")
    # For narrow 100nm FETs, use gap=440 between i1n and i1p so i1n GND M2 clears WL pad M2 (>= 100nm)
    gap_i1 = max(GAP_PN, 440)
    rb.x += gap_i1
    i1p = rb.column("P", rc.i1p, "S", bot_net="VDD")
    rb.poly_bridge("S", i1n["x1"], i1p["x0"])
    pad_wl1 = rb.pad("S", i1n["x1"] + (gap_i1 - 75) // 2)
    rb.m1_top_bridge(i1n["top"][0], i1p["top"][1])
    # Connect pad_wl1 up onto T3 (WL M3 bus)! Wait: check M2 clearance around i1n (GND M2 right = i1n.x0 + 50 + 70 = i1n.x1 + 20)
    # pad_wl1 x = i1n.x1 + 182; pad m2 left = i1n.x1 + 145 -> clear by 125nm >= M2.2 (70nm)!
    rb.box("v1", pad_wl1[0], pad_wl1[1][0], pad_wl1[0] + V1, pad_wl1[1][1])
    rb.box("m2", pad_wl1[0] - 37, pad_wl1[1][0] - 35, pad_wl1[0] + 103, 665)
    rb.box("v2", pad_wl1[0] - 2, 560, pad_wl1[0] + 68, 630)

    # i2: INV [P, N] -> i2p stays in same nwell as i1p!
    rb.x += GAP_G
    gap_i2 = max(GAP_PN, 400 if (rc.i2p < 250 or rc.i2n < 250) else GAP_PN)
    i2p = rb.column("P", rc.i2p, "S", bot_net="VDD")
    rb.x += gap_i2
    i2n = rb.column("N", rc.i2n, "S", bot_net="GND")
    rb.poly_bridge("S", i2p["x1"], i2n["x0"])
    pad_g1 = rb.pad("S", i2p["x1"] + (gap_i2 - 75) // 2)
    rb.m1_top_bridge(i2p["top"][0], i2n["top"][1])
    # Chain i1 output (g1, i1p["top"][1]) along MID to pad_g1 (exact lay_lib pattern)
    i1_out = i1p["top"][1]
    rb.box("m1", i1_out - 65, MID[0], i1_out, CT[1])
    rb.box("m1", i1_out - 65, MID[0], pad_g1[0] + CW + M1E, MID[1])

    # M9 (aa: NMOS, BOT=Y, TOP=WL, gate=G) & M10 (az: NMOS, BOT=Z, TOP=WL, gate=G)
    # Put G pad on LEFT of aa (gap=420 past i2n so chain_link M1 hits G pad cleanly)
    rb.x = max(i2n["x1"], i2n["top"][1]) + 420
    aa = rb.column("N", rc.aa, "S", bot_net=None)
    pad_G = rb.stub_pad("S", aa, "L")
    # Chain i2 output (G, i2n["top"][1]) down to pad_G
    i2_out = i2n["top"][1]
    rb.box("m1", i2_out - 65, MID[0], i2_out, CT[1])
    rb.box("m1", i2_out - 65, MID[0], pad_G[0] + CW + M1E, MID[1])

    rb.x += GAP_G
    az = rb.column("N", rc.az, "S", bot_net=None)
    rb.poly_bridge("S", aa["x1"], az["x0"])  # share G gate across aa and az!

    # WL TOP M1 across aa and az + T3 bus from M3 (cx_wl3) to right of az!
    rb.m1_top_bridge(aa["top"][0], az["top"][1])
    wl_right_tap = az["top"][1] + 150
    rb.box("m1", az["top"][0], CT[0], wl_right_tap + 100, CT[1])
    rb.box("v1", wl_right_tap - 32, CT[0], wl_right_tap + 33, CT[1])
    rb.box("m2", wl_right_tap - 70, CT[0] - 35, wl_right_tap + 70, 665)
    rb.box("v2", wl_right_tap - 35, 560, wl_right_tap + 35, 630)
    # Continuous T3 M3 bar for WL spanning from cx_wl3 to wl_right_tap + 103
    rb.box("m3", cx_wl3 - 70, 560, wl_right_tap + 103, 630)

    bl, br = rb.finalize_wells()
    wl_end = wl_right_tap + 103
    row_w_core = max(br, wl_end)

    return dict(
        M4=M4, M3=M3, M1=M1, M2=M2, i1p=i1p, i2n=i2n, aa=aa, az=az,
        pad_ps=pad_ps, pad_qs=pad_qs, pad_pr=pad_pr, pad_qr=pad_qr,
        x_mid_X=x_mid_X, wl_x=wl_end, row_w_core=row_w_core,
        cx_aa=(aa["bot"][0] + aa["bot"][1]) // 2,
        cx_az=(az["bot"][0] + az["bot"][1]) // 2,
        free_t1t2_x=i1p["x1"] + 300,  # safe M3 landing start overcell right of WL/P/Q pads
    )


def place_input_landings(rb, info):
    """Connect PS+PR -> T2 (P) and QS+QR -> T1 (Q) inside rowcell."""
    xe_ps = rb.m2_landing(info["pad_ps"], T2) + 103
    xe_pr = rb.m2_landing(info["pad_pr"], T2) + 103
    rb.box("m3", info["pad_ps"][0] - 37, T2[0], xe_pr, T2[1])

    xe_qs = rb.m2_landing(info["pad_qs"], T1) + 103
    xe_qr = rb.m2_landing(info["pad_qr"], T1) + 103
    rb.box("m3", info["pad_qs"][0] - 37, T1[0], xe_qr, T1[1])

    # Y (aa["bot"]) -> v1 -> m2 -> T1 (225..295); Z (az["bot"]) -> v1 -> m2 -> T2 (405..475)
    cx_y, cx_z = info["cx_aa"], info["cx_az"]
    rb.box("v1", cx_y - 32, CB[0], cx_y + 33, CB[1])
    rb.box("m2", cx_y - 70, CB[0] - 35, cx_y + 70, T1[1] + 35)
    rb.box("v2", cx_y - 35, T1[0], cx_y + 35, T1[1])

    rb.box("v1", cx_z - 32, CB[0], cx_z + 33, CB[1])
    rb.box("m2", cx_z - 70, CB[0] - 35, cx_z + 70, T2[1] + 35)
    rb.box("v2", cx_z - 35, T2[0], cx_z + 35, T2[1])


def make_tap_cell(ly, name, ref_rb, x_end, x_bus0):
    c = ly.create_cell(name)
    rb = RB(ly, c)
    cols = ref_rb.cols
    bounds = [cols[0][1] - 180] + [(a[2] + b[1]) // 2 for a, b in zip(cols, cols[1:])] + [cols[-1][2] + 180]
    m1_spans = []
    for i, (k, a, b) in enumerate(cols):
        x0, x1 = bounds[i], bounds[i + 1]
        rb.box("nwell" if k == "P" else "pwell", x0, 0, x1, ROW)
        rb.box("nplus" if k == "P" else "pplus", x0, 0, x1, ROW)
        cx = (a + b) // 2
        tw = min(max(b - a, 160), 600, b - a + 100)
        rb.box("active", cx - tw // 2, ACT[0], cx + tw // 2, ACT[1])
        cxs = rb.contacts(cx - tw // 2, cx + tw // 2, (353, 418))
        m1_l, m1_r = cxs[0] - M1E, cxs[1] + M1E
        rb.box("m1", m1_l, 353, m1_r, 418)
        m1_spans.append((k, m1_l, m1_r))
        cv = (cxs[0] + cxs[1]) // 2
        has_sup = any(sx0 <= cv <= sx1 for (sx0, sx1, _) in ref_rb.supply)
        if has_sup:
            rb.box("v1", cv - 32, 353, cv + 33, 418)
    for (k0, l0, r0), (k1, l1, r1) in zip(m1_spans, m1_spans[1:]):
        if k0 == k1:
            rb.box("m1", l0, 353, r1, 418)
    for (x0, x1, net) in ref_rb.supply:
        rb.box("m2", x0, 0, x1, ROW)
        cx = (x0 + x1) // 2
        if net == "GND":
            rb.box("v2", cx - 35, 95, cx + 35, 165)
        else:
            rb.box("v2", cx - 35, 605, cx + 35, 675)
    rb.box("m3", x_bus0, 60, x_end, 200)
    rb.box("m3", x_bus0, 570, x_end, 710)
    dummy_poly(rb, 0, x_end)
    return c


def run_drc(gds_path, out_lyrdb):
    env = os.environ.copy()
    env["DRC_IN"] = gds_path
    env["DRC_OUT"] = out_lyrdb
    log_path = out_lyrdb.replace(".lyrdb", ".log")
    with open(log_path, "w") as lf:
        subprocess.run(["klayout", "-b", "-r", "$HOME/klayout/runset_work/drc_work.drc"],
                       env=env, stdout=lf, stderr=subprocess.STDOUT, check=True)
    t = open(out_lyrdb).read()
    items = re.findall(r"<item>.*?<category>'?([^<']+)'?</category>", t, re.S)
    c = collections.Counter(items)
    return sum(c.values()), dict(c)


def run_lvs(gds_path, top_cell, ref_sp, out_prefix):
    env = os.environ.copy()
    env["LVS_GDS"] = gds_path
    env["LVS_TOP"] = top_cell
    env["LVS_DB"] = out_prefix + ".lvsdb"
    env["LVS_EXT"] = out_prefix + "_extracted.cir"
    env["LVS_REF"] = ref_sp
    log_path = out_prefix + ".lvs.log"
    res = subprocess.run(["klayout", "-b", "-r", "../../lvs_dec.lvs"],
                         env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True, check=True)
    with open(log_path, "w") as lf:
        lf.write(res.stdout + "\n" + res.stderr)
    ok = "LVS_COMPARE_RESULT: true" in res.stdout
    return ok, res.stdout


def emit_row_ref_spice(rc, top_name, path):
    txt = f""".subckt {rc.name} PS PR QS QR X Y Z WL VDD GND
M1 WL PR GND GND NMOS_VTG w={rc.wn}n l=50n
M2 WL QR GND GND NMOS_VTG w={rc.wnb}n l=50n
M3 WL QS X VDD PMOS_VTG w={rc.wq}n l=50n
M4 X PS VDD VDD PMOS_VTG w={rc.ws}n l=50n
M5 g1 WL VDD VDD PMOS_VTG w={rc.i1p}n l=50n
M6 g1 WL GND GND NMOS_VTG w={rc.i1n}n l=50n
M7 G g1 VDD VDD PMOS_VTG w={rc.i2p}n l=50n
M8 G g1 GND GND NMOS_VTG w={rc.i2n}n l=50n
M9 WL G Y GND NMOS_VTG w={rc.aa}n l=50n
M10 WL G Z GND NMOS_VTG w={rc.az}n l=50n
.ends
.subckt {top_name} P Q X Y Z WL VDD GND
X0 P P Q Q X Y Z WL VDD GND {rc.name}
.ends
"""
    open(path, "w").write(txt)


def main():
    os.makedirs(OUTDIR, exist_ok=True)
    cfg = load_cfg(CFG)
    xmod = globals().get("XMOD", "n76_arch")
    mode = globals().get("MODE", "overcell_locx")
    rc, au, _ = get_rowas_params(cfg, xmod)

    XC = 300
    rail_x = lambda t: XC + 280 * t
    if mode == "side":
        n_left = 64
        xdev = rail_x(n_left) + 500
    else:
        n_left = 32
        xdev = rail_x(n_left) + 340  # 9600 nm (>= 480nm clear of Q31 M4 at 9120nm)

    # 1) Build single ROW cell for LVS & DRC
    ly = pya.Layout(); ly.dbu = 0.001
    row_top_name = f"ROW_{NAME}_{mode}"
    TOP = ly.create_cell(row_top_name)
    Lr = {k: ly.layer(*v) for k, v in LY.items()}
    core = ly.create_cell("ROWCORE")
    rb = RB(ly, core, x0=xdev)
    info = add_row_transistors(rb, rc, mode=mode, xdev_nm=xdev)
    place_input_landings(rb, info)

    # Track indices for VY (0..15) and VZ (0..15)
    if mode == "side":
        vy_t0, vz_t0 = 32, 48
    else:
        end_tr = max(63, int(math.floor((info["row_w_core"] - 140 - XC) / 280)))
        min_vy = int(math.ceil((info["pad_qr"][0] + 350 - XC) / 280))
        vy_t0 = max(min_vy, 34, end_tr - 31)
        vz_t0 = vy_t0 + 16

    xj_base = max(28000, info["row_w_core"] + 120, rail_x(vz_t0 + 15) + 260)
    x_bus_end = xj_base + 240 + 140 + 35
    dummy_poly(rb, 0, info["row_w_core"])
    tap = make_tap_cell(ly, "TAP_ARR", rb, x_bus_end, xdev - 400)

    # Place TAP at y=0, ROWCORE at y=ROW
    TOP.insert(pya.CellInstArray(tap.cell_index(), pya.Trans(0, 0)))
    TOP.insert(pya.CellInstArray(core.cell_index(), pya.Trans(0, ROW)))

    # Connect single-row LVS pins (P on M3 T2 left, Q on M3 T1 left, X on M1/M3, Y on M3 T1, Z on M3 T2, WL on M1/M3, VDD/GND on TAP M3)
    TOP.shapes(Lr["m3"]).insert(pya.Box(XC, ROW + T2[0], info["pad_ps"][0], ROW + T2[1]))
    TOP.shapes(Lr["m3lbl"]).insert(pya.Text("P", pya.Trans(XC + 50, ROW + (T2[0] + T2[1]) // 2)))
    TOP.shapes(Lr["m3"]).insert(pya.Box(XC, ROW + T1[0], info["pad_qs"][0], ROW + T1[1]))
    TOP.shapes(Lr["m3lbl"]).insert(pya.Text("Q", pya.Trans(XC + 50, ROW + (T1[0] + T1[1]) // 2)))

    TOP.shapes(Lr["m1lbl"]).insert(pya.Text("X", pya.Trans(info["x_mid_X"], ROW + (CT[0] + CT[1]) // 2)))
    TOP.shapes(Lr["m3"]).insert(pya.Box(min(info["cx_aa"] - 70, rail_x(vy_t0)), ROW + T1[0], max(info["cx_aa"] + 70, rail_x(vy_t0) + 140), ROW + T1[1]))
    TOP.shapes(Lr["m3lbl"]).insert(pya.Text("Y", pya.Trans(info["cx_aa"], ROW + (T1[0] + T1[1]) // 2)))
    TOP.shapes(Lr["m3"]).insert(pya.Box(min(info["cx_az"] - 70, rail_x(vz_t0)), ROW + T2[0], max(info["cx_az"] + 70, rail_x(vz_t0) + 140), ROW + T2[1]))
    TOP.shapes(Lr["m3lbl"]).insert(pya.Text("Z", pya.Trans(info["cx_az"], ROW + (T2[0] + T2[1]) // 2)))
    TOP.shapes(Lr["m1lbl"]).insert(pya.Text("WL", pya.Trans(info["wl_x"] - 40, ROW + (CT[0] + CT[1]) // 2)))

    # Right supply M2 jumpers on TAP row
    for net, (b0, b1), xj in (("GND", (60, 200), xj_base), ("VDD", (570, 710), xj_base + 240)):
        yy = (b0 + b1) // 2
        TOP.shapes(Lr["m2"]).insert(pya.Box(xj, yy - 70, xj + 140, yy + 70))
        TOP.shapes(Lr["v2"]).insert(pya.Box(xj + 35, yy - 35, xj + 105, yy + 35))
        TOP.shapes(Lr["m3"]).insert(pya.Box(xj - 400, yy - 70, xj + 175, yy + 70))
        TOP.shapes(Lr["m3lbl"]).insert(pya.Text(net, pya.Trans(xj - 200, yy)))

    row_gds = f"{OUTDIR}/{row_top_name}.gds"
    ref_sp = f"{OUTDIR}/{row_top_name}_ref.spice"
    ly.write(row_gds)
    emit_row_ref_spice(rc, row_top_name, ref_sp)
    row_drc_cnt, row_drc_map = run_drc(row_gds, f"{OUTDIR}/{row_top_name}.lyrdb")
    row_lvs_ok, _ = run_lvs(row_gds, row_top_name, ref_sp, f"{OUTDIR}/{row_top_name}")

    # 2) Build full 256-row ARR block (with 64 M4 rails P/Q/VY/VZ and M3 connections)
    ly_a = pya.Layout(); ly_a.dbu = 0.001
    arr_top_name = f"ARR_{NAME}_{mode}"
    ATOP = ly_a.create_cell(arr_top_name)
    La = {k: ly_a.layer(*v) for k, v in LY.items()}
    acore = ly_a.create_cell("ROWCORE")
    arb = RB(ly_a, acore, x0=xdev)
    ainfo = add_row_transistors(arb, rc, mode=mode, xdev_nm=xdev)
    place_input_landings(arb, ainfo)
    dummy_poly(arb, 0, ainfo["row_w_core"])
    atap = make_tap_cell(ly_a, "TAP_ARR", arb, x_bus_end, xdev - 400)
    ATOP.insert(pya.CellInstArray(atap.cell_index(), pya.Trans(0, 0)))

    rail_span = {}
    def use(t, y0, y1):
        a = rail_span.setdefault(t, [y0, y1]); a[0] = min(a[0], y0); a[1] = max(a[1], y1)

    for r in range(256):
        y = (1 + r) * ROW
        ATOP.insert(pya.CellInstArray(acore.cell_index(), pya.Trans(0, y)))
        i, j = r >> 4, r & 15
        # P_i (track i) -> PS pad on T2
        xp = rail_x(i)
        ATOP.shapes(La["v3"]).insert(pya.Box(xp + 35, y + T2[0], xp + 105, y + T2[1]))
        ATOP.shapes(La["m3"]).insert(pya.Box(xp, y + T2[0], ainfo["pad_ps"][0] + 103, y + T2[1]))
        use(i, 0, y + T2[1])
        # Q_j (track 16+j) -> QS pad on T1
        xq = rail_x(16 + j)
        ATOP.shapes(La["v3"]).insert(pya.Box(xq + 35, y + T1[0], xq + 105, y + T1[1]))
        ATOP.shapes(La["m3"]).insert(pya.Box(xq, y + T1[0], ainfo["pad_qs"][0] + 103, y + T1[1]))
        use(16 + j, 0, y + T1[1])
        # VY_i -> Y (T1)
        xvy = rail_x(vy_t0 + i)
        ATOP.shapes(La["v3"]).insert(pya.Box(xvy + 35, y + T1[0], xvy + 105, y + T1[1]))
        lo_x = min(xvy, ainfo["cx_aa"] - 70); hi_x = max(xvy + 140, ainfo["cx_aa"] + 70)
        ATOP.shapes(La["m3"]).insert(pya.Box(lo_x, y + T1[0], hi_x, y + T1[1]))
        use(vy_t0 + i, 0, y + T1[1])
        # VZ_j -> Z (T2)
        xvz = rail_x(vz_t0 + j)
        ATOP.shapes(La["v3"]).insert(pya.Box(xvz + 35, y + T2[0], xvz + 105, y + T2[1]))
        lo_z = min(xvz, ainfo["cx_az"] - 70); hi_z = max(xvz + 140, ainfo["cx_az"] + 70)
        ATOP.shapes(La["m3"]).insert(pya.Box(lo_z, y + T2[0], hi_z, y + T2[1]))
        use(vz_t0 + j, 0, y + T2[1])
        ATOP.shapes(La["m1lbl"]).insert(pya.Text(f"WL{r}", pya.Trans(ainfo["wl_x"] - 40, y + (CT[0] + CT[1]) // 2)))

    # 4-row X node sharing via vertical M2 strap between M4 and M3 TOP M1 (clear of VDD/GND M2 stripes!)
    xx_j = (ainfo["M4"]["x1"] + ainfo["M3"]["x0"]) // 2
    for grp in range(64):
        r0 = 1 + 4 * grp
        y0_j = r0 * ROW + CT[0] - 35
        y1_j = (r0 + 3) * ROW + CT[1] + 35
        ATOP.shapes(La["m2"]).insert(pya.Box(xx_j - 70, y0_j, xx_j + 70, y1_j))
        for k in range(4):
            yk = (r0 + k) * ROW
            ATOP.shapes(La["v1"]).insert(pya.Box(xx_j - 32, yk + CT[0], xx_j + 33, yk + CT[1]))

    for t, (y0, y1) in rail_span.items():
        ATOP.shapes(La["m4"]).insert(pya.Box(rail_x(t), y0 - 35, rail_x(t) + 140, y1 + 35))

    # Full-height right M2 jumpers on ARR
    for net, (b0, b1), xj in (("GND", (60, 200), xj_base), ("VDD", (570, 710), xj_base + 240)):
        yy = (b0 + b1) // 2
        ATOP.shapes(La["m2"]).insert(pya.Box(xj, yy - 70, xj + 140, 257 * ROW))
        ATOP.shapes(La["v2"]).insert(pya.Box(xj + 35, yy - 35, xj + 105, yy + 35))
        ATOP.shapes(La["m3"]).insert(pya.Box(xj - 400, yy - 70, xj + 175, yy + 70))

    arr_gds = f"{OUTDIR}/{arr_top_name}.gds"
    ly_a.write(arr_gds)
    arr_drc_cnt, arr_drc_map = run_drc(arr_gds, f"{OUTDIR}/{arr_top_name}.lyrdb")
    bb = ATOP.bbox()
    full_w_um = round((bb.right - bb.left) / 1000.0, 3)

    summary = dict(
        mode=mode, name=NAME, xmod=xmod, cfg_path=CFG,
        n_mod_row_w_um=au["row_w"],
        real_xdev_um=xdev / 1000.0,
        real_cell_right_um=round(info["row_w_core"] / 1000.0, 3),
        vy_track_range=[vy_t0, vy_t0 + 15],
        vz_track_range=[vz_t0, vz_t0 + 15],
        real_arr_bbox_um=[bb.left / 1000.0, bb.bottom / 1000.0, bb.right / 1000.0, bb.top / 1000.0],
        real_full_bbox_W_um=full_w_um,
        PASS_30um=(full_w_um <= 30.0),
        row_drc_violations=row_drc_cnt,
        row_drc_detail=row_drc_map,
        row_lvs_ok=row_lvs_ok,
        arr_drc_violations=arr_drc_cnt,
        arr_drc_detail=arr_drc_map,
        row_gds=row_gds, arr_gds=arr_gds, ref_sp=ref_sp,
    )
    out_json = f"{OUTDIR}/summary_{NAME}_{mode}.json"
    json.dump(summary, open(out_json, "w"), indent=1)
    print(json.dumps(summary, indent=1))


if __name__ == "__main__":
    main()
