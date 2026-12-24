#!/usr/bin/env python3
"""Hierarchical xschem schematic & LVS netlist generator for n74_hyb 256-row WL decoder."""
import argparse
import json
import os
import re
import subprocess
import sys

for _p in ('../../05_scripts/arch', '../../05_scripts/layout', '../../05_scripts/verify'):
    if _p not in sys.path: sys.path.insert(0, _p)

import n76_arch as n74_hyb

HDR = """v {xschem version=3.4.8RC file_version=1.3}
G {}
K {}
V {}
S {}
F {}
E {}
"""


def norm_net(n):
    return 'GND' if n == 'VSS' else n


def parse_subckt_lines(subckt_txt):
    ports = []
    fets = []
    for raw in subckt_txt.splitlines():
        s = raw.strip()
        if not s or s.startswith('*'):
            continue
        lo = s.lower()
        if lo.startswith('.subckt '):
            toks = s.split()
            ports = [norm_net(p) for p in toks[2:]]
        elif lo.startswith('.ends'):
            break
        elif s[0] in 'Mm':
            toks = s.split()
            mname = toks[0]
            d, g, sr, b = [norm_net(x) for x in toks[1:5]]
            mod = toks[5]
            w_val = '100n'
            l_val = '50n'
            m_val = '1'
            for t in toks[6:]:
                if '=' in t:
                    k, v = t.split('=', 1)
                    kl = k.lower()
                    if kl == 'w':
                        w_val = v
                    elif kl == 'l':
                        l_val = v
                    elif kl == 'm':
                        m_val = v
            fets.append((mname, d, g, sr, b, mod, w_val, l_val, m_val))
    return ports, fets


def make_sym_text(left_pins, right_pins, pin_dirs, all_ports_in_order):
    n_l = len(left_pins)
    n_r = len(right_pins)
    n_max = max(n_l, n_r, 1)
    half_h = max(40, ((n_max * 20) // 2) + 20)
    # Snap half_h to multiple of 10 so pins lie on 20-grid cleanly
    half_h = ((half_h + 9) // 10) * 10

    fmt_ports = ' '.join(f'@@{p}' for p in all_ports_in_order)
    lines = [
        'v {xschem version=3.4.8RC file_version=1.3}',
        'K {type=subcircuit',
        f'format="@name {fmt_ports} @symname"',
        'template="name=x1"',
        '}',
        f'T {{@symname}} -60 {-half_h - 22} 0 0 0.25 0.25 {{}}',
        f'T {{@name}} -60 {half_h + 4} 0 0 0.2 0.2 {{}}',
        f'P 4 5 -80 {-half_h} 80 {-half_h} 80 {half_h} -80 {half_h} -80 {-half_h} {{}}',
    ]

    def pin_y0(n):
        return -((n - 1) * 10) if n > 0 else 0

    pin_coords = {}
    yl0 = pin_y0(n_l)
    # Round start to multiple of 20 for clean schematic wiring
    yl0 = -(((-yl0) + 19) // 20) * 20
    for idx, p in enumerate(left_pins):
        py = yl0 + idx * 20
        d = pin_dirs.get(p, 'in')
        lines.append(f'B 5 -102.5 {py - 2.5} -97.5 {py + 2.5} {{name={p} dir={d}}}')
        lines.append(f'L 4 -100 {py} -80 {py} {{}}')
        lines.append(f'T {{{p}}} -75 {py - 6} 0 0 0.18 0.18 {{}}')
        pin_coords[p] = (-100, py, 'L')

    yr0 = pin_y0(n_r)
    yr0 = -(((-yr0) + 19) // 20) * 20
    for idx, p in enumerate(right_pins):
        py = yr0 + idx * 20
        d = pin_dirs.get(p, 'out')
        lines.append(f'B 5 97.5 {py - 2.5} 102.5 {py + 2.5} {{name={p} dir={d}}}')
        lines.append(f'L 4 80 {py} 100 {py} {{}}')
        lines.append(f'T {{{p}}} 75 {py - 6} 0 1 0.18 0.18 {{}}')
        pin_coords[p] = (100, py, 'R')

    return '\n'.join(lines) + '\n', pin_coords


def classify_cell_pins(cname, kind, ports):
    pin_dirs = {}
    if kind == 'ROWAS':
        left = ['PS', 'PR', 'QS', 'QR', 'X', 'Y', 'Z', 'VDD', 'GND']
        right = ['WL']
        for p in ['PS', 'PR', 'QS', 'QR', 'Y', 'Z']:
            pin_dirs[p] = 'in'
        pin_dirs['X'] = 'inout'
        pin_dirs['WL'] = 'out'
    elif kind == 'FLATCH':
        left = ['R', 'S', 'VDD', 'GND']
        out_p = 'Z' if 'Z' in ports else 'F'
        right = [out_p]
        pin_dirs['R'] = 'in'
        pin_dirs['S'] = 'in'
        pin_dirs[out_p] = 'out'
    elif kind == 'NOR2LSD':
        left = [p for p in ['A', 'B', 'X', 'VDD', 'GND'] if p in ports]
        right = ['Y'] if 'Y' in ports else []
        for p in ('A', 'B'):
            if p in ports:
                pin_dirs[p] = 'in'
        if 'X' in ports:
            pin_dirs['X'] = 'inout'
        if 'Y' in ports:
            pin_dirs['Y'] = 'out'
    elif kind == 'NAND2LA':
        right = [p for p in ports if p.startswith('O')]
        ins = [p for p in ports if not p.startswith('O') and p not in ('VDD', 'GND')]
        left = ins + ['VDD', 'GND']
        for p in ins:
            pin_dirs[p] = 'in'
        for p in right:
            pin_dirs[p] = 'out'
    else:
        right = ['Y'] if 'Y' in ports else []
        ins = [p for p in ports if p not in ('Y', 'VDD', 'GND')]
        left = ins + [p for p in ('VDD', 'GND') if p in ports]
        for p in ins:
            pin_dirs[p] = 'in'
        for p in right:
            pin_dirs[p] = 'out'
    pin_dirs['VDD'] = 'inout'
    pin_dirs['GND'] = 'inout'
    return left, right, pin_dirs


def emit_pin_decls(lines, left_pins, right_pins, pin_dirs, lx=-350, rx=350, y0=-150):
    pidx = 1
    for i, p in enumerate(left_pins):
        d = pin_dirs.get(p, 'in')
        sym = {'in': 'ipin.sym', 'out': 'opin.sym', 'inout': 'iopin.sym'}[d]
        lines.append(f'C {{{sym}}} {lx} {y0 + i * 25} 0 0 {{name=p{pidx} lab={p}}}')
        pidx += 1
    for i, p in enumerate(right_pins):
        d = pin_dirs.get(p, 'out')
        sym = {'in': 'ipin.sym', 'out': 'opin.sym', 'inout': 'iopin.sym'}[d]
        lines.append(f'C {{{sym}}} {rx} {y0 + i * 25} 0 0 {{name=p{pidx} lab={p}}}')
        pidx += 1


def write_leaf_cell(outdir, sc):
    cname = sc.name
    ports, fets = parse_subckt_lines(sc.subckt())
    left_pins, right_pins, pin_dirs = classify_cell_pins(cname, sc.kind, ports)
    sym_txt, pin_coords = make_sym_text(left_pins, right_pins, pin_dirs, ports)
    with open(os.path.join(outdir, f'{cname}.sym'), 'w') as f:
        f.write(sym_txt)

    lines = [HDR.rstrip('\n')]
    max_cols = 8
    lidx = 1
    for idx, (mname, d, g, sr, b, mod, wv, lv, mv) in enumerate(fets):
        cx = (idx % max_cols) * 220
        cy = (idx // max_cols) * 160
        is_pmos = mod.upper().startswith('PMOS')
        sym_dev = 'pmos-sub.sym' if is_pmos else 'nmos-sub.sym'
        sub = 'VDD' if is_pmos else 'GND'
        # Make sure M-name starts nicely and preserves unique indexing
        lines.append(
            f'C {{{sym_dev}}} {cx} {cy} 0 0 '
            f'{{name={mname} model={mod} substrate={sub} w={wv} l={lv} m={mv}}}'
        )
        top_net = sr if is_pmos else d
        bot_net = d if is_pmos else sr
        # Top pin (cx+20, cy-30)
        lines.append(f'N {cx + 20} {cy - 30} {cx + 50} {cy - 30} {{lab={top_net}}}')
        lines.append(f'C {{lab_wire.sym}} {cx + 50} {cy - 30} 0 0 {{name=l{lidx} sig_type=std_logic lab={top_net}}}')
        lidx += 1
        # Gate pin (cx-20, cy)
        lines.append(f'N {cx - 20} {cy} {cx - 50} {cy} {{lab={g}}}')
        lines.append(f'C {{lab_wire.sym}} {cx - 50} {cy} 0 0 {{name=l{lidx} sig_type=std_logic lab={g}}}')
        lidx += 1
        # Bottom pin (cx+20, cy+30)
        lines.append(f'N {cx + 20} {cy + 30} {cx + 50} {cy + 30} {{lab={bot_net}}}')
        lines.append(f'C {{lab_wire.sym}} {cx + 50} {cy + 30} 0 0 {{name=l{lidx} sig_type=std_logic lab={bot_net}}}')
        lidx += 1

    rows = (len(fets) + max_cols - 1) // max_cols
    emit_pin_decls(lines, left_pins, right_pins, pin_dirs,
                   lx=-240, rx=max(500, max_cols * 220 + 100), y0=-240)
    with open(os.path.join(outdir, f'{cname}.sch'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    return ports, pin_coords


def write_hier_block(outdir, block_name, left_pins, right_pins, pin_dirs,
                     insts_with_ports, sym_coords_map, make_sym=True,
                     grid_cols=4, dx=500, dy=200):
    all_ports = left_pins + right_pins
    pin_coords = {}
    if make_sym:
        # Remove duplicates preserving order: inputs + outputs + inouts
        ins_only = [p for p in left_pins if p not in ('VDD', 'GND')]
        inouts = [p for p in ('VDD', 'GND') if p in left_pins]
        port_order = ins_only + right_pins + inouts
        sym_txt, pin_coords = make_sym_text(left_pins, right_pins, pin_dirs, port_order)
        with open(os.path.join(outdir, f'{block_name}.sym'), 'w') as f:
            f.write(sym_txt)

    lines = [HDR.rstrip('\n')]
    lidx = 1
    # Adaptive y step based on max pin span of instances inside
    max_span = 120
    for idx, (inst_name, cell_sym_path, conn_nets, cell_ports) in enumerate(insts_with_ports):
        coords = sym_coords_map[cell_sym_path]
        ys = [abs(v[1]) for v in coords.values()]
        if ys:
            max_span = max(max_span, (max(ys) + 80) * 2)
    eff_dy = max(dy, max_span)

    for idx, (inst_name, cell_sym_path, conn_nets, cell_ports) in enumerate(insts_with_ports):
        col = idx % grid_cols
        row = idx // grid_cols
        cx = col * dx
        cy = row * eff_dy + 140
        lines.append(f'C {{{cell_sym_path}}} {cx} {cy} 0 0 {{name={inst_name}}}')
        coords = sym_coords_map[cell_sym_path]
        for p, net in zip(cell_ports, conn_nets):
            px, py, side = coords[p]
            net = norm_net(net)
            ax, ay = cx + px, cy + py
            if side == 'L':
                lines.append(f'N {ax} {ay} {ax - 20} {ay} {{lab={net}}}')
                lines.append(f'C {{lab_wire.sym}} {ax - 20} {ay} 2 0 {{name=l{lidx} sig_type=std_logic lab={net}}}')
            else:
                lines.append(f'N {ax} {ay} {ax + 20} {ay} {{lab={net}}}')
                lines.append(f'C {{lab_wire.sym}} {ax + 20} {ay} 0 0 {{name=l{lidx} sig_type=std_logic lab={net}}}')
            lidx += 1

    rx = max(2350, grid_cols * dx + 350)
    emit_pin_decls(lines, left_pins, right_pins, pin_dirs, lx=-450, rx=rx, y0=-200)
    sch_path = os.path.join(outdir, f'{block_name}.sch')
    with open(sch_path, 'w') as f:
        f.write('\n'.join(lines) + '\n')
    return pin_coords, port_order if make_sym else all_ports


def export_xschem(sch_path, outdir, outname):
    cmd = ['xschem', '-n', '-s', '-q', '-x', '-o', outdir, '-N', outname, sch_path]
    res = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                         universal_newlines=True)
    if res.returncode != 0:
        raise RuntimeError(f'xschem failed on {sch_path}: rc={res.returncode}\n{res.stdout}\n{res.stderr}')
    combined = (res.stdout or '') + '\n' + (res.stderr or '')
    bad = [ln for ln in combined.splitlines()
           if ('error' in ln.lower() or 'warning' in ln.lower())
           and 'ignored' not in ln.lower() and 'unused' not in ln.lower()]
    return res.returncode, bad, os.path.join(outdir, outname)


def spice_to_lvsref(spice_txt):
    out = []
    in_top_hdr = False
    for ln in spice_txt.splitlines():
        s = ln.strip()
        if s.startswith('**.subckt '):
            out.append(s.lstrip('*'))
            in_top_hdr = True
        elif in_top_hdr and (s.startswith('*+') or s.startswith('**+')):
            out.append('+' + s.lstrip('*+'))
        elif s == '**.ends':
            out.append('.ends')
            in_top_hdr = False
        elif s.lower() == '.end':
            continue
        else:
            in_top_hdr = False
            if s.lower().startswith('.global '):
                continue
            out.append(ln)
    return '\n'.join(out) + '\n'


def flatten_fet_stats(spice_txt, top_subckt=None):
    """Recursively expand hierarchical SPICE netlist to count leaf NMOS/PMOS FETs and total W."""
    subckts = {}
    cur = None
    top_lines = []
    # Join + continuation lines first
    joined = []
    for raw in spice_txt.splitlines():
        s = raw.strip()
        if not s or s.startswith('*'):
            continue
        if s.startswith('+') and joined:
            joined[-1] = joined[-1] + ' ' + s[1:].strip()
        else:
            joined.append(s)

    for s in joined:
        lo = s.lower()
        if lo.startswith('.subckt '):
            toks = s.split()
            cur = {'name': toks[1], 'ports': toks[2:], 'elems': []}
            subckts[toks[1]] = cur
        elif lo.startswith('.ends'):
            cur = None
        elif lo.startswith('.'):
            continue
        else:
            if cur is not None:
                cur['elems'].append(s)
            else:
                top_lines.append(s)

    cache = {}

    def count_sub(sname):
        if sname in cache:
            return cache[sname]
        n_n, n_p, w_n, w_p = 0, 0, 0, 0
        for el in subckts[sname]['elems']:
            toks = el.split()
            c0 = toks[0][0].upper()
            if c0 == 'M':
                mod = toks[5].upper()
                w_nm = 0
                m_val = 1
                for t in toks[6:]:
                    if '=' in t:
                        k, v = t.split('=', 1)
                        if k.lower() == 'w':
                            vl = v.lower()
                            if vl.endswith('n'):
                                w_nm = int(round(float(vl[:-1])))
                            elif vl.endswith('u'):
                                w_nm = int(round(float(vl[:-1]) * 1000))
                            else:
                                w_nm = int(round(float(vl) * 1e9))
                        elif k.lower() == 'm':
                            m_val = int(float(v))
                if 'PMOS' in mod:
                    n_p += m_val
                    w_p += w_nm * m_val
                else:
                    n_n += m_val
                    w_n += w_nm * m_val
            elif c0 == 'X':
                child = toks[-1]
                cn, cp, cwn, cwp = count_sub(child)
                n_n += cn
                n_p += cp
                w_n += cwn
                w_p += cwp
        cache[sname] = (n_n, n_p, w_n, w_p)
        return cache[sname]

    if top_subckt and top_subckt in subckts:
        return count_sub(top_subckt)
    tot = [0, 0, 0, 0]
    for el in top_lines:
        toks = el.split()
        if toks[0][0].upper() == 'X':
            sub = toks[-1]
            r = count_sub(sub)
            for k in range(4):
                tot[k] += r[k]
    return tuple(tot)


def make_tb_func256_sch(outdir, dec_sym_path, dec_coords, dec_ports, dec_name, T_ns=1.0, warm_ns=0.2, edge_ps=10):
    lines = [HDR.rstrip('\n')]
    lines.append(f'C {{{dec_sym_path}}} 0 0 0 0 {{name=XDUT}}')
    lidx = 1
    for p in dec_ports:
        px, py, side = dec_coords[p]
        net = '0' if p == 'GND' else p
        if side == 'L':
            lines.append(f'N {px} {py} {px - 20} {py} {{lab={net}}}')
            lines.append(f'C {{lab_wire.sym}} {px - 20} {py} 2 0 {{name=l{lidx} sig_type=std_logic lab={net}}}')
        else:
            lines.append(f'N {px} {py} {px + 20} {py} {{lab={net}}}')
            lines.append(f'C {{lab_wire.sym}} {px + 20} {py} 0 0 {{name=l{lidx} sig_type=std_logic lab={net}}}')
        lidx += 1

    # VDD source
    lines.append('C {vsource.sym} -1200 -1000 0 0 {name=Vdd value=1.0 savecurrent=false}')
    lines.append('N -1200 -1030 -1200 -1060 {lab=VDD}')
    lines.append(f'C {{lab_wire.sym}} -1200 -1060 0 0 {{name=l{lidx} sig_type=std_logic lab=VDD}}')
    lidx += 1
    lines.append('N -1200 -970 -1200 -940 {lab=0}')
    lines.append(f'C {{lab_wire.sym}} -1200 -940 0 0 {{name=l{lidx} sig_type=std_logic lab=0}}')
    lidx += 1

    # Build PWL for A0..A7 stepping through 0..255 at T_ns per address
    edge_ns = edge_ps / 1000.0
    for bit in range(8):
        pts = ['0.000n 0']
        prev = 0
        for addr in range(256):
            val = (addr >> bit) & 1
            if val != prev:
                t_sw = warm_ns + addr * T_ns
                pts.append(f'{t_sw:.3f}n {prev}')
                pts.append(f'{t_sw + edge_ns:.3f}n {val}')
                prev = val
        pwl = 'PWL(' + ' '.join(pts) + ')'
        vy = -700 + bit * 220
        lines.append(f'C {{vsource.sym}} -1200 {vy} 0 0 {{name=VA{bit} value="{pwl}" savecurrent=false}}')
        lines.append(f'N -1200 {vy - 30} -1200 {vy - 60} {{lab=A{bit}}}')
        lines.append(f'C {{lab_wire.sym}} -1200 {vy - 60} 0 0 {{name=l{lidx} sig_type=std_logic lab=A{bit}}}')
        lidx += 1
        lines.append(f'N -1200 {vy + 30} -1200 {vy + 60} {{lab=0}}')
        lines.append(f'C {{lab_wire.sym}} -1200 {vy + 60} 0 0 {{name=l{lidx} sig_type=std_logic lab=0}}')
        lidx += 1

    # 256 x 83um dummy WL loads
    for r in range(256):
        lx = 2480 + (r // 128) * 350
        ly = -2500 + (r % 128) * 160
        lines.append(f'C {{nmos-sub.sym}} {lx} {ly} 0 0 {{name=MLD{r} model=NMOS_VTG substrate=0 w=83u l=50n m=1}}')
        lines.append(f'N {lx + 20} {ly - 30} {lx + 50} {ly - 30} {{lab=0}}')
        lines.append(f'C {{lab_wire.sym}} {lx + 50} {ly - 30} 0 0 {{name=l{lidx} sig_type=std_logic lab=0}}')
        lidx += 1
        lines.append(f'N {lx - 20} {ly} {lx - 50} {ly} {{lab=WL{r}}}')
        lines.append(f'C {{lab_wire.sym}} {lx - 50} {ly} 0 0 {{name=l{lidx} sig_type=std_logic lab=WL{r}}}')
        lidx += 1
        lines.append(f'N {lx + 20} {ly + 30} {lx + 50} {ly + 30} {{lab=0}}')
        lines.append(f'C {{lab_wire.sym}} {lx + 50} {ly + 30} 0 0 {{name=l{lidx} sig_type=std_logic lab=0}}')
        lidx += 1

    t_tot = warm_ns + 256 * T_ns
    spice_setup = (
        '.include /home/PDK/freepdk45/FreePDK45/ncsu_basekit/models/hspice/tran_models/models_nom/NMOS_VTG.inc\n'
        '.include /home/PDK/freepdk45/FreePDK45/ncsu_basekit/models/hspice/tran_models/models_nom/PMOS_VTG.inc\n'
        '.temp 27\n'
        '.options method=gear klu\n'
        f'.tran 10p {t_tot:.1f}n'
    )
    lines.append(f'C {{code_shown.sym}} -1200 1200 0 0 {{name=SPICE_SETUP only_toplevel=false value="{spice_setup}"}}')

    sch_path = os.path.join(outdir, f'TB_FUNC256_{dec_name}.sch')
    with open(sch_path, 'w') as f:
        f.write('\n'.join(lines) + '\n')
    return sch_path


def run_xsgen(cfg_path, name, outdir):
    with open(cfg_path) as f:
        raw = json.load(f)
    cfg = raw.get('cfg', raw)
    mf_nm = int(cfg.get('mf_nm', 500))
    d = n74_hyb.build(cfg, name)
    os.makedirs(outdir, exist_ok=True)

    # 1. Generate leaf schematics/symbols
    cell_ports_map = {}
    sym_coords_map = {}
    for cname, sc in d.cells.items():
        ports, coords = write_leaf_cell(outdir, sc)
        cell_ports_map[cname] = ports
        sym_path = os.path.join(outdir, f'{cname}.sym')
        sym_coords_map[sym_path] = coords

    # 2. Partition d.inst into STREE, RTREE, FOOTERS, ROW
    row_insts, f_insts, r_insts, s_insts = [], [], [], []
    for inst in d.inst:
        toks = inst.split() if isinstance(inst, str) else list(inst)
        iname = toks[0]
        cname = toks[-1]
        nets = toks[1:-1]
        sc = d.cells[cname]
        if sc.kind == 'ROWAS':
            row_insts.append((iname, cname, nets))
        elif cname.startswith(('FL_', 'FN_', 'FNA_')) or (sc.kind == 'INV' and nets[1].startswith(('VY', 'VZ'))):
            f_insts.append((iname, cname, nets))
        elif cname.startswith(('N2S_R', 'N2A_R', 'R4P', 'R4Q')) or (
                sc.kind == 'INV' and nets[1].startswith(('rnA', 'rmA', 'rtA'))):
            r_insts.append((iname, cname, nets))
        else:
            s_insts.append((iname, cname, nets))

    assert len(row_insts) + len(f_insts) + len(r_insts) + len(s_insts) == len(d.inst), (
        f'Partition mismatch: {len(row_insts)}+{len(f_insts)}+{len(r_insts)}+{len(s_insts)} != {len(d.inst)}'
    )
    print(f'Partitioned {len(d.inst)} instances: STREE={len(s_insts)}, RTREE={len(r_insts)}, '
          f'FOOTERS={len(f_insts)}, ROW={len(row_insts)}')

    def to_hier_list(inst_list):
        out = []
        for iname, cname, nets in inst_list:
            sp = os.path.join(outdir, f'{cname}.sym')
            out.append((iname, sp, nets, cell_ports_map[cname]))
        return out

    # 3. STREE_<NAME>
    s_ins = [f'A{k}' for k in range(8)] + [f'RP{i}_l0' for i in range(16)] + [f'RQ{i}_l0' for i in range(16)]
    s_outs = [f'P{i}' for i in range(16)] + [f'Q{i}' for i in range(16)]
    s_dirs = {p: 'in' for p in s_ins}
    s_dirs.update({p: 'out' for p in s_outs})
    s_dirs['VDD'] = 'inout'
    s_dirs['GND'] = 'inout'
    s_coords, s_port_order = write_hier_block(
        outdir, f'STREE_{name}', s_ins + ['VDD', 'GND'], s_outs, s_dirs,
        to_hier_list(s_insts), sym_coords_map, grid_cols=6, dx=500, dy=200
    )
    s_sym = os.path.join(outdir, f'STREE_{name}.sym')
    sym_coords_map[s_sym] = s_coords

    # 4. RTREE_<NAME>
    r_ins = [f'A{k}' for k in range(8)]
    r_outs = [f'RP{i}_l0' for i in range(16)] + [f'RQ{i}_l0' for i in range(16)]
    r_dirs = {p: 'in' for p in r_ins}
    r_dirs.update({p: 'out' for p in r_outs})
    r_dirs['VDD'] = 'inout'
    r_dirs['GND'] = 'inout'
    r_coords, r_port_order = write_hier_block(
        outdir, f'RTREE_{name}', r_ins + ['VDD', 'GND'], r_outs, r_dirs,
        to_hier_list(r_insts), sym_coords_map, grid_cols=6, dx=500, dy=200
    )
    r_sym = os.path.join(outdir, f'RTREE_{name}.sym')
    sym_coords_map[r_sym] = r_coords

    # 5. FOOTERS_<NAME>
    f_ins = ([f'RP{i}_l0' for i in range(16)] + [f'RQ{i}_l0' for i in range(16)] +
             [f'P{i}' for i in range(16)] + [f'Q{i}' for i in range(16)])
    f_outs = [f'VY{i}' for i in range(16)] + [f'VZ{i}_0' for i in range(16)]
    f_dirs = {p: 'in' for p in f_ins}
    f_dirs.update({p: 'out' for p in f_outs})
    f_dirs['VDD'] = 'inout'
    f_dirs['GND'] = 'inout'
    f_coords, f_port_order = write_hier_block(
        outdir, f'FOOTERS_{name}', f_ins + ['VDD', 'GND'], f_outs, f_dirs,
        to_hier_list(f_insts), sym_coords_map, grid_cols=4, dx=500, dy=220
    )
    f_sym = os.path.join(outdir, f'FOOTERS_{name}.sym')
    sym_coords_map[f_sym] = f_coords

    # 6. PRE_<NAME>
    pre_ins = [f'A{k}' for k in range(8)]
    pre_outs = ([f'P{i}' for i in range(16)] + [f'Q{i}' for i in range(16)] +
                [f'VY{i}' for i in range(16)] + [f'VZ{i}_0' for i in range(16)])
    pre_dirs = {p: 'in' for p in pre_ins}
    pre_dirs.update({p: 'out' for p in pre_outs})
    pre_dirs['VDD'] = 'inout'
    pre_dirs['GND'] = 'inout'
    pre_insts = [
        ('XRTREE', r_sym, r_port_order, r_port_order),
        ('XSTREE', s_sym, s_port_order, s_port_order),
        ('XFOOTERS', f_sym, f_port_order, f_port_order),
    ]
    pre_coords, pre_port_order = write_hier_block(
        outdir, f'PRE_{name}', pre_ins + ['VDD', 'GND'], pre_outs, pre_dirs,
        pre_insts, sym_coords_map, grid_cols=3, dx=800, dy=400
    )
    pre_sym = os.path.join(outdir, f'PRE_{name}.sym')
    sym_coords_map[pre_sym] = pre_coords

    # 7. ROW_<NAME> (wraps ROWAS leaf cell)
    row_cname = row_insts[0][1]
    row_leaf_sym = os.path.join(outdir, f'{row_cname}.sym')
    row_left = ['PS', 'PR', 'QS', 'QR', 'X', 'Y', 'Z', 'VDD', 'GND']
    row_right = ['WL']
    row_dirs = {p: 'in' for p in ['PS', 'PR', 'QS', 'QR', 'Y', 'Z']}
    row_dirs['X'] = 'inout'
    row_dirs['WL'] = 'out'
    row_dirs['VDD'] = 'inout'
    row_dirs['GND'] = 'inout'
    row_ports = ['PS', 'PR', 'QS', 'QR', 'X', 'Y', 'Z', 'WL', 'VDD', 'GND']
    row_coords, _ = write_hier_block(
        outdir, f'ROW_{name}', row_left, row_right, row_dirs,
        [('X0', row_leaf_sym, row_ports, row_ports)],
        sym_coords_map, grid_cols=1, dx=500, dy=300
    )
    # Force ROW_<NAME>.sym format order to canonical 10 ports
    row_sym = os.path.join(outdir, f'ROW_{name}.sym')
    row_sym_txt, row_coords = make_sym_text(row_left, row_right, row_dirs, row_ports)
    with open(row_sym, 'w') as f:
        f.write(row_sym_txt)
    sym_coords_map[row_sym] = row_coords

    # 8. DEC_<NAME>
    dec_ins = [f'A{k}' for k in range(8)]
    dec_outs = [f'WL{r}' for r in range(256)]
    dec_dirs = {p: 'in' for p in dec_ins}
    dec_dirs.update({p: 'out' for p in dec_outs})
    dec_dirs['VDD'] = 'inout'
    dec_dirs['GND'] = 'inout'
    dec_insts = [('XPRE', pre_sym, pre_port_order, pre_port_order)]
    for idx, (iname, _cname, nets) in enumerate(row_insts):
        dec_insts.append((f'XROW{idx}', row_sym, [norm_net(n) for n in nets], row_ports))
    dec_coords, dec_port_order = write_hier_block(
        outdir, f'DEC_{name}', dec_ins + ['VDD', 'GND'], dec_outs, dec_dirs,
        dec_insts, sym_coords_map, grid_cols=8, dx=500, dy=260
    )
    dec_sym = os.path.join(outdir, f'DEC_{name}.sym')

    # 9. TB_FUNC256_<NAME>
    tb_sch = make_tb_func256_sch(outdir, dec_sym, dec_coords, dec_port_order, name, T_ns=1.0, warm_ns=0.2, edge_ps=10)

    # 10. Export all 7 hierarchical schematics with xschem
    targets = [
        f'ROW_{name}', f'STREE_{name}', f'RTREE_{name}', f'FOOTERS_{name}',
        f'PRE_{name}', f'DEC_{name}', f'TB_FUNC256_{name}'
    ]
    export_logs = {}
    for tgt in targets:
        rc, bad, sp_out = export_xschem(os.path.join(outdir, f'{tgt}.sch'), outdir, f'{tgt}.spice')
        assert rc == 0 and not bad, f'xschem warnings/errors in {tgt}: {bad}'
        export_logs[tgt] = {'rc': rc, 'warnings': len(bad), 'spice': sp_out}
        print(f'Exported {tgt}.spice (rc={rc}, warn={len(bad)})')

    # 11. Generate LVS reference netlists (unsplit & split_mf)
    with open(os.path.join(outdir, f'DEC_{name}.spice')) as f:
        dec_spice = f.read()
    dec_lvsref = spice_to_lvsref(dec_spice)
    dec_lvs_path = os.path.join(outdir, f'DEC_{name}_lvsref.spice')
    with open(dec_lvs_path, 'w') as f:
        f.write(dec_lvsref)

    dec_lvs_split = n74_hyb.split_mf(dec_lvsref, mf_nm)
    dec_lvs_split_path = os.path.join(outdir, f'DEC_{name}_lvsref_split.spice')
    with open(dec_lvs_split_path, 'w') as f:
        f.write(dec_lvs_split)

    # Wrap ROW_<NAME>.spice into ROW_<NAME>_overcell_locx for ROW Schematic-vs-Layout LVS
    with open(os.path.join(outdir, f'ROW_{name}.spice')) as f:
        row_spice = f.read()
    row_core = spice_to_lvsref(row_spice).replace(f'.subckt ROW_{name} ', f'.subckt ROW_{name}_CORE ')
    row_lvsref = (
        row_core.rstrip() + '\n\n'
        f'.subckt ROW_{name}_overcell_locx P Q X Y Z WL VDD GND\n'
        f'XC P P Q Q X Y Z WL VDD GND ROW_{name}_CORE\n'
        '.ends\n'
    )
    row_lvs_path = os.path.join(outdir, f'ROW_{name}_xschem_lvsref.spice')
    with open(row_lvs_path, 'w') as f:
        f.write(row_lvsref)
    row_lvs_split = n74_hyb.split_mf(row_lvsref, mf_nm)
    row_lvs_split_path = os.path.join(outdir, f'ROW_{name}_xschem_lvsref_split.spice')
    with open(row_lvs_split_path, 'w') as f:
        f.write(row_lvs_split)

    # 12. Verify FET counts & total W match design SPICE netlist
    xs_stats = flatten_fet_stats(dec_lvsref, f'DEC_{name}')
    xs_split_stats = flatten_fet_stats(dec_lvs_split, f'DEC_{name}')
    des_net = d.netlist()
    des_stats = flatten_fet_stats(des_net, f'DEC_{name}')
    des_split_stats = flatten_fet_stats(n74_hyb.split_mf(des_net, mf_nm), f'DEC_{name}')
    print(f'FET parity unsplit: xschem={xs_stats} vs design={des_stats}')
    print(f'FET parity split  : xschem={xs_split_stats} vs design={des_split_stats}')
    assert xs_stats == des_stats, f'Unsplit FET mismatch: {xs_stats} != {des_stats}'
    assert xs_split_stats == des_split_stats, f'Split FET mismatch: {xs_split_stats} != {des_split_stats}'

    # 13. Run ROW Schematic-vs-Layout LVS if ROW GDS exists
    row_gds = f'../../02_layout/row_cells/ROW_{name}_overcell_locx.gds'
    row_lvs_results = {}
    if os.path.exists(row_gds):
        for tag, lvs_script, ref_sp in [
            ('unsplit_std', '../../05_scripts/layout/lvs_dec.lvs', row_lvs_path),
            ('split_mf', '../../05_scripts/layout/lvs_dec_mf.lvs', row_lvs_split_path),
        ]:
            lvsdb = os.path.join(outdir, f'ROW_{name}_xs_{tag}.lvsdb')
            ext = os.path.join(outdir, f'ROW_{name}_xs_{tag}_extracted.cir')
            log = os.path.join(outdir, f'ROW_{name}_xs_{tag}.lvs.log')
            env = dict(os.environ)
            env['LVS_GDS'] = row_gds
            env['LVS_TOP'] = f'ROW_{name}_overcell_locx'
            env['LVS_DB'] = lvsdb
            env['LVS_EXT'] = ext
            env['LVS_REF'] = ref_sp
            cmd = ['klayout', '-b', '-r', lvs_script]
            r = subprocess.run(cmd, env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
            out_txt = (r.stdout or '') + '\n' + (r.stderr or '')
            with open(log, 'w') as lf:
                lf.write(out_txt)
            ok = 'LVS_COMPARE_RESULT: true' in out_txt
            row_lvs_results[tag] = ok
            print(f'ROW Schematic-vs-Layout LVS ({tag}): ok={ok}')
            assert ok, f'ROW LVS ({tag}) failed:\n{out_txt}'

    summary = {
        'name': name,
        'cfg_path': cfg_path,
        'outdir': outdir,
        'mf_nm': mf_nm,
        'exports': export_logs,
        'unsplit_fets': {'nmos': xs_stats[0], 'pmos': xs_stats[1], 'wn_nm': xs_stats[2], 'wp_nm': xs_stats[3]},
        'split_fets': {'nmos': xs_split_stats[0], 'pmos': xs_split_stats[1], 'wn_nm': xs_split_stats[2], 'wp_nm': xs_split_stats[3]},
        'row_lvs': row_lvs_results,
    }
    with open(os.path.join(outdir, f'xsgen_summary_{name}.json'), 'w') as f:
        json.dump(summary, f, indent=2)
    return summary


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--cfg', default='../../01_config/CAND_S1E2_r2.json')
    ap.add_argument('--name', default='BEST60')
    ap.add_argument('--outdir', default=None)
    args = ap.parse_args()
    outdir = args.outdir or f'../../03_schematic/{args.name}'
    run_xsgen(args.cfg, args.name, outdir)
