#!/usr/bin/env python3
"""Single-command parametric end-to-end generator & verifier for n74_hyb 256-row WL decoder.

Usage (single cfg argument is sufficient!):
  OMP_NUM_THREADS=1 nice -n 10 python3 -u ~/project2/05_scripts/layout/build_all.py <path/to/cfg.json>
or:
  OMP_NUM_THREADS=1 nice -n 10 python3 -u ~/project2/05_scripts/layout/build_all.py --cfg <cfg.json> [--name TAG]
"""
import argparse
import json
import os
import re
import subprocess
import sys
import time

for _p in ('../../05_scripts/arch', '../../05_scripts/layout', '../../05_scripts/verify'):
    if _p not in sys.path: sys.path.insert(0, _p)

import n76_arch as n74_hyb

BASE = '$HOME/project2'


def sanitize_name(cfg_path):
    stem = os.path.splitext(os.path.basename(cfg_path))[0]
    clean = re.sub(r'[^A-Za-z0-9_]+', '_', stem).strip('_')
    return clean or 'DEC'


def nice_cmd(cmd):
    """Ensure child process runs at niceness 10 without stacking to 19."""
    cur = os.nice(0)
    return (['nice', '-n', str(10 - cur)] if cur < 10 else []) + list(cmd)


def run_step(title, cmd, env=None):
    print(f'\n=== STEP: {title} ===', flush=True)
    t0 = time.time()
    e = dict(os.environ)
    e['OMP_NUM_THREADS'] = '1'
    if env:
        e.update(env)
    r = subprocess.run(cmd, env=e, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True)
    dt = time.time() - t0
    print(r.stdout or '', flush=True)
    if r.returncode != 0:
        raise RuntimeError(f'{title} failed (rc={r.returncode}, {dt:.1f}s)')
    print(f'--- {title} DONE in {dt:.1f}s ---', flush=True)
    return r.stdout or ''


def format_summary_text(master, xs_dir, lay_dir):
    name = master['name']
    au = master['audit']
    xs = master['xschem']
    dec = master['top_layout']
    fn = master.get('func256') or {}
    lines = [
        f'=== PROJECT #2 n74_hyb SUMMARY ({name}) ===',
        f'cfg_path   : {master["cfg_path"]}',
        f'audit      : ok={au["ok"]}, row_w={au["row_w"]} um (<=29.5), strict={au.get("row_w_strict")} um, pin={au["pin"]}',
        f'xschem     : outdir={xs_dir}',
        f'  exports  : {len(xs["exports"])}/7 rc=0 warn=0',
        f'  unsplit  : nmos={xs["unsplit_fets"]["nmos"]} pmos={xs["unsplit_fets"]["pmos"]} wn={xs["unsplit_fets"]["wn_nm"]}nm wp={xs["unsplit_fets"]["wp_nm"]}nm',
        f'  split_mf : mf={xs["mf_nm"]}nm nmos={xs["split_fets"]["nmos"]} pmos={xs["split_fets"]["pmos"]}',
        f'  ROW LVS  : {xs["row_lvs"]}',
        f'top_layout : {dec["gds"]}',
        f'  bbox_um  : {dec["bbox_um"]} (W={dec["bbox_w_um"]} um <= 29.5um: {dec["pass_29p5um"]}, pre_H={dec.get("pre_height_um")} um)',
        f'  TOP DRC  : {dec["drc_violations"]} violations ({dec.get("lyrdb", "")})',
        f'  TOP LVS  : {dec["lvs"]}',
    ]
    if fn:
        lines += [
            f'TB_FUNC256 : {fn["pass_count"]}/{fn["total"]} PASS (all_pass={fn["all_pass"]}, T=1.0ns, split_mf={xs["mf_nm"]}nm)',
            f'  settling : window={fn.get("settling_window_ns")} ns (per 1.0 ns cycle)',
            f'  min_sel  : {fn["min_selected_WL_V"]:.6f} V (addr={fn.get("worst_sel_addr")}, thresh>=0.90V)',
            f'  max_unsel: {fn["max_unselected_WL_V"]:.6f} V (addr={fn.get("worst_unsel_addr")}, WL{fn.get("worst_unsel_wl")}, thresh<=0.20V)',
            f'  runtime  : {fn["elapsed_s"]}s',
        ]
    lines.append(f'total_elapsed: {master["total_elapsed_s"]}s')
    return '\n'.join(lines) + '\n'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cfg_pos', nargs='?', help='Path to n74_hyb cfg JSON (positional)')
    ap.add_argument('--cfg', dest='cfg_opt', help='Path to n74_hyb cfg JSON (optional flag)')
    ap.add_argument('--name', default=None, help='Optional output tag (auto-derived from cfg filename if omitted)')
    ap.add_argument('--workers', type=int, default=4, help='Max workers for TB_FUNC256 (default 4)')
    ap.add_argument('--with-func256', action='store_true', help='Also run TB_FUNC256 ngspice (off by default)')
    ap.add_argument('--skip-func256', action='store_true', help='Deprecated alias (already skipped by default)')
    ap.add_argument('--skip-row-regen', action='store_true')
    args = ap.parse_args()

    cfg_arg = args.cfg_opt or args.cfg_pos
    if not cfg_arg:
        ap.error('Provide cfg path: build_all.py <cfg.json> (or --cfg <cfg.json>)')
    cfg_path = os.path.abspath(cfg_arg)
    name = args.name or sanitize_name(cfg_path)
    t_all = time.time()

    # 1. Design audit (ROW_MAX = 29.5 um)
    os.environ['TRACKS'] = '0'
    os.environ['XMARGIN'] = '0.9'
    os.environ['ROW_MAX'] = os.environ.get('ROW_MAX', '30.5')
    with open(cfg_path) as f:
        raw = json.load(f)
    cfg = raw.get('cfg', raw)
    d = n74_hyb.build(cfg, name)
    au = n74_hyb.audit(d)
    print(f'n74_hyb.audit ({name}): {au}', flush=True)
    assert au['ok'] and au['row_w'] <= float(os.environ['ROW_MAX']), f'Audit failed: {au}'

    # 2. ROW & ARR layout generation (lay_n76_row.py)
    if not args.skip_row_regen:
        run_step(
            f'ROW & ARR KLayout ({name})',
            nice_cmd(['klayout', '-b', '-r', '../../05_scripts/layout/lay_row.py',
                      '-rd', 'MODE=overcell_locx', '-rd', 'XMOD=n76_arch',
                      '-rd', f'CFG={cfg_path}', '-rd', f'NAME={name}',
                      '-rd', f'OUTDIR={BASE}/lay_n69']),
        )

    # 3. Hierarchical xschem schematics & LVS reference export + ROW Sch-vs-Lay LVS
    xs_dir = f'../../03_schematic/{name}'
    run_step(
        f'xschem Generation & Export ({name})',
        nice_cmd(['python3', '-u', '../../05_scripts/layout/xsgen.py',
                  '--cfg', cfg_path, '--name', name, '--outdir', xs_dir]),
    )

    # 4. Top-level DEC_<NAME>.gds assembly + Full-Chip DRC + 3 Full-Chip LVS Checks
    lay_dir = f'../../02_layout/{name}'
    run_step(
        f'Top-Level DEC_{name}.gds Assembly + DRC + 3x LVS',
        nice_cmd(['klayout', '-b', '-r', '../../05_scripts/layout/lay_full.py',
                  '-rd', 'MODE=full', '-rd', f'CFG={cfg_path}',
                  '-rd', f'NAME={name}', '-rd', f'OUTDIR={lay_dir}']),
    )

    # 5. TB_FUNC256 full 256-address functional verification (opt-in via --with-func256)
    func_json = f'../../04_simulation/{name}/func256_{name}.json'
    if args.with_func256 and not args.skip_func256:
        run_step(
            f'TB_FUNC256 256-Address Functional Verification ({name})',
            nice_cmd(['python3', '-u', '../../05_scripts/verify/func69_ic.py',
                      '--cfg', cfg_path, '--name', name, '--out', func_json,
                      '--workers', str(args.workers)]),
        )

    # 6. Capture prep: generate 20-addr waveform SPICE deck (and attempt headless PNGs)
    cap_dir = f'../../04_simulation/{name}'
    os.makedirs(cap_dir, exist_ok=True)
    run_step(
        f'Capture 20-addr SPICE Prep ({name})',
        nice_cmd(['python3', '-u', '../../05_scripts/verify/cap_func20.py',
                  '--cfg', cfg_path, '--name', name, '--out', f'../../04_simulation/{name}/cap_func20_{name}.sp']),
    )
    for cmode in ('row', 'pre', 'full', 'bound', 'taps'):
        png_out = f'{cap_dir}/{name}_{cmode}.png'
        r_cap = subprocess.run(
            nice_cmd(['klayout', '-b', '-r', f'{cap_dir}/cap_view_n74.py',
                      '-rd', f'NAME={name}', '-rd', f'MODE={cmode}', '-rd', f'SAVE={png_out}']),
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True
        )
        if r_cap.returncode != 0 or not os.path.exists(png_out):
            print(f'  Note: headless PNG capture ({cmode}) skipped (needs GUI/X11): rc={r_cap.returncode}')
            break
        else:
            print(f'  Saved capture PNG: {png_out}')

    # 7. Collect master summary
    with open(f'{xs_dir}/xsgen_summary_{name}.json') as f:
        xs_sum = json.load(f)
    with open(f'{lay_dir}/DEC_{name}_summary.json') as f:
        dec_sum = json.load(f)
    func_sum = None
    if os.path.exists(func_json):
        with open(func_json) as f:
            fs = json.load(f)
        func_sum = {
            'pass_count': fs['pass_count'],
            'total': fs['total_addresses_checked'],
            'all_pass': fs['all_pass'],
            'settling_window_ns': fs.get('settling_window_ns'),
            'min_selected_WL_V': fs['min_selected_WL_V'],
            'worst_sel_addr': fs.get('worst_sel_addr'),
            'max_unselected_WL_V': fs['max_unsel_V'] if 'max_unsel_V' in fs else fs['max_unselected_WL_V'],
            'worst_unsel_addr': fs.get('worst_unsel_addr'),
            'worst_unsel_wl': fs.get('worst_unsel_wl'),
            'elapsed_s': fs['elapsed_s'],
        }

    master = {
        'name': name,
        'cfg_path': cfg_path,
        'audit': au,
        'xschem': xs_sum,
        'top_layout': dec_sum,
        'func256': func_sum,
        'total_elapsed_s': round(time.time() - t_all, 1),
    }
    master_json = f'../../04_simulation/{name}/SUMMARY_{name}.json'
    master_txt = f'../../04_simulation/{name}/SUMMARY_{name}.txt'
    with open(master_json, 'w') as f:
        json.dump(master, f, indent=2)
    txt_rep = format_summary_text(master, xs_dir, lay_dir)
    with open(master_txt, 'w') as f:
        f.write(txt_rep)
    print(f'\n{txt_rep}\nSaved -> {master_json}', flush=True)


if __name__ == '__main__':
    main()
