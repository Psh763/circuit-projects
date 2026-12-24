#!/usr/bin/env python3
"""brk_s1e2r2.py: full-netlist stage breakdown of S1E2R2 worst rise (230->5) and worst fall (255->127)."""
import json
import os
import subprocess
import sys

for _p in ('../../05_scripts/arch', '../../05_scripts/layout', '../../05_scripts/verify'):
    if _p not in sys.path: sys.path.insert(0, _p)
import n76f as n74_hyb
import splib


def run_tr(net, dut_name, u, v, meas_list, tag):
    p0, q0 = u >> 4, u & 15
    warm, edge, T = 0.5e-9, 10e-12, 0.45e-9
    lines = [
        f'* brk {tag} {u}->{v}', splib.MODELS, '.temp 25', '.options method=gear klu',
        net, 'Vdd VDD 0 1.0', 'Vss VSS 0 0.0',
    ]
    ports = [f'A{k}' for k in range(8)] + [f'WL{r}' for r in range(256)] + ['VDD', 'VSS']
    lines.append('XDUT ' + ' '.join(ports) + f' {dut_name}')
    for r in range(256):
        lines.append(f'MLD{r} 0 WL{r} 0 0 NMOS_VTG w=83u l=50n')
    for k in range(8):
        b0, b1 = (u >> k) & 1, (v >> k) & 1
        if b0 == b1:
            lines.append(f'VA{k} A{k} 0 {b0:.1f}')
        else:
            lines.append(f'VA{k} A{k} 0 PWL(0n {b0:.1f} {warm*1e9:.4f}n {b0:.1f} {(warm+edge)*1e9:.4f}n {b1:.1f})')
    for i in range(16):
        sp, sq = (i == p0), (i == q0)
        for node, val in ((f'P{i}', 0 if sp else 1), (f'Q{i}', 0 if sq else 1),
                          (f'RP{i}_l0', 1 if sp else 0), (f'RQ{i}_l0', 1 if sq else 0),
                          (f'VY{i}', 1 if sp else 0), (f'VZ{i}_0', 1 if sq else 0)):
            lines.append(f'.ic v(XDUT.{node})={val:.1f}')
    for r in range(256):
        lines.append(f'.ic v(WL{r})={1.0 if r == u else 0.0:.1f}')

    tm = (warm + edge / 2) * 1e9
    td = warm * 1e9
    for m in meas_list:
        if m[0] == 'at':
            _, name, expr = m
            lines.append(f'.meas tran {name} FIND {expr} AT={tm:.4f}n')
        else:
            _, name, node, edge_dir = m
            lines.append(f'.meas tran {name} TRIG AT={tm:.4f}n TARG v({node}) VAL=0.5 {edge_dir}=1 TD={td:.4f}n')

    lines += [f'.tran 1p {(warm+T)*1e9:.4f}n uic', '.end']
    sp = f'/tmp/brk_{tag}.sp'
    with open(sp, 'w') as f:
        f.write('\n'.join(lines))
    r = subprocess.run(['nice', '-n', '10', 'ngspice', '-b', sp], capture_output=True, text=True,
                       env=dict(os.environ, OMP_NUM_THREADS='1'))
    os.unlink(sp)
    out = {}
    for l in r.stdout.splitlines():
        if ' = ' in l:
            parts = l.strip().split()
            if len(parts) >= 3 and parts[1] == '=':
                try:
                    out[parts[0]] = float(parts[2])
                except ValueError:
                    pass
    return out


def meas_for(u, v):
    p0, q0, p1, q1 = u >> 4, u & 15, v >> 4, v & 15
    m = []
    if p0 != p1:
        m += [('tr', f'P{p1}_F', f'XDUT.P{p1}', 'FALL'), ('tr', f'P{p0}_R', f'XDUT.P{p0}', 'RISE'),
              ('tr', f'RP{p0}_F', f'XDUT.RP{p0}_l0', 'FALL'), ('tr', f'VY{p0}_F', f'XDUT.VY{p0}', 'FALL')]
    if q0 != q1:
        m += [('tr', f'Q{q1}_F', f'XDUT.Q{q1}', 'FALL'), ('tr', f'Q{q0}_R', f'XDUT.Q{q0}', 'RISE'),
              ('tr', f'RQ{q0}_F', f'XDUT.RQ{q0}_l0', 'FALL'), ('tr', f'VZ{q0}_F', f'XDUT.VZ{q0}_0', 'FALL')]
    m += [('tr', f'WL{v}_R', f'WL{v}', 'RISE'), ('tr', f'WL{u}_F', f'WL{u}', 'FALL')]
    return m


def main():
    cfg = json.load(open('../../01_config/CAND_S1E2_r2.json')); cfg = cfg.get('cfg', cfg)
    d = n74_hyb.build(cfg, 'HY3')
    net = n74_hyb.split_mf(d.netlist(), int(cfg.get('mf_nm', 500)))
    res = {}
    for u, v in ((230, 5), (255, 127)):
        r = run_tr(net, 'DEC_HY3', u, v, meas_for(u, v), f's1e2_{u}_{v}')
        res[f'{u}_{v}'] = {k: round(x * 1e12, 3) for k, x in r.items()}
        print(u, v, res[f'{u}_{v}'], flush=True)
    json.dump(res, open('../../04_simulation/S1E2R2/breakdown_s1e2r2.json', 'w'), indent=2)


if __name__ == '__main__':
    main()
