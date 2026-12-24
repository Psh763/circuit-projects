#!/usr/bin/env python3
"""Generate lightweight 20-address (0->19) one-hot ngspice deck for report waveform capture."""
import argparse
import json
import os
import sys

for _p in ('../../05_scripts/arch', '../../05_scripts/layout', '../../05_scripts/verify'):
    if _p not in sys.path: sys.path.insert(0, _p)
import n74_hyb

MOD_NMOS = '/home/PDK/freepdk45/FreePDK45/ncsu_basekit/models/hspice/tran_models/models_nom/NMOS_VTG.inc'
MOD_PMOS = '/home/PDK/freepdk45/FreePDK45/ncsu_basekit/models/hspice/tran_models/models_nom/PMOS_VTG.inc'


def make_cap_func20(cfg_path, name, out_sp, T_ns=1.0, warm_ns=0.2, edge_ps=10):
    with open(cfg_path) as f:
        raw = json.load(f)
    cfg = raw.get('cfg', raw)
    mf_nm = int(cfg.get('mf_nm', 500))
    d = n74_hyb.build(cfg, name)
    split_net = n74_hyb.split_mf(d.netlist(), mf_nm)

    addrs = list(range(20))
    edge_ns = edge_ps / 1000.0
    lines = [
        f'* {name} 20-address (0->19) 1ns one-hot capture deck',
        f'.include {MOD_NMOS}',
        f'.include {MOD_PMOS}',
        '.temp 25',
        '.options method=gear klu',
        split_net.rstrip(),
        'Vdd VDD 0 1.0',
        f'XDUT ' + ' '.join(f'A{k}' for k in range(8)) + ' ' + ' '.join(f'WL{r}' for r in range(256)) + f' VDD 0 DEC_{name}',
    ]
    for r in range(256):
        lines.append(f'MLD{r} 0 WL{r} 0 0 NMOS_VTG w=83u l=50n')

    for bit in range(8):
        pts = ['0.0000n 0.0']
        prev = 0
        for idx, addr in enumerate(addrs):
            val = (addr >> bit) & 1
            if val != prev:
                t_sw = warm_ns + idx * T_ns
                pts.append(f'{t_sw:.4f}n {prev:.1f}')
                pts.append(f'{t_sw + edge_ns:.4f}n {val:.1f}')
                prev = val
        lines.append(f'VA{bit} A{bit} 0 PWL(' + ' '.join(pts) + ')')

    t_tot = warm_ns + len(addrs) * T_ns
    wls = ' '.join(f'v(WL{r})' for r in range(20))
    ais = ' '.join(f'v(A{k})' for k in range(5))
    lines.append(
        '.control\n'
        f'tran 10p {t_tot:.3f}n\n'
        f'plot {wls}\n'
        f'plot {ais}\n'
        '.endc\n'
        '.end\n'
    )
    os.makedirs(os.path.dirname(os.path.abspath(out_sp)), exist_ok=True)
    with open(out_sp, 'w') as f:
        f.write('\n'.join(lines))
    return out_sp


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--cfg', required=True)
    ap.add_argument('--name', required=True)
    ap.add_argument('--out', default=None)
    args = ap.parse_args()
    out_p = args.out or f'../../04_simulation/{args.name}/cap_func20_{args.name}.sp'
    make_cap_func20(args.cfg, args.name, out_p)
    print('Wrote', out_p)
