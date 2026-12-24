"""Exact-symmetry reduction for exploratory transient simulations.

An address tour drives several inputs with identical or constant waveforms. Devices and
unforced nodes in the same equitable class have equal nodal equations under those drives.
Collapse these nodes and preserve all device multiplicities. Verify winning candidates
again with the original full netlist.
"""
from collections import Counter, defaultdict
from functools import lru_cache
import os
import re

import fx


@lru_cache(maxsize=24)
def flatten(net):
    modules = {}
    current = None
    for line in net.splitlines():
        words = line.split()
        if not words:
            continue
        if words[0].lower() == ".subckt":
            current = words[1]
            modules[current] = (tuple(words[2:]), [])
        elif words[0].lower() == ".ends":
            current = None
        elif current is not None:
            modules[current][1].append(words)
    fets = []

    def walk(module, ports, prefix):
        pins, commands = modules[module]
        names = dict(zip(pins, ports))

        def resolved(node):
            return names.get(node, f"{prefix}.{node}" if prefix else node)

        for command in commands:
            key = command[0][0].upper()
            if key == "M":
                fets.append((tuple(resolved(node) for node in command[1:5]), tuple(command[5:])))
            elif key == "X":
                walk(command[-1], tuple(resolved(node) for node in command[1:-1]), f"{prefix}.{command[0]}")
            else:
                raise ValueError(f"Unexpected circuit element {command[0]}")
    top = next(name for name in modules if name.startswith("DEC_"))
    walk(top, tuple("0" if n == "VSS" else n for n in modules[top][0]), "")
    for r in range(256):
        fets.append((("0", f"WL{r}", "0", "0"), ("NMOS_VTG", "w=83u", "l=50n")))
    return tuple(fets)


def reduce(net, seq):
    original = flatten(net)
    drive_patterns = {tuple(0 for _ in seq): "0", tuple(1 for _ in seq): "VDD"}
    forced = {"0": "0", "VDD": "VDD"}
    for bit in range(8):
        address = f"A{bit}"
        pattern = tuple((v >> bit) & 1 for v in seq)
        forced[address] = drive_patterns.setdefault(pattern, address)
    names = sorted({n for terms, _ in original for n in terms})
    ident = {n: i for i, n in enumerate(names)}
    fixed = [forced.get(n) for n in names]
    keys = {}
    devices = []
    incidences = [[] for _ in names]
    for terms, sizing in original:
        shape = keys.setdefault(sizing, len(keys))
        nodes = tuple(ident[n] for n in terms)
        position = len(devices)
        devices.append((shape, nodes))
        for port, node in enumerate(nodes):
            if fixed[node] is None:
                incidences[node].append((position, port))

    categories = {}
    color = [categories.setdefault(t, len(categories)) for t in fixed]
    while True:
        tags = [(shape, *(color[i] for i in nodes)) for shape, nodes in devices]
        signatures = {}
        c_new = []
        for k, occurrences in enumerate(incidences):
            if fixed[k] is None:
                signature = (color[k], tuple(sorted((port, tags[j]) for j, port in occurrences)))
            else:
                signature = (color[k], ())
            c_new.append(signatures.setdefault(signature, len(signatures)))
        if c_new == color:
            break
        color = c_new

    representative = {name: fixed[k] or f"N{color[k]}" for k, name in enumerate(names)}
    grouped = Counter((tuple(representative[n] for n in terms), sizing) for terms, sizing in original)
    output = []
    for k, ((nodes, sizing), count) in enumerate(grouped.items()):
        suffix = f" m={count}" if count > 1 else ""
        output.append(f"M{k} {' '.join(nodes)} {' '.join(sizing)}{suffix}")
    return output, representative, len(original), len(grouped)


def active_breakpoints(n_steps, warm, period, step_ps):
    step = step_ps * 1e-12
    offset = [i*step for i in range(-4, round(155/step_ps)+1)]
    pairs = ["0 0"]
    level = 0
    for idx in range(n_steps):
        t = warm + idx*period
        for delta in offset:
            level ^= 1
            pairs.append(f"{(t+delta)*1e9:.4f}n {level}")
    # The time marker is electrically isolated from the decoder.
    return "V_TIME_MARKER TIME_MARKER 0 PWL("+"\n+ ".join(" ".join(pairs[k:k+10])
                                                        for k in range(0, len(pairs), 10))+")"


def fast_job(job):
    return _timed_job(job, profile="uniform")


def guarded_job(job):
    return _timed_job(job, profile="guarded")


def adaptive_job(job, max_step_ps=25):
    return _timed_job(job, profile="adaptive", max_step_ps=max_step_ps)


def _timed_job(job, profile, max_step_ps=25):
    name, net, tag, seq, T, step_ps, warm = job
    devices, alias, orig, compressed = reduce(net, seq)
    first_address = {}
    for k in range(8):
        n = alias[f"A{k}"]
        if n not in ("0", "VDD"):
            first_address.setdefault(n, k)
    edge = 10e-12
    vsrc = []
    for n, k in first_address.items():
        pts = [(0., (seq[0] >> k) & 1)]
        for index, (a,b) in enumerate(zip(seq, seq[1:])):
            old, new = (a >> k) & 1, (b >> k) & 1
            if old != new:
                t = warm + index*T
                pts.extend([(t, old), (t+edge, new)])
        vsrc.append(f"VS{k} {n} 0 PWL("+" ".join(f"{t*1e9:.4f}n {v}" for t,v in pts)+")")

    measures = []
    for i, (a,b) in enumerate(zip(seq,seq[1:])):
        t = warm+i*T
        t_ref = t+edge/2
        for src, out, direction in (("r", b, "rise"), ("f", a, "fall")):
            measures.append(f".meas tran {src}{i} TRIG AT={t_ref*1e9:.4f}n "
                            f"TARG v({alias[f'WL{out}']}) VAL=0.5 {direction}=1 TD={t*1e9:.4f}n")
    tstop = warm + (len(seq)-2)*T + min(T, 0.2e-9)
    saved = " ".join(f"v({a})" for a in sorted({alias[f"WL{i}"] for i in seq}))
    transient = f".tran {step_ps}p {tstop*1e9:.4f}n"
    if profile == "guarded":
        vsrc.append(active_breakpoints(len(seq)-1, warm, T, step_ps))
    if profile != "uniform":
        transient += f" 0 {max_step_ps}p"
    options = ".options method=gear"
    if os.getenv("DECODER_DELAY_KLU") == "1":
        options += " klu"
    deck = "\n".join([f"* {name} {tag} exact-symmetry reduction",
                      fx.splib.MODELS, ".temp 25", options, "VDD VDD 0 1.0",
                      *devices, *vsrc, f".save {saved}", *measures,
                      transient, ".end"])
    method = "reduced_" + profile
    spice = fx.DECKS / f"{name}_{tag}.{method}.sp"
    spice.write_text(deck)
    tick = fx.time.monotonic()
    try:
        proc = fx.subprocess.run(["ngspice", "-b", str(spice)], capture_output=True, text=True, timeout=3600)
    except fx.subprocess.TimeoutExpired:
        return dict(name=name, tag=tag, failed="timeout", rows=[])
    finally:
        spice.unlink(missing_ok=True)
    output = proc.stdout + proc.stderr
    v = {k: float(x)*1e12 for k,x in fx.MEAS.findall(output)}
    rows = [[tag, i, a, b, v.get(f"r{i}"), v.get(f"f{i}")] for i,(a,b) in enumerate(zip(seq,seq[1:]))]
    bad = any(r is None or f is None or not (0 < r < 195 and 0 < f < 195) for _,_,_,_,r,f in rows)
    failed = bad or proc.returncode != 0
    if failed:
        (fx.DECKS / f"{name}_{tag}.{method}.fail.log").write_text(output[-20000:])
    return dict(name=name, tag=tag, failed="meas" if failed else None, rows=rows,
                sec=round(fx.time.monotonic()-tick, 2), original_fets=orig, reduced_fets=compressed)

