#!/usr/bin/env python3
"""arch/fx.py -- flexible 4+4 static-CMOS row decoder builder + fast exact-netlist timing evaluator.
Row decoder SPICE builder and timing evaluator.

Design description = flat dict of floats (um / ratios):
  pin.tot            total gate width on each address pin (<= 5.0)
  in0.pf             single input inverter: PMOS share of pin.tot                       (classic: A -> in0 -> nA -> in1 -> tA)
  pin.s, in0t.pf, in0n.pf   split input: share s of pin.tot goes to in0t (A -> mA -> in1 -> tA), the rest to in0n (A -> nA)
  in1.wn/.wp
  dec2.* or d2_0.* (code 00: nA,nA) / d2_m.* (codes 01,10: pin A = true literal, pin B = complement) / d2_3.* (code 11: tA,tA)
  dec4.*  (NOR2, pin A = upper pair D, pin B = lower pair D),  row0.* (NAND2, pin A = P, pin B = Q),  rb0/rb1/rb2 .wn/.wp
2-input cell keys: .wn .wp  [.f = share of the series stack that has pin A next to the output, 0.5 = symmetric]
                   [.r = w(rail side)/w(output side) inside each stack]  [.pb = parallel device of pin B / pin A]
Timing: same TB as runT/gen.tb_timing (VDD 1.0, 25C, gear, 83um NMOS loads, 10 ps PWL edges, 50%-50%, .tran 1p),
but each deck is a short address tour with a shorter hold time per address (default 0.3 ns instead of 1 ns)."""
import os, sys, re, json, time, random, subprocess
from pathlib import Path
os.environ["OMP_NUM_THREADS"] = "1"; os.environ["OPENBLAS_NUM_THREADS"] = "1"
BASE = Path(__file__).resolve().parent; WORK = Path(os.environ.get("DEC_WORK", "/tmp/dec_work")); DECKS = WORK / "decks"
DECKS.mkdir(parents=True, exist_ok=True)
sys.path.insert(0, str(BASE))
import gen, splib
MEAS = re.compile(r"^\s*([rf]\d+)\s*=\s*([-+0-9.eE]+)", re.M)
L = "50n"
def nm(x): return int(round(float(x) * 1000))

class Cell:
    def __init__(s, kind, wn, wp, f=0.5, r=1.0, pb=1.0):
        s.kind, s.wn, s.wp, s.f, s.r, s.pb = kind, nm(wn), nm(wp), float(f), float(r), float(pb)
        s.name = f"{kind}_{s.wn}_{s.wp}" + ("" if kind == "INV" else f"_{round(s.f*1000)}_{round(s.r*1000)}_{round(s.pb*1000)}")
        if kind != "INV":
            ser = s.wn if kind == "NAND2" else s.wp
            par = s.wp if kind == "NAND2" else s.wn
            s.pa, s.pbw = par, int(round(par * s.pb))
            f1 = 1.0 if s.f >= 0.999 else (0.0 if s.f <= 0.001 else s.f)
            c1, c2 = 2 * f1 * ser, 2 * (1 - f1) * ser
            s.t1 = int(round(c1 / (1 + s.r))); s.b1 = int(round(c1)) - s.t1         # stack 1: pin A at the output, pin B at the rail
            s.t2 = int(round(c2 / (1 + s.r))); s.b2 = int(round(c2)) - s.t2         # stack 2: pin B at the output, pin A at the rail
    def nin(s): return 1 if s.kind == "INV" else 2
    def widths(s):
        if s.kind == "INV": return [s.wn, s.wp]
        return [s.pa, s.pbw] + [w for w in (s.t1, s.b1, s.t2, s.b2) if w > 0]
    def pin_w(s):
        if s.kind == "INV": return [s.wn + s.wp]
        return [s.pa + s.t1 + s.b2, s.pbw + s.b1 + s.t2]
    def lay_w(s):            # horizontal width in um, same rule as lay_lib (GAP_PN 355, GAP_SS 600)
        if s.kind == "INV": return (s.wn + s.wp) / 1000 + 0.355
        two = (s.t1 > 0) and (s.t2 > 0)
        return (s.pa + s.pbw + max(s.t1, s.b1) + max(s.t2, s.b2)) / 1000 + (1.310 if two else 0.710)
    def subckt(s):
        if s.kind == "INV":
            return (f".subckt {s.name} A Y VDD VSS\nMP Y A VDD VDD PMOS_VTG w={s.wp}n l={L}\n"
                    f"MN Y A VSS VSS NMOS_VTG w={s.wn}n l={L}\n.ends")
        o = [f".subckt {s.name} A B Y VDD VSS"]
        if s.kind == "NAND2": pm, sm, pr, sr = "PMOS_VTG", "NMOS_VTG", "VDD", "VSS"
        else:                 pm, sm, pr, sr = "NMOS_VTG", "PMOS_VTG", "VSS", "VDD"
        o += [f"MQ0 Y A {pr} {pr} {pm} w={s.pa}n l={L}", f"MQ1 Y B {pr} {pr} {pm} w={s.pbw}n l={L}"]
        if s.t1 > 0: o += [f"MS0 Y A x0 {sr} {sm} w={s.t1}n l={L}", f"MS1 x0 B {sr} {sr} {sm} w={s.b1}n l={L}"]
        if s.t2 > 0: o += [f"MS2 Y B x1 {sr} {sm} w={s.t2}n l={L}", f"MS3 x1 A {sr} {sr} {sm} w={s.b2}n l={L}"]
        return "\n".join(o + [".ends"])

class Design:
    def __init__(s, name): s.name, s.cells, s.inst, s.pin_load, s._n = name, {}, [], {}, 0
    def add(s, c, ins, out):
        s.cells[c.name] = c; s._n += 1
        s.inst.append(f"X{s._n} {' '.join(ins)} {out} VDD VSS {c.name}")
        for net, w in zip(ins, c.pin_w()): s.pin_load.setdefault(net, []).append(w)
        return out
    def netlist(s):
        ports = " ".join([f"A{k}" for k in range(8)] + [f"WL{r}" for r in range(256)])
        return "\n".join([f"* DUT {s.name}"] + [c.subckt() for c in s.cells.values()]
                         + [f".subckt DEC_{s.name} {ports} VDD VSS"] + s.inst + [".ends"])

def _inv(cfg, key): return Cell("INV", cfg[key + ".wn"], cfg[key + ".wp"])
def _g2(cfg, kind, key, fb=None):
    k = key if (key + ".wn") in cfg else fb
    g = lambda p, dflt: cfg.get(key + p, cfg.get(k + p, dflt))
    return Cell(kind, g(".wn", None), g(".wp", None), g(".f", 0.5), g(".r", 1.0), g(".pb", 1.0))
def _pin_inv(tot_nm, pf):
    wp = int(round(tot_nm * pf)); return Cell("INV", (tot_nm - wp) / 1000, wp / 1000)

def build(cfg, name="D"):
    d = Design(name); tot = nm(cfg.get("pin.tot", 5.0)); split = "pin.s" in cfg
    c_in1 = _inv(cfg, "in1")
    if split:
        tt = int(round(tot * cfg["pin.s"])); c_t = _pin_inv(tt, cfg["in0t.pf"]); c_n = _pin_inv(tot - tt, cfg["in0n.pf"])
        d.in_cells = [c_n, c_t, c_in1]
    else:
        c_0 = _pin_inv(tot, cfg["in0.pf"]); d.in_cells = [c_0, c_in1]
    for k in range(8):
        if split:
            d.add(c_n, [f"A{k}"], f"nA{k}"); d.add(c_t, [f"A{k}"], f"mA{k}"); d.add(c_in1, [f"mA{k}"], f"tA{k}")
        else:
            d.add(c_0, [f"A{k}"], f"nA{k}"); d.add(c_in1, [f"nA{k}"], f"tA{k}")
    c2 = {0: _g2(cfg, "NAND2", "d2_0", "dec2"), 1: _g2(cfg, "NAND2", "d2_m", "dec2"), 3: _g2(cfg, "NAND2", "d2_3", "dec2")}
    dn = {}
    for hi, lo in ((7, 6), (5, 4), (3, 2), (1, 0)):
        dn[(hi, 0)] = d.add(c2[0], [f"nA{hi}", f"nA{lo}"], f"D{hi}{lo}n0")
        dn[(hi, 1)] = d.add(c2[1], [f"tA{lo}", f"nA{hi}"], f"D{hi}{lo}n1")      # pin A = true (late) literal
        dn[(hi, 2)] = d.add(c2[1], [f"tA{hi}", f"nA{lo}"], f"D{hi}{lo}n2")
        dn[(hi, 3)] = d.add(c2[3], [f"tA{hi}", f"tA{lo}"], f"D{hi}{lo}n3")
    c4 = _g2(cfg, "NOR2", "dec4"); lines = {}
    for g, (h, l) in (("P", (7, 5)), ("Q", (3, 1))):
        for i in range(16): lines[(g, i)] = d.add(c4, [dn[(h, i >> 2)], dn[(l, i & 3)]], f"{g}{i}")
    cr = _g2(cfg, "NAND2", "row0"); rb = [_inv(cfg, f"rb{i}") for i in range(3)]
    for r in range(256):
        x = d.add(cr, [lines[("P", r >> 4)], lines[("Q", r & 15)]], f"R{r}n")
        d.add(rb[0], [x], f"WL{r}_s0"); d.add(rb[1], [f"WL{r}_s0"], f"WL{r}_s1"); d.add(rb[2], [f"WL{r}_s1"], f"WL{r}")
    d.row_cells = [cr] + rb; d.pre_cells = d.in_cells + list(c2.values()) + [c4]
    return d

def audit(d):
    errs = []; mw = min(min(c.widths()) for c in d.cells.values())
    if mw < 100: errs.append(f"W<100nm ({mw})")
    pins = sorted({sum(d.pin_load[f"A{k}"]) for k in range(8)})
    if pins[0] < 3000 or pins[-1] > 5000: errs.append(f"pin width sum {pins}")
    row_w = round(9.760 + sum(c.lay_w() for c in d.row_cells) + 0.220 * (len(d.row_cells) - 1) + 0.308, 3)
    pre_w = round(14.240 + max(c.lay_w() for c in d.pre_cells) + 0.380, 3)
    if row_w > 30.0: errs.append(f"row width {row_w}")
    if pre_w > 30.0: errs.append(f"pre width {pre_w}")
    return dict(ok=not errs, errs=errs, min_w=mw, pin=pins, row_w=row_w, pre_w=pre_w, nmos=sum(len(c.widths()) for c in d.cells.values()))

# ---------------- address tours (decks) ----------------
def official_chunks():
    walk = gen.euler_walk(); es = [(walk[i], walk[i + 1]) for i in range(len(walk) - 1)]
    ch = {f"e{c:02d}": es[c * 16:(c + 1) * 16] for c in range(len(es) // 16)}
    pairs = [(0, 255), (255, 0), (15, 16), (16, 15), (127, 128), (128, 127), (0x0F, 0xF0), (0xF0, 0x0F), (0x55, 0xAA), (0xAA, 0x55),
             (31, 32), (32, 31), (63, 64), (64, 63), (7, 8), (8, 7), (3, 4), (4, 3), (0x1F, 0xE0), (0xE0, 0x1F)]
    rnd = random.Random(2026)
    while len(pairs) < 44:
        a, b = rnd.randrange(256), rnd.randrange(256)
        if bin(a ^ b).count("1") >= 2: pairs.append((a, b))
    seq = [x for p in pairs for x in p]; seq = [x for i, x in enumerate(seq) if i == 0 or x != seq[i - 1]]
    mbs = [(seq[i], seq[i + 1]) for i in range(len(seq) - 1)]
    ch.update({f"mb{c:02d}": mbs[c * 6:(c + 1) * 6] for c in range((len(mbs) + 5) // 6)})
    return ch
OFF = official_chunks()
TOURS = {k: [v[0][0]] + [b for _, b in v] for k, v in OFF.items()}
TOURS.update({
    "sb_lo": [0, 1, 3, 2, 0, 2, 3, 1, 0],                      # bits 0,1 both directions, both partner values (other bits 0)
    "sb_hi": [255, 191, 63, 127, 255, 127, 63, 191, 255],      # bits 6,7 (other bits 1)
    "sb_mid": [165, 173, 165, 181, 165, 161, 165, 133, 165],   # bits 3,4,2,5 around 0xA5
    "sb_m2": [90, 94, 86, 82, 90, 122, 106, 74, 90],           # bits 2,3 / 5,4 around 0x5A, both partner values
})
MB_ALL = [f"mb{c:02d}" for c in range(13)]
SB_ALL = ["sb_lo", "sb_hi", "sb_mid", "sb_m2"]

def _job(job):
    name, net, tag, seq, T, step_ps, warm = job
    tedge = 10e-12; srcs = []
    for k in range(8):
        pts = [(0.0, (seq[0] >> k) & 1)]
        for n in range(1, len(seq)):
            a, b = (seq[n - 1] >> k) & 1, (seq[n] >> k) & 1
            if a != b:
                t = warm + (n - 1) * T; pts += [(t, a), (t + tedge, b)]
        srcs.append(f"VA{k} A{k} 0 PWL(" + " ".join(f"{t*1e9:.4f}n {v:.1f}" for t, v in pts) + ")")
    meas = []
    for n in range(len(seq) - 1):
        a, b = seq[n], seq[n + 1]; t = warm + n * T; tm = t + tedge / 2
        meas.append(f".meas tran r{n} TRIG AT={tm*1e9:.4f}n TARG v(WL{b}) VAL=0.5 RISE=1 TD={t*1e9:.4f}n")
        meas.append(f".meas tran f{n} TRIG AT={tm*1e9:.4f}n TARG v(WL{a}) VAL=0.5 FALL=1 TD={t*1e9:.4f}n")
    tstop = warm + (len(seq) - 2) * T + min(T, 0.2e-9)
    deck = (f"* {name}_{tag}\n" + splib.MODELS + ".temp 25\n.options method=gear\n" + net + "\nVdd VDD 0 1.0\n"
            + f"XDUT {' '.join(f'A{k}' for k in range(8))} {' '.join(f'WL{r}' for r in range(256))} VDD 0 DEC_{name}\n"
            + "\n".join(f"MLD{r} 0 WL{r} 0 0 NMOS_VTG w=83u l=50n" for r in range(256)) + "\n" + "\n".join(srcs) + "\n"
            + ".save " + " ".join([f"v(A{k})" for k in range(8)] + [f"v(WL{r})" for r in sorted(set(seq))]) + "\n"
            + "\n".join(meas) + f"\n.tran {step_ps}p {tstop*1e9:.4f}n\n.end\n")
    sp = DECKS / f"{name}_{tag}.sp"; sp.write_text(deck); t0 = time.time()
    try:
        p = subprocess.run(["ngspice", "-b", str(sp)], capture_output=True, text=True, timeout=5400); out = p.stdout + p.stderr
    except subprocess.TimeoutExpired:
        return dict(name=name, tag=tag, failed="timeout", rows=[])
    finally:
        try: sp.unlink()
        except OSError: pass
    v = {k: float(x) * 1e12 for k, x in MEAS.findall(out)}; rows = []; bad = False
    for n in range(len(seq) - 1):
        r, f = v.get(f"r{n}"), v.get(f"f{n}")
        if r is None or f is None or not (0 < r < 195) or not (0 < f < 195): bad = True
        rows.append([tag, n, seq[n], seq[n + 1], r, f])
    if bad: (DECKS / f"{name}_{tag}.fail.log").write_text(out[-20000:])
    return dict(name=name, tag=tag, failed="meas" if bad else None, rows=rows, sec=round(time.time() - t0, 1))

def evaluate(cands, decks, ex, T=0.3e-9, step_ps=1, warm=0.05e-9):
    """cands: [(tag, cfg)], decks: [tour names]. Returns one result dict per candidate (same order)."""
    res, jobs = {}, []
    for tag, cfg in cands:
        try: d = build(cfg, tag); au = audit(d)
        except Exception as e: res[tag] = dict(tag=tag, ok=False, errs=[f"build: {e}"], cfg=cfg); continue
        if not au["ok"]: res[tag] = dict(tag=tag, ok=False, errs=au["errs"], audit=au, cfg=cfg); continue
        res[tag] = dict(tag=tag, ok=True, audit=au, cfg=cfg, rows=[])
        net = d.netlist(); jobs += [(tag, net, dk, TOURS[dk], T, step_ps, warm) for dk in decks]
    t0 = time.time()
    for r in ex.map(_job, jobs):
        o = res[r["name"]]
        if r["failed"]: o["ok"] = False; o.setdefault("errs", []).append(f"{r['tag']}: {r['failed']}")
        o["rows"] += r["rows"]
    for tag, o in res.items():
        if o.get("ok"):
            wr = max(o["rows"], key=lambda x: x[4]); wf = max(o["rows"], key=lambda x: x[5])
            o.update(rise=round(wr[4], 4), fall=round(wf[5], 4), worst=round(max(wr[4], wf[5]), 4), r_case=wr[:4], f_case=wf[:4])
        o["batch_s"] = round(time.time() - t0, 1)
    return [res[t] for t, _ in cands]

A4 = {"pin.tot": 4.95, "in0.pf": 2.75 / 4.95, "in1.wn": 3.292, "in1.wp": 3.995, "dec2.wn": 2.63, "dec2.wp": 1.836,
      "dec4.wn": 0.983, "dec4.wp": 2.126, "row0.wn": 0.224, "row0.wp": 0.184,
      "rb0.wn": 0.352, "rb0.wp": 0.468, "rb1.wn": 1.0, "rb1.wp": 1.101, "rb2.wn": 2.079, "rb2.wp": 2.581}

def log(path, recs, **extra):
    with open(WORK / path, "a") as fh:
        for r in recs: fh.write(json.dumps(dict(r, **extra)) + "\n")
def show(r):
    if not r.get("ok"): return f"{r['tag']:26s} INVALID {r.get('errs')}"
    return (f"{r['tag']:26s} worst {r['worst']:.3f}  rise {r['rise']:.3f} {r['r_case'][0]}:{r['r_case'][2]}->{r['r_case'][3]}"
            f"  fall {r['fall']:.3f} {r['f_case'][0]}:{r['f_case'][2]}->{r['f_case'][3]}  rowW {r['audit']['row_w']} pin {r['audit']['pin']}")
