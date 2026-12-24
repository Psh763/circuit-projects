"""Project#2 row-decoder netlist / testbench generator (ngspice, FreePDK45 VTG).
Cells are transistor-level CMOS subckts with explicit widths (um), L = 50 nm.
Port order: INV(A Y VDD VSS), NAND2(A B Y VDD VSS), NAND3(A B C Y VDD VSS), NOR2(A B Y VDD VSS).
For stacks, input A is the transistor nearest the output.
"""
import itertools, math
from splib import MODELS
L = "50n"

def _w(x):  # um -> spice string, 1 nm resolution
    return f"{round(x*1000)}n"

class Cell:
    def __init__(self, kind, wn, wp, sym=False, wpb=None, ws=None):
        # wpb (plain NAND2 only): PMOS width of input B when it differs from input A (wp). Input A is next to the output.
        # sym=True (2-input NAND/NOR only): the series stack is built as two half-width stacks in parallel with the
        # input order swapped (A-B and B-A), so every input is next to the output in one half ("symmetric" gate).
        self.kind, self.wn, self.wp, self.sym = kind, wn, wp, bool(sym)
        self.wpb = wpb; self.ws = ws
        assert wpb is None or (kind == "NAND2" and not sym)
        assert (ws is not None) == (kind == "NOR2LS")       # NOR2LSX / PMOS1: shared pull-up drawn as its own device
        self.name = f"{kind}_N{round(wn*1000)}_P{round(wp*1000)}" + ("_S" if self.sym else "") + (f"_PB{round(wpb*1000)}" if wpb else "") + (f"_S{round(ws*1000)}" if ws else "")
    def dev_widths(self):  # every transistor width in the cell (um)
        if self.kind == "INV": return [self.wn, self.wp]
        if self.kind == "NOR2LS": return [self.wn, self.wn, self.ws, self.wp]
        if self.kind == "NOR2LSX": return [self.wn, self.wn, self.wp]
        if self.kind == "PMOS1": return [self.wp]
        n = self.nin()
        if self.sym:
            return ([self.wp] * 2 + [self.wn / 2] * 4) if self.kind == "NAND2" else ([self.wn] * 2 + [self.wp / 2] * 4)
        if self.wpb: return [self.wn, self.wn, self.wp, self.wpb]
        return [self.wn, self.wp] * n
    def nin(self): return {"INV":1, "NAND2":2, "NAND3":3, "NOR2":2, "NOR3":3, "NOR2LS":3, "NOR2LSX":3, "PMOS1":1}[self.kind]
    def subckt(self):
        k, wn, wp = self.kind, _w(self.wn), _w(self.wp)
        ins = "ABC"[:self.nin()]
        s = [f".subckt {self.name} {' '.join(ins)} Y VDD VSS"]
        if k == "NOR2LSX":  # NOR2 whose input-A pull-up is a separate shared PMOS1 on node C
            s += [f"MN0 Y A VSS VSS NMOS_VTG w={wn} l={L}", f"MN1 Y B VSS VSS NMOS_VTG w={wn} l={L}",
                  f"MP1 Y B C VDD PMOS_VTG w={wp} l={L}", ".ends"]
            return "\n".join(s)
        if k == "PMOS1":    # shared pull-up: Y = node, gate A, source VDD
            s += [f"MP0 Y A VDD VDD PMOS_VTG w={wp} l={L}", ".ends"]
            return "\n".join(s)
        if k == "NOR2LS":   # A, B logic inputs; C = shared node.  Y = NOR(A, B): pull-up VDD -[ws, gate A]- C -[wp, gate B]- Y
            s += [f"MN0 Y A VSS VSS NMOS_VTG w={wn} l={L}", f"MN1 Y B VSS VSS NMOS_VTG w={wn} l={L}",
                  f"MP0 C A VDD VDD PMOS_VTG w={_w(self.ws)} l={L}", f"MP1 Y B C VDD PMOS_VTG w={wp} l={L}", ".ends"]
            return "\n".join(s)
        if self.sym:
            assert k in ("NAND2", "NOR2")
            if k == "NAND2":
                hn = _w(self.wn / 2)
                s += [f"MP0 Y A VDD VDD PMOS_VTG w={wp} l={L}", f"MP1 Y B VDD VDD PMOS_VTG w={wp} l={L}",
                      f"MN0 Y A n0 VSS NMOS_VTG w={hn} l={L}", f"MN1 n0 B VSS VSS NMOS_VTG w={hn} l={L}",
                      f"MN2 Y B n1 VSS NMOS_VTG w={hn} l={L}", f"MN3 n1 A VSS VSS NMOS_VTG w={hn} l={L}"]
            else:
                hp = _w(self.wp / 2)
                s += [f"MN0 Y A VSS VSS NMOS_VTG w={wn} l={L}", f"MN1 Y B VSS VSS NMOS_VTG w={wn} l={L}",
                      f"MP0 Y A p0 VDD PMOS_VTG w={hp} l={L}", f"MP1 p0 B VDD VDD PMOS_VTG w={hp} l={L}",
                      f"MP2 Y B p1 VDD PMOS_VTG w={hp} l={L}", f"MP3 p1 A VDD VDD PMOS_VTG w={hp} l={L}"]
            s.append(".ends")
            return "\n".join(s)
        if k == "INV":
            s += [f"MP Y A VDD VDD PMOS_VTG w={wp} l={L}", f"MN Y A VSS VSS NMOS_VTG w={wn} l={L}"]
        elif k.startswith("NAND"):
            for i, a in enumerate(ins):
                s.append(f"MP{i} Y {a} VDD VDD PMOS_VTG w={_w(self.wpb) if (self.wpb and i == 1) else wp} l={L}")
            nodes = ["Y"] + [f"n{i}" for i in range(len(ins)-1)] + ["VSS"]
            for i, a in enumerate(ins):
                s.append(f"MN{i} {nodes[i]} {a} {nodes[i+1]} VSS NMOS_VTG w={wn} l={L}")
        elif k.startswith("NOR"):
            for i, a in enumerate(ins):
                s.append(f"MN{i} Y {a} VSS VSS NMOS_VTG w={wn} l={L}")
            nodes = ["Y"] + [f"p{i}" for i in range(len(ins)-1)] + ["VDD"]
            for i, a in enumerate(ins):
                s.append(f"MP{i} {nodes[i]} {a} {nodes[i+1]} VDD PMOS_VTG w={wp} l={L}")
        s.append(".ends")
        return "\n".join(s)
    def gate_w(self):  # gate width seen at ONE input pin (um); for wpb cells: input A
        return self.wn + self.wp
    def row_xspan(self):
        """Horizontal-poly row cell: each parallel device needs its own x-span;
        a series stack shares one x-span. Returns summed device x-span (um), no gaps."""
        n = self.nin()
        if self.kind == "INV": return self.wn + self.wp
        if self.kind == "NOR2LS": return 2 * self.wn + self.ws + self.wp
        if self.wpb: return self.wp + self.wpb + self.wn
        if self.kind.startswith("NAND"): return n*self.wp + self.wn
        return n*self.wn + self.wp  # NOR

class Design:
    def __init__(self, name):
        self.name, self.cells, self.inst, self.n = name, {}, [], 0
        self.recs = []               # (tag, cell, ins, out) structured instance list
        self.pin_load = {}           # net -> list of (cell, inst) gate loads
        self.row_cells = []          # cells inside one row (for width estimate)
    def add(self, cell, ins, out, tag=""):
        self.cells[cell.name] = cell
        self.n += 1
        self.inst.append(f"X{tag}{self.n} {' '.join(ins)} {out} VDD VSS {cell.name}")
        self.recs.append((tag, cell, list(ins), out))
        for i in ins:
            self.pin_load.setdefault(i, []).append(cell)
        return out
    def chain(self, cells, inp, outname, tag=""):
        """INV/buffer chain; returns final net."""
        net = inp
        for k, c in enumerate(cells):
            nxt = outname if k == len(cells)-1 else f"{outname}_s{k}"
            self.add(c, [net], nxt, tag)
            net = nxt
        return net
    def netlist(self):
        ports = " ".join([f"A{k}" for k in range(8)] + [f"WL{r}" for r in range(256)])
        out = [f"* DUT {self.name}"]
        out += [c.subckt() for c in self.cells.values()]
        out.append(f".subckt DEC_{self.name} {ports} VDD VSS")
        out += self.inst
        out.append(".ends")
        return "\n".join(out)
    def pin_wsum(self):
        return {f"A{k}": round(sum(c.gate_w() for c in self.pin_load.get(f"A{k}", [])), 4) for k in range(8)}

def inbuf(d, p):
    """A[k] -> nA_k (complement) -> tA_k (true). Only the first INV loads A[k]."""
    for k in range(8):
        if "in0n" in p:      # split input: the pin drives two inverters (width sum <= 5 um): A -> nA  and  A -> mA -> tA
            d.add(p["in0n"], [f"A{k}"], f"nA{k}", "I")
            d.add(p["in0t"], [f"A{k}"], f"mA{k}", "I")
            d.add(p["in1"], [f"mA{k}"], f"tA{k}", "I")
        else:
            d.add(p["in0"], [f"A{k}"], f"nA{k}", "I")
            d.add(p["in1"], [f"nA{k}"], f"tA{k}", "I")
def lit(k, v): return f"tA{k}" if v else f"nA{k}"

def build_A(p):
    """Candidate A: 4+4.  2->4 NAND2 (active-low) -> 4->16 NOR2 (active-high) -> line buffer (even INVs)
    -> row: NAND2(P_i, Q_j) -> odd INV chain -> WL[16i+j]."""
    d = Design(p.get("name", "A44")); inbuf(d, p)
    dn = {}
    for (hi, lo) in [(7, 6), (5, 4), (3, 2), (1, 0)]:
        for m in range(4):
            if "dec2_m" in p:    # one cell per code: 00 (nA,nA) / 01,10 (input A = true literal, next to the output) / 11 (tA,tA)
                cell = (p["dec2_0"], p["dec2_m"], p["dec2_m"], p["dec2_3"])[m]
                ins = [lit(lo, 1), lit(hi, 0)] if m == 1 else [lit(hi, m >> 1), lit(lo, m & 1)]
                dn[(hi, m)] = d.add(cell, ins, f"D{hi}{lo}n{m}", "D")
            else:
                dn[(hi, m)] = d.add(p["dec2"], [lit(hi, m >> 1), lit(lo, m & 1)], f"D{hi}{lo}n{m}", "D")
    lines = {}
    for g, (h, l) in (("P", (7, 5)), ("Q", (3, 1))):
        for i in range(16):
            raw = d.add(p["dec4"], [dn[(h, i >> 2)], dn[(l, i & 3)]], f"{g}r{i}" if p["line"] else f"{g}{i}", "D")
            lines[(g, i)] = d.chain(p["line"], raw, f"{g}{i}", "L") if p["line"] else raw
    for r in range(256):
        i, j = r >> 4, r & 15
        x = d.add(p["row0"], [lines[("P", i)], lines[("Q", j)]], f"R{r}n", "R")
        d.chain(p["rowbuf"], x, f"WL{r}", "R")
    d.row_cells = [p["row0"]] + list(p["rowbuf"])
    d.groups = {"P": "A[7:4]", "Q": "A[3:0]"}; d.nlines = 32
    return d

def build_S4(p):
    """Candidate S4: split input + per-code 2->4 NAND2 (as A5) -> 4->16 NOR2LS (the 4 lines that share the same upper
    2->4 output share its pull-up PMOS through node Z) -> line inverter(s) (active-low lines Pb/Qb, named P/Q)
    -> row NOR2LS(P_i, Q_j) drives the WL directly; the P-input pull-up PMOS is shared by grp contiguous rows (node X)."""
    d = Design(p.get("name", "S4")); inbuf(d, p)
    dn = {}
    for (hi, lo) in [(7, 6), (5, 4), (3, 2), (1, 0)]:
        for m in range(4):
            cell = (p["dec2_0"], p["dec2_m"], p["dec2_m"], p["dec2_3"])[m]
            ins = [lit(lo, 1), lit(hi, 0)] if m == 1 else [lit(hi, m >> 1), lit(lo, m & 1)]
            dn[(hi, m)] = d.add(cell, ins, f"D{hi}{lo}n{m}", "D")
    lines = {}
    if p["dec4"].kind == "NOR2LSX":                  # one shared pull-up PMOS per upper code (4 lines): node Z{g}{k}
        for g, (h, l) in (("P", (7, 5)), ("Q", (3, 1))):
            for k in range(4): d.add(p["dec4_sh"], [dn[(h, k)]], f"Z{g}{k}", "D")
    for g, (h, l) in (("P", (7, 5)), ("Q", (3, 1))):
        for i in range(16):
            raw = d.add(p["dec4"], [dn[(h, i >> 2)], dn[(l, i & 3)], f"Z{g}{i >> 2}"], f"{g}r{i}", "D")
            lines[(g, i)] = d.chain(p["line"], raw, f"{g}{i}", "L")
    grp = p.get("grp", 4)
    if p["row0"].kind == "NOR2LSX":                  # one shared pull-up PMOS per group of grp rows (gate P_i, node X{g})
        for k in range(256 // grp): d.add(p["row_sh"], [lines[("P", (k * grp) >> 4)]], f"X{k}", "S")
    for r in range(256):
        i, j = r >> 4, r & 15
        d.add(p["row0"], [lines[("P", i)], lines[("Q", j)], f"X{r // grp}"], f"WL{r}", "R")
    d.row_cells = [p["row0"]]
    d.groups = {"P": "A[7:4]", "Q": "A[3:0]"}; d.nlines = 32
    return d

def build_B(p):
    """Candidate B: 3+3+2.  3->8 NAND3 (active-low) -> INV(s) (active-high lines), 2->4 NAND2 -> INV(s)
    -> row: NAND3(P_i, Q_j, R_k) -> odd INV chain -> WL[32i+4j+k]."""
    d = Design(p.get("name", "B332")); inbuf(d, p)
    lines = {}
    for g, bits, cell, buf in (("P", (7, 6, 5), p["dec3"], p["line3"]), ("Q", (4, 3, 2), p["dec3"], p["line3"]),
                               ("R", (1, 0), p["dec2"], p["line2"])):
        nb = len(bits)
        for m in range(2 ** nb):
            ins = [lit(b, (m >> (nb - 1 - t)) & 1) for t, b in enumerate(bits)]
            raw = d.add(cell, ins, f"{g}n{m}", "D")
            lines[(g, m)] = d.chain(buf, raw, f"{g}{m}", "L")
    for r in range(256):
        i, j, k = r >> 5, (r >> 2) & 7, r & 3
        x = d.add(p["row0"], [lines[("P", i)], lines[("Q", j)], lines[("R", k)]], f"R{r}n", "R")
        d.chain(p["rowbuf"], x, f"WL{r}", "R")
    d.row_cells = [p["row0"]] + list(p["rowbuf"])
    d.groups = {"P": "A[7:5]", "Q": "A[4:2]", "R": "A[1:0]"}; d.nlines = 20
    return d

def row_width_est(d, gap=0.45, fixed=2.0):
    """Rough row-cell width: device x-spans + per-device-column gaps + fixed overhead (M4 taps, wells)."""
    span = sum(c.row_xspan() for c in d.row_cells)
    cols = sum(c.nin() + 1 if c.kind != "INV" else 2 for c in d.row_cells)
    return span + cols * gap + fixed

# ---------------- testbenches ----------------
def tb_header(d, title):
    return f"""* {title}
{MODELS}
.temp 25
.options method=gear
{d.netlist()}
Vdd VDD 0 1.0
XDUT {' '.join(f'A{k}' for k in range(8))} {' '.join(f'WL{r}' for r in range(256))} VDD 0 DEC_{d.name}
""" + "\n".join(f"MLD{r} 0 WL{r} 0 0 NMOS_VTG w=83u l=50n" for r in range(256)) + "\n"

def pwl_from_seq(seq, T, tedge=10e-12, t0=0.0):
    """seq: list of addresses; address seq[n] applied from t0+n*T (edge starts at t0+n*T)."""
    srcs = []
    for k in range(8):
        pts = [(0.0, (seq[0] >> k) & 1)]
        for n in range(1, len(seq)):
            a, b = (seq[n-1] >> k) & 1, (seq[n] >> k) & 1
            if a != b:
                t = t0 + n * T
                pts += [(t, a), (t + tedge, b)]
        s = " ".join(f"{t*1e9:.4f}n {v*1.0:.1f}" for t, v in pts)
        srcs.append(f"VA{k} A{k} 0 PWL({s})")
    return "\n".join(srcs)

def tb_func(d, T=1e-9, out="func.csv", tstep=20e-12):
    """Apply 0..255 in order, each held T. Output: all WL + A sampled on a uniform grid (linearize)."""
    seq = list(range(256))
    net = tb_header(d, f"{d.name} functional 256-address")
    net += pwl_from_seq(seq, T) + "\n"
    tstop = 256 * T
    vecs = " ".join([f"v(A{k})" for k in range(8)] + [f"v(WL{r})" for r in range(256)])
    net += f""".control
set wr_singlescale
set wr_vecnames
option numdgt=6
save {vecs}
tran {tstep*1e12:.1f}p {tstop*1e9:.3f}n
linearize
wrdata {out} {vecs}
.endc
.end
"""
    return net

def euler_walk(n=8):
    """Directed Euler circuit over the 8-cube where each step flips one bit:
    covers all 256*8 = 2048 single-bit transitions exactly once."""
    N = 1 << n
    used = {v: list(range(n)) for v in range(N)}   # remaining out-edges (bits)
    stack, circ = [0], []
    while stack:
        v = stack[-1]
        if used[v]:
            b = used[v].pop()
            stack.append(v ^ (1 << b))
        else:
            circ.append(stack.pop())
    circ.reverse()
    return circ  # length 2049, circ[0]==circ[-1]==0

def tb_timing(d, steps, T=1e-9, warm=1e-9, tedge=10e-12, tag="t"):
    """steps: list of (from_addr, to_addr). Built as one address sequence; consecutive steps must chain
    (to of step n == from of step n+1)."""
    seq = [steps[0][0]] + [b for (_, b) in steps]
    net = tb_header(d, f"{d.name} timing {tag}")
    net += pwl_from_seq(seq, T, tedge, t0=warm - T) + "\n"
    meas = []
    for n, (a, b) in enumerate(steps):
        t = warm + n * T               # edge start of step n
        tm = t + tedge / 2             # trigger = 50% of the ideal input edge
        meas.append(f".meas tran r{n} TRIG AT={tm*1e9:.4f}n TARG v(WL{b}) VAL=0.5 RISE=1 TD={t*1e9:.4f}n")
        meas.append(f".meas tran f{n} TRIG AT={tm*1e9:.4f}n TARG v(WL{a}) VAL=0.5 FALL=1 TD={t*1e9:.4f}n")
    tstop = warm + len(steps) * T
    used = sorted({a for st in steps for a in st})
    save = ".save " + " ".join([f"v(A{k})" for k in range(8)] + [f"v(WL{r})" for r in used])
    net += save + "\n" + "\n".join(meas) + f"\n.tran 1p {tstop*1e9:.4f}n\n.end\n"
    return net
