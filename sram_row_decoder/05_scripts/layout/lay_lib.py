"""KLayout (pya) layout library for horizontal-poly row cells, h_row = 770 nm (FreePDK45, DBU = 1 nm).
Vertical stack inside one row (all y in nm, row spans 0..770, dummy poly centred on y=0 and y=770):
  dummy(25) | 140 (POLY.2) | active 165..605 | 140 | dummy
  contact rows: BOT 170..235, TOP 535..600 (5 nm active enclosure, >=35 nm to gate)
  gate y: S=360..410 (single), 1=285..335 / 2=435..485 (2-stack, uncontacted middle node)
  M1 tracks: BOT 170..235 | MID 353..418 (and pad landings 300..365 / 405..470) | TOP 535..600
  M3 tracks: T1 225..295, T2 405..475 ; M2 = vertical supply stripes + input landings ; M4 = vertical predecode rails
"""
import pya
LY = dict(active=(1, 0), pwell=(2, 0), nwell=(3, 0), nplus=(4, 0), pplus=(5, 0), poly=(9, 0), cont=(10, 0), m1=(11, 0),
          v1=(12, 0), m2=(13, 0), v2=(14, 0), m3=(15, 0), v3=(16, 0), m4=(17, 0),
          m1lbl=(3, 1), m2lbl=(5, 1), m3lbl=(7, 1))
ROW = 770
ACT = (165, 605)
CB, CT = (170, 235), (535, 600)
GY = {"S": (360, 410), "1": (285, 335), "2": (435, 485)}
PADC = {"S": (353, 418), "1": (300, 365), "2": (405, 470)}   # contact y on the gate pad (= M1 landing y)
MID = (353, 418)
T1, T2 = (225, 295), (405, 475)
CW, CSP, CENC, M1E = 65, 75, 5, 35
GAP_PN, GAP_G, ENDCAP = 355, 220, 55
GAP_SS = 600            # gap between the two half stacks of a symmetric gate (two input pads side by side)
IMPM, NWM = 75, 100        # implant / nwell margin around active (x)
V1, V2, V3 = 65, 70, 70

class RB:
    """Row builder: places gates left->right inside one cell."""
    def __init__(self, ly, cell, x0=0):
        self.ly, self.c, self.x = ly, cell, x0
        self.L = {k: ly.layer(*v) for k, v in LY.items()}
        self.supply = []      # (x0, x1, net) M2 stripe extents
        self.cols = []        # (kind, x0, x1) in placement order
    def box(self, lay, x0, y0, x1, y1):
        self.c.shapes(self.L[lay]).insert(pya.Box(int(round(x0)), int(round(y0)), int(round(x1)), int(round(y1))))
    def text(self, lay, s, x, y):
        self.c.shapes(self.L[lay]).insert(pya.Text(s, pya.Trans(int(x), int(y))))
    def contacts(self, x0, x1, yr):
        W = x1 - x0
        n = max(1, int((W - 2 * CENC + CSP) // (CW + CSP)))
        span = n * CW + (n - 1) * CSP
        s = x0 + (W - span) // 2
        xs = [s + i * (CW + CSP) for i in range(n)]
        for x in xs: self.box("cont", x, yr[0], x + CW, yr[1])
        return xs[0], xs[-1] + CW
    def column(self, kind, W, gates, top_net=None, bot_net=None):
        x0 = self.x; x1 = x0 + W
        self.box("active", x0, ACT[0], x1, ACT[1])
        self.cols.append((kind, x0, x1))
        cb = self.contacts(x0, x1, CB); ct = self.contacts(x0, x1, CT)
        self.box("m1", cb[0] - M1E, CB[0], cb[1] + M1E, CB[1])
        self.box("m1", ct[0] - M1E, CT[0], ct[1] + M1E, CT[1])
        for g in gates:
            y = GY[g]; self.box("poly", x0 - ENDCAP, y[0], x1 + ENDCAP, y[1])
        col = dict(kind=kind, x0=x0, x1=x1, bot=(cb[0] - M1E, cb[1] + M1E), top=(ct[0] - M1E, ct[1] + M1E), bot_net=bot_net)
        if bot_net in ("VDD", "GND"):
            cx = (cb[0] + cb[1]) // 2      # centre on the contacts (not the column): keeps M1 enclosure of via1 symmetric for odd W
            self.box("v1", cx - 32, CB[0], cx + 33, CB[1])
            self.box("m2", cx - 70, 0, cx + 70, ROW)
            self.supply.append((cx - 70, cx + 70, bot_net))
        self.x = x1
        return col
    def pad(self, g, xl):
        """poly pad + contact + M1 landing in a gap; pad left edge at xl."""
        cy = PADC[g]
        self.box("poly", xl, cy[0] - CENC, xl + CW + 2 * CENC, cy[1] + CENC)
        cx0 = xl + CENC
        self.box("cont", cx0, cy[0], cx0 + CW, cy[1])
        self.box("m1", cx0 - M1E, cy[0], cx0 + CW + M1E, cy[1])
        return (cx0, cy)
    def poly_bridge(self, g, xa, xb):
        y = GY[g]; self.box("poly", xa, y[0], xb, y[1])
    def m1_top_bridge(self, xa, xb):
        self.box("m1", xa, CT[0], xb, CT[1])
    # ---------------- gates ----------------
    def inv(self, wn, wp):
        P = self.column("P", wp, "S", bot_net="VDD")
        self.x += GAP_PN
        N = self.column("N", wn, "S", bot_net="GND")
        self.poly_bridge("S", P["x1"], N["x0"])
        pin = self.pad("S", P["x1"] + 140)
        self.m1_top_bridge(P["top"][0], N["top"][1])
        return dict(inp=[pin], out_x=N["top"][1], x0=P["x0"], cols=[P, N])
    def nand2(self, wn, wp):
        Pa = self.column("P", wp, "1", bot_net="VDD"); self.x += GAP_PN
        N = self.column("N", wn, "12", bot_net="GND"); self.x += GAP_PN
        Pb = self.column("P", wp, "2", bot_net="VDD")
        self.poly_bridge("1", Pa["x1"], N["x0"]); self.poly_bridge("2", N["x1"], Pb["x0"])
        p1 = self.pad("1", Pa["x1"] + 140); p2 = self.pad("2", N["x1"] + 140)
        self.m1_top_bridge(Pa["top"][0], Pb["top"][1])
        return dict(inp=[p1, p2], out_x=Pb["top"][1], x0=Pa["x0"], cols=[Pa, N, Pb])
    def nor2(self, wn, wp):
        Na = self.column("N", wn, "1", bot_net="GND"); self.x += GAP_PN
        P = self.column("P", wp, "12", bot_net="VDD"); self.x += GAP_PN
        Nb = self.column("N", wn, "2", bot_net="GND")
        self.poly_bridge("1", Na["x1"], P["x0"]); self.poly_bridge("2", P["x1"], Nb["x0"])
        p1 = self.pad("1", Na["x1"] + 140); p2 = self.pad("2", P["x1"] + 140)
        self.m1_top_bridge(Na["top"][0], Nb["top"][1])
        return dict(inp=[p1, p2], out_x=Nb["top"][1], x0=Na["x0"], cols=[Na, P, Nb])
    def stub_pad(self, g, col, side):
        """Gate poly of one column at level g extended into the gap on `side` ('R'/'L') to its own pad."""
        y = GY[g]; pw = CW + 2 * CENC
        if side == "R":
            xl = col["x1"] + 140; self.box("poly", col["x1"], y[0], xl + pw, y[1])
        else:
            xl = col["x0"] - 140 - pw; self.box("poly", xl, y[0], col["x0"], y[1])
        return self.pad(g, xl)
    def _sym2(self, outer, inner, wo, wi_total, out_rail, in_rail):
        """Symmetric 2-input gate: outer(A) | half-stack 1 (A top, B bottom) | half-stack 2 (B top, A bottom) | outer(B).
        Level '2' (upper) is next to the output (TOP contact row), level '1' next to the rail (BOT row)."""
        h = int(round(wi_total / 2))
        Oa = self.column(outer, wo, "2", bot_net=out_rail); self.x += GAP_PN
        S1 = self.column(inner, h, "12", bot_net=in_rail); self.x += GAP_SS
        S2 = self.column(inner, h, "12", bot_net=in_rail); self.x += GAP_PN
        Ob = self.column(outer, wo, "2", bot_net=out_rail)
        self.poly_bridge("2", Oa["x1"], S1["x0"]); pA1 = self.pad("2", Oa["x1"] + 140)      # A: outer a + top of stack 1
        pB1 = self.stub_pad("1", S1, "R")                                                    # B: bottom of stack 1
        pA2 = self.stub_pad("1", S2, "L")                                                    # A: bottom of stack 2
        self.poly_bridge("2", S2["x1"], Ob["x0"]); pB2 = self.pad("2", S2["x1"] + 140)      # B: top of stack 2 + outer b
        self.m1_top_bridge(Oa["top"][0], Ob["top"][1])
        return dict(inp=[pB1, pA1], inpA=[pA1, pA2], inpB=[pB1, pB2], sym=True, out_x=Ob["top"][1], x0=Oa["x0"], cols=[Oa, S1, S2, Ob])
    def nand2s(self, wn, wp): return self._sym2("P", "N", wp, wn, "VDD", "GND")
    def nor2s(self, wn, wp): return self._sym2("N", "P", wn, wp, "GND", "VDD")
    def chain_link(self, prev, nxt):
        """prev output (TOP M1) -> jog down in the inter-gate gap -> MID track -> next gate's single pad landing."""
        xj = prev["out_x"]                       # jog starts at the end of prev TOP strip
        self.box("m1", xj - 65, MID[0], xj, CT[1])          # vertical jog (65 wide), overlaps TOP strip end
        px = nxt["inp"][0][0]
        self.box("m1", xj - 65, MID[0], px + CW + M1E, MID[1])  # MID track to landing
    def m2_landing(self, pinxy, track):
        """via1 on the pad landing, M2 patch, via2 on M3 track, short M3 piece. pinxy = (contact x0, contact y)."""
        x, cy = pinxy
        self.box("v1", x, cy[0], x + V1, cy[1])
        y0 = min(cy[0], track[0]); y1 = max(cy[1], track[1])
        self.box("m2", x - 37, y0 - 35, x + 103, y1 + 35)
        self.box("v2", x - 2, track[0], x + 68, track[1])
        self.box("m3", x - 37, track[0], x + 103, track[1])
        return x
    def finalize_wells(self, left_margin=180, right_margin=180):
        """Tile nwell/pplus over P columns and pwell/nplus over N columns, abutting at mid-gap boundaries
        (no well gaps -> WELL.3/4 clean; every active inside a well -> ACTIVE.4)."""
        cols = self.cols
        bounds = [cols[0][1] - left_margin]
        for (k0, a0, a1), (k1, b0, b1) in zip(cols, cols[1:]):
            bounds.append((a1 + b0) // 2)
        bounds.append(cols[-1][2] + right_margin)
        for i, (k, a, b) in enumerate(cols):
            x0, x1 = bounds[i], bounds[i + 1]
            self.box("nwell" if k == "P" else "pwell", x0, 0, x1, ROW)
            self.box("pplus" if k == "P" else "nplus", x0, 0, x1, ROW)
        return bounds[0], bounds[-1]
def dummy_poly(rb, x0, x1):
    rb.box("poly", x0, -25, x1, 25); rb.box("poly", x0, ROW - 25, x1, ROW + 25)
