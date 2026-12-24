import re
def ic_lines(net, a0, rail_inv=1):
    """.ic for DEC_DP internal select/reset/rail nodes (hierarchical xdut.*) + WL, for start address a0."""
    m = re.search(r"^\.subckt DEC_DP .*?^\.ends", net, re.M | re.S)
    body = m.group(0) if m else net
    toks = set(re.findall(r"[A-Za-z_][\w]*", body))
    q0, p0 = a0 & 15, a0 >> 4
    out = []
    def ns(n, v):
        if n in toks: out.append(f".ic v(xdut.{n})={v}")
    for i in range(16):
        sp, sq = (i == p0), (i == q0)
        ns(f"P{i}", 0.0 if sp else 1.0); ns(f"Q{i}", 0.0 if sq else 1.0)
        ns(f"RP{i}_l0", 1.0 if sp else 0.0); ns(f"RQ{i}_l0", 1.0 if sq else 0.0)
        ns(f"PR{i}", 0.0 if sp else 1.0); ns(f"QR{i}", 0.0 if sq else 1.0)
        ns(f"FP{i}", 0.0 if sp else 1.0); ns(f"FQ{i}", 0.0 if sq else 1.0)
        if rail_inv:
            ns(f"VY{i}", 1.0 if sp else 0.0); ns(f"VZ{i}_0", 1.0 if sq else 0.0)
    out += [f".ic v(WL{r})={1.0 if r == a0 else 0.0}" for r in range(256)]
    return out
