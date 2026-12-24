"""Small ngspice helper: write netlist, run batch, parse .meas results."""
import subprocess, re, os, tempfile
MODELS = """.include /home/PDK/freepdk45/FreePDK45/ncsu_basekit/models/hspice/tran_models/models_nom/NMOS_VTG.inc
.include /home/PDK/freepdk45/FreePDK45/ncsu_basekit/models/hspice/tran_models/models_nom/PMOS_VTG.inc
"""
def run(net, name="tmp", wd="runs"):
    os.makedirs(wd, exist_ok=True)
    f = os.path.join(wd, name + ".sp")
    open(f, "w").write(net)
    p = subprocess.run(["ngspice", "-b", f], capture_output=True, text=True, timeout=36000)
    out = p.stdout + p.stderr
    open(os.path.join(wd, name + ".log"), "w").write(out)
    res = {}
    for m in re.finditer(r"^\s*([A-Za-z_][\w]*)\s*=\s*([-+0-9.eE]+)", out, re.M):
        try: res[m.group(1).lower()] = float(m.group(2))
        except ValueError: pass
    return res, out
