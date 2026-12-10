"""
Air round the printed arm in the prop's wash, by the loadpath wind tunnel.

  python arm_flow.py hover|cruise OUT_DIR [cells]

hover : the prop's actuator disk blowing down on the arm (spec thrust 0.775 N, 3.5 in disk, hub 14 mm), no stream.
cruise: the same disk plus the 8 m/s stream, horizontal, 45 deg to the arm (a diagonal boom of a quad
        flying forward).
Writes OUT_DIR/report.json (drag, download share of the rotor thrust, grid, Reynolds) and OUT_DIR/field.npz
(velocity m/s on every level, tunnel frame) with the rotation back to the arm's frame, for arm_streams.py.
"""
import json, sys, time
import numpy as np, trimesh
from loadpath.aero import external_flow, _frame

case, out = sys.argv[1], sys.argv[2]
cells = int(sys.argv[3]) if len(sys.argv) > 3 else 16
import os
arm = trimesh.load('/home/user/hum/out/' + ('arm-tube' if os.environ.get('ARM') == 'tube' else 'arm') + '/arm.stl')
L = 50.0
zt = float(arm.bounds[1][2])
rotor = {"center": [L, 0.0, zt + 2.0 + 15.5 + 12.0], "axis": [0, 0, -1], "radius": 44.45, "hub": 14.0, "thrust": 0.775}
if case == "hover":
    kw = dict(speed=0.0, direction=(1, 0, 0))
else:
    kw = dict(speed=8.0, direction=(-np.sqrt(.5), np.sqrt(.5), 0.0))
t0 = time.time()
r = external_flow(arm, rotors=[rotor], cells=cells, max_layers=0, max_time=40, verbose=True, **kw)
tun = r["_tunnel"]; tun.fill_parents()
vel = r["referenceSpeed"] / r["latticeSpeed"]
R = _frame(kw["direction"] if kw["speed"] > 0 else rotor["axis"], None)
levels = {}
for k, Lv in enumerate(tun.levels):
    levels[f"u{k}"] = (np.asarray(Lv.u, np.float32) * np.float32(vel))
    levels[f"s{k}"] = (np.asarray(Lv.ntype) == 1)
    levels[f"o{k}"] = np.asarray(Lv.origin, float); levels[f"h{k}"] = float(Lv.h)
np.savez_compressed(f"{out}/field.npz", R=R, n=len(tun.levels), **levels)
rep = {k: v for k, v in r.items() if not k.startswith("_") and k != "load_case"}
rep["rotor"] = rotor
json.dump(rep, open(f"{out}/report.json", "w"), default=float)
print("DONE", case, r["drag"], r.get("rotors"), time.time() - t0, flush=True)
