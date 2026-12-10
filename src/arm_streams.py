"""
Streamlines of the arm's simulated air in the launch video's exchanger format.

  python arm_streams.py FIELD_DIR OUT_DIR [n_paths]

Reads field.npz / report.json from arm_flow.py, integrates RK2 streamlines of the simulated
velocity (the same recipe as the exchanger's prep_hx_stream: seeds over the inlet, steps
snapped out of the solid), and writes raw binaries in the scene.json hx 'paths' layout:
  paths.pos (Float32 xyz, mm, the arm's frame, z up), paths.tim (cumulative arclength mm),
  paths.tmp (Float32 per point: air speed m/s, the colour channel; exchanger uses T),
  paths.off (Uint32 n+1), paths.fl (Uint8, 0 = air); mesh pos/nrm/idx for the arm.
"""
import json, sys
from pathlib import Path
import numpy as np
from scipy.ndimage import map_coordinates

fd, out = Path(sys.argv[1]), Path(sys.argv[2]); out.mkdir(parents=True, exist_ok=True)
n_paths = int(sys.argv[3]) if len(sys.argv) > 3 else 700
Z = np.load(fd / "field.npz"); rep = json.load(open(fd / "report.json"))
R = Z["R"]; n = int(Z["n"])
lv = [dict(u=Z[f"u{k}"], s=Z[f"s{k}"], o=Z[f"o{k}"], h=float(Z[f"h{k}"])) for k in range(n)]
for L in lv:
    L["shape"] = np.array(L["s"].shape)


def sample(p):
    """velocity (m/s, tunnel frame) at tunnel-frame points p (N,3) from the finest level that holds them; solid flag."""
    u = np.zeros((len(p), 3)); sol = np.zeros(len(p), bool); done = np.zeros(len(p), bool)
    for L in reversed(lv):
        idx = (p - L["o"]) / L["h"]
        inside = np.all((idx >= 2) & (idx <= L["shape"] - 3), axis=1) & ~done
        if inside.any():
            c = idx[inside].T
            for a in range(3):
                u[inside, a] = map_coordinates(L["u"][a], c, order=1, mode="nearest")
            sol[inside] = map_coordinates(L["s"].astype(np.float32), c, order=0) > 0.5
            done |= inside
    return u, sol, done


# seeds: a disk's worth of plane over the arm in the arm's frame, mapped to the tunnel
rot = rep["rotor"]; cx, cy, cz = rot["center"]
rng = np.random.default_rng(3)
zs = cz - 2.0
r = np.sqrt(rng.uniform((rot["hub"] * 1.0) ** 2, (rot["radius"] * 0.98) ** 2, n_paths * 8))
th = rng.uniform(0, 2 * np.pi, n_paths * 8)
seeds = np.c_[cx + r * np.cos(th), cy + r * np.sin(th), np.full(len(r), zs)]
# keep the seeds whose line of fall passes within 14 mm of the arm's section (the picture is the arm)
arm_c = np.array([cx - 25.0, 0.0])
d_arm = np.where((seeds[:, 0] >= cx - 50) & (seeds[:, 0] <= cx), np.abs(seeds[:, 1]), np.hypot(seeds[:, 0] - cx, seeds[:, 1]))
near = d_arm < 14.0
sel = np.r_[np.nonzero(near)[0][: int(n_paths * 0.7)], np.nonzero(~near)[0][: int(n_paths * 0.3)]]
seeds = seeds[sel]
paths = []
ds = 0.6
P = seeds @ R.T                                   # arm frame -> tunnel frame (tunnel = R @ part)
alive = np.ones(len(P), bool)
traj = [[p.copy()] for p in P]
spd = [[] for _ in P]
cur = P.copy()
for step in range(900):
    idxs = np.nonzero(alive)[0]
    if not len(idxs):
        break
    p = cur[idxs]
    u1, s1, ok = sample(p)
    m1 = np.linalg.norm(u1, axis=1) + 1e-9
    mid = p + 0.5 * ds * u1 / m1[:, None]
    u2, s2, ok2 = sample(mid)
    m2 = np.linalg.norm(u2, axis=1) + 1e-9
    nxt = p + ds * u2 / m2[:, None]
    u3, s3, ok3 = sample(nxt)
    stop = s3 | ~ok3 | (m2 < 0.2)
    for j, i in enumerate(idxs):
        if stop[j]:
            alive[i] = False
        else:
            traj[i].append(nxt[j]); spd[i].append(float(m2[j]))
            cur[i] = nxt[j]
pos, tim, tmp, off = [], [], [], [0]
for t, s in zip(traj, spd):
    if len(t) < 40:
        continue
    t = np.array(t)
    k = 15                                        # smooth the wobble a coarse grid and a jet leave (stylised, not data)
    pad = np.pad(t, ((k // 2, k // 2), (0, 0)), mode="edge")
    t = np.stack([np.convolve(pad[:, a], np.ones(k) / k, mode="valid") for a in range(3)], axis=1)
    t = t @ R                                     # back to the arm's frame
    a = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(t, axis=0), axis=1))]
    pos.append(t); tim.append(a); tmp.append(np.r_[s[0], s])
    off.append(off[-1] + len(t))
np.concatenate(pos).astype("<f4").ravel().tofile(out / "paths.pos")
np.concatenate(tim).astype("<f4").tofile(out / "paths.tim")
np.concatenate(tmp).astype("<f4").tofile(out / "paths.tmp")
np.array(off, "<u4").tofile(out / "paths.off")
np.zeros(len(off) - 1, "u1").tofile(out / "paths.fl")
json.dump({"n": len(off) - 1, "points": off[-1], "speedMax": float(np.concatenate(tmp).max())}, open(out / "paths.json", "w"))
print("paths", len(off) - 1, "points", off[-1], "max speed", float(np.concatenate(tmp).max()))
