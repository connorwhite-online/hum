"""
hum motor arm under a prop: the cross-section the physics picks.

The arm sits in the rotor's downwash, so the air meets it along the arm's
thin direction. Three things decide its section, all derived here from
numbers already in spec.json (momentum theory, rigid-body dynamics):

1. Stiffness: the arm carries the motor and prop (23.5 g) at its tip and its
   first bending mode, in either direction, must clear the full-throttle
   1x rotor line with the same margin the frame uses (minFrequency 546 Hz):
   f = sqrt(3 E I / (m L^3)) / 2 pi  ->  I_req, both principal axes.
2. Swirl: a rotor sheds torque into its wake as swirl. Angular momentum
   Q = mdot r v_theta  ->  v_theta = Q / (mdot r),  mdot = rho A w, so the
   flow meets a radial arm at atan(v_theta / w) off the downwash direction,
   about 11 deg at hover and at full throttle (Q/w^2 is constant for a
   rotor), larger inboard. The section is canted to it.
3. Drag: thrust the arm costs is the drag of the strip in that wash. Section
   drag comes from NeuralFoil (Xfoil-trained, laminar bubbles and the
   Reynolds range 1e4-3e4 included) on a Kulfan (CST) shape; wall thickness
   is the printing process's (SLS PA12, 1.2 mm), so I comes from the real
   hollow ring, not a solid.

Run: python arm_section.py  -> arm_section.json
Assumptions (one line each): arm clamped at the stack, L = 50 mm to the motor
centre; wash speed is the hover wake (2 x induced) 14.4 m/s; swirl at the
arm's mean radius.
"""
from __future__ import annotations

import json
from pathlib import Path

import aerosandbox as asb
import numpy as np
from scipy.optimize import differential_evolution, minimize
from shapely.geometry import Polygon

HERE = Path(__file__).parent
SPEC = json.loads((HERE / "spec.json").read_text())
RHO, NU = 1.20, 1.5e-5
E_PA12 = 1.9e9                     # loadpath.materials pa12 (HP MJF/SLS datasheet)
WALL = 1.2e-3                      # SLS minimum printed wall used in hum's frame study
M_TIP = 0.020 + 0.0035             # motor + prop, spec.py
L = 0.050                          # arm: stack edge to motor centre
F_MIN = SPEC["minFrequency"]
T_OVER_C_MAX = 0.30                # NeuralFoil's training range for thickness
CONF_MIN = 0.85                    # its own analysis_confidence floor
V_CRUISE = 8.0                     # m/s, spec.py cruise
W_HOVER = SPEC["wakeVelocity"][0]
R_DISK = 0.04445
R_HUB = 0.014
Q_HOVER = SPEC["motorTorqueNm"][0]


def swirl_angles(r):
    """Flow angle off the downwash (deg) at radius r (m): v_theta = Q/(mdot r)."""
    area = np.pi * (R_DISK ** 2 - R_HUB ** 2)
    mdot = RHO * area * W_HOVER
    return np.degrees(np.arctan2(Q_HOVER / (mdot * np.asarray(r)), W_HOVER))


def required_inertia():
    """Second moment (m^4) a clamped arm needs for f1 >= F_MIN with the tip mass."""
    k = M_TIP * (2 * np.pi * F_MIN) ** 2
    return k * L ** 3 / (3.0 * E_PA12)


def contour(weights, chord_mm, te_mm=0.8):
    """Closed outline (mm), chord along +y of the wash (y down the flow), thickness along x."""
    n = len(weights)
    af = asb.KulfanAirfoil(upper_weights=weights, lower_weights=-weights, leading_edge_weight=0.0,
                           TE_thickness=te_mm / chord_mm)
    xy = af.coordinates * chord_mm            # x along chord (0 LE .. c TE), y thickness
    return xy


def section_properties(xy, wall_mm=WALL * 1e3):
    """Area and principal second moments (mm^4) of the hollow printed ring."""
    outer = Polygon(xy).buffer(0)
    ring = outer.difference(outer.buffer(-wall_mm))
    return _raster(ring)


def _raster(ring, h=0.06):
    minx, miny, maxx, maxy = ring.bounds
    xs = np.arange(minx + h / 2, maxx, h)
    ys = np.arange(miny + h / 2, maxy, h)
    from shapely import contains_xy
    X, Y = np.meshgrid(xs, ys)
    m = contains_xy(ring, X, Y)
    a = m.sum() * h * h
    cx, cy = X[m].mean(), Y[m].mean()
    dx, dy = X[m] - cx, Y[m] - cy
    ixx = (dy ** 2).sum() * h * h
    iyy = (dx ** 2).sum() * h * h
    ixy = (dx * dy).sum() * h * h
    avg = 0.5 * (ixx + iyy)
    dif = np.hypot(0.5 * (ixx - iyy), ixy)
    return {"area": a, "I_max": avg + dif, "I_min": avg - dif, "ixx": ixx, "iyy": iyy}


def flow_cases(radius=0.030):
    """(weight, speed m/s, angle off the section's vertical, deg) the arm lives in.

    Hover: the wake alone, with swirl. Cruise at V_CRUISE: the air the arm meets is the
    wake plus the stream, a diagonal arm sees the stream's component across it, U_c =
    V sin 45 deg, either side of the wake direction (front arms and rear arms see opposite
    signs against the swirl), so the section must hold both."""
    sw = float(swirl_angles([radius])[0])
    uc = V_CRUISE * np.sin(np.pi / 4)
    ang = np.degrees(np.arctan2(uc, W_HOVER))
    speed = float(np.hypot(W_HOVER, uc))
    return [(0.5, W_HOVER, sw), (0.25, speed, sw + ang), (0.25, speed, sw - ang)]


def drag_per_length(weights, chord_mm, cant_deg, model="xlarge", detail=False):
    """Time-weighted drag per metre of arm along the wash (N/m); section canted `cant_deg`."""
    af = asb.KulfanAirfoil(upper_weights=weights, lower_weights=-weights, leading_edge_weight=0.0,
                           TE_thickness=0.8 / chord_mm)
    total, rows, conf = 0.0, [], 1.0
    for wgt, speed, ang in flow_cases():
        Re = speed * chord_mm * 1e-3 / NU
        out = af.get_aero_from_neuralfoil(alpha=np.array([ang - cant_deg]), Re=Re, mach=0.0, model_size=model)
        conf = min(conf, float(out['analysis_confidence'][0]))
        q = 0.5 * RHO * speed ** 2
        cd, cl = float(out["CD"][0]), float(out["CL"][0])
        a = np.radians(ang - cant_deg)
        d_wash = (cd * np.cos(a) + cl * np.sin(a))          # section force along the flow, on chord
        # thrust lost is the force's component along the wake axis (vertical)
        f = (cd * np.cos(a) + cl * np.sin(a)) * chord_mm * 1e-3 * q
        f_vert = f * np.cos(np.radians(ang)) if True else f
        total += wgt * f_vert
        rows.append({"speed": speed, "angleDeg": ang, "Re": Re, "cd": cd, "cl": cl, "forceNperM": f})
    if detail:
        return total, rows
    return total, conf


def width_mm(xy, cant_deg):
    """Extent across the downwash (what the rotor's disk sees from above), canted."""
    a = np.radians(cant_deg)
    x = xy[:, 0] * np.cos(a) + xy[:, 1] * np.sin(a)   # not exactly, chord along flow
    return float(np.ptp(x))


def optimize(n_w=5, seed=0):
    i_req = required_inertia() * 1e12          # mm^4
    naca = asb.KulfanAirfoil("naca0018").upper_weights
    # reduce to n_w by least squares on a naca basis: simply start from first n_w of a fit
    x0 = np.r_[naca[:n_w], 28.0, 10.0]
    # bounds: chord 14..48 mm, cant 0..20 deg, CST weights 0.02..0.6
    bounds = [(0.02, 0.7)] * n_w + [(20.0, 90.0), (0.0, 20.0)]

    def wts(x):
        w = np.asarray(x[:n_w])
        # pad to 8 by smooth extrapolation of the last weight
        return np.r_[w, np.full(8 - n_w, w[-1])]

    def evaluate(x):
        w, c, th = wts(x), x[n_w], x[n_w + 1]
        xy = contour(w, c)
        sp = section_properties(xy)
        d, conf = drag_per_length(w, c, th)
        return d, sp, xy, conf, float(np.ptp(xy[:, 1]) / c)

    def obj(x):
        try:
            d, sp, xy, cd, tc = evaluate(x)
        except Exception:
            return 1e3
        short = max(0.0, 1.0 - sp["I_min"] / i_req)
        # NeuralFoil is trained on airfoils up to ~0.3 thick and is only trusted where it says so
        out_of = max(0.0, tc - T_OVER_C_MAX) + max(0.0, CONF_MIN - cd)
        return d + 50.0 * short + 50.0 * out_of       # N/m (drag ~0.05..1), exact-penalty on stiffness

    res = differential_evolution(obj, bounds, seed=seed, maxiter=25, popsize=10, tol=1e-6, polish=False,
                                 init="sobol", workers=1)
    # polish locally
    r2 = minimize(obj, res.x, method="Nelder-Mead", bounds=bounds, options={"xatol": 1e-4, "fatol": 1e-8,
                                                                          "maxiter": 600})
    x = r2.x if r2.fun <= res.fun else res.x
    d, sp, xy, cd, Re = evaluate(x)
    return x, wts(x), d, sp, xy, cd, Re, i_req


def round_tube():
    """The obvious arm: a round tube of the same wall with the same required I."""
    i_req = required_inertia() * 1e12
    for D in np.arange(10, 40, 0.05):
        th = np.linspace(0, 2 * np.pi, 361)
        xy = np.c_[D / 2 * np.cos(th), D / 2 * np.sin(th)]
        sp = section_properties(xy)
        if sp["I_min"] >= i_req:
            return D, sp
    raise RuntimeError


if __name__ == "__main__":
    i_req = required_inertia() * 1e12
    print(f"I_req {i_req:.0f} mm^4 for f1 >= {F_MIN} Hz at L {L * 1e3:.0f} mm, tip {M_TIP * 1e3:.1f} g, "
          f"swirl {swirl_angles([0.02, 0.03, 0.04])} deg")
    D, sp = round_tube()
    q = 0.5 * RHO * W_HOVER ** 2
    print(f"round tube D {D:.2f} mm wall 1.2: I_min {sp['I_min']:.0f}, area {sp['area']:.1f} mm^2, "
          f"drag at Cd 1.2: {1.2 * D * 1e-3 * q:.3f} N/m")
    x, w, d, sp, xy, cd, Re, _ = optimize()
    n_w = 5
    _, rows = drag_per_length(w, x[n_w], x[n_w + 1], detail=True)
    print(rows)
    print("weights", np.round(w, 4), "chord", x[n_w], "cant", x[n_w + 1], "drag N/m", d, "Cd", cd, "Re", Re,
          "I_min", sp["I_min"], "I_max", sp["I_max"], "area", sp["area"])
    out = {"requiredInertiaMm4": i_req, "roundTube": {"diameterMm": D, "inertia": sp["I_min"]},
           "weights": w.tolist(), "chordMm": float(x[n_w]), "cantDeg": float(x[n_w + 1]), "dragPerM": d, "cd": cd,
           "cases": rows, "properties": {k: float(v) for k, v in sp.items()},
           "outlineMm": xy.tolist()}
    (HERE.parent / "out").mkdir(exist_ok=True)
    (HERE.parent / "out" / "arm_section.json").write_text(json.dumps(out))
