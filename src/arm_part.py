"""
hum motor arm: builds the printed arm from the section arm_section.py found.

Frame (mm): arm axis +X from the stack edge (x 0) to the motor centre (x 50),
Z up, the prop's wash comes down -Z, Y across the arm. The hollow ring is the
optimized section (leading edge up into the wash, canted to the swirl) swept
along the arm; the motor base sits on a flat pad at the tip (M2 pattern on
12 mm from spec.py MOTOR) and a plate closes the root (stack side).

Out: out/arm/arm.stl and out/arm/ghost-motor.stl, ghost-prop.stl (context only).
"""
from __future__ import annotations

import json
import os
from pathlib import Path

import numpy as np
import trimesh
from shapely.geometry import Point, Polygon

HERE = Path(__file__).parent
OUT = HERE.parent / "out" / ("arm-tube" if os.environ.get("ARM") == "tube" else "arm")
SEC = json.loads((HERE.parent / "out" / "arm_section.json").read_text())
WALL = 1.2
L = 50.0
MOTOR_D, MOTOR_H = 23.0, 15.5
PAD_T = 2.0
BOLT_PCD = 12.0          # spec.py MOTOR boltPattern


def section_polygon():
    if os.environ.get("ARM") == "tube":
        D = SEC["roundTube"]["diameterMm"]
        th = np.linspace(0, 2 * np.pi, 193)[:-1]
        return Polygon(np.c_[D / 2 * np.cos(th), D / 2 * np.sin(th) - D / 2 * 0 - D / 2]).buffer(0)
    xy = np.asarray(SEC["outlineMm"])
    c = np.radians(SEC["cantDeg"])
    xc, yt = xy[:, 0] - 0.0, xy[:, 1]
    Y = xc * np.sin(c) + yt * np.cos(c)
    Z = -xc * np.cos(c) + yt * np.sin(c)
    return Polygon(np.c_[Y, Z]).buffer(0)


def swept(poly, x0, x1):
    m = trimesh.creation.extrude_polygon(poly, x1 - x0)      # extrudes along +z of (u,v,z)
    # map (u, v, w) -> (X = w, Y = u, Z = v)
    P = np.array([[0, 0, 1, x0], [1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 0, 1]], float)
    m.apply_transform(P)
    return m


def _box(x0, x1, w):
    b = trimesh.creation.box((x1 - x0, w, w))
    b.apply_translation([(x0 + x1) / 2, 0, 0])
    return b


def _cyl(x, r):
    c = trimesh.creation.cylinder(radius=r, height=200.0, sections=96)
    c.apply_translation([x, 0, 0])
    return c


def build():
    outer = section_polygon()
    inner = outer.buffer(-WALL)
    R = MOTOR_D / 2 + 1.0
    zt = outer.bounds[3]

    def tongue(poly, x1, r):
        """sweep to the motor axis, rounded in plan like the pad (a vertical cylinder of radius r)"""
        sol = swept(poly, -1.0, x1 + r)
        cut = trimesh.boolean.union([_box(-2.0, x1, 200.0), _cyl(x1, r)], engine="manifold")
        return sol.intersection(cut, engine="manifold")

    shell = tongue(outer, L, R).difference(tongue(inner, L, R - WALL), engine="manifold")
    pad = trimesh.creation.cylinder(radius=R, height=PAD_T, sections=96)
    pad.apply_translation([L, 0.0, zt + PAD_T / 2])
    holes = []
    for k in range(4):
        a = np.pi / 2 * k + np.pi / 4
        h = trimesh.creation.cylinder(radius=1.0, height=PAD_T + 40.0, sections=24)
        h.apply_translation([L + BOLT_PCD / 2 * np.cos(a), BOLT_PCD / 2 * np.sin(a), zt])
        holes.append(h)
    part = trimesh.boolean.union([shell, pad], engine="manifold")
    for h in holes:
        part = part.difference(h, engine="manifold")
    OUT.mkdir(parents=True, exist_ok=True)
    part.export(OUT / "arm.stl")
    motor = trimesh.creation.cylinder(radius=MOTOR_D / 2, height=MOTOR_H, sections=64)
    motor.apply_translation([L, 0, zt + PAD_T + MOTOR_H / 2])
    motor.export(OUT / "ghost-motor.stl")
    prop = trimesh.creation.cylinder(radius=44.45, height=0.6, sections=128)
    prop.apply_translation([L, 0, zt + PAD_T + MOTOR_H + 3.0])
    prop.export(OUT / "ghost-prop.stl")
    return part, outer


if __name__ == "__main__":
    part, outer = build()
    print("watertight", part.is_watertight, "volume cm3", part.volume / 1e3, "mass g (PA12 1.01)",
          part.volume / 1e3 * 1.01, "bounds", part.bounds.tolist())
