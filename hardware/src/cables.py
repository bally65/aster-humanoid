# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""Plug keepouts and moving harness allocation, with flexible conductors represented as continuous sleeves.
Turns and slack are not manufactured rigidly. See routing table for unclipped lengths."""

import json
import math

import build123d as b
import numpy as np
import scipy.interpolate as si
from core import COPPER, loc, vec
from geometry import ROOT, mat, unit
from terminal import plugs

# group, maximum occupied section under assembly, nominal bundle mass in g/m
owners = dict(AB="BASE", BC="SP", CD="U", DE="E", EF="F", FG="W", HI="PI", IJ="LY")
wt = dict(AB=92, BC=83, CD=77, DE=63, EF=64, FG=40, HI=105, IJ=85)
captions = dict(
    AB="胸背至肩橋",
    BC="肩橋至上臂",
    CD="肱骨到肘後",
    DE="肘後至旋前座",
    EF="旋前座至腕",
    FG="腕掌主束",
    HI="薦骨至側腰",
    IJ="側腰至胸椎",
)


def roundpath(nodes, maxerr=0.09):
    edges = []
    rads = []
    sens = []
    p = nodes[0]
    for i in range(1, len(nodes) - 1):
        a, m, c = nodes[i - 1 : i + 2]
        v = unit(m - a)
        w = unit(c - m)
        cs = v @ w
        ang = math.acos(min(1, max(cs, -1)))
        if ang < 0.001:
            continue
        t = 0.489 * min(np.linalg.norm(m - a), np.linalg.norm(c - m))
        u = m - v * t
        z = m + w * t
        if np.linalg.norm(p - u) > 0.0002:
            edges.append(b.Edge.make_line(vec(p), vec(u)))
        rads.append(t / math.tan(0.5 * ang))
        edges.append(b.Edge.make_tangent_arc(vec(u), vec(v), vec(z)))
        p = z
    edges.append(b.Edge.make_line(vec(p), vec(nodes[-1])))
    return b.Wire(edges), min(rads + [9999.0])


def wire(
    H,
    key,
    owner,
    p,
    r,
    lin,
    col,
    name,
    fast=False,
    trim=0.0,
    wirecode="loom",
    terminal=None,
):
    pp = np.array(p)
    t = np.r_[0, np.cumsum(np.linalg.norm(np.diff(pp, axis=0), axis=1))]
    calc = si.make_interp_spline(t, pp, k=min(len(pp) - 1, 3))
    lo = min(trim, t[-1] * 0.17)
    hi = t[-1] - lo
    locs = np.r_[lo, t[(t > lo + 0.1) & (t < hi - 0.1)], hi]
    vc = calc(locs)
    a = calc(lo, nu=1)
    end = calc(hi, nu=1)
    e, rr = roundpath(vc)
    disk = b.Plane(origin=vec(vc[0]), z_dir=vec(unit(vc[1] - vc[0]))) * b.Circle(
        float(r)
    )
    solid = b.sweep(disk, e, is_frenet=False)
    if terminal is not None:
        pt, axis = terminal
        offset = 0.52 if key.endswith("J4P") else 0.025
        # outer jacket butts against its port. Trim ONLY the jacket immediately at the strain relief.
        cutplane = loc(pt + axis * (offset - 1.0), axis) * b.Box(
            2 * r + 0.5, 2 * r + 0.5, 2.0
        )
        solid = solid - cutplane
    l = e.length
    rc = np.array([rr])
    xyz = np.array(
        [
            vec(e.position_at(float(t)))
            for t in np.linspace(0.0, 1.0, max(5, int(l / 1.5) + 1))
        ]
    )
    H.add(
        key,
        owner,
        mat(),
        solid,
        name,
        "KIT",
        col,
        l * lin / 1000,
        code=wirecode,
        process="線路",
        role="cable",
        notes=f"中心線 {l:.2f}，外徑 {r * 2:.2f}，最小曲率半徑 {rc.min():.2f}，柔性件非剛性連桿",
    )
    H.routes.append(
        dict(
            id=key,
            owner=owner,
            name=name,
            length=l,
            radius=r,
            minR=min(9999.0, rc.min()),
            path=xyz[:: max(1, len(xyz) // 100)].tolist() + [xyz[-1].tolist()],
        )
    )


def cables(m, portion="complete"):
    pp = plugs(m)
    routes = json.loads((ROOT / "data" / "routes.json").read_text(encoding="utf-8"))
    for code, (P, r) in routes.items():
        isbody = code in ["HI", "IJ"] or code.startswith(("P", "T"))
        if portion == "left" and isbody:
            continue
        if portion == "core" and not isbody:
            continue
        g = owners.get(code)
        l = wt.get(
            code,
            11
            if code.startswith("M")
            else 16
            if code in ("J4P", "J6AP", "J6BP")
            else 37
            if code.startswith("J")
            else 48,
        )
        if not g:
            if code not in pp:
                continue
            g = pp[code][0]
        tag = ("CXW_" if isbody else "WXW_") + code
        title = captions.get(code, code + " 支線")
        wire(
            m,
            tag,
            g,
            np.array(P),
            r,
            l,
            COPPER
            if code in owners
            else "CF9139"
            if not code.startswith("M")
            else "B85031",
            title,
            trim=0.92 if code in owners else 0.01,
            terminal=None if code in owners else pp[code][1:],
        )
