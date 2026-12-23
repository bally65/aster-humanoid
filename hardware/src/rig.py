# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""B03 assembled on the existing hip bolt centres. Operating assembly excludes bench feet.
This variant includes both legs. The optional right arm is a mass/clearance reflection, not a released second arm."""

import copy

import build123d as b
import numpy as np
from calf import shin
from core import Model, axes
from geometry import at
from kin import REFLECT, mirrorpose
from lower import adaptpelvis, thigh
from make import assembly
from power import host, pack
from shoe import shoe

RIGHT = "X_"


def rightgroup(k):
    return "HR" if k == "HL" else k if k in ("PI", "BASE") else "rt_" + k


def mirror(m, ids, prefix=RIGHT, kind="leg"):
    ids = set(ids)
    # End devices and structural castings have mirrored hole centres. Thread handedness and motor clock are specification checks.
    for k in sorted(ids):
        meta, obj = m.parts[k]
        key = prefix + k
        md = copy.deepcopy(meta)
        md.update(
            id=key,
            owner=rightgroup(md["owner"]),
            com=at(REFLECT, md["com"]),
            transform=mirrorpose(md["transform"]),
            mirror=k,
        )
        md["zone"] = kind
        sh = b.mirror(obj, about=b.Plane.YZ).solids()[0]
        if not sh.is_valid:
            raise ValueError(("mirror", k))
        sh.label = key
        sh.color = obj.color
        m.parts[key] = (md, sh)
        m.groups.setdefault(md["owner"], []).append(key)
        if md["code"] in m.catalog:
            md["code"] = prefix + md["code"]
            m.catalog[md["code"]] = (md, axes(np.linalg.inv(md["transform"])) * sh)
            c = meta["code"]
            if c in m.plates:
                fq, h, hh = m.plates[c]
                m.plates[md["code"]] = (
                    b.mirror(fq, about=b.Plane.YZ),
                    h,
                    [(-x, y, r) for x, y, r in hh],
                )
    for r in list(m.screws):
        if r["id"] not in ids:
            continue
        u = copy.deepcopy(r)
        u.update(
            id=prefix + r["id"],
            seat=at(REFLECT, r["seat"]),
            head_dir=at(REFLECT, r["head_dir"]),
            owner=rightgroup(r["owner"]),
        )
        if r["into"] in ids:
            u["into"] = prefix + r["into"]
        elif r["into"].startswith("PL_"):
            u["into"] = "PR_" + r["into"][3:]
        m.screws.append(u)
    for r in list(m.routes):
        if r["id"] not in ids:
            continue
        u = copy.deepcopy(r)
        u.update(
            id=prefix + r["id"],
            owner=rightgroup(r["owner"]),
            path=at(REFLECT, r["path"]).tolist(),
        )
        m.routes.append(u)


def arm_part(k):
    return (
        not k.startswith(("T", "L", "P", "C"))
        and not k.startswith(("S01_P", "S01_F"))
        and k != "S01"
    )


def stamp(m, zone):
    for k, (p, o) in m.parts.items():
        if "zone" not in p:
            p["zone"] = zone


def build(mode="All", wire=False):
    noleg = mode in ("Core", "Energy")
    core = mode in ("All", "Core", "Bilateral", "Energy", "Lower")
    upper = mode in ("All", "Bilateral")
    both = mode in ("All", "Bilateral", "Lower", "Pair")
    if core:
        m = assembly(
            "complete" if upper else "core" if mode != "Lower" else "pelvis",
            upper or mode == "Energy",
        )
        if upper:
            for k, (p, z) in m.parts.items():
                if arm_part(k):
                    p["zone"] = "LeftArm"
            if mode == "Bilateral":
                mirror(
                    m,
                    [k for k in m.parts if arm_part(k) and k != "WXW_AB"],
                    "R_",
                    "RightArm",
                )
        adaptpelvis(m)
        stamp(m, "Body")
        pack(m)
        stamp(m, "Battery")
        if mode != "Lower":
            host(m)
            stamp(m, "Computer")
    else:
        m = Model()
    if not noleg:
        before = set(m.parts)
        if mode not in ("Sole", "Shank"):
            thigh(m)
            stamp(m, "Thigh")
        if mode not in ("Sole", "Femur"):
            shin(m)
            stamp(m, "Shin")
        if mode not in ("Shank", "Femur"):
            shoe(m)
            stamp(m, "Foot")
        if wire and mode not in ("Shank", "Sole", "Femur"):
            from sock import leads

            leads(m)
            stamp(m, "LegCable")
        if both:
            keys = [k for k in m.parts if k not in before]
            mirror(m, keys, kind="RightLeg")
    return m
