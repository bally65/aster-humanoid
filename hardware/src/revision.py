# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""ASTER R2 and fixed H01, built from source without reading an intermediate STEP.

Only neutral placement and design mass assumptions live here. Right-side reflections
are for packaging studies. They do not determine thread hand or motor clocking.
"""

import json
from pathlib import Path

import build123d as b
import core
import foot_parts
import head
import make
import numpy as np
import ribs
import rig
from frame import HIGH, LOW
from geometry import rx
from OCP.BRepBuilderAPI import BRepBuilderAPI_Copy

DATA = Path(__file__).resolve().parents[1] / "data"
SEATS = json.loads((DATA / "cut_transforms.json").read_text(encoding="utf-8"))
NEW_TOE = ("M11P", "M12P", "M16P", "M20P")
HEAD_NAMES = {
    "H01": "顱骨開窗框",
    "H02": "固定頸架",
    "H03": "眼窩座環",
    "H04": "側座環",
    "H05": "底座螺栓 M3×12",
    "H06": "上座螺栓 M3×10",
}


def one(s):
    # Make repeated shapes (notably screw stock) independent XCAF products.
    # Otherwise some STEP readers return the last label for every occurrence.
    if len(s.solids()) != 1:
        raise ValueError(f"Expected a single solid for {s.label}")
    obj = b.Solid(BRepBuilderAPI_Copy(s.solids()[0].wrapped, True, False).Shape())
    obj.label, obj.color = s.label, s.color
    return obj


def locate(item, s):
    t = np.array(item["T"], dtype=float)
    if np.linalg.det(t[:3, :3]) < 0:
        s = b.mirror(s, about=b.Plane.XY)
        t[:3, 2] *= -1
    return (core.axes(t) * s).solids()[0]


def replace_plates(m):
    masters = {}
    for name, item in SEATS.items():
        if name not in m.parts:
            continue
        key = item["key"]
        proto = m.catalog[key][1]
        md, previous = m.parts[name]
        placed = locate(item, proto)
        if (
            np.linalg.norm(np.array(list(placed.center())) - list(previous.center()))
            > 0.002
        ):
            raise ValueError(f"Check the stock datum for {name}")
        if key not in masters:
            masters[key] = ribs.reinforce(key, proto)
        updated = locate(item, masters[key])
        updated.label = name
        updated.color = b.Color(0.86, 0.47, 0.17)
        md = dict(
            md,
            code=key + "_Rev2",
            gram=md["gram"] * updated.volume / previous.volume,
            vol=updated.volume,
            com=list(updated.center()),
            notes="R2 整料留肋。" + md["notes"],
        )
        m.parts[name] = (md, updated)


def replace_toes(m, both):
    original = [s for md, s in m.parts.values() if md["zone"] == "Foot"]
    left = foot_parts.assembly(original)
    for prefix in ["", "X_"] if both else [""]:
        saved = {obj.label: m.parts.pop(prefix + obj.label) for obj in original}
        for part in left.children:
            k = part.label
            oldid = k[:-1] if k in NEW_TOE else k
            md = saved[oldid][0].copy()
            name = prefix + k
            if prefix:
                shape = b.mirror(part, about=b.Plane.YZ).solids()[0]
                shape.label, shape.color = name, part.color
                md["mirror"] = k
            else:
                shape = part
            if k in NEW_TOE:
                md.update(
                    code=name,
                    gram=shape.volume * core.density[md["material"]],
                    notes="P2 四連桿與前掌數位試裝。請按本版幾何重核間隙。",
                )
            md.update(id=name, vol=shape.volume, com=list(shape.center()))
            m.parts[name] = (md, shape)
    m.screws = [d for d in m.screws if d["id"] in m.parts]
    # The output flange and four retained countersunk screws have a new clock angle.
    a0 = foot_parts.pin_locations(0, *foot_parts.B03_TOE)[2]
    front, rear, phase = foot_parts.pin_locations(0)
    phi = phase - (a0 + 30.0)
    axis = np.array([0.0, 3.0, 39.0])
    for d in m.screws:
        pin = d["id"].removeprefix("X_")
        if pin in ("M13H", "M13F"):
            d["seat"] = np.r_[d["seat"][0], rear if pin == "M13H" else front]
        if d["id"].removeprefix("X_").startswith("M11_B"):
            d["seat"] = axis + rx(phi) @ (np.asarray(d["seat"]) - axis)
        if d["into"].removeprefix("X_") in ("M11", "M12", "M16", "M20"):
            d["into"] += "P"


def add_head(m):
    for s in head.build().children:
        k = s.label
        group = k[:3]
        fast = group in ("H05", "H06")
        density = 0.00790 if fast else 0.00270
        md = dict(
            id=k,
            owner="BASE",
            code=k.rsplit("_", 1)[0] if fast else k,
            name=HEAD_NAMES[group],
            process="標準件" if fast else "曲面或車銑評估",
            material="SS" if fast else "Al",
            vol=s.volume,
            gram=s.volume * density,
            com=list(s.center()),
            role="fastener" if fast else "part",
            zone="Head",
            notes="固定式 H01。螺紋、止退、接頭與有效牙深待驗。",
        )
        m.parts[k] = (md, s)
        if fast:
            up = group == "H06"
            x, y = (HIGH if up else LOW)[int(k[-1]) - 1]
            m.screws.append(
                dict(
                    id=k,
                    type="M3x10" if up else "M3x12",
                    owner="BASE",
                    seat=[x, y, 1510 if up else 1411],
                    head_dir=[0, 0, -1 if up else 1],
                    grip=6,
                    engage=4 if up else 6,
                    limit=None,
                    margin=None,
                    into="H01_Cranium" if up else "C04",
                    notes="名義包絡。有效螺紋深度未定。",
                )
            )


def model(target):
    if target == "head":
        m = core.Model()
    elif target == "arm":
        m = make.assembly("left", wire=True)
        rig.stamp(m, "LeftArm")
        replace_plates(m)
    elif target == "foot":
        m = rig.build("Sole")
        replace_toes(m, False)
    elif target in ("body", "full"):
        m = rig.build("Bilateral", True)
        if len(m.parts) != 1454:
            raise ValueError("B03 baseline does not match this revision")
        replace_plates(m)
        replace_toes(m, True)
    else:
        raise ValueError(target)
    if target in ("head", "full"):
        add_head(m)
    return m


def assembly(m, target):
    items = []
    for name, (md, s) in m.parts.items():
        if s.label != md["id"] or name != s.label:
            raise ValueError(f"Label mismatch {name}: {s.label}")
        items.append(one(s))
    expected = {"head": 14, "foot": 47, "body": 1452, "full": 1466}
    if len(items) != expected.get(target, len(items)):
        raise ValueError(f"{target}: unexpected part count {len(items)}")
    return b.Compound(children=items, label="ASTER_" + target.upper())
