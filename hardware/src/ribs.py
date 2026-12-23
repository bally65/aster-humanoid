# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""Plate revisions preserve the B03 original stock datums, bores and bolt seats.
Ribs are part of the blank, not added bonded overlays. Nominal millimetres.
"""

from foot_parts import b, good, math, np, rect


def pins(R, n, phase, origin=0):
    return [
        (origin + R * math.cos(a), R * math.sin(a))
        for a in np.radians(phase + np.arange(n) * 360 / n)
    ]


def addstock(core, pad, targets):
    for (x, y), R in targets:
        box = pad.bounding_box()
        if (
            x + R < box.min.X
            or x - R > box.max.X
            or y + R < box.min.Y
            or y - R > box.max.Y
        ):
            continue
        pad = pad - (b.Pos(float(x), float(y), 0) * b.Cylinder(R, 90))
    return core + pad


def skin(part, z, sign):
    faces = [f for f in part.faces().filter_by(b.Axis.Z) if f.normal_at().Z * sign > 0]
    face = max(faces, key=lambda f: f.area)
    return b.extrude(face, amount=z, dir=(0, 0, sign))


def reinforce(key, part, depth=None, version="Rev2", width=44.0, low=28.0, sweep=False):
    if key == "L02":
        # Preserve the original front motor seat at z=10 and the underside at y=-74.
        z = 5.5 if depth is None else depth
        # Material at the load-carrying fork. The central opening is kept clear.
        pad = skin(part, z, -1) & rect(-43, 43, -75, -35.0, -z - 0.1, 0.12, 10.0)
        seat = [(k, 5.7) for k in pins(49, 8, 22.5)]
        # Relief for the rear M4 cap bolt. Its axis lies at x=0 z=-8.5.
        pad = pad - (b.Pos(0, -70, -8.5) * b.Rot(90, 0, 0) * b.Cylinder(5.25, 19.0))
        # Bottom M4 tapped holes and edge of the cap remain unaltered.
        part = addstock(part, pad, seat)
    elif key in ("P_L7", "P_R7"):
        z = 4.6 if depth is None else depth
        s = 1.0 if key == "P_L7" else -1.0
        # The shoulder of each countersink remains at the original z=7 plane.
        blank = skin(part, z, 1)
        pad = blank & rect(
            -width,
            width,
            min(s * low, s * 84),
            max(s * low, s * 84),
            6.95,
            7.1 + z,
            11.0,
        )
        # Hip flexion sweeps the outer saddle across the anterior sector.
        if sweep:
            pad = pad - rect(
                -75.0,
                -8.0,
                min(s * -68.0, s * 21.5),
                max(s * -68.0, s * 21.5),
                6.8,
                20.0,
                7.0,
            )
        seat = [(k, 5.8) for k in pins(49, 8, 22.5)] + [
            ((x, 78 * s), 5.9) for x in (-28, -3, 25)
        ]
        part = addstock(part, pad, seat)
    elif key == "S01":
        z = 3.4 if depth is None else depth
        pad = skin(part, z, 1) & rect(-48, 63, -86, -10, 7.95, 8.1 + z, 16.0)
        # Cable passage through the dorsal side of the yoke. Retain the 8 mm original seat.
        pad = pad - (b.Pos(47.0, -62.0, 10.0) * b.Cylinder(12.0, 20.0))
        seat = [(k, 5.5) for k in pins(53, 10, 81, 8)] + [
            ((x, -74), 7.0) for x in (-30, 30)
        ]
        part = addstock(part, pad, seat)
    else:
        raise KeyError(key)
    return good(part, key + "_" + version, "0F827C")
