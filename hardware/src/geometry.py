# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""B03L-3. Coordinates in mm. +X own left, +Y posterior, +Z up. Right handed."""

import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as R

ROOT = Path(__file__).resolve().parents[1]
v = lambda *a: np.array(a, dtype=float)
X, Y, Z = np.eye(3)
unit = lambda a: np.asarray(a) / np.linalg.norm(a)
DEG = math.pi / 180
rx = lambda a: R.from_rotvec(a * DEG * X).as_matrix()
ry = lambda a: R.from_rotvec(a * DEG * Y).as_matrix()
rz = lambda a: R.from_rotvec(a * DEG * Z).as_matrix()
S = v(152, 13, 1354)
E = v(169, 5, 1112)
W = v(213, -29, 882)
S4 = S + 8.0 * Y
U = ry(-5.40)
G = rx(-7.7)
F = G @ ry(-8.25)
I = np.eye(3)


def mat(p=(0, 0, 0), a=I):
    m = np.eye(4)
    m[:3, :3] = a
    m[:3, 3] = p
    return m


def at(m, p):
    return np.asarray(p) @ m[:3, :3].T + m[:3, 3]


def about(p, a):
    return mat(p - a @ p, a)


def fr(p, a):
    return mat(p, a)


WU = fr(E, U)
WF = fr(W, F)
WG = fr(W, G)
SU = at(np.linalg.inv(WU), S)
EF = at(np.linalg.inv(WF), E)
UF = np.linalg.inv(WU) @ WF
# Rotating datum of each drive
y2 = 5.0
z3 = 151.0
y3 = 18.0
z5 = 155.5  # RS05 projected flange; its back is 44.5 upstream
z6 = 46.0
A6 = v(0, 10, 139)
C6 = v(0, 0, z6)
B6 = v(0, 14.8, z6)
import wrist_math as wr
from lift_params import ANGLE, RED, RODL, SC_LEAD, XCR, YMOT, YSC, law


def elbowdef():
    return [RODL, YSC, XCR, ANGLE]


def elbow(q, design=None):
    if design is not None:
        raise ValueError("L3 uses a guided crosshead; check elbow geometry")
    return law(q)


def wrist(q):
    a = A6
    b = C6 + rx(q) @ (B6 - C6)
    return (
        a,
        b,
        np.linalg.norm(a - b),
        np.linalg.norm(np.cross(a - C6, b - C6)) / np.linalg.norm(a - b),
    )


def rodmat(a, b):
    w = unit(b - a)
    u = X
    return mat(a, np.column_stack((u, np.cross(w, u), w)))


def joints(q):
    # joint convention elevation (front), abduction (out), upper yaw, elbow flexion, pronation, palmar flexion, ulnar deviation
    q1, q2, q3, q4, q5, q6, q7 = q[:7]
    d = {"BASE": np.eye(4)}
    d["SP"] = about(S4, rx(-q1))
    d["SA"] = d["SP"] @ about(S, ry(-q2))
    d["U"] = d["SA"] @ about(E + y3 * Y, U @ rz(q3) @ U.T)
    d["E"] = d["U"] @ about(E, U @ rx(-q4) @ U.T)
    d["F"] = d["E"] @ about(W, F @ rz(q5) @ F.T)
    d["W"] = d["F"] @ about(W, G @ ry(q6) @ G.T)
    d["H"] = d["W"] @ about(W, G @ rx(q7) @ G.T)
    a, b, l, _ = elbow(q4)
    a0, b0, l0, _ = elbow(0)
    d["Slide"] = d["U"] @ about(E, I) @ mat(U[:, 2] * (l - l0))
    d["Link"] = d["U"] @ WU @ rodmat(a, b) @ np.linalg.inv(WU @ rodmat(a0, b0))
    # Right-hand screw: theta(screw) = -deltaZ/lead; the small pinion spins oppositely.
    rev = -(l - l0) / SC_LEAD
    d["Power"] = d["U"] @ about(at(WU, [0, YSC, 0]), U @ rz(360.0 * rev) @ U.T)
    d["Pinion"] = d["U"] @ about(at(WU, [0, YMOT, 0]), U @ rz(-360.0 * rev * RED) @ U.T)
    for sg, label in [(-1, "A"), (1, "B")]:
        c1, m1, r1 = wr.transfer(q6, q7, sg)
        c0, m0, r0 = wr.transfer(0.0, 0.0, sg)
        d["Slide" + label] = d["F"] @ mat(F[:, 2] * (m1[2] - m0[2]))
        d["Rod" + label] = d["F"] @ WF @ mat(c1, r1) @ np.linalg.inv(WF @ mat(c0, r0))
        tr = -360.0 * (m1[2] - m0[2]) / wr.STEPW
        d["Nut" + label] = d["F"] @ about(
            at(WF, [wr.WX, wr.WY * sg, 0.0]), F @ rz(tr) @ F.T
        )
    return d
