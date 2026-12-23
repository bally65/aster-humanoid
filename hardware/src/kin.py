# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""Left lower limb in B03 global millimetres. Angles are commanded in degrees.
Whole right kinematics use true spatial reflection, so a positive input has the same anatomical meaning."""

import math
from pathlib import Path

import numpy as np
from scipy.optimize import brentq

D = Path(__file__).resolve().parents[1]
from geometry import X, Z, about, mat, rx, ry, rz, unit, v

REFLECT = np.diag([-1.0, 1.0, 1.0, 1.0])
H = v(85, 9, 900)
K = v(87, -2, 547)
A = v(92, 25, 142)
R = v(91, -25.0, 804.0)
V = v(87.0, -4.0, 712.0)
BELT = 360.0
N1 = 28
N2 = 40
PITCH = 5.0
RA = N1 * PITCH / math.tau
RB = N2 * PITCH / math.tau


def beltl(d):
    h = math.asin((RB - RA) / d)
    return 2.0 * d * math.cos(h) + math.pi * (RA + RB) + 2 * h * (RB - RA)


CD = brentq(lambda c: beltl(c) - BELT, 50.0, 180.0)
KDRV = v(67.1, -9.0, K[2] + math.sqrt(CD * CD - 7.0**2))
BELTX = 51.0
# Stationary calf screw axes and heel-ball coordinates are in absolute X,Y at neutral.
SCREW_X = 97.0
SCREW_Y = 30.0
SEP = 23.45
ANKLE_LEAD = 4.0
JOURNAL = 10.0
A_R = 19.3
A_BACK = 22.0
A_Z = -11.6
LINK = 158.0
S_X = 97.0
S_Y = 55.0
S_B = 20.50


def calcankle(p, r):
    a = rx(p)
    g = a @ ry(r)
    e = []
    for sg in (-1, 1):
        f = g @ v(4.9 + sg * A_R, A_BACK, A_Z)
        P = A + f
        u = v(S_X + sg * S_B, S_Y, A[2])
        h = math.sqrt(LINK**2 - np.sum((u[:2] - P[:2]) ** 2))
        U = v(u[0], u[1], P[2] + h)
        N = (U - P) / LINK
        J = np.cross(f, N) @ np.array([X, a[:, 1]]).T / N[2]
        # Both spherical cup axes lie on the transverse axis.
        y0 = sg * X + sg * g[:, 0]
        y = unit(y0 - (N @ y0) * N)
        frame = mat(P, np.column_stack([np.cross(y, N), y, N]))
        e.append((U, P, N, J, frame))
    return e


def transfer(p, r):
    refs = calcankle(p, r)
    return (
        np.array([w[0][2] for w in refs]),
        np.stack([w[3] for w in refs]),
        np.stack([w[2] for w in refs]),
    )


TOE = v(95.0, -93.0, 24.5)
HEEL = v(77.0, 3.0, 39.0)
# Only the intermediate B03 blank uses the first set. Final linkage motion uses P2.
B03_TOE = (19.0, 13.0, 24.0, 96.0)
P2_TOE = (31.0, 8.5, 17.0, 102.25)


def toe(t, params=P2_TOE):
    RTOE, ROUT, TOFF, BCL = params
    A = TOE + rx(TOFF - t) @ (Z * RTOE)
    A[0] = 65.0
    O = HEEL.copy()
    O[0] = 65.0
    d = O - A
    l = np.linalg.norm(d)
    n = d / l
    per = np.cross(X, n)
    s = (l * l + BCL * BCL - ROUT**2) / (2 * l)
    if BCL * BCL <= s * s:
        raise ValueError("toe toggle")
    B = A + s * n + math.sqrt(max(0.0, BCL * BCL - s * s)) * per
    phi = math.degrees(math.atan2(-(B - O)[1], (B - O)[2]))
    h = unit(B - A)
    j0 = h @ np.cross(X, B - O)
    j1 = h @ np.cross(-X, A - TOE)
    return A, B, phi, j1 / j0, mat(A, np.column_stack([X, h, np.cross(X, h)]))


def zeros():
    return np.zeros(7)


def frames(q):
    hp, ab, yaw, k, p, r, t = q
    m = {"PI": mat()}
    m["HL"] = about(H, rx(-hp))
    m["Ab"] = m["HL"] @ about(R, ry(-ab))
    m["Th"] = m["Ab"] @ about(V, rz(yaw))
    m["KP"] = m["Th"] @ about(KDRV, rx(k * N2 / N1))
    m["Sh"] = m["Th"] @ about(K, rx(k))
    m["Ax"] = m["Sh"] @ about(A, rx(p))
    m["Ft"] = m["Ax"] @ about(A, ry(r))
    m["Toe"] = m["Ft"] @ about(TOE, rx(-t))
    ah = calcankle(p, r)
    az = calcankle(0.0, 0.0)
    for i, tag in enumerate("IO"):
        dh = (ah[i][0] - az[i][0])[2]
        m["B" + tag] = m["Sh"] @ mat(dh * Z)
        m["S" + tag] = m["Sh"] @ about(
            v(SCREW_X + (-1 if i == 0 else 1) * SEP, SCREW_Y, 0),
            rz(-360.0 * dh / ANKLE_LEAD),
        )
        m["D" + tag] = m["Sh"] @ ah[i][4] @ np.linalg.inv(az[i][4])
    u = toe(t)
    w = toe(0.0)
    m["TM"] = m["Ft"] @ about(HEEL, rx(u[2] - w[2]))
    m["TL"] = m["Ft"] @ u[4] @ np.linalg.inv(w[4])
    return m


def mirrorpose(a):
    return REFLECT @ a @ REFLECT
