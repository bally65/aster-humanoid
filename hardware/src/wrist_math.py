# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""Two parallel linear drives. All vectors have F components except APP and B (G neutral).
Q6 rotates about the common G-y spindle and Q7 about the transported G-x pin."""

import math

import numpy as np

RAD = math.pi / 180.0


# forearm F expressed in the palm frame = R_y(-8.25)
def RY(t):
    c = math.cos(t * RAD)
    s = math.sin(t * RAD)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def RX(t):
    c = math.cos(t * RAD)
    s = math.sin(t * RAD)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


X, Y, Z = np.eye(3)
u = lambda x: x / np.linalg.norm(x)
# base parameters: bell arm X, half-span, ball height, slide X, slide half-span, rod length.
DEFAULT = np.array([13.65, 13.35, -5.0, 14.6, 13.40, 45.0])
FL = RY(8.25)


def remote(beta, alpha, design=DEFAULT):
    x, y, z, c, h, r = design
    A = FL @ RY(beta)
    R = A @ RX(alpha)
    ref = np.array([[x, -y, z], [x, y, z]])
    p = ref @ R.T  # Palm ball centres F
    d = np.array([[c, -h], [c, h]]) - p[:, :2]
    w = np.sqrt(r * r - np.sum(d * d, 1))
    hi = p[:, 2] + w
    U = p + np.c_[d, w]
    N = (U - p) / r
    # h' = n . (axis x p) / n_z
    J = np.cross(p, N) @ np.array([Y, A[:, 0]]).T / N[:, 2, None]
    return p, U, N, J


def projectload(q, tau, design=DEFAULT):
    p, U, N, J = remote(*q, design)
    axial = np.linalg.solve(J.T, 1000 * np.array(tau))
    return axial, axial / N[:, 2], J


def rod_frame(a, b, axis1=Y, axis2=Y):
    z = u(a - b)
    y = axis1 + axis2
    y = u(y - z * (y @ z))
    x = np.cross(y, z)
    return np.column_stack((x, y, z))


def sensor(q, design=DEFAULT):
    p, M, N, J = remote(*q, design)
    V = FL @ RY(q[0]) @ RX(q[1]) @ Y
    ar = np.stack([rod_frame(m, a, Y, V) for m, a in zip(M, p)])
    return np.degrees(np.arccos(np.clip(ar[:, :, 1] @ np.stack([Y, V]).T, -1.0, 1.0)))


# 12 V NFP-GM20-180-EN 156:1. Ratings are design inputs pending supplier confirmation.
WX = 2.75
WY = 11.60
GUIDE_X = -5.70
RAILS = (6.60, 16.60)
ROD = 45.0
ARC = (1, -1)
YM = 13.35
STEPW = 2.0
GEAR = 156.0
NOM = 4.0 * 0.0980665
WMAX = 0.325
RATING_RPM = 72.0
MUW = 0.38
SLIDE = 0.80
LINK = 0.97
LOSS = 0.026
MAXLOAD = 2 * math.pi * (WMAX - LOSS) * MUW * 1000 / STEPW * SLIDE * LINK
COL = 20.1
B_W = 3.70


def transfer(beta, alpha, side):
    A = FL @ RY(beta)
    R = A @ RX(alpha)
    p, M, N, J = remote(beta, alpha)
    ix = int(side > 0)
    y = R[:, 1]
    return p[ix], M[ix], rod_frame(M[ix], p[ix], Y, y)


def wrist_frames(a, b):
    out = {"W": FL @ RY(a) @ FL.T, "H": FL @ RY(a) @ RX(b) @ FL.T}
    return out
