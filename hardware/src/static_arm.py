# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""Pose-specific inverse dynamics. One payload unit is 1 kg applied at the hand test centre.
Uses generalized power by point-Jacobian differences incl. the slider bodies. All external torques N m."""

import numpy as np
import wrist_math as wr
from digits import fk
from geometry import DEG, WG, E, S, W, Z, at, elbow, v
from lift_params import AXIAL, ROD_EFF
from opposition import REF
from trunk import spin

AXES = [
    "T1 腰轉",
    "T2 腰側彎",
    "T3 胸腰俯仰",
    "J1 肩前抬",
    "J2 肩外展",
    "J3 肱骨旋轉",
    "J4 屈肘",
    "J5 前臂旋轉",
    "J6 腕屈伸",
    "J7 尺橈偏",
]
CHANNELS = AXES[:8] + ["A 前側推桿", "B 後側推桿"]
AUX_W = ["SlideA", "SlideB", "RodA", "RodB", "NutA", "NutB"]
g = 9.80665


def actuate(q, tor):
    # Preserve the joint torques separately. Substitute the two independent screw forces
    # (in N) for J6 and J7 when applying actuator and budget constraints.
    ans = np.array(tor, dtype=float)
    ans[8:] = np.linalg.solve(wr.remote(*q[8:])[3].T, 1.0e3 * ans[8:])
    return ans


def available(q, ratio=0.7, rot=0.0):
    a = caps(q) * ratio
    a[8:] = (
        np.maximum(0.0, ratio * wr.WMAX - wr.LOSS - rot)
        * wr.MAXLOAD
        / (wr.WMAX - wr.LOSS)
    )
    return a


def caps(q):
    return v(
        5,
        20,
        20,
        30,
        5,
        5,
        AXIAL * ROD_EFF * 0.001 * elbow(q[6])[3],
        1.60,
        wr.MAXLOAD,
        wr.MAXLOAD,
    )


def frame(q, curls):
    return wholepose(q[3:], np.r_[q[:3], 0.0, 0.0], curls)


def limit(b, k, cap):
    ok = np.abs(b) < cap + 1e-8
    sg = np.where(np.abs(k) > 1e-8, k, 1.0)
    res = np.maximum(
        0, np.where(ok, np.where(abs(k) > 1e-8, (np.sign(k) * cap - b) / sg, 1e5), 0.0)
    )
    return float(res.min()), int(res.argmin()), res


def reserve_masses():
    return [
        ("SP", 35, S),
        ("SA", 28, S + v(0, 5, -25)),
        ("U", 95, (E + S) / 2),
        ("E", 35, E),
        ("F", 76, (W + E) / 2),
        ("W", 19, W + 25 * Z),
        ("H", 22, at(WG, [0, 0, -60])),
        ("BASE", 530, v(0, -4, 1254)),
        ("LR", 95, v(10, 3, 1150)),
        ("LY", 130, v(0, 0, 1050)),
        ("PI", 290, v(-5, 8, 920)),
    ]


class Inverse:
    def __init__(self, parts, grasp, extra=True, case=None, offset=REF):
        self.curls, self.contact, self.joints = grasp
        self.offset = np.array(offset)
        self.own = list(frame(np.zeros(10), self.curls))
        self.idx = {j: i for i, j in enumerate(self.own)}
        self.m = np.zeros(len(self.own))
        cm = np.zeros((len(self.own), 3))
        data = parts
        items = [(p["owner"], p["gram"], p["com"]) for p in data]
        if extra:
            items += reserve_masses() if case is None else case
        for own, m, c in items:
            ix = self.idx[own]
            self.m[ix] += m * 0.001
            cm[ix] += np.array(c) * m * 0.001
        self.cm = cm / np.maximum(self.m[:, None], 1e-9)
        self.details = items
        self.mass = self.m.sum()

    def world(self, q, hand=None):
        d = frame(q, self.curls)
        a = np.array([d[k] for k in self.own])
        p = (a[:, :3, :3] @ self.cm[:, :, None])[:, :, 0] + a[:, :3, 3]
        ref = at(WG, self.offset if hand is None else hand)
        return 0.001 * p, 0.001 * at(d["H"], ref), (d["H"] @ WG)[:3, :3]

    def gravity(self, q, hand=None, diag=False):
        q = np.asarray(q, dtype=float)
        h = 1e-5
        J = []
        J1 = []
        for i in np.eye(10) * h / DEG:
            a, p, r = self.world(q + i, hand)
            b, s, r = self.world(q - i, hand)
            J.append((a - b) / (2 * h))
            J1.append((p - s) / (2 * h))
        if diag:
            return np.array(J), np.array(J1)
        return g * (np.array(J)[:, :, 2] @ self.m), g * np.array(J1)[:, 2]

    def basic(self, q, offset=None, ratio=0.7):
        b, k = self.gravity(q, offset)
        p, x, r = self.world(q, offset)
        u = caps(q)
        ab = actuate(q, b)
        ak = actuate(q, k)
        nom, j, ls = limit(ab, ak, u)
        work, jj, lc = limit(ab, ak, available(q, ratio))
        return dict(
            b=b,
            kg=k,
            payload_nom=nom,
            motor_b=ab,
            motor_kg=ak,
            nom_axis=CHANNELS[j],
            payload_margin=work,
            axis=CHANNELS[jj],
            j=jj,
            cap=u,
            active=ls,
            worst=lc,
            handCG=x * 1000,
            unit_load=r.T @ Z,
            CG=p.T @ self.m / self.m.sum() * 1000,
        )


def wholepose(a=(0.0,) * 7, t=(0.0,) * 5, curls=None):
    k = spin(t)
    q = fk(a, curls)
    return {**k, **{i: k["BASE"] @ m for i, m in q.items()}}


RET = np.array(
    [1.0, 14.0, 14.0, 1.0, 14.0, 14.0, 1.0, 14.0, 14.0, 1.0, 11.5, 2.0, 1.0, 1.1]
)
DRIVE_K = 0.70
# commanded poses: first three trunk then seven arm angles
CASES = {
    "手臂下垂": [0] * 10,
    "水平直伸・掌側向": [0, 0, 0, 90, 0, 0, 0, 0, 0, 0],
    "水平直伸・掌上轉": [0, 0, 0, 90, 0, 0, 0, 75, 0, 0],
    "肘彎 90°・掌側向": [0, 0, 0, 0, 0, 0, 90, 0, 0, 0],
    "肘彎 90°・掌上轉": [0, 0, 0, 0, 0, 0, 90, 75, 0, 0],
    "舊動作中段": [0, 0, 0, 45, 0, 0, 45, 75, 0, 0],
    "協同抬舉起點": [0, 0, 0, 4, 0, 0, 66, 85, 0, 0],
    "協同抬舉中段": [0, 0, 0, 12.5, 0, 0, 72, 85, 0, 0],
    "協同抬舉終點": [0, 0, 0, 21, 0, 0, 78, 85, 0, 0],
    "水平直伸・85°": [0, 0, 0, 90, 0, 0, 0, 85, 0, 0],
    "肩外展 30°": [0, 0, 0, 0, 30, 0, 0, 0, 0, 0],
    "肩外展 70°": [0, 0, 0, 0, 70, 0, 0, 0, 0, 0],
}
