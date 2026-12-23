# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: MIT
"""Forward simulation with six unactuated root coordinates and discrete sole contacts.
The input tape provides only reference positions and torques, not ground reactions.
The root is initialized once, without velocities. Contact reactions are read from Newton.
"""

import hashlib
import json
import math
import os
import time
from pathlib import Path
from xml.etree import ElementTree as et

import newton as nt
import numpy as np
import warp as wp


def p2_gain(x):
    a = math.radians(17) - x
    y = -93.0 - 31 * math.sin(a)
    z = 24.5 + 31 * math.cos(a)
    dy = 3 - y
    dz = 39 - z
    d = math.hypot(dy, dz)
    c = (d * d + 102.25**2 - 8.5**2) / (2 * d * 102.25)
    if not -1.0 < c < 1.0:
        return 0.0
    s = math.sqrt(1 - c * c)
    v = (dy * c - dz * s) / d
    w = (dz * c + dy * s) / d
    return abs(((y + 93) * w - (z - 24.5) * v) / ((y - 3) * w - (z - 39) * v))


def controller():
    jl = np.array([640.0, 390.0, 150.0, 560.0, 895.0, 550.0, 39.0])
    dl = np.array([18.0, 12.0, 3.4, 10.0, 22.0, 13.0, 0.52])
    g = np.array([0.3, 0.65, 0.31, 0.275, 0.094, 0.045, 1011.0, 0.003, 33.02, 34.0])
    wn = np.array([39.0, 44.0, 52.0, 48.0, 48.0, 50.0, 22.0, 43.0, 24.0, 24.0])
    return np.r_[jl, jl, g * wn**2], np.r_[dl, dl, g * wn * 1.70]


def clip(u, x, capacity, mat, j, cap, rpm_ratio, work, free):
    a, b, c, d = mat.flatten()
    det = a * d - b * c
    alpha, beta = u[j : j + 2]
    v, w = x[j : j + 2]
    f0 = (d * alpha - c * beta) * 1000.0 / det
    f1 = (a * beta - b * alpha) * 1000.0 / det
    n0 = (a * v + b * w) * rpm_ratio
    n1 = (c * v + d * w) * rpm_ratio
    p = f0
    q = f1
    f0 = max(-cap, min(cap, f0))
    f1 = max(-cap, min(cap, f1))
    if n0 * f0 > 0:
        f0 *= min(1.0, max(0.0, (free - abs(n0)) / (free - work)))
    if n1 * f1 > 0:
        f1 *= min(1.0, max(0.0, (free - abs(n1)) / (free - work)))
    u[j] = 0.001 * (a * f0 + c * f1)
    u[j + 1] = 0.001 * (b * f0 + d * f1)
    return [n0, n1, f0, f1, p, q]


def foot_proxy(a, rows, step_mm=0.0):
    if not rows:
        return
    # Original pressure pads at z=0. Actual M20 span y=-157...-91.25 with pivot at -93 mm.
    # Test an alternate discretisation using samples close to the proximal and distal edge.
    for body in a.findall(".//body"):
        key = body.get("name")
        if key not in ("Toe", "rt_Toe"):
            continue
        for shape in list(body.findall("geom")):
            body.remove(shape)
        for j, y in enumerate(rows):
            if not -153 <= y <= -94.5:
                raise ValueError("pad sample outside CAD patch")
            for side in (-1, 1):
                lift = step_mm * 0.001 if y < -110 else 0.0
                et.SubElement(
                    body,
                    "geom",
                    type="sphere",
                    pos=f"{side * 0.030} {(93 + y) * 0.001} {-0.02175 + lift / 2}",
                    size=str(0.00275 - lift / 2),
                    friction=".85 .003 .0001",
                    condim="3",
                    contype="2",
                    conaffinity="1",
                    solref=".006 1",
                )


def trial(
    where,
    dev,
    tag,
    sub=4,
    mu=0.85,
    ke=74000.0,
    kd=166.0,
    kf=4400.0,
    sec=6.0,
    debug=False,
    save=True,
    ks=1.0,
    ds=1.0,
    delt=0.0,
    suffix="",
    delay=0,
    scale=1.0,
    trim=0.0,
    offset=0.0,
    toe_rows=None,
    toe_k=1.0,
    toe_d=1.0,
    toe_s=1.0,
    toe_ratio=1.0,
    cop_g=0.0,
    cop_d=0.0,
    split=0.0,
    trim0=0.0,
    step_mm=0.0,
):
    where = Path(where)
    wp.init()
    wp.set_device(dev)
    path = where / ("free_" + tag + ".npz")
    xml = where / ("body_" + tag + ".xml")
    d = dict(np.load(path, allow_pickle=False))
    t = d["t"]
    r = d["q"]
    v = d["v"]
    N = min(len(r), int(round(sec * 500)) + 1)
    a = et.parse(xml).getroot()
    z = a.find("worldbody")
    z.remove(z.find("geom"))
    foot_proxy(a, toe_rows, step_mm)
    b = nt.ModelBuilder()
    b.add_mjcf(
        et.tostring(a, encoding="unicode"),
        enable_self_collisions=False,
        parse_visuals=False,
        parse_sites=False,
        ignore_inertial_definitions=False,
    )
    b.add_ground_plane()
    nj = len(d["names"]) - 1
    nb = nj + 1
    assert (
        nj in (24, 31)
        and len(b.joint_q) == nj + 7
        and len(b.joint_qd) == nj + 6
        and [s.split("/")[-1] for s in b.body_label] == list(d["names"])
    )
    nrows = len(toe_rows) if toe_rows else 1
    assert (
        sorted(b.shape_body)
        == [-1] + [6] * 4 + [7] * 2 * nrows + [13] * 4 + [14] * 2 * nrows
    )
    for k in range(b.shape_count):
        weight = toe_s if b.shape_body[k] in [7, 14] else 1.0
        b.shape_material_ke[k] = ke * weight
        b.shape_material_kd[k] = kd * weight
        b.shape_material_kf[k] = kf * weight
        b.shape_material_mu[k] = mu
    m = b.finalize(device=dev)
    state = m.state()
    nxt = m.state()
    c = m.control()
    pipe = nt.CollisionPipeline(m)
    contacts = pipe.contacts()
    sim = nt.solvers.SolverFeatherstone(m, angular_damping=0.0)
    assert np.max(abs(m.joint_armature.numpy()[6:] - d["armature"])) < 0.001
    # Start in free static stance, flat undeformed soles. No motion of the root is prescribed.
    q = r[0].copy()
    q[3:7] = [0.0, 0.0, 0.0, 1.0]
    q[2] += delt
    state.joint_q.assign(q.astype("f"))
    state.joint_qd.zero_()
    nt.eval_fk(m, state.joint_q, state.joint_qd, state)
    dt = 0.002
    before = time.time()
    ft = np.zeros(nj + 6, dtype="f")
    K, P = controller()
    K[:14] *= ks
    P[:14] *= ds
    K[[6, 13]] *= toe_k
    P[[6, 13]] *= toe_d
    if nj == 31:
        K = np.r_[K, K[17:24].copy()]
        P = np.r_[P, P[17:24].copy()]
        for k, w0 in [(27, 22.0), (29, 24.0), (30, 24.0)]:
            K[k] = d["armature"][k] * w0 * w0
            P[k] = d["armature"][k] * w0 * 1.7
    if "elbow_spec" in d:
        K[20] = d["armature"][20] * 22.0**2
        P[20] = d["armature"][20] * 22.0 * 1.7
    xi = np.empty((N, nj + 7))
    vi = np.empty((N, nj + 6))
    ee = np.empty((N, nj))
    applied = np.empty_like(ee)
    wheel = np.empty((N, 24 if nj == 31 else 18))
    p2 = tag.startswith(("flatp", "rise5p", "rise10p"))
    toe_drive = np.zeros((N, 6))
    graphs = None
    if dev.startswith("cuda") and not sub % 2 and not os.environ.get("ASTER_NO_GRAPH"):
        # Capture only the repeated dynamics and copy telemetry on the device.
        # Initialization is repeated AFTER warmup and BEFORE the measured segment.
        totals = wp.zeros((sub * nb,), dtype=wp.spatial_vector, device=dev)
        counts = wp.zeros((sub,), dtype=wp.int32, device=dev)

        def cycle():
            for a0 in range(sub):
                h0, h1 = (state, nxt) if a0 % 2 == 0 else (nxt, state)
                h0.clear_forces()
                pipe.collide(h0, contacts)
                sim.step(h0, h1, c, contacts, dt / sub)
                wp.copy(totals, sim.body_f_ext, dest_offset=a0 * nb, count=nb)
                wp.copy(counts, contacts.rigid_contact_count, dest_offset=a0, count=1)

        cycle()
        wp.synchronize()
        with wp.ScopedCapture(device=dev) as capture:
            cycle()
        graphs = capture.graph
        state.joint_q.assign(q.astype("f"))
        state.joint_qd.zero_()
        nt.eval_fk(m, state.joint_q, state.joint_qd, state)
        wp.synchronize()
    bodies = np.zeros((N, nb, 7), dtype="f")
    pads = np.zeros((N, 4, 6))
    peak = 0.0
    stop = ""
    contacts_n = np.zeros(N)
    for i in range(N):
        x = state.joint_q.numpy().astype(float)
        u = state.joint_qd.numpy().astype(float)
        j = max(0, i - delay)
        if not np.all(np.isfinite(x)) or not np.all(np.isfinite(u)):
            raise ArithmeticError("nonfinite")
        xi[i] = x
        vi[i] = u
        bodies[i] = state.body_q.numpy()
        delta = r[j, 7:] - x[7:]
        cmd = d["u"][j] + K * delta + P * (v[j, 6:] - u[6:])
        # Symmetric shoe load-distribution term. Reduces toe pad preload at the reference.
        cmd[[6, 13]] += trim
        cmd[[4, 11]] += offset
        shift = cop_g * (r[j, 1] - x[1]) + cop_d * (v[j, 1] - u[1])
        cmd[[4, 11]] += shift
        cmd[[6, 13]] -= shift * split + trim0
        ee[i] = cmd
        cap = d["cap"][j] * scale
        cap[[6, 13]] *= toe_ratio
        if p2:
            assert toe_ratio == 1.0
            for side, ind in enumerate([6, 13]):
                gain = p2_gain(x[7 + ind])
                speed = gain * u[6 + ind] * 60 / (2 * math.pi)
                cap[ind] = 0.7 * 1.60 * 0.88 * gain * scale
                if speed * cmd[ind] > 0:
                    cap[ind] *= min(1.0, max(0.0, (300.0 - abs(speed)) / 222.0))
                toe_drive[i, side * 3 : side * 3 + 3] = [gain, speed, cap[ind]]
        T = np.clip(cmd, -cap, cap)
        for jj, beg in enumerate([4, 11, 22]):
            isarm = jj == 2
            wheel[i, 6 * jj : 6 * jj + 6] = clip(
                T,
                u[6:],
                cap,
                d["Wj"][j] if isarm else d["J"][j],
                beg,
                (186.66815 if isarm else 993.89938) * scale,
                30.0 if isarm else 15.0,
                72.0 if isarm else 78.0,
                80.0 if isarm else 300.0,
            )
        vel = u[6 + 20] * d["slew"][j] * (60.0 / 1.5 * 55 / 15)
        free, work = (
            (d["elbow_spec"][2], d["elbow_spec"][-1])
            if "elbow_spec" in d
            else (87.0, 80.0)
        )
        if vel * T[20] > 0.0:
            T[20] *= min(1.0, max(0.0, (free - abs(vel)) / (free - work)))
        if nj == 31:
            wheel[i, 18:] = clip(
                T, u[6:], cap, d["Rj"][j], 29, 186.66815 * scale, 30.0, 72.0, 80.0
            )
            velR = u[6 + 27] * d["rslew"][j] * (60.0 / 1.5 * 55 / 15)
            if velR * T[27] > 0.0:
                T[27] *= min(1.0, max(0.0, (87.0 - abs(velR)) / 7.0))
        applied[i] = T
        ft[6:] = T - d["drag"] * u[6:]
        # first six entries stay zero for every substep
        c.joint_f.assign(ft)
        if debug and i % 200 == 0:
            print(
                i,
                round(t[i], 3),
                "root",
                x[:7].round(4),
                "max err",
                round(float(abs(delta).max() / math.pi * 180), 3),
                "gr",
                round(pads[max(0, i - 1), :, 2].sum(), 1),
                flush=True,
            )
        if p2 and (
            min(x[13], x[20]) < math.radians(-4.0)
            or max(x[13], x[20]) > math.radians(15.0)
        ):
            stop = "cartridge_range"
            break
        if (
            x[2] < 0.74
            or abs(x[6]) < 0.88
            or max(abs(u)) > 200
            or max(abs(delta)) > 0.57
        ):
            stop = "loss_of_tracking"
            break
        if i == N - 1:
            pads[i] = pads[max(i - 1, 0)]
            contacts_n[i] = contacts_n[max(i - 1, 0)]
            break
        if graphs is not None:
            wp.capture_launch(graphs)
            data = totals.numpy().reshape(sub, nb, 6)
            pads[i] = data[:, [6, 7, 13, 14], :].mean(0)
            contacts_n[i] = float(counts.numpy().mean())
            peak = max(peak, float(data[:, :, 2].sum(1).max()))
            continue
        for _ in range(sub):
            state.clear_forces()
            pipe.collide(state, contacts)
            sim.step(state, nxt, c, contacts, dt / sub)
            f = sim.body_f_ext.numpy()
            pads[i] += f[[6, 7, 13, 14]] / sub
            peak = max(peak, float(f[:, 2].sum()))
            contacts_n[i] += float(contacts.rigid_contact_count.numpy()[0]) / sub
            state, nxt = nxt, state
    sl = slice(0, i + 1)
    xx = xi[sl]
    bdy = bodies[sl]
    errors = np.linalg.norm(xx[:, :3] - r[sl, :3], axis=1)
    maxrot = np.max(np.arccos(np.clip(np.abs(xx[:, 6]), 0.0, 1.0))) * 360.0 / math.pi
    drift = np.linalg.norm((bdy[:, [6, 13], :2] - bdy[0, [6, 13], :2]), axis=-1).max()
    result = dict(
        device=dev,
        label=str(wp.get_device(dev).name),
        newton=nt.__version__,
        warp=wp.__version__,
        profile=tag,
        substeps=sub,
        controls=i + 1,
        seconds=float(t[i] - t[0]),
        last_song_s=float(t[i]),
        mu=mu,
        ke=ke,
        kd=kd,
        kf=kf,
        dt=dt,
        kp_scale=ks,
        kd_scale=ds,
        delay_ms=delay * 2,
        scale=scale,
        trim=trim,
        offset=offset,
        reason=stop,
        mass_kg=float(m.body_mass.numpy().sum()),
        joints=nj,
        free_dofs=6,
        root_input_max=float(abs(ft[:6]).max()),
        resets=0,
        contact_shapes=b.shape_count - 1,
        toe_rows=toe_rows,
        toe_stiffness_scale=toe_s,
        toe_k=toe_k,
        toe_d=toe_d,
        initial_offset=delt,
        toe_ratio=toe_ratio,
        cop_g=cop_g,
        cop_d=cop_d,
        split=split,
        trim0=trim0,
        step_mm=step_mm,
        geometric_p2=p2,
        graph=graphs is not None,
        peak_toe_rpm=float(np.max(np.abs(toe_drive[sl][:, [1, 4]]))),
        max_root_position_mm=float(errors.max() * 1e3),
        max_rotation_deg=float(maxrot),
        foot_excursion_mm=float(drift * 1e3),
        error_deg=float(np.max(np.abs(xx[:, 7:] - r[sl, 7:])) * 180 / math.pi),
        saturated=int(np.sum(np.any(abs(applied[sl] - ee[sl]) > 0.0002, axis=1))),
        rpm_max=float(np.max(abs(wheel[sl][:, [0, 1, 6, 7]]))),
        peak_vertical_N=peak,
        elapsed=time.time() - before,
        xml_sha256=hashlib.sha256(xml.read_bytes()).hexdigest(),
        plan_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
    )
    if save:
        out = where / ("forward_" + tag + suffix)
        np.savez_compressed(
            out.with_suffix(".npz"),
            t=t[sl],
            q=xx,
            v=vi[sl],
            u=applied[sl],
            req=ee[sl],
            wheel=wheel[sl],
            body=bdy,
            forces=pads[sl],
            ncontact=contacts_n[sl],
            toe=toe_drive[sl],
        )
        out.with_suffix(".json").write_text(json.dumps(result, indent=1))
    print(
        "done",
        tag,
        round(result["seconds"], 3),
        stop,
        "rot",
        round(maxrot, 3),
        "mm",
        round(errors.max() * 1000, 2),
        "sat",
        result["saturated"],
        "rpm",
        round(result["rpm_max"], 2),
        "joint",
        round(result["error_deg"], 3),
        "effort",
        round(time.time() - before, 1),
        flush=True,
    )
    return result
