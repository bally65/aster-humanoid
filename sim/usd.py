# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: MIT
"""Open the saved USD layers, rebuild physics in Newton, verify signs of all recorded axes
at both engineering limits. This check does NOT launch Omniverse or Isaac Sim.
"""

import json
import math
from pathlib import Path

import newton as nt
import numpy as np
import warp as wp
from pxr import Gf, Usd, UsdGeom, UsdPhysics
from scipy.spatial.transform import Rotation as R


def check(root, device="cpu"):
    root = Path(root).resolve()
    wp.init()
    wp.set_device(device)
    body = {q["id"]: q for q in json.loads((root / "registration.json").read_text())}
    full = len(body) == 32
    size = 1452 if full else 1454
    b0 = len(body)
    nc = 24 if full else 12
    shapes = {}
    for k in ["Articulation.usda", "IsaacScene.usda"]:
        u = Usd.Stage.Open(str(root / k))
        assert u and u.GetDefaultPrim() and not u.GetCompositionErrors()
        assert (
            UsdGeom.GetStageUpAxis(u) == "Z"
            and abs(UsdGeom.GetStageMetersPerUnit(u) - 1.0) < 1e-8
        )
        ids = [
            p.GetAttribute("aster:id").Get()
            for p in u.Traverse()
            if p.IsA(UsdGeom.Mesh)
        ]
        assert len(ids) == len(set(ids)) == 1452
        items = list(u.Traverse())
        n = sum(p.IsA(UsdGeom.Mesh) for p in items)
        rigid = sum(p.HasAPI(UsdPhysics.RigidBodyAPI) for p in items)
        collision = sum(p.HasAPI(UsdPhysics.CollisionAPI) for p in items)
        joints = [
            UsdPhysics.RevoluteJoint(p)
            for p in items
            if p.IsA(UsdPhysics.RevoluteJoint)
        ]
        assert (
            n == size
            and (rigid, len(joints), collision)
            == (
                {
                    "Articulation.usda": (b0, b0 - 1, nc),
                    "IsaacScene.usda": (b0, b0 - 1, nc + 1),
                }[k]
            )
        ), (n, rigid, len(joints), collision)
        shapes[k] = dict(meshes=n, links=rigid, joints=len(joints), contacts=collision)
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    errors = []
    for jt in joints:
        p = u.GetPrimAtPath(jt.GetBody0Rel().GetTargets()[0])
        q = u.GetPrimAtPath(jt.GetBody1Rel().GetTargets()[0])
        v0 = cache.GetLocalToWorldTransform(p).Transform(
            Gf.Vec3d(jt.GetLocalPos0Attr().Get())
        )
        v1 = cache.GetLocalToWorldTransform(q).Transform(
            Gf.Vec3d(jt.GetLocalPos1Attr().Get())
        )
        errors.append(float((v0 - v1).GetLength()))
    assert max(errors) < 1.0e-6
    b = nt.ModelBuilder()
    b.add_usd(
        str(root / "Articulation.usda"),
        enable_self_collisions=False,
        load_visual_shapes=False,
        load_static_visual_shapes=False,
        skip_mesh_approximation=True,
    )
    m = b.finalize(device=device)
    d = m.state()
    print(
        "import",
        b.body_count,
        len(b.joint_q),
        b.shape_count,
        "kg",
        sum(b.body_mass),
        "anchors",
        max(errors),
    )
    assert (
        b.body_count == b0
        and len(b.joint_q) == b0 + 6
        and abs(sum(b.body_mass) - sum(q["kg"] for q in body.values())) < 0.0002
    )
    assert abs(sum(b.body_mass) - (34.57702 if full else 34.42375863)) < 0.0003
    entries = {k.split("/")[-1]: i for i, k in enumerate(b.body_label)}
    a0 = m.joint_q.numpy().copy()
    zz = []
    assert np.max(abs(a0[7:])) < 1e-5
    for jt in joints:
        child = str(jt.GetPrim().GetName())[1:]
        ix = entries[child]
        base = body[child]
        ref = np.array(base["R"])
        axis = np.array(base["axis"])
        j = [k.split("/")[-1] for k in b.joint_label].index("j" + child)
        offset = b.joint_q_start[j]
        for a in [0.0, jt.GetLowerLimitAttr().Get(), jt.GetUpperLimitAttr().Get()]:
            test = a0.copy()
            test[offset] = math.radians(a)
            d.joint_q.assign(test)
            nt.eval_fk(m, d.joint_q, d.joint_qd, d)
            v = d.body_q.numpy()[ix].astype(float)
            target = R.from_rotvec(axis * math.radians(a)).as_matrix() @ ref
            err = float(np.max(abs(R.from_quat(v[3:]).as_matrix() - target)))
            dist = float(np.linalg.norm(v[:3] - base["pos"]))
            zz.append([child, a, err, dist])
    print("worst", max(zz, key=lambda x: x[2]), max(zz, key=lambda x: x[3]))
    assert max(e[2] for e in zz) < 0.00005 and max(e[3] for e in zz) < 0.00001
    report = dict(
        variants=shapes,
        device=device,
        engine=nt.__version__,
        hinge_tests=zz,
        anchor_error_m=max(errors),
        mass_kg=sum(map(float, b.body_mass)),
    )
    return report


def export(assembly, root):
    """Create the neutral, named mechanical layer from the local, untextured ASTER GLB."""
    import csv
    import shutil

    from pxr import Sdf, Tf, Vt

    src = Path(__file__).resolve().parents[1] / "hardware" / "usd"
    root.mkdir(parents=True, exist_ok=False)
    raw = (assembly / "model.glb").read_bytes()
    length = int.from_bytes(raw[12:16], "little")
    meta = json.loads(raw[20 : 20 + length])
    if meta["asset"]["generator"] != "ASTER mechanical preview":
        raise ValueError("Use the unmodified output of tools/mesh.py")
    with (assembly / "parts.csv").open(encoding="utf-8-sig", newline="") as f:
        rows = {row["id"]: row for row in csv.DictReader(f)}

    def arr(i):
        acc = meta["accessors"][i]
        view = meta["bufferViews"][acc["bufferView"]]
        t = {5126: "<f4", 5123: "<u2", 5125: "<u4"}[acc["componentType"]]
        a = np.frombuffer(
            raw,
            dtype=t,
            count=view["byteLength"] // np.dtype(t).itemsize,
            offset=28 + length + view["byteOffset"],
        )
        if acc["type"] == "VEC3":
            return np.ascontiguousarray(
                a.reshape(-1, 3)[:, [0, 2, 1]] * np.array([1, -1, 1], dtype="f")
            )
        return a.astype(np.int32)

    stage = Usd.Stage.CreateNew(str(root / "Mechanism.usdc"))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/B03").GetPrim())
    groups = sorted({q["owner"] for q in rows.values() if q["zone"] != "Head"})
    if len(groups) != 102:
        raise ValueError("Unexpected R2 frame count")
    for key in groups:
        UsdGeom.Xform.Define(stage, "/B03/" + key)
    seen = set()
    for node in meta["nodes"]:
        name = node["name"]
        row = rows[name]
        if row["zone"] == "Head":
            continue
        group = row["owner"]
        path = "/B03/" + group + "/" + Tf.MakeValidIdentifier(name)
        if path in seen:
            raise ValueError(name)
        seen.add(path)
        mesh = UsdGeom.Mesh.Define(stage, path)
        q = meta["meshes"][node["mesh"]]["primitives"][0]
        xyz = arr(q["attributes"]["POSITION"])
        normals = arr(q["attributes"]["NORMAL"])
        indices = arr(q["indices"])
        mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(xyz))
        mesh.CreateFaceVertexCountsAttr(
            Vt.IntArray.FromNumpy(np.full(len(indices) // 3, 3, dtype=np.int32))
        )
        mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(indices))
        mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(normals))
        mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
        rgb = meta["materials"][q["material"]]["pbrMetallicRoughness"][
            "baseColorFactor"
        ][:3]
        mesh.CreateDisplayColorAttr([Gf.Vec3f(*rgb)])
        mesh.GetPrim().CreateAttribute("aster:id", Sdf.ValueTypeNames.String).Set(name)
    if len(seen) != 1452:
        raise ValueError("Wrong number of R2 meshes")
    stage.GetRootLayer().Save()
    for name in ("Articulation.usda", "IsaacScene.usda", "registration.json"):
        shutil.copyfile(src / name, root / name)


if __name__ == "__main__":
    import argparse

    if not __debug__:
        raise SystemExit("Enable assertions")
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("assembly", type=Path)
    p.add_argument("--out", type=Path, default=Path("build/usd"))
    p.add_argument("--device", choices=["cpu", "cuda:0"], default="cpu")
    args = p.parse_args()
    export(args.assembly, args.out)
    report = check(args.out, args.device)
    (args.out / "verification.json").write_text(
        json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
