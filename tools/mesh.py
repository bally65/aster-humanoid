# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: MIT
"""STEP to untextured GLB. Keep the robot part labels and author no external URIs."""

import argparse
import json
import struct
from pathlib import Path

import build123d as b
import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from verify import check, keyed


def triangulate(shape, lin, angle):
    BRepTools.Clean_s(shape.wrapped)
    BRepMesh_IncrementalMesh(shape.wrapped, lin, False, angle, False)
    vertices = []
    faces = []
    exp = TopExp_Explorer(shape.wrapped, TopAbs_FACE)
    while exp.More():
        surface = TopoDS.Face_s(exp.Current())
        exp.Next()
        loc = TopLoc_Location()
        poly = BRep_Tool.Triangulation_s(surface, loc)
        if poly is None or not poly.NbTriangles():
            raise ValueError(f"Unmeshed face on {shape.label}")
        pose = loc.Transformation()
        indices = (
            np.array([e.Get() for e in poly.Triangles()], dtype=np.int32)
            + len(vertices)
            - 1
        )
        faces.append(
            indices[:, [0, 2, 1]]
            if surface.Orientation() == TopAbs_REVERSED
            else indices
        )
        vertices.extend(
            poly.Node(j).Transformed(pose).Coord() for j in range(1, poly.NbNodes() + 1)
        )
    return np.asarray(vertices), np.vstack(faces)


def tessellate(shape, head):
    for lin, ang in [
        (0.055, 0.15) if head else (0.08, 0.22),
        (0.03, 0.15),
        (0.01, 0.12),
        (0.002, 0.09),
    ]:
        try:
            points, faces = triangulate(shape, lin, ang)
            break
        except ValueError as e:
            print(e, lin, ang, flush=True)
    else:
        raise RuntimeError("Triangulation failed: " + shape.label)
    # CAD in mm, +Z up -> glTF in m, +Y up. Proper rotation preserves face winding.
    points = points[:, [0, 2, 1]] * np.array([0.001, 0.001, -0.001])
    a, c, d = points[faces].transpose(1, 0, 2)
    normal = np.cross(c - a, d - a)
    ok = np.linalg.norm(normal, axis=1) > 1e-17
    faces, normal = faces[ok], normal[ok]
    check(len(faces) and np.isfinite(points).all(), f"Bad mesh {shape.label}")
    used, remap = np.unique(faces, return_inverse=True)
    points = points[used]
    faces = remap.reshape(-1, 3)
    normals = np.zeros_like(points)
    for col in faces.T:
        np.add.at(normals, col, normal)
    length = np.linalg.norm(normals, axis=1)
    normals[length < 1.0e-22] = [0.0, 1.0, 0.0]
    normals /= np.linalg.norm(normals, axis=1)[:, None]
    index_type = "<u2" if len(points) < 65536 else "<u4"
    return points.astype("<f4"), normals.astype("<f4"), faces.astype(index_type)


def linear(c):
    x = c / 255
    return x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4


def convert(folder):
    meta = json.loads((folder / "assembly.json").read_text(encoding="utf-8"))
    rows = keyed(folder / "parts.csv")
    step = b.import_step(folder / "model.step")
    check(
        len(rows) == len(step.children)
        and rows.keys() == {x.label for x in step.children},
        "STEP/table IDs differ",
    )
    gltf = {
        "asset": {"version": "2.0", "generator": "ASTER mechanical preview"},
        "scene": 0,
        "scenes": [{"name": "ASTER " + meta["model"], "nodes": []}],
        "nodes": [],
        "materials": [],
        "meshes": [],
        "buffers": [],
        "bufferViews": [],
        "accessors": [],
    }
    blob = bytearray()

    def append(a, target):
        while len(blob) % 4:
            blob.append(0)
        view = len(gltf["bufferViews"])
        gltf["bufferViews"].append(
            dict(buffer=0, byteOffset=len(blob), byteLength=a.nbytes, target=target)
        )
        blob.extend(a.tobytes())
        acc = dict(
            bufferView=view,
            count=len(a),
            type="VEC3" if a.ndim == 2 else "SCALAR",
            componentType={"<f4": 5126, "<u2": 5123, "<u4": 5125}[a.dtype.str],
        )
        if a.ndim == 2:
            acc.update(min=a.min(axis=0).tolist(), max=a.max(axis=0).tolist())
        gltf["accessors"].append(acc)
        return len(gltf["accessors"]) - 1

    mats = {}
    ntri = 0
    for i, s in enumerate(step.children):
        if i and i % 250 == 0:
            print("Converted", i, "parts", flush=True)
        tag = s.label
        row = rows[tag]
        rgb = row["rgb"]
        soft = row["role"] in ("pad", "plug", "cable", "belt", "battery", "clearance")
        key = (rgb, soft)
        if key not in mats:
            mats[key] = len(mats)
            pbr = dict(
                baseColorFactor=[*(linear(x) for x in bytes.fromhex(rgb)), 1.0],
                roughnessFactor=0.65 if soft else 0.37,
                metallicFactor=0.08 if soft else 0.54,
            )
            gltf["materials"].append(
                dict(
                    name=rgb + ("_soft" if soft else ""),
                    pbrMetallicRoughness=pbr,
                    doubleSided=False,
                )
            )
        v, n, f = tessellate(s, row["zone"] == "Head")
        ntri += len(f)
        primitive = dict(
            attributes={"POSITION": append(v, 34962), "NORMAL": append(n, 34962)},
            indices=append(f.ravel(), 34963),
            material=mats[key],
        )
        gltf["meshes"].append(dict(name=tag, primitives=[primitive]))
        gltf["nodes"].append(
            dict(
                name=tag,
                mesh=i,
                extras={k: row[k] for k in ("zone", "owner", "role", "code")},
            )
        )
        gltf["scenes"][0]["nodes"].append(i)
    while len(blob) % 4:
        blob.append(0)
    gltf["buffers"].append(dict(byteLength=len(blob)))
    header = bytearray(
        json.dumps(gltf, allow_nan=False, separators=(",", ":")).encode()
    )
    while len(header) % 4:
        header.append(32)
    with (folder / "model.glb").open("wb") as f:
        f.write(struct.pack("<4sII", b"glTF", 2, 28 + len(header) + len(blob)))
        for kind, chunk in [(b"JSON", header), (b"BIN\x00", blob)]:
            f.write(struct.pack("<I4s", len(chunk), kind))
            f.write(chunk)
    print(meta["model"], len(gltf["nodes"]), "nodes", ntri, "triangles")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path, nargs="+")
    for folder in p.parse_args().folder:
        convert(folder)
