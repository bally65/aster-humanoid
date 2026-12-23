# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: MIT
"""Build a self-contained neutral mechanical viewer from a verified full assembly."""

from pathlib import Path
import argparse
import csv
import gzip
import base64
import json
import html
import subprocess
import hashlib

D = Path(__file__).resolve().parent


def table(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        return {r["id"]: r for r in csv.DictReader(f)}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("html", type=Path)
    args = p.parse_args()
    folder = args.folder
    info = json.loads((folder / "assembly.json").read_text(encoding="utf-8"))
    check = json.loads((folder / "verification.json").read_text(encoding="utf-8"))
    with (folder / "model.step").open("rb") as f:
        if (
            info["model"] != "full"
            or check.get("sha256") != hashlib.file_digest(f, "sha256").hexdigest()
        ):
            raise ValueError("Verify the full assembly before packaging.")
    db = {"info": info}
    for name in ("parts", "routes", "fasteners"):
        db[name] = table(folder / f"{name}.csv")
    binary = (folder / "model.glb").read_bytes()
    index = json.loads(binary[20 : 20 + int.from_bytes(binary[12:16], "little")])
    if (
        len(index["nodes"]) != len(db["parts"])
        or {q["name"] for q in index["nodes"]} != db["parts"].keys()
    ):
        raise ValueError("GLB instance list is not current.")
    buf = json.dumps(db, ensure_ascii=False, separators=(",", ":")).encode()
    data = base64.b64encode(
        gzip.compress(
            len(buf).to_bytes(4, "little") + buf + binary, compresslevel=6, mtime=0
        )
    ).decode()
    command = "require('esbuild').build({entryPoints:['app.js'],bundle:true,minify:true,format:'iife',write:false}).then(r=>process.stdout.write(r.outputFiles[0].text))"
    src = (
        subprocess.check_output(["node", "-e", command], cwd=D)
        .decode()
        .replace("</script", "<\\/script")
    )
    # Include the component map, both grants and the original Three.js notice.
    lic = "\n\n".join(
        f.read_text(encoding="utf-8")
        for f in (
            D.parent / "LICENSE",
            D.parent / "LICENSES/MIT.txt",
            D.parent / "LICENSES/CERN-OHL-P-2.0.txt",
            D / "node_modules/three/LICENSE",
        )
    )
    page = (
        (D / "index.html")
        .read_text(encoding="utf-8")
        .replace("<!--LICENCE-->", html.escape(lic))
        .replace("/*SCRIPT*/", src)
        .replace("<!--GLB-->", data)
    )
    args.html.parent.mkdir(parents=True, exist_ok=True)
    args.html.write_text(page, encoding="utf-8")
    print(len(db["parts"]), "instances ·", args.html.stat().st_size, "bytes")


if __name__ == "__main__":
    main()
