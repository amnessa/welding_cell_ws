#!/usr/bin/env python3
"""The metal surface sets of the `look:` option (render/look.py), with provenance - into out/metal_sets/.

    python scripts/fetch_metal_sets.py [--root out/metal_sets]

`out/render_assets/` holds 19 ambientCG sets, three of them for rusted and three for primed parts, so
a full tier-2 render showed the same six surfaces on two scenes in five. This library holds many
more of the same kind and source (ambientCG, CC0 1.0). The 19 are part of it and are referenced
where they lie; `out/render_assets/manifest.json` is not touched, because its hash is in the id of
every earlier render.

What is left out, by the user's rule of 2026-09-11 (never seen on parts handed to a welding cell):
heavy corrosion (`Rust###`, Metal041C, 054C, 055C, 056C, 064) and peeling paint (`PaintedMetal###`).
Left out after rendering every set on one part (2026-12-22): Metal051C and 049C (dents that make a
part look like crumpled foil), 005 (a crust of pits), 044B (black blotches), 040 (large
spangle, reads as camouflage), and 052A, 059A, 060A, 061A,
062A (no pattern at all: one look under five names; 049A, 050A and 053A stay for the clean finish).
Also left out: gold and copper colours (the alloy's own reflectance sets the colour of a bare metal,
materials.F0_TABLE), verdigris, hammered and perforated sheet.

Each entry carries the means of its colour map (linear light) and roughness map: the look option lays
the alloy's or the primer's colour over the map's variation, and draws the roughness around its own value. Idempotent: a set already there with
its source stamp is kept.
"""
from __future__ import annotations

import argparse
import hashlib
import io
import json
import os
import pathlib
import sys
import urllib.request
import zipfile
from concurrent.futures import ThreadPoolExecutor

import numpy as np
from PIL import Image

ROOT = pathlib.Path(__file__).resolve().parents[1]
RES = "1K"

SETS = {
    # bare: ground, brushed, scratched, blasted
    "ground": ["Metal001", "Metal002", "Metal003", "Metal004", "Metal006", "Metal009", "Metal010", "Metal011", "Metal012",
               "Metal037", "Metal038", "Metal039", "Metal041A", "Metal044A", "Metal045A", "Metal045B", "Metal049A", "Metal049B",
               "Metal050A", "Metal050B", "Metal050C", "Metal052B", "Metal053A", "Metal054A", "Metal059B", "Metal060B", "Metal061B", "Metal062B"],
    # dark or uneven oxide, stains, worn stock
    "mill_scale": ["Metal013", "Metal014", "Metal015", "Metal016", "Metal019", "Metal021", "Metal024", "Metal046A", "Metal046B",
                   "Metal052C", "Metal055A", "Metal056A", "Metal059C", "Metal060C", "Metal061C", "Metal062C", "Metal063"],
    # light surface rust with metal still showing
    "rusted": ["Metal018", "Metal020", "Metal022", "Metal023", "Metal025", "Metal026", "Metal041B", "Metal053B", "Metal053C", "Metal054B",
               "Metal055B", "Metal056B"],
    # an even coat; its colour is drawn (look option), the set gives the texture of the coat
    "primed": ["Metal027", "Metal028", "Metal029", "Metal030", "Metal031", "Metal032", "Metal033", "Metal036"],
}
KEYS = ("color", "roughness", "normalgl", "metalness", "displacement")


def _get(url: str, timeout: int = 180) -> bytes:
    req = urllib.request.Request(url, headers={"User-Agent": "asset-fetch/1.0"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return r.read()


def linear_mean(path: pathlib.Path) -> list[float]:
    a = np.asarray(Image.open(path).convert("RGB").resize((256, 256), Image.BOX)).astype(float) / 255.0
    lin = np.where(a <= 0.04045, a / 12.92, ((a + 0.055) / 1.055) ** 2.4)
    return [round(float(v), 5) for v in lin.reshape(-1, 3).mean(0)]


def raw_mean(path: pathlib.Path) -> float:
    return round(float(np.asarray(Image.open(path).convert("L").resize((256, 256), Image.BOX)).mean() / 255.0), 5)


def fetch_one(root: pathlib.Path, aid: str) -> dict:
    """One set's directory and source record; the 19 of out/render_assets are used where they are."""
    old = ROOT / "out" / "render_assets" / "textures" / aid
    d = old if (old / "source.json").exists() else root / "textures" / aid
    stamp = d / "source.json"
    if not stamp.exists():
        url = f"https://ambientcg.com/get?file={aid}_{RES}-JPG.zip"
        data = _get(url); d.mkdir(parents=True, exist_ok=True)
        with zipfile.ZipFile(io.BytesIO(data)) as z:
            for info in z.infolist():                        # only the maps, by name: nothing else of the archive is written
                name = pathlib.PurePosixPath(info.filename).name
                if name.startswith(f"{aid}_{RES}-JPG_") and name.lower().endswith(".jpg") and name.rsplit("_", 1)[-1][:-4].lower() in KEYS:
                    (d / name).write_bytes(z.read(info))
        stamp.write_text(json.dumps({"url": url, "sha256_zip": hashlib.sha256(data).hexdigest(), "size": len(data)}))
        print(f"  {aid}: {len(data) / 1e6:.1f} MB", flush=True)
    src = json.loads(stamp.read_text()); files = {}
    for f in sorted(d.glob("*.jpg")):
        key = f.stem.split("_")[-1].lower()
        if key in KEYS:
            files[key] = os.path.relpath(f, root)
    missing = [k for k in ("color", "roughness", "normalgl") if k not in files]
    if missing:
        raise RuntimeError(f"{aid}: no {missing} map in {d}")
    return {"asset_id": aid, "dir": os.path.relpath(d, root), "files": files, "color_mean_linear": linear_mean(root / files["color"]),
            "roughness_mean": raw_mean(root / files["roughness"]),
            "source": "ambientcg.com", "license": "CC0 1.0", "url": src["url"], "sha256_zip": src["sha256_zip"], "size": src["size"],
            "tile_mm": 1000.0}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", default=str(ROOT / "out" / "metal_sets")); args = ap.parse_args()
    root = pathlib.Path(args.root).resolve(); root.mkdir(parents=True, exist_ok=True)
    ids = [a for lst in SETS.values() for a in lst]
    assert len(ids) == len(set(ids)), "a set belongs to one condition"
    with ThreadPoolExecutor(6) as ex:
        tex = list(ex.map(lambda a: fetch_one(root, a), ids))
    cond = {a: c for c, lst in SETS.items() for a in lst}
    for t in tex:
        t["condition"] = cond[t["asset_id"]]
    digest = hashlib.sha256(json.dumps([sorted(t["sha256_zip"] for t in tex), SETS], sort_keys=True).encode()).hexdigest()[:16]
    m = {"version": "metal_sets-2026-12-22", "license": {"ambientcg.com": "CC0 1.0"}, "textures": tex,
         "conditions": {**SETS, "oily": SETS["ground"]}, "set_hash": digest}      # oily = a film on a ground surface
    tmp = root / "manifest.json.tmp"; tmp.write_text(json.dumps(m, indent=1)); tmp.replace(root / "manifest.json")
    print(f"{len(tex)} metal sets ({', '.join(f'{c} {len(v)}' for c, v in SETS.items())}), set_hash {digest}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
