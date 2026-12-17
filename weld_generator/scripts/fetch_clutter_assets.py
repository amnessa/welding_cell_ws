"""Fetch the CC0 clutter models for the tier-2 clutter option - into out/clutter_assets/.

    python scripts/fetch_clutter_assets.py [--root out/clutter_assets]

Workshop props from Poly Haven (CC0 1.0, the source of the renderer's HDRIs): hand tools,
torches, spray cans and tins, gloves, a metal box. Chosen by name from the site's catalogue
(categories `tools`, `industrial`, `containers`) for what lies on a welding bench, under
600 mm and without a rig, so the choice is reproducible and citable. Each is downloaded as
glTF with 1k textures, md5-checked against the API, and converted once:

* the triangles, normals and texture coordinates, in millimetres with +Z up
  (`weldgen/render/gltf.py`), to `<id>/geometry.npz`, one group per material;
* its RESTING POSES on a bench, by the quasi-static drop model (`weldgen/render/poses.py`)
  about the centre of mass of the solid convex hull (the models are visual surfaces, so
  their own volume is not defined): kept when at least 0.2 % likely, at most 64, with the
  share dropped recorded and the rest renormalised. A round object rests on many thin
  facets, so a higher floor would drop its lying poses and stand every can upright. Each
  pose puts the model on z = 0 with its footprint centred on the origin.

The manifest records source URL, licence, authors, md5 and sha256 per file, the catalogue
dimensions next to the converted ones, and a `set_hash` over the downloads, the converted
arrays and the poses, which enters the clutter render id. Idempotent: files with the right
md5 are kept.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import pathlib
import sys
import urllib.request

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from weldgen.render.gltf import read_gltf  # noqa: E402
from weldgen.render.poses import stable_poses  # noqa: E402

API = "https://api.polyhaven.com"
#: A generic client name: the API asks for one, and nothing about the user goes out.
USER_AGENT = "asset-fetch/1.0"
VERSION = "clutter_assets-2026-12-17"

#: Poly Haven model id -> clutter category.
MODELS = {
    # hand tools
    "adjustable_wrench": "hand_tool", "combination_wrench": "hand_tool", "pipe_wrench": "hand_tool",
    "pliers": "hand_tool", "tongue_groove_pliers": "hand_tool", "cross_pein_hammer": "hand_tool",
    "wooden_hammer_01": "hand_tool", "flathead_screwdriver": "hand_tool", "screwdriver": "hand_tool",
    "screwdrivers_02": "hand_tool", "measuring_tape_01": "hand_tool", "rusted_hacksaw": "hand_tool",
    "Drill_01": "power_tool",
    # gas torches (tagged "welding" in the catalogue)
    "brass_blowtorch": "torch", "propane_torch": "torch", "propane_torch_02": "torch",
    # sprays, tins and cans
    "lubricant_spray": "container", "spray_paint_bottles": "container", "cleaner_tin_01": "container",
    "oil_tin": "container", "can_rusted": "container", "small_oil_can_01": "container",
    # the rest of a bench
    "garden_gloves_01": "glove", "ammo_box": "box", "gate_latch_01": "hardware", "medical_tape": "tape",
}

MIN_POSE_PROBABILITY = 0.002
MAX_POSES = 64


def _get(url: str, timeout: int = 120) -> bytes:
    req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return r.read()


def _sha(b: bytes) -> str:
    return hashlib.sha256(b).hexdigest()


def _fetch_file(url: str, md5: str, path: pathlib.Path) -> bytes:
    if path.exists():
        data = path.read_bytes()
        if hashlib.md5(data).hexdigest() == md5:
            return data
    data = _get(url)
    if hashlib.md5(data).hexdigest() != md5:
        raise ValueError(f"md5 mismatch for {url}")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data)
    return data


def resting_poses(vertices: np.ndarray) -> tuple[list[dict], float]:
    """The kept resting poses, rounded for the manifest, and the probability share dropped."""
    every = stable_poses(vertices)
    kept = stable_poses(vertices, min_probability=MIN_POSE_PROBABILITY, max_poses=MAX_POSES)
    raw = {tuple(np.round(p["normal"], 9)): p["probability"] for p in every}
    dropped = 1.0 - sum(raw.get(tuple(np.round(p["normal"], 9)), 0.0) for p in kept)
    out = [{"T": [[round(float(x), 9) for x in row] for row in p["T"]],
            "probability": round(p["probability"], 9),
            "normal": [round(float(x), 9) for x in p["normal"]],
            "height_mm": round(p["height_mm"], 3), "footprint_mm": [round(x, 3) for x in p["footprint_mm"]]}
           for p in kept]
    return out, max(0.0, dropped)


def arrays_digest(groups: list[dict]) -> str:
    h = hashlib.sha256()
    for g in groups:
        for key in ("vertices", "faces", "normals", "uv"):
            a = g[key]
            h.update(key.encode())
            if a is not None:
                h.update(np.ascontiguousarray(a).tobytes())
    return h.hexdigest()


def fetch_model(root: pathlib.Path, asset_id: str, category: str, catalogue: dict) -> dict:
    info = json.loads(_get(f"{API}/files/{asset_id}"))["gltf"]["1k"]["gltf"]
    d = root / asset_id
    gltf_path = d / pathlib.Path(info["url"]).name
    files = {gltf_path.name: _sha(_fetch_file(info["url"], info["md5"], gltf_path))}
    for rel, inc in sorted(info["include"].items()):
        files[rel] = _sha(_fetch_file(inc["url"], inc["md5"], d / rel))
    groups = read_gltf(gltf_path)
    np.savez(d / "geometry.npz", **{f"{k}{i}": g[k] for i, g in enumerate(groups)
                                     for k in ("vertices", "faces", "normals", "uv") if g[k] is not None})
    V = np.concatenate([g["vertices"] for g in groups])
    n_tris = sum(len(g["faces"]) for g in groups)
    poses, dropped = resting_poses(V)
    cat = catalogue[asset_id]
    dims = [float(x) for x in np.ptp(V, 0)]
    dims_cat = [float(x) for x in cat.get("dimensions", [])]
    if dims_cat and not np.allclose(sorted(dims), sorted(dims_cat), rtol=0.03, atol=1.0):
        raise ValueError(f"{asset_id}: converted dims {dims} do not match the catalogue {dims_cat}")
    return {"asset_id": asset_id, "name": cat.get("name", asset_id), "category": category,
            "source": "polyhaven.com", "license": "CC0 1.0", "authors": sorted(cat.get("authors", {})),
            "url": f"https://polyhaven.com/a/{asset_id}", "dir": asset_id, "gltf": gltf_path.name,
            "geometry": "geometry.npz", "files_sha256": files, "arrays_sha256": arrays_digest(groups),
            "groups": [{"material": g["material"], "n_vertices": int(len(g["vertices"])),
                        "n_triangles": int(len(g["faces"])), "has_uv": g["uv"] is not None,
                        "has_normals": g["normals"] is not None} for g in groups],
            "n_triangles": int(n_tris), "dims_mm": dims, "catalogue_dims_mm": dims_cat,
            "poses": poses, "pose_probability_dropped": round(dropped, 6)}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default=str(ROOT / "out" / "clutter_assets"))
    args = ap.parse_args()
    root = pathlib.Path(args.root); root.mkdir(parents=True, exist_ok=True)
    catalogue = json.loads(_get(f"{API}/assets?t=models"))
    assets, skipped = [], {}
    for asset_id, category in MODELS.items():
        try:
            a = fetch_model(root, asset_id, category, catalogue)
        except Exception as e:                       # recorded, never silently dropped
            skipped[asset_id] = f"{type(e).__name__}: {e}"
            print(f"  SKIP {asset_id}: {skipped[asset_id]}", flush=True)
            continue
        assets.append(a)
        p0 = a["poses"][0]
        print(f"  {asset_id:24s} {a['category']:10s} {a['n_triangles']:6d} tris, dims "
              f"{[round(x) for x in a['dims_mm']]} mm, {len(a['poses'])} poses (top {p0['probability']:.2f}, "
              f"height {p0['height_mm']:.0f} mm), dropped {a['pose_probability_dropped']:.3f}", flush=True)
    digests = sorted(h for a in assets for h in a["files_sha256"].values()) \
        + sorted(a["arrays_sha256"] for a in assets) \
        + [hashlib.sha256(json.dumps([a["poses"] for a in assets], sort_keys=True).encode()).hexdigest()]
    manifest = {"version": VERSION, "license": {"polyhaven.com": "CC0 1.0"},
                "conversion": "weldgen/render/gltf.py: mm, +Z up, st = (u, 1 - v); "
                              "poses: weldgen/render/poses.py, quasi-static drop about the solid hull's "
                              f"centre of mass, p >= {MIN_POSE_PROBABILITY}, at most {MAX_POSES}, renormalised",
                "assets": assets, "skipped": skipped,
                "set_hash": hashlib.sha256(json.dumps(digests).encode()).hexdigest()[:16]}
    (root / "manifest.json").write_text(json.dumps(manifest, indent=1))
    print(f"manifest: {len(assets)} models, {len(skipped)} skipped, set_hash {manifest['set_hash']}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
