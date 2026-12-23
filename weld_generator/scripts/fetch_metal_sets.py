#!/usr/bin/env python3
"""The metal stocks of the `look:` option (render/look.py), with provenance - into out/metal_sets/.

    python scripts/fetch_metal_sets.py [--root out/metal_sets] [--variants 8]

A STOCK is one bare surface set of ambientCG (CC0 1.0, 2K maps) with the marks of handling on it: a wiped,
smeared or fingerprinted film and, on two in three, fine scratches, from the same source's imperfection maps.
Every set is baked into `--variants` stocks, so that a full tier-2 render shows each only about a dozen
times and no part looks like fresh from a material library. A film darkens the colour a little and changes
the roughness; the normal map stays the set's own. The bake is seeded by the stock's name: the same script
gives the same pixels.

What is left out:
* by the user (2026-09-11): heavy corrosion (`Rust###`, Metal041C, 054C, 055C, 056C, 064) and peeling paint;
* by the user (2026-12-23): every painted or primed set (027 to 033, 036); 037 (reads as camouflage), 059C, 060C,
  062C (black spots), 054B, 056A, 056B (vein-like scratches), 053C (rust blotches), 041B; "we could allow rust but
  not that much" - so also every set with more rust than 041B has (27 % of its pixels): 018, 022, 023, 025, 026;
* after rendering the stocks (2026-12-23): 039 (a web of scratches like 056's), 013 (a crust with 14 % rust);
* after rendering each on one part (2026-12-22): 051C, 049C, 005, 044B, 040, 052A, 059A, 060A, 061A, 062A;
* gold and copper colours (the alloy's own reflectance sets the hue of a bare metal), verdigris, hammered
  and perforated sheet; of the overlays a handprint (Fingerprints004), stain rings (SurfaceImperfections004), and
  thick paint-like smears (Smear001, 005, 006).

Idempotent: what is already there with its source stamp is kept.
"""
from __future__ import annotations

import argparse
import hashlib
import io
import json
import pathlib
import sys
import urllib.request
import zipfile
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
from functools import partial

import numpy as np
from PIL import Image

ROOT = pathlib.Path(__file__).resolve().parents[1]
RES, SIZE, RULE = "2K", 2048, "stock-0.1"

SETS = {
    # bare: ground, brushed, scratched, blasted
    "ground": ["Metal001", "Metal002", "Metal003", "Metal004", "Metal006", "Metal009", "Metal010", "Metal011", "Metal012",
               "Metal038", "Metal041A", "Metal044A", "Metal045A", "Metal045B", "Metal049A", "Metal049B",
               "Metal050A", "Metal050B", "Metal050C", "Metal052B", "Metal053A", "Metal054A", "Metal059B", "Metal060B", "Metal061B", "Metal062B"],
    # dark or uneven oxide, stains, worn stock
    "mill_scale": ["Metal014", "Metal015", "Metal016", "Metal019", "Metal046A", "Metal046B", "Metal052C", "Metal055A", "Metal061C", "Metal063"],
    # light surface rust: 2 to 10 % of the pixels
    "rusted": ["Metal020", "Metal021", "Metal024", "Metal053B", "Metal055B"],
}
FILMS = ["Fingerprints001", "Fingerprints002", "Fingerprints003", "Fingerprints005", "Fingerprints007", "Fingerprints008", "Fingerprints009",
         "Smear002", "Smear003", "Smear004", "Smear007", "Smear008",
         "SurfaceImperfections001", "SurfaceImperfections002", "SurfaceImperfections003", "SurfaceImperfections008", "SurfaceImperfections013",
         "SurfaceImperfections014", "SurfaceImperfections015", "SurfaceImperfections016", "SurfaceImperfections017", "SurfaceImperfections018",
         "SurfaceImperfections019", "SurfaceImperfections020"]
SCRATCHES = ["Scratches001", "Scratches002", "Scratches003", "Scratches004", "Scratches005"]
KEYS = ("color", "roughness", "normalgl", "opacity")


def _get(url: str, timeout: int = 300) -> bytes:
    req = urllib.request.Request(url, headers={"User-Agent": "asset-fetch/1.0"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return r.read()


def fetch_one(root: pathlib.Path, aid: str) -> dict:
    """The maps of one set, by name, and its source record."""
    d = root / "source_2k" / aid; stamp = d / "source.json"
    if not stamp.exists():
        url = f"https://ambientcg.com/get?file={aid}_{RES}-JPG.zip"
        data = _get(url); d.mkdir(parents=True, exist_ok=True)
        with zipfile.ZipFile(io.BytesIO(data)) as z:
            for info in z.infolist():                        # only the maps, by name: nothing else of the archive is written
                name = pathlib.PurePosixPath(info.filename).name
                if name.startswith(f"{aid}_{RES}-JPG_") and name.lower().endswith(".jpg") and name.rsplit("_", 1)[-1][:-4].lower() in KEYS:
                    (d / name).write_bytes(z.read(info))
        stamp.write_text(json.dumps({"url": url, "sha256_zip": hashlib.sha256(data).hexdigest(), "size": len(data)}))
    files = {f.stem.split("_")[-1].lower(): str(f.relative_to(root)) for f in sorted(d.glob("*.jpg"))}
    return {"asset_id": aid, "files": files, **json.loads(stamp.read_text())}


def to_linear(a: np.ndarray) -> np.ndarray:
    return np.where(a <= 0.04045, a / 12.92, ((a + 0.055) / 1.055) ** 2.4)


def to_srgb(a: np.ndarray) -> np.ndarray:
    return np.where(a <= 0.0031308, a * 12.92, 1.055 * np.maximum(a, 1e-9) ** (1 / 2.4) - 0.055)


def overlay(path: pathlib.Path, repeat: int, turns: int, shift) -> np.ndarray:
    """An imperfection map in 0..1 (its 1st to 99th percentile), repeated, turned and shifted over the stock."""
    n = SIZE // repeat; a = np.asarray(Image.open(path).convert("L").resize((n, n), Image.BOX), np.float32) / 255.0
    lo, hi = np.percentile(a, [1, 99]); a = np.clip((a - lo) / max(hi - lo, 1e-3), 0.0, 1.0)
    return np.roll(np.rot90(np.tile(a, (repeat, repeat)), turns), [int(s * SIZE) for s in shift], (0, 1))


def bake(root: pathlib.Path, src: dict, job: tuple[str, str, int]) -> dict:
    """One stock: `job` = (condition, set, variant)."""
    cond, aid, k = job; sid = f"{aid}_{k}"; rng = np.random.default_rng(int(hashlib.sha256(f"{RULE}|{sid}".encode()).hexdigest()[:16], 16))
    film = FILMS[int(rng.integers(len(FILMS)))]; scr = SCRATCHES[int(rng.integers(len(SCRATCHES)))] if rng.uniform() < 2 / 3 else None
    rec = {"film": film, "film_repeat": int(rng.choice([1, 2, 4])), "film_darkens": round(float(rng.uniform(0.05, 0.30)), 3),
           "film_roughness": round(float(rng.uniform(-0.12, 0.22)), 3), "scratches": scr, "scratch_repeat": int(rng.choice([1, 2, 4])),
           "scratch_lightens": round(float(rng.uniform(0.1, 0.5)), 3)}
    place = [(int(rng.integers(4)), rng.uniform(size=2)) for _ in range(2)]
    d = root / "stocks" / sid; d.mkdir(parents=True, exist_ok=True); s = src[aid]["files"]; out = {"color": d / "color.jpg", "roughness": d / "roughness.jpg"}
    load = lambda key, mode: np.asarray(Image.open(root / s[key]).convert(mode).resize((SIZE, SIZE), Image.LANCZOS), np.float32) / 255.0
    lin = to_linear(load("color", "RGB")); rough = load("roughness", "L")
    pick = lambda i: root / src[i]["files"].get("opacity", src[i]["files"].get("roughness", ""))
    f = overlay(pick(film), rec["film_repeat"], *place[0]); lin = lin * (1.0 - rec["film_darkens"] * f)[..., None]; rough = rough + rec["film_roughness"] * (f - f.mean())
    if scr:
        c = overlay(pick(scr), rec["scratch_repeat"], *place[1]); lin = lin * (1.0 + rec["scratch_lightens"] * c)[..., None]; rough = rough - 0.08 * c
    lin, rough = np.clip(lin, 0.0, 1.0), np.clip(rough, 0.02, 1.0)
    Image.fromarray((to_srgb(lin) * 255 + 0.5).astype(np.uint8)).save(out["color"], quality=94)
    Image.fromarray((rough * 255 + 0.5).astype(np.uint8)).save(out["roughness"], quality=94)
    return {"asset_id": sid, "set": aid, "condition": cond, "marks": rec, "files": {**{n: str(p.relative_to(root)) for n, p in out.items()}, "normalgl": s["normalgl"]},
            "color_mean_linear": [round(float(v), 5) for v in lin.reshape(-1, 3).mean(0)], "roughness_mean": round(float(rough.mean()), 5), "dir": str(d.relative_to(root)), "tile_mm": 1000.0}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", default=str(ROOT / "out" / "metal_sets")); ap.add_argument("--variants", type=int, default=8)
    ap.add_argument("--workers", type=int, default=8); args = ap.parse_args()
    root = pathlib.Path(args.root).resolve(); root.mkdir(parents=True, exist_ok=True)
    metals = [a for lst in SETS.values() for a in lst]
    assert len(metals) == len(set(metals)), "a set belongs to one condition"
    with ThreadPoolExecutor(6) as ex:
        src = {s["asset_id"]: s for s in ex.map(partial(fetch_one, root), metals + FILMS + SCRATCHES)}
    missing = [a for a in metals if not {"color", "roughness", "normalgl"} <= set(src[a]["files"])]
    if missing:
        raise RuntimeError(f"no colour, roughness or normal map: {missing}")
    jobs = [(c, a, k) for c, lst in SETS.items() for a in lst for k in range(args.variants)]
    with ProcessPoolExecutor(args.workers) as ex:
        tex = list(ex.map(partial(bake, root, src), jobs, chunksize=4))
    ids = {c: [t["asset_id"] for t in tex if t["condition"] == c] for c in SETS}
    digest = hashlib.sha256(json.dumps([RULE, sorted((s["asset_id"], s["sha256_zip"]) for s in src.values()), SETS, FILMS, SCRATCHES, args.variants], sort_keys=True).encode()).hexdigest()[:16]
    m = {"version": "metal_sets-2026-12-23", "rule": RULE, "license": {"ambientcg.com": "CC0 1.0"}, "textures": tex,
         "sources": [{k: s[k] for k in ("asset_id", "url", "sha256_zip", "size")} for s in src.values()],
         "conditions": {**ids, "oily": ids["ground"]}, "set_hash": digest}      # oily = a film on a ground surface
    tmp = root / "manifest.json.tmp"; tmp.write_text(json.dumps(m, indent=1)); tmp.replace(root / "manifest.json")
    print(f"{len(tex)} stocks of {len(metals)} metal sets ({', '.join(f'{c} {len(v)}' for c, v in ids.items())}), set_hash {digest}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
