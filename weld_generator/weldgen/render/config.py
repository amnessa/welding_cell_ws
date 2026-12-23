"""Render configuration and its id - Phase 8.

`render_id` plays for a render pass the role `config_id` plays for a scene: the first 8 hex
characters of the sha256 of the canonical resolved config. Two things are deliberately
outside the hash - filesystem paths (machine-specific) - and one thing deliberately
inside it - the background set's own hash from its manifest, so a different set of
photographs is a different render_id.

A config may `extends:` another (path relative to itself); the two are deep-merged, the
extending file winning, and the id is taken over the RESOLVED config, so how a config is
split across files never enters it. The tier-2 clutter option (`render/clutter.py`) is a
`clutter:` block on top of a base config: `base_config()` strips it again, and the base's
render_id seeds the appearance and camera draws, so a cluttered render shares cameras,
lights and materials with the plain render of the same scene.
"""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Any

import yaml

from ..hashing import canonical_json

PATH_KEYS = ("backgrounds_manifest", "panoramas_dir", "render_assets_manifest")
#: path keys of the `clutter:` block, likewise outside the id (its manifest's set_hash is inside)
CLUTTER_PATH_KEYS = ("assets_manifest",)
#: path keys of the `surface:` block (render/surface.py), likewise; the surface set's hash is inside
SURFACE_PATH_KEYS = ("surfaces_manifest",)
#: path keys of the `look:` block (render/look.py), likewise; the metal library's hash is inside
LOOK_PATH_KEYS = ("metal_sets_manifest",)
#: the option blocks a config may carry on top of a base config
OPTION_BLOCKS = ("clutter", "surface", "look", "depth_range")


def _deep_merge(base: dict, over: dict) -> dict:
    out = dict(base)
    for k, v in over.items():
        out[k] = _deep_merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


def load_render_config(path: str | Path) -> dict[str, Any]:
    path = Path(path)
    cfg = yaml.safe_load(path.read_text())
    ext = cfg.pop("extends", None)
    if ext:
        base_path = path.parent / ext
        base = {k: v for k, v in load_render_config(base_path).items() if not k.startswith("_")}
        cfg = _deep_merge(base, cfg)
        cfg["_extends"] = str(base_path)
    cfg["_source"] = str(path)
    return cfg


def base_config(cfg: dict[str, Any], drop: tuple[str, ...] = OPTION_BLOCKS) -> dict[str, Any]:
    """The config without its option blocks (`clutter:`, `surface:`, `look:`, `depth_range:`): the render they are
    added to, whose id seeds the appearance and camera draws. `drop=SURFACE_SEED_DROP` keeps the
    surface: the id that seeds the surface placement, shared by a surface render, its cluttered one
    and the one with the look option."""
    return json.loads(json.dumps({k: v for k, v in cfg.items() if k not in drop}))


#: what is dropped for the id that seeds the surface placement
SURFACE_SEED_DROP = ("clutter", "look", "depth_range")


def load_clutter_assets(cfg: dict[str, Any], root: str | Path) -> dict[str, Any] | None:
    """The clutter model manifest (scripts/fetch_clutter_assets.py) with its directory, or None
    when the config has no clutter block or no manifest is named (procedural clutter only)."""
    rel = (cfg.get("clutter") or {}).get("assets_manifest")
    if not rel:
        return None
    mpath = Path(root) / rel
    if not mpath.exists():
        raise FileNotFoundError(f"clutter assets manifest {mpath} is missing: run scripts/fetch_clutter_assets.py")
    m = json.loads(mpath.read_text()); m["_dir"] = str(mpath.parent)
    return m


def load_backgrounds(cfg: dict[str, Any], root: str | Path) -> dict[str, Any]:
    """The backgrounds manifest, with absolute photo/panorama paths attached."""
    root = Path(root)
    mpath = root / cfg["environment"]["backgrounds_manifest"]
    m = json.loads(mpath.read_text())
    m["_dir"] = str(mpath.parent)
    m["_panoramas"] = sorted(str(p) for p in (root / cfg["environment"]["panoramas_dir"]).glob("*")
                             if p.suffix.lower() in (".jpeg", ".jpg", ".png", ".hdr", ".exr"))
    return m


def load_render_assets(cfg: dict[str, Any], root: str | Path) -> dict[str, Any] | None:
    """The CC0 asset manifest (scripts/fetch_render_assets.py) with absolute paths, or None."""
    rel = cfg["environment"].get("render_assets_manifest")
    if not rel:
        return None
    mpath = Path(root) / rel
    if not mpath.exists():
        return None
    m = json.loads(mpath.read_text()); m["_dir"] = str(mpath.parent)
    return m


def hashable_config(cfg: dict[str, Any], backgrounds: dict[str, Any] | None, assets: dict[str, Any] | None = None,
                    clutter_assets: dict[str, Any] | None = None, surfaces: dict[str, Any] | None = None,
                    metal_sets: dict[str, Any] | None = None) -> dict[str, Any]:
    out = json.loads(json.dumps({k: v for k, v in cfg.items() if not k.startswith("_")}))
    env = dict(out.get("environment", {}))
    for k in PATH_KEYS:
        env.pop(k, None)
    out["environment"] = env
    if "clutter" in out:
        out["clutter"] = {k: v for k, v in out["clutter"].items() if k not in CLUTTER_PATH_KEYS}
        if clutter_assets is not None:
            out["clutter_assets_set_hash"] = clutter_assets["set_hash"]
            out["clutter_assets_version"] = clutter_assets.get("version")
    if "surface" in out:
        out["surface"] = {k: v for k, v in out["surface"].items() if k not in SURFACE_PATH_KEYS}
        if surfaces is not None:
            out["surfaces_set_hash"] = surfaces["set_hash"]
    if "look" in out:
        out["look"] = {k: v for k, v in out["look"].items() if k not in LOOK_PATH_KEYS}
        if metal_sets is not None:
            out["metal_sets_set_hash"] = metal_sets["set_hash"]
    if backgrounds is not None:
        out["backgrounds_set_hash"] = backgrounds["set_hash"]
        out["panoramas"] = [Path(p).name for p in backgrounds["_panoramas"]]
    if assets is not None:
        out["render_assets_set_hash"] = assets["set_hash"]
        out["render_assets_version"] = assets.get("version")
    return out


def render_id(cfg: dict[str, Any], backgrounds: dict[str, Any] | None, assets: dict[str, Any] | None = None,
              clutter_assets: dict[str, Any] | None = None, surfaces: dict[str, Any] | None = None,
              metal_sets: dict[str, Any] | None = None) -> str:
    h = hashable_config(cfg, backgrounds, assets, clutter_assets, surfaces, metal_sets)
    return hashlib.sha256(canonical_json(h).encode()).hexdigest()[:8]
