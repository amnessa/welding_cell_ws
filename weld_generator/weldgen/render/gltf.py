"""A minimal glTF 2.0 reader for the clutter assets - pure numpy and json, no trimesh.

Written for the CC0 models of Poly Haven (`scripts/fetch_clutter_assets.py`): a `.gltf`
file, one `.bin` buffer and JPEG textures, triangles only, no extensions. Anything outside
that - sparse accessors, Draco, texture transforms, a second UV set, points or lines - is
refused with an error naming it, so an asset is either read exactly or not at all.

The reader converts to weldgen's conventions on the way out:

* **units and axes**: glTF is metres with +Y up; weldgen is millimetres with +Z up, so a
  point `(x, y, z)` becomes `1000 * (x, -z, y)` (a +90 degree turn about x);
* **texture coordinates**: glTF puts `(0, 0)` at the image's top-left corner, USD's
  `UsdUVTexture` at the bottom-left, so `st = (u, 1 - v)`;
* **node transforms** (matrix, or translation / rotation / scale) are applied to the
  positions, and their inverse transpose to the normals.

Primitives that share a material are merged into one group, so a group is one USD mesh
with one material.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

_COMPONENT = {5120: np.int8, 5121: np.uint8, 5122: np.int16, 5123: np.uint16,
              5125: np.uint32, 5126: np.float32}
_NCOMP = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16}
_NORMALIZED_MAX = {np.int8: 127.0, np.uint8: 255.0, np.int16: 32767.0, np.uint16: 65535.0}

#: Optional material extensions a UsdPreviewSurface has no input for: they only refine the
#: specular lobe, so the material is read without them and the names are recorded.
IGNORABLE_MATERIAL_EXTENSIONS = frozenset({"KHR_materials_specular", "KHR_materials_ior"})

#: glTF (metres, +Y up) -> weldgen (millimetres, +Z up): a +90 degree turn about x.
Y_UP_TO_Z_UP = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]])
MM_PER_M = 1000.0


def _accessor(g: dict, buffers: list[bytes], index: int) -> np.ndarray:
    a = g["accessors"][index]
    if "sparse" in a:
        raise ValueError(f"accessor {index}: sparse accessors are not supported")
    if "bufferView" not in a:
        raise ValueError(f"accessor {index}: no bufferView")
    bv = g["bufferViews"][a["bufferView"]]
    dt = np.dtype(_COMPONENT[a["componentType"]])
    n = _NCOMP[a["type"]]
    count = int(a["count"])
    offset = int(bv.get("byteOffset", 0)) + int(a.get("byteOffset", 0))
    stride = int(bv.get("byteStride", 0)) or dt.itemsize * n
    arr = np.ndarray(shape=(count, n), dtype=dt, buffer=buffers[bv["buffer"]],
                     offset=offset, strides=(stride, dt.itemsize))
    out = np.array(arr)                                    # own the memory
    if a.get("normalized") and dt.type in _NORMALIZED_MAX:
        out = np.maximum(out.astype(np.float64) / _NORMALIZED_MAX[dt.type], -1.0)
    return out


def _quat_matrix(q) -> np.ndarray:
    x, y, z, w = (float(v) for v in q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def node_matrix(node: dict) -> np.ndarray:
    """A node's local 4x4: `matrix` (column-major) or `T * R * S`."""
    if "matrix" in node:
        return np.asarray(node["matrix"], dtype=float).reshape(4, 4).T
    M = np.eye(4)
    S = np.diag([float(v) for v in node.get("scale", [1.0, 1.0, 1.0])])
    M[:3, :3] = _quat_matrix(node.get("rotation", [0.0, 0.0, 0.0, 1.0])) @ S
    M[:3, 3] = [float(v) for v in node.get("translation", [0.0, 0.0, 0.0])]
    return M


def _texture_uri(g: dict, info: dict | None) -> str | None:
    if not info:
        return None
    if info.get("texCoord", 0) != 0:
        raise ValueError("a texture on a second UV set is not supported")
    if info.get("extensions"):
        raise ValueError(f"texture extensions are not supported: {sorted(info['extensions'])}")
    src = g["textures"][info["index"]]["source"]
    uri = g["images"][src].get("uri")
    if uri is None:
        raise ValueError("embedded (bufferView) images are not supported")
    return uri


def material_of(g: dict, index: int | None) -> dict:
    """The parts of a glTF material a UsdPreviewSurface can carry."""
    if index is None:
        return {"name": "default", "base_color_texture": None, "base_color_factor": [1.0, 1.0, 1.0, 1.0],
                "metallic_roughness_texture": None, "metallic_factor": 1.0, "roughness_factor": 1.0,
                "normal_texture": None, "normal_scale": 1.0, "double_sided": False,
                "alpha_mode": "OPAQUE", "ignored_extensions": []}
    m = g["materials"][index]
    ext = sorted(m.get("extensions", {}))
    unknown = [e for e in ext if e not in IGNORABLE_MATERIAL_EXTENSIONS]
    if unknown:
        raise ValueError(f"material extensions are not supported: {unknown}")
    pbr = m.get("pbrMetallicRoughness", {})
    nt = m.get("normalTexture")
    return {"name": m.get("name", f"material_{index}"),
            "base_color_texture": _texture_uri(g, pbr.get("baseColorTexture")),
            "base_color_factor": [float(v) for v in pbr.get("baseColorFactor", [1.0, 1.0, 1.0, 1.0])],
            "metallic_roughness_texture": _texture_uri(g, pbr.get("metallicRoughnessTexture")),
            "metallic_factor": float(pbr.get("metallicFactor", 1.0)),
            "roughness_factor": float(pbr.get("roughnessFactor", 1.0)),
            "normal_texture": _texture_uri(g, nt),
            "normal_scale": float((nt or {}).get("scale", 1.0)),
            "double_sided": bool(m.get("doubleSided", False)),
            "alpha_mode": m.get("alphaMode", "OPAQUE"),
            "ignored_extensions": ext}


def read_gltf(path: str | Path) -> list[dict]:
    """Every triangle of the default scene, grouped by material, in weldgen's frame.

    Returns `[{"material": dict, "vertices": (n, 3) mm, "normals": (n, 3) or None,
    "uv": (n, 2) st or None, "faces": (m, 3) int64}]`.
    """
    path = Path(path)
    g = json.loads(path.read_text())
    if g.get("extensionsRequired"):
        raise ValueError(f"{path.name}: required extensions {g['extensionsRequired']}")
    buffers = []
    for b in g.get("buffers", []):
        uri = b.get("uri")
        if uri is None or uri.startswith("data:"):
            raise ValueError(f"{path.name}: only external .bin buffers are supported")
        data = (path.parent / uri).read_bytes()
        if len(data) < int(b["byteLength"]):
            raise ValueError(f"{path.name}: buffer {uri} is shorter than its byteLength")
        buffers.append(data)

    groups: dict[int | None, dict] = {}

    def visit(node_index: int, parent: np.ndarray) -> None:
        node = g["nodes"][node_index]
        M = parent @ node_matrix(node)
        if "mesh" in node:
            for prim in g["meshes"][node["mesh"]]["primitives"]:
                if prim.get("mode", 4) != 4:
                    raise ValueError(f"{path.name}: primitive mode {prim['mode']} is not triangles")
                if prim.get("extensions"):
                    raise ValueError(f"{path.name}: primitive extensions {sorted(prim['extensions'])}")
                at = prim["attributes"]
                p = _accessor(g, buffers, at["POSITION"]).astype(np.float64)
                n = len(p)
                faces = (_accessor(g, buffers, prim["indices"]).reshape(-1, 3).astype(np.int64)
                         if "indices" in prim else np.arange(n, dtype=np.int64).reshape(-1, 3))
                p = p @ M[:3, :3].T + M[:3, 3]
                nrm = None
                if "NORMAL" in at:
                    nrm = _accessor(g, buffers, at["NORMAL"]).astype(np.float64) @ np.linalg.inv(M[:3, :3])
                uv = _accessor(g, buffers, at["TEXCOORD_0"]).astype(np.float64) if "TEXCOORD_0" in at else None
                if np.linalg.det(M[:3, :3]) < 0.0:                 # a mirroring node flips winding
                    faces = faces[:, ::-1]
                grp = groups.setdefault(prim.get("material"), {"v": [], "n": [], "uv": [], "f": [], "count": 0})
                grp["f"].append(faces + grp["count"])
                grp["v"].append(p); grp["n"].append(nrm); grp["uv"].append(uv)
                grp["count"] += n
        for child in node.get("children", []):
            visit(child, M)

    scene = g["scenes"][g.get("scene", 0)]
    for root in scene["nodes"]:
        visit(root, np.eye(4))

    out = []
    for mi, grp in groups.items():
        v = np.concatenate(grp["v"]) @ Y_UP_TO_Z_UP.T * MM_PER_M
        normals = None
        if all(x is not None for x in grp["n"]):
            normals = np.concatenate(grp["n"]) @ Y_UP_TO_Z_UP.T
            normals /= np.clip(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12, None)
        uv = None
        if all(x is not None for x in grp["uv"]):
            uv = np.concatenate(grp["uv"])
            uv = np.column_stack([uv[:, 0], 1.0 - uv[:, 1]])
        out.append({"material": material_of(g, mi), "vertices": v, "normals": normals, "uv": uv,
                    "faces": np.concatenate(grp["f"])})
    return out
