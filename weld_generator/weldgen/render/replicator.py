"""Render products and annotators — `omni` is imported inside functions only.

One render product on the stage camera; four annotators: `rgb`, `distance_to_image_plane`
(= z_cam, the depth `camera.project` uses), `instance_id_segmentation_fast` (the id buffer,
keyed by prim path -> our `mask_object` labels), `normals` (world frame). `render()` steps
the orchestrator and returns numpy arrays in weldgen units.

The id buffer now and then comes back empty for one frame while colour and depth are right (2 of the
42 000 frames of 2026-12-23: an object mask without a part). In a good frame every pixel with a depth
belongs to a labelled prim, so a frame that does not say so is taken again.
"""

from __future__ import annotations

import numpy as np

from .conventions import LABEL_NONE, MM_PER_M

ANNOTATORS = ("rgb", "distance_to_image_plane", "instance_id_segmentation_fast", "normals")
#: a frame is whole when at least this share of the pixels with a depth has a label; else it is retaken, so often
MIN_LABELLED, MAX_RETAKES = 0.99, 5


class LabelsMissing(RuntimeError):
    """The renderer gave no usable id buffer, not even after `MAX_RETAKES` more frames."""


def labelled_share(mask_object: np.ndarray, valid: np.ndarray) -> float:
    """Share of the pixels with a depth that carry a label (part, fixture or environment)."""
    return float((mask_object[valid] != LABEL_NONE).mean()) if valid.any() else 1.0


def whole_frame(take, max_retakes: int = MAX_RETAKES) -> dict:
    """The first frame of `take()` whose id buffer covers what the depth shows. `out["retakes"]` counts the others."""
    for n in range(max_retakes + 1):
        out = take(); share = labelled_share(out["mask_object"], out["valid"])
        if share >= MIN_LABELLED:
            return {**out, "retakes": n}
    raise LabelsMissing(f"{share:.3f} of the pixels with a depth have a label after {max_retakes} retakes")


def labels_from_ids(ids: np.ndarray, id_to_label: dict, label_by_path: dict) -> np.ndarray:
    """Map the id buffer to `mask_object` labels. The lookup table spans every id the
    renderer declares, not only those present in this frame - a prim that is fully hidden
    in a view still has an id (an edge scene crashed on that, 2026-09-12)."""
    n = max([int(ids.max()) if ids.size else 0] + [int(k) for k in id_to_label]) + 1
    lut = np.full(n, LABEL_NONE, dtype=np.uint8)
    for k, path in id_to_label.items():
        lut[int(k)] = label_by_path.get(path, LABEL_NONE)
    return lut[ids]


class Renderer:
    def __init__(self, camera_path: str, width: int, height: int, rt_subframes: int = 16, linear: bool = False):
        import omni.replicator.core as rep
        self.rep = rep
        self.width, self.height, self.rt_subframes = int(width), int(height), int(rt_subframes)
        self.rp = rep.create.render_product(camera_path, (self.width, self.height))
        self.ann = {}
        for n in ANNOTATORS:
            a = rep.AnnotatorRegistry.get_annotator(n, init_params={"colorize": False} if "segmentation" in n else None)
            a.attach(self.rp); self.ann[n] = a
        if linear:                         # the image before the tone curve, for render/look.py
            self.ann["HdrColor"] = rep.AnnotatorRegistry.get_annotator("HdrColor"); self.ann["HdrColor"].attach(self.rp)

    def render(self, label_by_path: dict, warmup_steps: int = 1, extra_labels: dict | None = None) -> dict:
        """Step until the frame is settled; return rgb, depth_mm, valid, mask_object, normals,
        and with `extra_labels` (prim path -> value, e.g. the clutter instances) `mask_clutter`
        read from the same id buffer. A frame with an empty id buffer is taken again (`whole_frame`)."""
        return whole_frame(lambda: self._take(label_by_path, warmup_steps, extra_labels))

    def _take(self, label_by_path: dict, warmup_steps: int, extra_labels: dict | None) -> dict:
        for _ in range(warmup_steps + 1):
            self.rep.orchestrator.step(rt_subframes=self.rt_subframes)
        rgb = np.asarray(self.ann["rgb"].get_data())[..., :3].astype(np.uint8)
        d = np.asarray(self.ann["distance_to_image_plane"].get_data(), dtype=np.float64) * MM_PER_M
        valid = np.isfinite(d) & (d > 0)
        d = np.where(valid, d, 0.0)
        seg = self.ann["instance_id_segmentation_fast"].get_data()
        mask_object = labels_from_ids(np.asarray(seg["data"]), seg["info"]["idToLabels"], label_by_path)
        normals = np.asarray(self.ann["normals"].get_data(), dtype=np.float32)[..., :3]
        out = {"rgb": rgb, "depth_mm": d, "valid": valid, "mask_object": mask_object, "normals": normals}
        if "HdrColor" in self.ann:
            out["linear"] = np.asarray(self.ann["HdrColor"].get_data())[..., :3].astype(np.float32)
        if extra_labels is not None:
            out["mask_clutter"] = labels_from_ids(np.asarray(seg["data"]), seg["info"]["idToLabels"], extra_labels)
        return out


def close_app(app) -> None:
    app.close()
