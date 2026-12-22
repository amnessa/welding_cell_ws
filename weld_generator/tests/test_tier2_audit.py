"""`scripts/tier2_audit.py`: a scene counts as rendered only when all of it is there and whole."""
import json
import pathlib
import sys

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT)); sys.path.insert(0, str(ROOT / "scripts"))

from tier2_audit import check  # noqa: E402
from weldgen.render.writer import write_render, write_view  # noqa: E402


def _render(d, n=2, rid="r1", gate=True):
    g = np.random.default_rng(0); a = lambda: g.integers(0, 3, (12, 16)).astype(np.uint8)      # noqa: E731
    es = [write_view(d / "views" / str(k), g.integers(0, 255, (12, 16, 3)).astype(np.uint8), g.uniform(300, 900, (12, 16)),
                     np.ones((12, 16), bool), a(), a(), a(), {"view": k, "view_kind": "drawn"}, mask_clutter=a()) for k in range(n)]
    write_render(d, {"render_id": rid, "scene_id": "x", "twin_gate": {"pass": gate}}, es, {"views": n})


def test_every_way_a_render_can_be_incomplete_is_named(tmp_path):
    def why(name, damage=None, quick=False, **kw):
        d = tmp_path / name; d.mkdir(); _render(d, **kw)
        if damage:
            damage(d)
        return check("r1", 2, quick, str(d))[1]
    empty = tmp_path / "empty"; empty.mkdir()
    assert check("r1", 2, True, str(empty))[1] == "not rendered"
    assert why("ok") == "done" and why("ok_quick", quick=True) == "done"
    assert why("other", rid="r0") == "another render id"
    assert why("gate", gate=False) == "twin gate failed"
    assert why("short", n=1) == "1 of 2 views"
    assert why("gone", lambda d: (d / "views/1/mask_tack.png").unlink()).startswith("file missing")
    assert why("empty_file", lambda d: (d / "views/0/rgb.png").write_bytes(b"")).startswith("file missing or empty")
    assert why("cut", lambda d: (d / "render.json").write_text('{"render_id": "r1", ')).startswith("unreadable")
    assert why("sha", lambda d: (d / "render.sha256").write_text("")) == "render.sha256 damaged"
    swap = lambda f: (lambda d: (d / "views/0" / f).write_bytes((d / "views/1" / f).read_bytes()))   # noqa: E731
    assert why("depth", swap("depth.png")).startswith("hash")
    assert why("rgb", swap("rgb.png")) == "rgb damaged"
    assert why("rgb_quick", swap("rgb.png"), quick=True) == "done", "only the full audit reads the images"
