"""A sweep panorama placed on the dome's sphere (`weldgen/render/panorama.py`)."""
from pathlib import Path

import numpy as np
import pytest

from weldgen.render.panorama import sphere_to_strip, strip_vfov_deg

ROOT = Path(__file__).resolve().parents[1]


def test_the_strip_sits_at_its_own_angles():
    W, H, cov = 3400, 1000, 340.0                       # 10 px per degree of azimuth
    mx, my, inside = sphere_to_strip(3600, 1800, W, H, cov)
    f = W / np.radians(cov)
    # the sphere's centre (azimuth 0, horizon) is the strip's centre
    assert abs(mx[900, 1800] - (W / 2 - 0.5)) < 6 and abs(my[900, 1800] - (H / 2 - 0.5)) < 6
    # azimuth: equal steps; 100 texels = 10 degrees = 100 strip pixels
    assert abs((mx[900, 1900] - mx[900, 1800]) - 100.0) < 1e-3
    # elevation: rows are tan(elevation); 30 degrees up is f * tan(30) pixels above the centre
    assert abs((H / 2 - 0.5 - my[600, 1800]) - f * np.tan(np.radians(29.95))) < 1.0
    # the strip ends where it ends: 340 of 360 degrees across, and its own vertical field
    cols = inside[900].nonzero()[0]; rows = inside[:, 1800].nonzero()[0]
    assert abs(len(cols) / 3600 * 360.0 - cov) < 0.5
    assert abs(len(rows) / 1800 * 180.0 - strip_vfov_deg(W, H, cov)) < 0.5
    assert not inside[0].any() and not inside[-1].any() and not inside[900, 0] and not inside[900, -1]


def test_more_coverage_means_a_narrower_band():
    assert strip_vfov_deg(11904, 3680, 360.0) > strip_vfov_deg(11904, 3680, 340.0) > strip_vfov_deg(11904, 3680, 300.0)
    assert 84.0 < strip_vfov_deg(11904, 3680, 340.0) < 86.0


@pytest.mark.skipif(not (ROOT / "out" / "background_panorama_dome" / "dome.json").exists(), reason="dome panoramas not built")
def test_the_dome_panoramas_keep_the_names_the_render_id_hashes():
    from weldgen.render.config import load_backgrounds, load_render_assets, load_render_config, render_id
    cfg = load_render_config(ROOT / "configs" / "render" / "lab_v1.yaml")
    bgs = load_backgrounds(cfg, ROOT)
    assert [Path(p).name for p in bgs["_panoramas"]] == ["panorama1.jpeg", "panorama2.jpeg"]
    assets = load_render_assets(cfg, ROOT)
    if assets is not None:
        assert render_id(cfg, bgs, assets) == "b1cec5a0"      # the id of the stored tier-2 renders
