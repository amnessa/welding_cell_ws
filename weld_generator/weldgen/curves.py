"""Exact seam curves — Phase 6b, D33.

Every D29 seam is closed-form or constructed, so D1 stands unqualified:

> **Substituting a line into a quadric yields a quadratic.** Intersecting any *ruled*
> surface (plane, cylinder, cone) with any *quadric* is closed-form along the ruling.

Plane ∩ cylinder is a circle or ellipse (`ellipse_from_plane_cylinder`). Cylinder ∩
cylinder is the saddle curve, parametrized around the BRANCH cylinder: every branch
surface point is `P(φ, s) = c(φ) + s·â`, a line in `s`, so the main cylinder's implicit
form gives a quadratic in `s` per `φ` — one square root, exact, with unequal radii,
arbitrary branch angle and offset axes all covered (`saddle_from_cylinders`). The swept
configurations (D29 #6–#7) never intersect anything: their seam is CONSTRUCTED first
(`Arc3D`, `BSplineCurve`) and the parts are swept along it, the same D3 move that made
every straight seam exact.

The two box-profile families with a cut end (D29 #8-#9, 2026-12-17) use the same
substitution along a different ruling: a box profile's wall is ruled along its axis, so
each point of its outline, traced along the axis, meets a plane in one linear solve and a
cylinder in one quadratic (`SectionTraceCurve`). On a plate the result has a simpler
closed form still - the outline stretched by 1 / cos(tilt) along the lean: straight runs
and quarter ELLIPSES (`mitred_rounded_rect_curve`, `EllipseArc3D`).

Positions and tangents are analytic everywhere. The arclength PARAMETRIZATION of the
non-circular forms is numeric (a fine cumulative-chord table over the exact curve): the
resampled points still lie exactly on the curve — only their spacing is approximate —
so no label position ever carries solver error. That distinction is what lets D1 keep
its claim while `sample(density)` stays available at any density.

Conventions shared by every form:

  * `point(t)` / `tangent(t)` — vectorised over a parameter array; tangents are unit.
  * `closed` — True for full intersection curves; the parameter period is `t_period`.
  * `length_mm` — total arclength (closed curves: one full period), per the 6b schema
    ruling that `length_mm` is arclength and `closed` disambiguates.
  * `sample(density_per_mm)` — uniform-in-arclength polyline; closed curves do NOT
    repeat the wrap point (the consumer knows to close via the flag).
  * `to_parametric()` / `from_parametric(d)` — the seam block's exact-form JSON.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

#: Grid used for the numeric arclength table. Positions on the table are exact curve
#: points; the table only maps arclength -> parameter, so its error affects spacing,
#: never membership of the curve.
_ARCLEN_N = 8192


def _unit(v: np.ndarray) -> np.ndarray:
    v = np.asarray(v, dtype=float)
    n = float(np.linalg.norm(v))
    if n < 1e-12:
        raise ValueError("zero-length direction")
    return v / n


def _frame(axis: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """A deterministic orthonormal pair spanning the plane normal to `axis`."""
    a = _unit(axis)
    tmp = np.array([0.0, 0.0, 1.0])
    if abs(float(a @ tmp)) > 0.9:
        tmp = np.array([1.0, 0.0, 0.0])
    u = _unit(np.cross(a, tmp))
    return u, np.cross(a, u)


class _CurveBase:
    """Shared sampling / arclength machinery over exact `point` / `tangent`."""

    closed: bool = False
    t_period: float = 1.0

    # --- exact, provided by each form ---------------------------------------------
    def point(self, t):                                   # pragma: no cover - abstract
        raise NotImplementedError

    def tangent(self, t):                                 # pragma: no cover - abstract
        raise NotImplementedError

    # --- numeric arclength table over the exact curve -----------------------------
    def _table(self) -> tuple[np.ndarray, np.ndarray]:
        if not hasattr(self, "_tab"):
            ts = np.linspace(0.0, self.t_period, _ARCLEN_N + 1)
            pts = self.point(ts)
            seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
            s = np.concatenate([[0.0], np.cumsum(seg)])
            self._tab = (ts, s)
        return self._tab

    @property
    def length_mm(self) -> float:
        return float(self._table()[1][-1])

    def t_at_arclength(self, s) -> np.ndarray:
        ts, tab = self._table()
        return np.interp(np.asarray(s, dtype=float), tab, ts)

    def sample(self, density_per_mm: float) -> np.ndarray:
        """Uniform-in-arclength polyline of exact curve points.

        Open curves include both endpoints (>= 2 points, matching `sample_polyline`);
        closed curves cover one period WITHOUT repeating the wrap point.
        """
        L = self.length_mm
        if self.closed:
            n = max(3, int(round(L * float(density_per_mm))))
            s = np.linspace(0.0, L, n, endpoint=False)
        else:
            n = max(2, int(round(L * float(density_per_mm))) + 1)
            s = np.linspace(0.0, L, n)
        return self.point(self.t_at_arclength(s))

    def arclengths(self, n: int) -> np.ndarray:
        L = self.length_mm
        return (np.linspace(0.0, L, n, endpoint=False) if self.closed
                else np.linspace(0.0, L, n))


@dataclass
class Ellipse3D(_CurveBase):
    """`P(t) = c + a·cos t·û + b·sin t·v̂` — plane ∩ cylinder, and the circle at a = b.

    `û`, `v̂` are orthonormal; `a >= b` by construction in the factory (û is the major
    direction). Closed, period 2π.
    """

    center: np.ndarray
    u_dir: np.ndarray
    v_dir: np.ndarray
    a_mm: float
    b_mm: float

    closed = True
    t_period = 2.0 * np.pi

    def point(self, t):
        t = np.atleast_1d(np.asarray(t, dtype=float))
        return (self.center[None, :]
                + self.a_mm * np.cos(t)[:, None] * self.u_dir[None, :]
                + self.b_mm * np.sin(t)[:, None] * self.v_dir[None, :])

    def tangent(self, t):
        t = np.atleast_1d(np.asarray(t, dtype=float))
        d = (-self.a_mm * np.sin(t)[:, None] * self.u_dir[None, :]
             + self.b_mm * np.cos(t)[:, None] * self.v_dir[None, :])
        return d / np.linalg.norm(d, axis=1, keepdims=True)

    @property
    def is_circle(self) -> bool:
        return abs(self.a_mm - self.b_mm) < 1e-9

    def to_parametric(self) -> dict:
        kind = "circle" if self.is_circle else "ellipse"
        out = {"kind": kind,
               "center_mm": [float(v) for v in self.center],
               "u_dir": [float(v) for v in self.u_dir],
               "v_dir": [float(v) for v in self.v_dir]}
        if kind == "circle":
            out["radius_mm"] = float(self.a_mm)
        else:
            out["a_mm"] = float(self.a_mm)
            out["b_mm"] = float(self.b_mm)
        return out


@dataclass
class Arc3D(_CurveBase):
    """Open circular arc `P(t) = c + r(cos t·û + sin t·v̂)`, `t ∈ [t0, t1]`.

    A constructed form (D29 #6–#7): the seam is drawn first and the parts swept along
    it, so the arc's parameters are inputs, never fit outputs.
    """

    center: np.ndarray
    u_dir: np.ndarray
    v_dir: np.ndarray
    radius_mm: float
    t0: float
    t1: float

    closed = False

    def __post_init__(self):
        if self.t1 <= self.t0:
            raise ValueError("arc needs t1 > t0")
        self.t_period = self.t1 - self.t0

    def point(self, t):
        t = np.atleast_1d(np.asarray(t, dtype=float)) + self.t0
        return (self.center[None, :]
                + self.radius_mm * (np.cos(t)[:, None] * self.u_dir[None, :]
                                    + np.sin(t)[:, None] * self.v_dir[None, :]))

    def tangent(self, t):
        t = np.atleast_1d(np.asarray(t, dtype=float)) + self.t0
        d = (-np.sin(t)[:, None] * self.u_dir[None, :]
             + np.cos(t)[:, None] * self.v_dir[None, :])
        return d / np.linalg.norm(d, axis=1, keepdims=True)

    @property
    def length_mm(self) -> float:                          # closed form beats the table
        return float(self.radius_mm * (self.t1 - self.t0))

    def t_at_arclength(self, s):
        return np.asarray(s, dtype=float) / self.radius_mm

    def to_parametric(self) -> dict:
        return {"kind": "arc",
                "center_mm": [float(v) for v in self.center],
                "u_dir": [float(v) for v in self.u_dir],
                "v_dir": [float(v) for v in self.v_dir],
                "radius_mm": float(self.radius_mm),
                "t0": float(self.t0), "t1": float(self.t1)}


@dataclass
class EllipseArc3D(_CurveBase):
    """Open elliptical arc `P(t) = c + a·cos t·û + b·sin t·v̂`, `t ∈ [t0, t1]` (D29 #8).

    What a box profile's rounded corner becomes where the profile meets a plate at a
    tilt: the corner is a quarter cylinder, and plane ∩ cylinder is an ellipse. `û`, `v̂`
    are orthonormal and need not be ordered by size (the lean decides which axis is
    stretched). `t` is the ellipse's own angle, not arclength; the arclength table of
    the base class maps one to the other, as for every non-circular form.
    """

    center: np.ndarray
    u_dir: np.ndarray
    v_dir: np.ndarray
    a_mm: float
    b_mm: float
    t0: float
    t1: float

    closed = False

    def __post_init__(self):
        if self.t1 <= self.t0:
            raise ValueError("arc needs t1 > t0")
        if min(self.a_mm, self.b_mm) <= 0.0:
            raise ValueError("semi-axes must be positive")
        self.t_period = self.t1 - self.t0

    def point(self, t):
        t = np.atleast_1d(np.asarray(t, dtype=float)) + self.t0
        return (self.center[None, :]
                + self.a_mm * np.cos(t)[:, None] * self.u_dir[None, :]
                + self.b_mm * np.sin(t)[:, None] * self.v_dir[None, :])

    def tangent(self, t):
        t = np.atleast_1d(np.asarray(t, dtype=float)) + self.t0
        d = (-self.a_mm * np.sin(t)[:, None] * self.u_dir[None, :]
             + self.b_mm * np.cos(t)[:, None] * self.v_dir[None, :])
        return d / np.linalg.norm(d, axis=1, keepdims=True)

    def to_parametric(self) -> dict:
        return {"kind": "ellipse_arc",
                "center_mm": [float(v) for v in self.center],
                "u_dir": [float(v) for v in self.u_dir],
                "v_dir": [float(v) for v in self.v_dir],
                "a_mm": float(self.a_mm), "b_mm": float(self.b_mm),
                "t0": float(self.t0), "t1": float(self.t1)}


@dataclass
class SaddleCurve(_CurveBase):
    """Pipe-to-pipe intersection, parametrized around the branch (D33).

    `P(φ) = c(φ) + s(φ)·â` with `c(φ) = o + r(cos φ·û + sin φ·v̂)` on the branch and
    `s(φ)` the root of the quadratic obtained by substituting that line into the main
    cylinder's implicit form. `root_sign = -1` takes the entering intersection for a
    set-on stub whose axis `â` points toward the main pipe.
    """

    branch_origin: np.ndarray
    branch_axis: np.ndarray                 # unit, pointing from stub body toward main
    u_dir: np.ndarray
    v_dir: np.ndarray
    branch_radius_mm: float
    main_point: np.ndarray
    main_axis: np.ndarray                   # unit
    main_radius_mm: float
    root_sign: float = -1.0

    closed = True
    t_period = 2.0 * np.pi

    def _quad(self, phi):
        phi = np.atleast_1d(np.asarray(phi, dtype=float))
        c = (self.branch_origin[None, :]
             + self.branch_radius_mm * (np.cos(phi)[:, None] * self.u_dir[None, :]
                                        + np.sin(phi)[:, None] * self.v_dir[None, :]))
        d = c - self.main_point[None, :]
        am = float(self.branch_axis @ self.main_axis)
        dm = d @ self.main_axis
        A = 1.0 - am * am
        B = 2.0 * (d @ self.branch_axis - dm * am)
        C = np.einsum("ij,ij->i", d, d) - dm * dm - self.main_radius_mm ** 2
        return c, A, B, C

    def s_of(self, phi):
        c, A, B, C = self._quad(phi)
        disc = B * B - 4.0 * A * C
        if np.any(disc <= 0.0):
            raise ValueError("branch does not fully intersect the main pipe")
        return c, (-B + self.root_sign * np.sqrt(disc)) / (2.0 * A)

    def point(self, t):
        c, s = self.s_of(t)
        return c + s[:, None] * self.branch_axis[None, :]

    def tangent(self, t):
        # Implicit differentiation: Q(s, phi) = A s^2 + B(phi) s + C(phi) = 0, so
        # s' = -(B' s + C') / (2 A s + B); P' = c'(phi) + s' a. Every term closed-form.
        phi = np.atleast_1d(np.asarray(t, dtype=float))
        c, A, B, C = self._quad(phi)
        disc = np.sqrt(B * B - 4.0 * A * C)
        s = (-B + self.root_sign * disc) / (2.0 * A)
        cp = self.branch_radius_mm * (-np.sin(phi)[:, None] * self.u_dir[None, :]
                                      + np.cos(phi)[:, None] * self.v_dir[None, :])
        am = float(self.branch_axis @ self.main_axis)
        dpm = cp @ self.main_axis
        Bp = 2.0 * (cp @ self.branch_axis - dpm * am)
        d = c - self.main_point[None, :]
        Cp = 2.0 * (np.einsum("ij,ij->i", cp, d) - dpm * (d @ self.main_axis))
        sp = -(Bp * s + Cp) / (2.0 * A * s + B)
        out = cp + sp[:, None] * self.branch_axis[None, :]
        return out / np.linalg.norm(out, axis=1, keepdims=True)

    def to_parametric(self) -> dict:
        return {"kind": "saddle",
                "branch_origin_mm": [float(v) for v in self.branch_origin],
                "branch_axis": [float(v) for v in self.branch_axis],
                "u_dir": [float(v) for v in self.u_dir],
                "v_dir": [float(v) for v in self.v_dir],
                "branch_radius_mm": float(self.branch_radius_mm),
                "main_point_mm": [float(v) for v in self.main_point],
                "main_axis": [float(v) for v in self.main_axis],
                "main_radius_mm": float(self.main_radius_mm),
                "root_sign": float(self.root_sign)}


@dataclass
class BSplineCurve(_CurveBase):
    """Clamped uniform B-spline over control points — CONSTRUCTED input only (D33).

    Appears exclusively as a drawn seam that parts are swept along (D29 #6–#7); it is
    never a fitted approximation of an intersection, which is what keeps spline error
    out of every label. Degree 3 unless there are too few control points.
    """

    control_mm: np.ndarray
    degree: int = 3

    closed = False
    t_period = 1.0

    def __post_init__(self):
        self.control_mm = np.asarray(self.control_mm, dtype=float)
        n = len(self.control_mm)
        if n < 2:
            raise ValueError("a spline needs at least 2 control points")
        self.degree = int(min(self.degree, n - 1))
        p, m = self.degree, n
        inner = np.linspace(0.0, 1.0, m - p + 1)
        self._knots = np.concatenate([np.zeros(p), inner, np.ones(p)])

    def _basis_eval(self, t):
        # de Boor, vectorised over query points; clamped so endpoints interpolate.
        t = np.clip(np.atleast_1d(np.asarray(t, dtype=float)), 0.0, 1.0 - 1e-12)
        p, kn, P = self.degree, self._knots, self.control_mm
        out = np.empty((len(t), P.shape[1]))
        for i, tv in enumerate(t):
            k = int(np.searchsorted(kn, tv, side="right") - 1)
            k = min(max(k, p), len(P) - 1)
            d = [P[j + k - p].astype(float) for j in range(p + 1)]
            for r in range(1, p + 1):
                for j in range(p, r - 1, -1):
                    denom = kn[j + 1 + k - r] - kn[j + k - p]
                    alpha = 0.0 if denom == 0.0 else (tv - kn[j + k - p]) / denom
                    d[j] = (1.0 - alpha) * d[j - 1] + alpha * d[j]
            out[i] = d[p]
        return out

    def point(self, t):
        return self._basis_eval(t)

    def tangent(self, t):
        t = np.atleast_1d(np.asarray(t, dtype=float))
        h = 1e-6
        d = (self._basis_eval(np.clip(t + h, 0, 1))
             - self._basis_eval(np.clip(t - h, 0, 1)))
        return d / np.linalg.norm(d, axis=1, keepdims=True)

    def to_parametric(self) -> dict:
        return {"kind": "bspline",
                "degree": int(self.degree),
                "control_mm": [[float(v) for v in row] for row in self.control_mm]}


@dataclass
class Segment3D(_CurveBase):
    """Straight segment parametrized BY ARCLENGTH (t in [0, L]) — composite member."""

    p0: np.ndarray
    p1: np.ndarray

    closed = False

    def __post_init__(self):
        self.p0 = np.asarray(self.p0, dtype=float)
        self.p1 = np.asarray(self.p1, dtype=float)
        self.t_period = float(np.linalg.norm(self.p1 - self.p0))
        if self.t_period < 1e-9:
            raise ValueError("degenerate segment")
        self._dir = (self.p1 - self.p0) / self.t_period

    def point(self, t):
        t = np.atleast_1d(np.asarray(t, dtype=float))
        return self.p0[None, :] + t[:, None] * self._dir[None, :]

    def tangent(self, t):
        t = np.atleast_1d(np.asarray(t, dtype=float))
        return np.tile(self._dir, (len(t), 1))

    @property
    def length_mm(self) -> float:
        return self.t_period

    def t_at_arclength(self, s):
        return np.asarray(s, dtype=float)

    def to_parametric(self) -> dict:
        return {"kind": "line",
                "p0_mm": [float(v) for v in self.p0],
                "p1_mm": [float(v) for v in self.p1]}


class CompositeCurve(_CurveBase):
    """Open curves laid end to end, parametrized by GLOBAL arclength (D29 #5).

    Each member must start where the previous one ends; `closed=True` additionally
    requires the last end to meet the first start. Every member is exact, so the
    composite is - a rounded rectangle is four segments and four quarter arcs, all
    closed-form, which is how the tube-on-plate seam keeps D1's claim."""

    def __init__(self, segments, closed: bool = False):
        if not segments:
            raise ValueError("empty composite")
        ends = [seg.point([seg.t_period])[0] for seg in segments]
        starts = [seg.point([0.0])[0] for seg in segments]
        for a, b in zip(ends[:-1], starts[1:]):
            if np.linalg.norm(a - b) > 1e-6:
                raise ValueError("composite members do not chain")
        if closed and np.linalg.norm(ends[-1] - starts[0]) > 1e-6:
            raise ValueError("closed composite does not wrap")
        self.segments = list(segments)
        self.closed = bool(closed)
        self._lens = np.array([seg.length_mm for seg in self.segments])
        self._cum = np.concatenate([[0.0], np.cumsum(self._lens)])
        self.t_period = float(self._cum[-1])

    @property
    def length_mm(self) -> float:
        return self.t_period

    def _delegate(self, t, method):
        t = np.atleast_1d(np.asarray(t, dtype=float))
        t = np.clip(t, 0.0, self.t_period)
        idx = np.clip(np.searchsorted(self._cum, t, side="right") - 1,
                      0, len(self.segments) - 1)
        out = np.empty((len(t), 3))
        for k in np.unique(idx):
            seg = self.segments[k]
            local = t[idx == k] - self._cum[k]
            frac = local / self._lens[k]
            out[idx == k] = getattr(seg, method)(
                seg.t_at_arclength(frac * seg.length_mm)
                if not isinstance(seg, (Segment3D,)) else local)
        return out

    def point(self, t):
        return self._delegate(t, "point")

    def tangent(self, t):
        return self._delegate(t, "tangent")

    def t_at_arclength(self, s):
        return np.asarray(s, dtype=float)                  # t IS arclength here

    def to_parametric(self) -> dict:
        return {"kind": "composite", "closed": bool(self.closed),
                "segments": [seg.to_parametric() for seg in self.segments]}


def rounded_rect_curve(center, x_dir, y_dir, w_mm: float, h_mm: float,
                       corner_r_mm: float) -> CompositeCurve:
    """The closed rounded-rectangle seam of a rectangular tube on a plate (D29 #5):
    four straight runs and four quarter arcs, CCW in the (x_dir, y_dir) plane."""
    c = np.asarray(center, dtype=float)
    x = _unit(x_dir)
    y = _unit(y_dir)
    hw, hh, r = w_mm / 2.0, h_mm / 2.0, float(corner_r_mm)
    if not (0.0 < r < min(hw, hh)):
        raise ValueError("corner radius must be positive and under half the sides")
    segs = []
    # CCW starting mid-bottom edge; quarter arcs sweep 90 deg at each corner.
    corners = [(+1, -1, -0.5 * np.pi), (+1, +1, 0.0),
               (-1, +1, 0.5 * np.pi), (-1, -1, np.pi)]
    pts_in = [c - (hw - r) * x - hh * y, c + (hw - r) * x - hh * y]
    for k, (sx, sy, a0) in enumerate(corners):
        segs.append(Segment3D(pts_in[0], pts_in[1]))
        cc = c + sx * (hw - r) * x + sy * (hh - r) * y
        segs.append(Arc3D(cc, x, y, r, a0, a0 + 0.5 * np.pi))
        nxt = corners[(k + 1) % 4]
        # start/end of the next straight run, rotating the frame by the corner order
        if k == 0:
            pts_in = [c + hw * x - (hh - r) * y, c + hw * x + (hh - r) * y]
        elif k == 1:
            pts_in = [c + (hw - r) * x + hh * y, c - (hw - r) * x + hh * y]
        elif k == 2:
            pts_in = [c - hw * x + (hh - r) * y, c - hw * x - (hh - r) * y]
        del nxt
    return CompositeCurve(segs, closed=True)


def mitred_rounded_rect_curve(center, x_dir, y_dir, w_mm: float, h_mm: float,
                              corner_r_mm: float, tilt_deg: float,
                              lean: str = "x") -> CompositeCurve:
    """The closed seam of a box profile standing TILTED on a plate with a mitred end
    (D29 #8): the profile's outline stretched by `1 / cos(tilt)` along the lean.

    `w_mm`, `h_mm`, `corner_r_mm` are the profile's OWN section (measured square to its
    axis), `w` along `x_dir` and `h` along `y_dir` before the tilt. The axis leans by
    `tilt_deg` from the plate normal toward `x_dir` (`lean="x"`) or `y_dir` (`"y"`). A
    section point at `(ξ, η)` traced along the axis meets the plate at `(ξ / cos τ, η)`
    (lean x), so the straight sides stay straight and each quarter-circle corner becomes
    a quarter ellipse with semi-axes `r / cos τ` along the lean and `r` across it.
    Four segments and four elliptical arcs, CCW in the `(x_dir, y_dir)` plane, starting
    mid-bottom like `rounded_rect_curve`; at zero tilt it is that curve.
    """
    if lean not in ("x", "y"):
        raise ValueError("lean must be 'x' or 'y'")
    c = np.asarray(center, dtype=float)
    x = _unit(x_dir)
    y = _unit(y_dir)
    k = 1.0 / np.cos(np.radians(float(tilt_deg)))
    kx, ky = (k, 1.0) if lean == "x" else (1.0, k)
    r = float(corner_r_mm)
    if not (0.0 < r < min(w_mm, h_mm) / 2.0):
        raise ValueError("corner radius must be positive and under half the sides")
    hw, hh = kx * w_mm / 2.0, ky * h_mm / 2.0           # stretched half sides
    rx, ry = kx * r, ky * r                             # the corner ellipse's semi-axes
    corners = [(+1, -1, -0.5 * np.pi), (+1, +1, 0.0),
               (-1, +1, 0.5 * np.pi), (-1, -1, np.pi)]
    runs = [(c - (hw - rx) * x - hh * y, c + (hw - rx) * x - hh * y),
            (c + hw * x - (hh - ry) * y, c + hw * x + (hh - ry) * y),
            (c + (hw - rx) * x + hh * y, c - (hw - rx) * x + hh * y),
            (c - hw * x + (hh - ry) * y, c - hw * x - (hh - ry) * y)]
    segs = []
    for (p0, p1), (sx, sy, a0) in zip(runs, corners):
        segs.append(Segment3D(p0, p1))
        cc = c + sx * (hw - rx) * x + sy * (hh - ry) * y
        segs.append(EllipseArc3D(cc, x, y, rx, ry, a0, a0 + 0.5 * np.pi))
    return CompositeCurve(segs, closed=True)


@dataclass
class SectionTraceCurve(_CurveBase):
    """A profile's outline traced along the profile's axis onto a plane or a cylinder
    (D29 #8-#9): `P(t) = O + ξ(t)·ê₁ + η(t)·ê₂ + s(t)·â`.

    `section` is the outline, a closed curve in its own z = 0 plane parametrized by
    arclength (a `CompositeCurve`: the rounded rectangle), with `(ξ, η)` its x and y.
    `(ê₁, ê₂, â)` is the profile's frame at `O`, `â` the axis. `s(t)` is where the
    line through the outline point along `â` meets the target:

      * `{"kind": "plane", "point_mm", "normal"}` - one linear solve (a mitre);
      * `{"kind": "cylinder", "point_mm", "axis", "radius_mm", "root_sign"}` - the D33
        quadratic, one square root per point (a fishmouth: the box profile coped onto
        the run pipe). `root_sign = -1` takes the first contact for an axis `â` that
        points toward the cylinder, as `SaddleCurve` does.

    The parameter is the SECTION's arclength, so a wall normal of the profile at `t`
    is the normal at the trace point `P(t)`; the trace's own arclength comes from the
    base class's table. Exact: a line into a plane or a quadric, never a fit.
    """

    section: object
    origin: np.ndarray
    e1: np.ndarray
    e2: np.ndarray
    axis: np.ndarray
    target: dict

    def __post_init__(self):
        self.origin = np.asarray(self.origin, dtype=float)
        self.e1, self.e2, self.axis = _unit(self.e1), _unit(self.e2), _unit(self.axis)
        if self.target["kind"] not in ("plane", "cylinder"):
            raise ValueError(f"unknown trace target {self.target['kind']!r}")
        self.closed = bool(self.section.closed)
        self.t_period = float(self.section.t_period)

    # --- the outline point and its derivative, in the profile's frame -------------
    def _base(self, t):
        t = np.atleast_1d(np.asarray(t, dtype=float))
        q = self.section.point(t)
        d = self.section.tangent(t)
        c = (self.origin[None, :] + q[:, :1] * self.e1[None, :]
             + q[:, 1:2] * self.e2[None, :])
        cp = d[:, :1] * self.e1[None, :] + d[:, 1:2] * self.e2[None, :]
        return c, cp

    def _solve(self, c):
        """`s` per outline point, and the target's gradient at the trace point."""
        tg = self.target
        p0 = np.asarray(tg["point_mm"], dtype=float)
        if tg["kind"] == "plane":
            n = _unit(tg["normal"])
            den = float(self.axis @ n)
            if abs(den) < 1e-9:
                raise ValueError("profile axis parallel to the plane")
            s = ((p0[None, :] - c) @ n) / den
            return s, np.tile(n, (len(c), 1))
        m = _unit(tg["axis"])
        R = float(tg["radius_mm"])
        d = c - p0[None, :]
        am = float(self.axis @ m)
        dm = d @ m
        A = 1.0 - am * am
        if A < 1e-9:
            raise ValueError("profile axis parallel to the cylinder's")
        B = 2.0 * (d @ self.axis - dm * am)
        C = np.einsum("ij,ij->i", d, d) - dm * dm - R * R
        disc = B * B - 4.0 * A * C
        if np.any(disc <= 0.0):
            raise ValueError("profile does not fully meet the cylinder")
        s = (-B + float(tg.get("root_sign", -1.0)) * np.sqrt(disc)) / (2.0 * A)
        e = d + s[:, None] * self.axis[None, :]
        return s, e - (e @ m)[:, None] * m[None, :]         # radial: the gradient / 2

    def s_of(self, t):
        c, _ = self._base(t)
        return c, self._solve(c)[0]

    def point(self, t):
        c, s = self.s_of(t)
        return c + s[:, None] * self.axis[None, :]

    def tangent(self, t):
        # F(P) = 0 on the target and P = c(t) + s(t) a, so grad F . (c' + s' a) = 0:
        # s' = -(grad F . c') / (grad F . a). Closed form for both targets.
        c, cp = self._base(t)
        _, g = self._solve(c)
        sp = -np.einsum("ij,ij->i", g, cp) / (g @ self.axis)
        out = cp + sp[:, None] * self.axis[None, :]
        return out / np.linalg.norm(out, axis=1, keepdims=True)

    def residual_mm(self, points: np.ndarray) -> np.ndarray:
        """How far each point is from lying on BOTH surfaces the trace is the meeting
        line of: the profile's wall (distance to the outline, in the profile's frame)
        and the target (plane or cylinder). Zero on the trace, to machine precision.

        The gate for a seam that was drawn in another form (#8's lines and elliptical
        arcs): it tests the drawn points against the placed surfaces, with no
        correspondence of parameters needed.
        """
        p = np.atleast_2d(np.asarray(points, dtype=float))
        d = p - self.origin[None, :]
        q = np.column_stack([d @ self.e1, d @ self.e2])
        # nearest outline point: a coarse start, then the arclength fixed point
        # t <- t + (q - c(t)) . T(t), which lands on a straight run in one step and
        # contracts on an arc
        grid = np.linspace(0.0, self.section.t_period, 2048, endpoint=False)
        ref = self.section.point(grid)[:, :2]
        t = grid[np.argmin(((q[:, None, :] - ref[None, :, :]) ** 2).sum(-1), axis=1)]
        for _ in range(12):
            c = self.section.point(t)[:, :2]
            t = t + np.einsum("ij,ij->i", q - c, self.section.tangent(t)[:, :2])
            if self.closed:
                t = np.mod(t, self.section.t_period)
        wall = np.linalg.norm(q - self.section.point(t)[:, :2], axis=1)
        tg = self.target
        e = p - np.asarray(tg["point_mm"], dtype=float)[None, :]
        if tg["kind"] == "plane":
            surf = np.abs(e @ _unit(tg["normal"]))
        else:
            m = _unit(tg["axis"])
            surf = np.abs(np.linalg.norm(e - (e @ m)[:, None] * m[None, :], axis=1)
                          - float(tg["radius_mm"]))
        return np.maximum(wall, surf)

    def to_parametric(self) -> dict:
        tg = {"kind": self.target["kind"],
              "point_mm": [float(v) for v in self.target["point_mm"]]}
        if tg["kind"] == "plane":
            tg["normal"] = [float(v) for v in _unit(self.target["normal"])]
        else:
            tg["axis"] = [float(v) for v in _unit(self.target["axis"])]
            tg["radius_mm"] = float(self.target["radius_mm"])
            tg["root_sign"] = float(self.target.get("root_sign", -1.0))
        return {"kind": "section_trace",
                "section": self.section.to_parametric(),     # in the profile's frame
                "origin_mm": [float(v) for v in self.origin],
                "e1": [float(v) for v in self.e1], "e2": [float(v) for v in self.e2],
                "axis": [float(v) for v in self.axis],
                "target": tg}


@dataclass
class OffsetCurve(_CurveBase):
    """The in-plane parallel of a spine at signed `offset_mm` along `n̂ = ẑ × T̂`.

    This is what makes a swept STIFFENER's welds exact: the drawn spine is the sweep
    path (mid-material — not a weld), and the two fillet seams are its offsets at
    ±t/2. A parallel curve's tangent is parallel to the spine's (for offsets inside
    the curvature radius, which the SweptSlab guard enforces), so positions AND
    tangents stay analytic.
    """

    spine: object
    offset_mm: float

    def __post_init__(self):
        self.closed = bool(self.spine.closed)
        self.t_period = float(self.spine.t_period)

    def _n2(self, t):
        tan = self.spine.tangent(t)
        return np.column_stack([-tan[:, 1], tan[:, 0], np.zeros(len(tan))])

    def point(self, t):
        t = np.atleast_1d(np.asarray(t, dtype=float))
        return self.spine.point(t) + self.offset_mm * self._n2(t)

    def tangent(self, t):
        return self.spine.tangent(t)

    def to_parametric(self) -> dict:
        return {"kind": "offset", "spine": self.spine.to_parametric(),
                "offset_mm": float(self.offset_mm)}


# ------------------------------------------------------------------ the factories


def ellipse_from_plane_cylinder(plane_point, plane_normal, cyl_point, cyl_axis,
                                radius_mm: float) -> Ellipse3D:
    """Exact plane ∩ cylinder: a circle when the axis is normal to the plane, an
    ellipse with semi-minor `r` and semi-major `r / cos θ` otherwise (θ between axis
    and plane normal). Raises when the axis lies in the plane (no bounded curve).

    Per the D29 curve-first amendment this factory belongs to the VERIFICATION side:
    generation constructs the curve directly and derives the cylinder from it; the D4
    arms use this to rediscover the seam from the placed surfaces."""
    n = _unit(plane_normal)
    a = _unit(cyl_axis)
    cos_t = float(a @ n)
    if abs(cos_t) < 1e-6:
        raise ValueError("cylinder axis parallel to the plane: unbounded intersection")
    q = np.asarray(plane_point, dtype=float)
    p0 = np.asarray(cyl_point, dtype=float)
    center = p0 + (float((q - p0) @ n) / cos_t) * a
    r = float(radius_mm)
    if abs(abs(cos_t) - 1.0) < 1e-9:
        u, v = _frame(n)
        return Ellipse3D(center, u, v, r, r)
    v = _unit(np.cross(n, a))                # in-plane, perpendicular to the axis
    u = _unit(np.cross(n, v))                # in-plane major direction
    return Ellipse3D(center, u, v, r / abs(cos_t), r)


def saddle_from_cylinders(branch_origin, branch_axis, branch_radius_mm: float,
                          main_point, main_axis, main_radius_mm: float,
                          root_sign: float = -1.0) -> SaddleCurve:
    """Exact cylinder ∩ cylinder around the branch, with a full-penetration guard.

    The guard walks the whole φ circle and requires a strictly positive discriminant:
    a grazing branch would split the curve, which D29 #4 excludes by construction
    (the sampler draws configurations where the stub lands fully on the main pipe)."""
    a = _unit(branch_axis)
    m = _unit(main_axis)
    if abs(float(a @ m)) > 1.0 - 1e-6:
        raise ValueError("branch parallel to main: not a pipe joint")
    u, v = _frame(a)
    curve = SaddleCurve(np.asarray(branch_origin, dtype=float), a, u, v,
                        float(branch_radius_mm),
                        np.asarray(main_point, dtype=float), m,
                        float(main_radius_mm), float(root_sign))
    curve.s_of(np.linspace(0.0, 2.0 * np.pi, 720, endpoint=False))   # raises if grazing
    return curve


def transform_parametric(d: dict, T: np.ndarray) -> dict:
    """The parametric dict of the same curve after the rigid transform `T`.

    Points map affinely, direction fields rotate. Used to store seam curves in WORLD
    coordinates while construction works in the joint frame. NOTE the `offset` kind's
    in-plane normal is defined via the local z axis, so `T` must preserve z-up
    (rotation about z plus translation) - exactly the pose family fixture-free curved
    scenes use; anything else raises rather than silently bending the offset.
    """
    R = np.asarray(T, dtype=float)[:3, :3]
    t = np.asarray(T, dtype=float)[:3, 3]

    def pt(v):
        return [float(x) for x in (R @ np.asarray(v, dtype=float) + t)]

    def vec(v):
        return [float(x) for x in (R @ np.asarray(v, dtype=float))]

    k = d["kind"]
    out = dict(d)
    if k in ("circle", "ellipse", "arc", "ellipse_arc"):
        out["center_mm"] = pt(d["center_mm"])
        out["u_dir"] = vec(d["u_dir"])
        out["v_dir"] = vec(d["v_dir"])
    elif k == "line":
        out["p0_mm"] = pt(d["p0_mm"])
        out["p1_mm"] = pt(d["p1_mm"])
    elif k == "saddle":
        for key in ("branch_origin_mm", "main_point_mm"):
            out[key] = pt(d[key])
        for key in ("branch_axis", "u_dir", "v_dir", "main_axis"):
            out[key] = vec(d[key])
    elif k == "bspline":
        out["control_mm"] = [pt(row) for row in d["control_mm"]]
    elif k == "composite":
        out["segments"] = [transform_parametric(seg, T) for seg in d["segments"]]
    elif k == "section_trace":
        # the outline stays in the profile's frame; the frame and the target move
        out["origin_mm"] = pt(d["origin_mm"])
        for key in ("e1", "e2", "axis"):
            out[key] = vec(d[key])
        tg = dict(d["target"])
        tg["point_mm"] = pt(tg["point_mm"])
        dir_key = "normal" if tg["kind"] == "plane" else "axis"
        tg[dir_key] = vec(tg[dir_key])
        out["target"] = tg
    elif k == "offset":
        z_img = R @ np.array([0.0, 0.0, 1.0])
        if abs(float(z_img[2]) - 1.0) > 1e-9:
            raise ValueError("offset curves only transform under z-preserving poses")
        out["spine"] = transform_parametric(d["spine"], T)
    else:
        raise ValueError(f"unknown parametric kind {k!r}")
    return out


def from_parametric(d: dict):
    """Rebuild a curve from its seam-block JSON (the consumer-side inverse)."""
    k = d["kind"]
    if k == "circle":
        return Ellipse3D(np.asarray(d["center_mm"], float),
                         np.asarray(d["u_dir"], float), np.asarray(d["v_dir"], float),
                         float(d["radius_mm"]), float(d["radius_mm"]))
    if k == "ellipse":
        return Ellipse3D(np.asarray(d["center_mm"], float),
                         np.asarray(d["u_dir"], float), np.asarray(d["v_dir"], float),
                         float(d["a_mm"]), float(d["b_mm"]))
    if k == "arc":
        return Arc3D(np.asarray(d["center_mm"], float),
                     np.asarray(d["u_dir"], float), np.asarray(d["v_dir"], float),
                     float(d["radius_mm"]), float(d["t0"]), float(d["t1"]))
    if k == "ellipse_arc":
        return EllipseArc3D(np.asarray(d["center_mm"], float),
                            np.asarray(d["u_dir"], float), np.asarray(d["v_dir"], float),
                            float(d["a_mm"]), float(d["b_mm"]),
                            float(d["t0"]), float(d["t1"]))
    if k == "section_trace":
        return SectionTraceCurve(from_parametric(d["section"]),
                                 np.asarray(d["origin_mm"], float),
                                 np.asarray(d["e1"], float), np.asarray(d["e2"], float),
                                 np.asarray(d["axis"], float), dict(d["target"]))
    if k == "saddle":
        return SaddleCurve(np.asarray(d["branch_origin_mm"], float),
                           np.asarray(d["branch_axis"], float),
                           np.asarray(d["u_dir"], float),
                           np.asarray(d["v_dir"], float),
                           float(d["branch_radius_mm"]),
                           np.asarray(d["main_point_mm"], float),
                           np.asarray(d["main_axis"], float),
                           float(d["main_radius_mm"]), float(d["root_sign"]))
    if k == "bspline":
        return BSplineCurve(np.asarray(d["control_mm"], float), int(d["degree"]))
    if k == "line":
        return Segment3D(np.asarray(d["p0_mm"], float), np.asarray(d["p1_mm"], float))
    if k == "composite":
        return CompositeCurve([from_parametric(seg) for seg in d["segments"]],
                              closed=bool(d.get("closed", False)))
    if k == "offset":
        return OffsetCurve(from_parametric(d["spine"]), float(d["offset_mm"]))
    raise ValueError(f"unknown parametric kind {k!r}")
