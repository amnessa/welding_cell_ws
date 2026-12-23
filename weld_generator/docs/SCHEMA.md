# Weld Seam Dataset — Scene Schema

**schema_version: 2.6.0** — 1.0.0 frozen 2026-08-13; 1.1.0 D12/D16; 1.2.0 D18–D21; **2.0.0 (2026-08-15) removes `objects[].features`** — D17 withdrawn; **2.3.0 (2026-08-17)** adds `seams[].matches_joint_type`, `in_frame_fraction`, `visible_fraction` and **narrows `occluded_fraction`** to occlusion by another part.
Phase 0 deliverable of [`../notes/dataset_plan.md`](../notes/dataset_plan.md) §4.
Companion: [`PARAMETERS.md`](PARAMETERS.md).

---

## 0. What "frozen" means, and how to change it

Every field below has a reason to exist. Adding a field after Phase 4 forces a full
regeneration and invalidates every plotted number (`dataset_plan.md` §8).

Change policy, semver on `schema_version`:

| Change | Bump | Consequence |
|---|---|---|
| New **optional** field, absent readers unaffected | patch | none |
| New **required** field, or new enum member | minor | regeneration of affected splits |
| **Existing field's meaning narrowed or widened**, name and type unchanged | minor, and say so in the version note | regeneration; readers do not error, which is what makes this the dangerous one |
| Field removed, renamed, retyped, or unit changed | major | full regeneration, new release DOI |
| Enum member **retired** (kept valid, nothing emits it) | minor | none; the enum stays append-only |

`schema_version` is the *format*. `generator_version` is the *code that filled it in*.
They move independently: a generator bugfix that changes geometry bumps
`generator_version` and forces regeneration without touching `schema_version`.

**2.0.0 is a major bump because `objects[].features` — a required field — was removed** when
D17 was withdrawn (§2.2.1). The policy above says that costs a full regeneration and a new
DOI. It costs neither here, because **no scenes have been generated yet**; Phase 1 has not
started. Recorded anyway, because the policy is only worth having if it is applied when it is
free as well as when it hurts.

**2.6.0 renames one enum member of `noise_model.profile`: `d435i` is now `d435`**
(2026-12-23). The lab camera is a RealSense D435; the profile's four numbers are the D430 depth
module's, which both cameras share, so nothing but the name changes (`LIMITS.md` §6). Per the
table above the new name is a minor bump and the old one is retired: it stays valid, and nothing
writes it. Every stored scene of that profile was renamed in place
(`scripts/relabel_derived.py`) and takes the version string with it. `config_id` still hashes
the old spelling (`weldgen.hashing.PROFILE_ID_NAMES`), so no `scene_id` and no render draw moved.

**2.5.0 adds two enum members of `seams[].parametric.kind`: `ellipse_arc` and
`section_trace`** (2026-12-17), with an optional `base_cut` in a `swept_slab`'s `params`.
They carry the two strata of the box profile with a cut end (D29 families 8 and 9:
mitred on a plate, coped onto a pipe; §2.2, §2.5 and `LIMITS.md` §8). A minor bump per the
table above. Only scenes of those two strata use them, so no stored scene is affected and
every 2.3.0, 2.4.0 and 2.4.1 scene stays valid; a reader that rebuilds parts or seams
(`weldgen.geom.from_object`, `weldgen.curves.from_parametric`) needs the new forms before
it opens one of the two strata.

**2.4.1 adds one optional field: `seams[].iso_2553`** (2026-12-17), the ISO 2553 welding
symbol of a weld seam (§2.5.2). A patch bump per the table above: readers that do not know
the field are unaffected, and every 2.3.0 and 2.4.0 scene stays valid. It is a derived label,
so a stored corpus takes it from `scripts/relabel_derived.py` without regeneration; a scene
that gains the field takes the version string with it.

**2.4.0 adds one enum member: `contact_mode: "line"`** (2026-10-19), a cylinder resting on the
fixture table along a line. It exists because the D12 fixture twins were extended from the
six plate strata to all twelve: five curved families rest flat on a plate or strip like the
plate joints, but the saddle's main pipe lies on the table (user decision: on the table, not
in V-blocks). Minor bump per the table above; the affected split is `bench_phase4_fx`, whose
curved twins are new. Every 2.3.0 scene stays valid (the schema accepts both versions). One
consequence to remember: `schema_version` is hashed, so regenerating a 2.3.0 corpus with
this code reproduces its scenes exactly except for that string, and the stored content
hashes no longer match byte for byte.

**2.3.0 adds three `seams[]` fields and narrows one.** The narrowing is the part worth
reading: `occluded_fraction` used to mean *everything the sensor did not return* — occlusion,
image bounds and blind zone together. It now means **occlusion by another part** alone, with
framing split out into `in_frame_fraction` and the conjunction stored as `visible_fraction`.
A reader that kept using `occluded_fraction` would not error; it would silently answer a
different question. That is why the policy table now has a row for it.

`matches_joint_type` is the other change with teeth. `weldable` previously folded two
different claims together — *a torch can reach this* and *this is a weld the declared joint
type produces* — by rejecting off-class seams as `wrong_class_for_joint`. Every other
rejection means unreachable; that one meant reachable but off-label, so a baseline finding a
lap toe in an edge-joint scene would be scored as a false positive for a correct detection,
mixing taxonomy errors into the weldable-vs-interior metric that the whole lap/edge argument
rests on. Now `weldable` is reachability, `matches_joint_type` is taxonomy, and
`wrong_class_for_joint` is retired.

---

## 1. Conventions

These are load-bearing. Every one of them has caused a silent bug in somebody's pipeline.

| Concern | Convention | Why |
|---|---|---|
| **Length unit** | **millimetres**, everywhere, no exceptions | ISO 5817, root gap, thickness, plate stock are all specified in mm; the repo's CAD library is already mm (`MESH_SCALE=0.001`, admittance README §13). Metres appear only at the ROS boundary. |
| **Angle unit** | **degrees** in JSON, radians never stored | ISO 5817 states β in degrees; JSON is read by humans |
| **Array dtype** | `float32` for point data, `float64` for transforms/parameters | float32 at 1000 mm resolves ~6e-5 mm — far below any real tolerance. float64 for transforms so composition doesn't drift |
| **Transforms** | 4×4 **row-major**, nested lists, homogeneous, last row `[0,0,0,1]` | `T_world_x` maps a point in frame `x` to world: `p_world = T_world_x @ p_x` |
| **Naming** | `T_<to>_<from>` | reading left-to-right composes: `T_world_cam @ T_cam_pt` |
| **Handedness** | right-handed throughout | |
| **NaN/Inf** | never written; a missing value is `null` | JSON NaN is non-standard and breaks strict parsers |

### 1.1 Frames

Four frames, all right-handed.

**`world`** — the frame all stored geometry lives in. Everything in `cloud.npz` and
`seams.npz` is in world. Origin is the nominal workcell reference point. **+Z is up,
against gravity** — that is the only load-bearing part of the definition, because
`camera.elevation_deg` is measured from the world XY plane.

**Nothing is pinned to the origin.** The assembly pose is sampled (substream 3), and the
fixture, when present, is tilted and z-offset (D12). Pinning either would leak the answer:
a seam that always starts at the origin is trivially predictable, and a fixture whose
working surface is always `z = 0` teaches a model "contacts with the `z = 0` plane are
never weldable" — a rule that transfers to nothing.

**`part`** (one per object) — origin at the primitive's centroid, axes are the
primitive's own `(u, v, w)` (see §2.1). `T_world_part` places it.

**`joint`** — the canonical seam-local frame, one per scene, defined from **seam id 0**:

```
origin = seam0 start point (arc length s = 0)
+X     = unit seam tangent at s = 0
+Z     = the admissible torch axis at s = 0 (§2.6.1) — the dihedral bisector unless an
         obstruction forced a work-angle tilt, pointing into free space
+Y     = Z × X
```

Stored as `T_world_joint`. It exists so scenes are comparable after canonicalisation,
and because the tack rule (Phase 7) and the quality field are naturally expressed in it.
It is a *derived convenience*, not truth — `seams[].parametric` is truth.

**`cam`** — **OpenCV optical convention**: +X right, +Y **down**, +Z **forward along the
view axis**. Stated explicitly because ROS REP-103 body frames (+X forward, +Z up) and
ROS `*_optical_frame` differ, and mixing them silently mirrors every scene. `T_world_cam`
uses this convention. A consumer wanting the ROS body frame applies the standard
`(x,y,z)→(z,-x,-y)` rotation themselves.

### 1.2 The torch approach direction, and a sign disagreement in the literature

For a seam whose two faces have outward normals `n_A`, `n_B`:

```
approach_dir = unit(n_A + n_B)          # points FROM the seam TOWARD the torch
torch_z_axis = -approach_dir            # tool +Z points INTO the work
```

Both cited constructions are the same geometry with opposite sign conventions —
Yi et al. write `v₀ = v₁ + v₂`, Wang et al. write `Z_W = −(n_b + n_m)`. We store
`approach_dir` (torch-ward) and say so here so nobody has to guess.

### 1.3 What "the seam" means when the root gap is non-zero (D19)

**This is a definition, not a measurement, and the dataset must state which one it stores.**

At `g > 0` the two joint faces do not touch, so there is no single curve that is obviously
"the seam". Three candidates exist, they are **not** the same curve, and the spread between
them is `O(g)` — at the reference gap of 1,1 mm **[repo]** that is larger than the ~0,6 mm
RMSE the literature reports. A paper comparing against a dataset that never says which one
it used is comparing against an unknown systematic offset.

Let `F_A ⊂ Π_A` and `F_B ⊂ Π_B` be the two joint faces, separated by root gap `g`.

| Name | Definition | Symmetric in A↔B? | Moves with `g`? |
|---|---|---|---|
| **`nominal`** ← **STORED** | `Π_A ∩ Π_B`, the intersection of the two **extended supporting planes**, clipped to where both faces have support. The line the seam would occupy at `g = 0`. | yes — plane intersection is commutative | **no** |
| `root` | The boundary edge of the **terminating** face — the edge at which one face stops because the part ends there. For a T-fillet, the bottom edge of the standing plate's side face. | **no** — swapping which part terminates changes the curve | yes |
| `gap_mid` | Midpoints of the closest-point pairs between `F_A` and `F_B`. | yes | yes |

**`nominal` is the stored definition.** `seams[].parametric` and `seams[].sampled` are always
`nominal`. Three reasons, in order of weight:

1. It is a property of the **design**, not of the realized fit-up, so it does not move when
   `g` is resampled. That makes it the stable reference against which the other two are
   measured, rather than one moving target among three.
2. It is symmetric under A↔B relabelling. `root` is not, and an asymmetric ground truth
   silently encodes part ordering into the label.
3. It is continuous as `g → 0`, where all three converge — so the zero-gap and non-zero-gap
   scenes lie on one curve instead of two.

For a 90° fillet with the standing plate lifted by `g`, the three are collinear and offset by
`0`, `g/2`, `g` respectively. **That closed form does not survive D18** — once the included
angle is sampled over 60–120°, the offsets depend on `α`. So the generator does not publish a
formula; it emits `root` and `gap_mid` as **derived arrays** alongside `nominal` (§5.2), and
the conversion is read off numerically per scene.

That is what makes the Phase 4 D19 conversion table cheap: it is a subtraction over arrays
that already exist, not a re-derivation.

---

## 2. Naming registries

These are the strings that must be stable across joint types and across phases
(`dataset_plan.md` Phase 0, bullet 4).

### 2.1 Objects

Objects are listed in `objects[]`. Each has:

- `id` — `"A"`, `"B"`, `"C"`, … assigned in construction order; the fixture is always `"F"`.
- `role` — **`"workpiece"` | `"fixture"`**. Load-bearing, see §2.5.
- `object_id` — the `uint8` written per-point in `cloud.npz`. Workpieces are `0,1,2,…`
  in `objects[]` order; **the fixture is always `255`**, so workpiece ids stay
  contiguous from 0 no matter how many parts a scene has.
- `primitive` — the shape family, from the §2.2 registry. Parts are **plain slabs through
  Phase 5**; `prism` arrives in Phase 6a (D28 outlines); `swept_slab`, `cylinder` and
  `tube` arrive in Phase 6b.
- `outline_uv`, `outline_shape` — **prism only**: the CCW convex outline in the part's
  local u-v plane, and the D28 vocabulary entry it was sampled from. The prism is that
  polygon extruded over `w in [-t/2, +t/2]`; `dims_mm` stays `[L, W, t]` as the outline's
  bounding dims, so pose- and size-level consumers of the slab layout keep working.

**The fixture is optional (D12).** A scene contains at most one `role: "fixture"` object.
When absent, `joint.contact_mode` is `"free"` and no `object_id` 255 appears in the cloud.
Presence is sampled ~50/50 from Phase 2 onward and is **off throughout Phase 1**, so the
determinism gate is proven before resting-consistency placement exists.

The `objects[]` list is open-ended from day one. Phases 1–6 emit two workpieces and
optionally the fixture, but nothing in the schema assumes it, so 3-part assemblies later
cost no regeneration.

### 2.2 Face names, per primitive

Every primitive declares a local frame `(u, v, w)` and a **fixed** face-name registry.
The rule that makes this stable:

> **`w` is always the thickness axis** — the ISO 5817 `t`. For every slab in the dataset,
> the broad faces are `±w` and the edge faces are `±u`, `±v`.

That single invariant means the tack edge-margin rule (`2t` from a free edge, Phase 7)
and the linear-misalignment defect (`h` along `w`) are expressible without a per-joint
special case.

| Primitive | Local axes | Face names |
|---|---|---|
| `slab` (Phases 1–2, and the fixture) | `u` = length `L`, `v` = width `W`, `w` = thickness `t` | `+u` `-u` `+v` `-v` `+w` `-w` |
| `prepared_slab` (Phase 6b, D35 grooves) | `u` = length (seam direction), `v` = width with the prepared edge at v = 0, `w` = thickness (top at w = 0) | `+u` `-u` ends, `-v` back, `+w` `-w` broad, and the ISO 17659 preparation faces: `root` (root face), `fusion` (fusion face), `radius` (single-U's curved run; plane null, cylinder surface). Grooved seams store `seam_<i>_grooveroot` (the root-face-top gap centreline) IN PLACE of the D19 `_root`/`_gapmid` pair, which is square-prep only (D36). |
| `prepared_prism` (2026-09-07, D28 on grooved butts) | the `prepared_slab` frame (`u` seam direction, prepared edge on v = 0, material v <= 0, top at w = 0) with a `prism` outline (`outline_uv` CCW, seam edge = vertices 0->1) | `+w` `-w` caps, `root` / `fusion` / `radius` (the prepared edge, as on `prepared_slab`), `s1` … `s{k-1}` (the outline's other sides; `s1` and `s{k-1}` are the notched end faces, planar). `s0` IS the prepared edge and is not a face. Cross-section identical to the rectangular primitive by construction (`PreparedSlab` is the edge oracle). |
| `prism` (Phase 6a, D28 outlines) | `u`, `v` = outline plane, `w` = thickness `t` | `+w` `-w` (the caps — deliberately the slab's broad-face names, so `±w`-based classification is untouched), `s0` … `s{k-1}` (side rectangles; `s0` spans outline vertices 0→1, which the layouts pin as the seam-bearing edge) |
| `swept_slab` (Phase 6, curved plate) | `u` = sweep parameter, `v` = width, `w` = thickness | `+u` `-u` (end caps), `+v` `-v` (lateral swept), `+w` `-w` (broad offset surfaces). With `params.base_cut` (2.5.0: the box profile with a cut end) the `-v` end is CUT by the surface the band lands on, in the two forms a `tube`'s `base_cut` has: `{"kind": "plane", "n_local", "d"}` (a mitre; the face has a `plane`) or `{"kind": "cylinder", "point_local", "axis_local", "radius_mm"}` (a fishmouth; the face has a cylinder `surface`). The bottom is then at `cut(x, y) + z0_mm`, so `z0_mm` is the root gap along the band's axis and no longer the bottom; `z1_mm` stays the flat top. `weldgen.geom.from_object` builds either |
| `cylinder` / `tube` (Phase 6) | `w` = axis | `lateral+` (outer), `lateral-` (inner, tube only), `+w` `-w` (caps) |

**Face reference string:** `"<object_id>:<face_name>"` → `"A:+w"`, `"F:+w"`, `"B:-v"`.

#### 2.2.1 Where part-geometry diversity comes from

Not from procedural features. An earlier revision (D17) proposed generating chamfers, holes,
slots, notches and stiffeners on the slabs; **it was withdrawn 2026-08-15**. Those features
were decoration dressed as diversity — they would have let the D11 "held-out geometry" split
*claim* held-out geometry while really holding out dimensions with cosmetic variation on top.

The honest position, which the rest of these docs now state plainly:

| Phase | Part geometry | What the D11 split actually holds out |
|---|---|---|
| 1 – 5 | plain slabs | **dimensions** |
| 6 | `swept_slab`, `cylinder`, `tube` — curved plates, pipe-on-plate | genuine geometry |
| 9 | scanned MDF workpieces | genuine geometry, with real saw kerf, edge break, warp and paint |

Phase 6 and Phase 9 are where varied geometry is the *point* rather than the garnish, and
scanned parts carry the kind of irregularity no feature vocabulary reproduces honestly.

### 2.3 The scene face registry

`faces[]` in `scene.json` is a flat, scene-wide list. Its index **is** the per-point
`face_id` in `cloud.npz`:

```jsonc
"faces": [
  { "face_id": 0, "ref": "A:+w", "object": "A", "name": "+w",
    "plane": { "n": [0,0,1], "d": -8.0 },     // n·p + d = 0, n outward
    "area_mm2": 24000.0 }
]
```

Cost: a few hundred bytes. Buys three things — free per-point **face segmentation
labels** (a superset of the per-part A/B/intersect masks that K-Net-style methods
consume, `thesis_direction_handoff.md` §3), a stable `face_id → ref` map, and the plane
equations that both the D4 verification function (Phase 2) and the Phase 4 plane-pair methods need.

`plane` is `null` for non-planar faces (Phase 6); those carry `surface` instead
(`{"kind":"cylinder","axis":[...],"point":[...],"radius_mm":...}`).

### 2.4 `face_pair` canonical ordering

Always a 2-element list, sorted by `(object_id, face_name)` lexicographically, with the
fixture `"F"` sorting **last**. So `["A:+w", "B:-v"]`, never the reverse. String equality
on the pair is therefore meaningful.

### 2.5 `role`, and why the fixture forces it

When a scene contains the fixture (the steel plate the magnets hold the MDF against —
sampled ~50/50 from Phase 2, D12), a plate standing on it produces a contact line with:

- two **exterior** faces (`A:-w` and `F:+w`),
- a clean 90° dihedral,
- a bisector that escapes to free space.

It passes rule **D4** in full and would be labelled `weldable: true`. It is not — welding
the workpiece to the fixture is exactly the failure you are trying to avoid.

So D4 gains a semantic precondition: **both faces must belong to objects with
`role == "workpiece"`.** Failing that yields `reject_reason: "fixture_contact"`.

This is worth stating in the paper rather than hiding: the rejection is *not* derivable
from geometry. A purely geometric seam detector — including both of our baselines — cannot
distinguish the part–fixture contact line from a genuine fillet. That makes
`fixture_contact` the most interesting class in the weldable-vs-interior confusion metric
(`dataset_plan.md` §7), and it is a hard negative that only exists because the fixture is
in the scene.

**Why sampled rather than always (D12).** The hard negative only pays if there is a
fixture-free control to compare it against — that pairing is the Phase 4 plot quantifying
how much published seam-extraction performance is an artifact of pre-isolated workpieces.
Uniform presence makes the dataset harder without making it informative. See `twin_key`
(§6.4) for how the on/off arms are joined.

### 2.5.1 `seam_class` — what KIND of weld a seam is (D22)

Derived from the faces that form it, never declared — the same discipline as
`quality_level`. Slab faces split into **broad** (`±w`, the two large faces) and **edge**
(`±u`, `±v`):

| `seam_class` | Faces | Dihedral | Joint |
|---|---|---|---|
| `fillet` | face × face | 60–120° | T, corner (inside weld) |
| `butt` | face × face | ~180°, coplanar | butt centreline |
| `lap_toe` | **edge × face** | ~90° | lap — the edge of one part against the *face* of the other |
| `edge` | **edge × edge** | ~180°, coplanar | edge joint — *both* parts contribute an edge |

**The joint type determines which classes are legitimate**, and this is what keeps the
type label honest:

| `joint.type` | allowed | why |
|---|---|---|
| `T` | `fillet` | |
| `corner` | `fillet`, `edge` | weldable from inside *and* outside |
| `butt` | `butt` | the short runs across the plate thickness at the ends are not seams |
| `lap` | `lap_toe` | edge of one part, face of the other — never edge-to-edge |
| `edge` | `edge` | a weld along the *surface* of one part is a lap toe, not an edge weld |

Off-class seams are real geometry, so they are kept as `weldable: false` with
`reject_reason: "wrong_class_for_joint"` rather than dropped — they are exactly what a
geometric method returns when it does not know what kind of joint it is looking at.

Before this rule an `edge` scene reported four edge welds when two of them were lap toes,
and a `butt` scene emitted a rectangle of seams whose short sides merely tracked the plate
thickness.

### 2.5.2 `seams[].iso_2553` — the welding symbol of a weld seam (schema 2.4.1)

ISO 2553:2013 is the drawing notation for a weld. `seam_class` says what kind of weld a seam
is in the generator's terms; `iso_2553` says it in the standard's, for every seam that is a
weld of the joint (`weldable` and `matches_joint_type` both true). Other seams carry `null`.
Derived by `weldgen/symbols.py` (`rule_version: "weldsymbol-0.1"`) from the joint type, the
preparation, the seam class, the face pair, the throat and the gap: no draw.

```jsonc
"iso_2553": {
  "rule_version": "weldsymbol-0.1",
  "elementary": "fillet",          // the elementary symbol, by its name in Table 1
  "table_1_no": 10,                // ... and its number there
  "side": "arrow",                 // 4.7.2.1, with the arrow pointing at THIS seam
  "size": {"letter": "a", "mm": 3.5},   // clause 5; null where no dimension is written
  "all_around": false,             // 4.5.2, the weld all-around symbol
  "root_gap_mm": null,             // 6.2, butt only
  "groove_angle_deg": null,        // 6.3, V and bevel only
  "tail": {"process_iso_4063": null, "position_iso_6947": null,
           "filler": null, "quality_iso_5817": null}     // 4.8: not modelled
}
```

| `seam_class` | `joint.type` | Elementary symbol (Table 1 no.) | Basis |
|---|---|---|---|
| `fillet` | T, corner | fillet (10) | ISO 9692-1 refs 3.1.1, 3.1.3: the standard's own column "Symbol (in accordance with ISO 2553)" |
| `lap_toe` | lap, edge | fillet (10) | ISO 9692-1 ref 3.1.2; ISO 2553 Annex B, "Lap / Fillet" |
| `edge` | corner (the outside weld) | fillet (10) | ISO 2553 Annex B, "Corner / Fillet, over 30° and less than 135°"; ISO 9692-1 ref 4.1.1 draws both welds of a corner with the fillet symbol |
| `edge` | edge | edge (19) | ISO 2553 Table 1; Annex B, "Edge, 0° to 30°" |
| `butt` | butt, square | square butt (1) | ISO 9692-1 refs 1.2.1, 2.1 |
| `butt` | butt, single V | single-V butt (2); drawn from row 1.5: with broad root face (3) | ISO 9692-1 refs 1.3, 1.5 |
| `butt` | butt, single bevel | single-bevel butt (4) | ISO 9692-1 ref 1.9.1 |
| `butt` | butt, single U | single-U butt (6) | the symbol of ISO 9692-1 ref 1.8; the drawn section is ours (LIMITS.md A8) |

The other fields:

- **`size`** (clause 5). A fillet carries `a`, the nominal throat (5.5.1), which is
  `fit.throat_thickness_mm` = 0.7 × the thinnest gauge. That is the generator's throat, not
  a designed one: on 1 mm sheet it is 0.7 mm. A butt weld carries none, which the standard
  reads as full penetration (5.4.1). An edge weld's dimension is its weld metal thickness
  (5.10), which is not modelled: `null`.
- **`side`** (4.7.2.1). `"arrow"`: the weld is made from this seam's side, so with the arrow on
  this seam the symbol sits on the continuous line. `"other"`: the root-side seam of a grooved
  butt, whose weld is made from the face the groove opens on (`+w`), so the symbol would sit
  on the dashed line (system A). A T-joint's two fillets are two welds, each `"arrow"` on its
  own seam; the two are not combined into one double-sided symbol.
- **`all_around`** (4.5.2). True for a closed seam around a non-circular section: the box
  profile. A seam around a circular section (pipe on plate, tilted pipe, saddle) does not take
  it: "Welds extending around the circumference of a circular section ... do not require the
  use of the weld all-around symbol".
- **`root_gap_mm`, `groove_angle_deg`** (clause 6): what MAY be written with a butt symbol and
  the scene already holds. A U's radius and root face are not part of a symbol (6.4); they are
  in `joint.groove`.
- **`tail`** (4.8). Process (ISO 4063), position (ISO 6947), filler and REQUIRED quality level
  are not modelled, and the nulls say so. `joint.quality_level` is the ISO 5817 level the
  FIT-UP satisfies, which is not the level a drawing requires of the weld.

Two limits of the label. The fillet symbol of ISO 9692-1 Tables 3 and 4 carries the footnote
"Symbol is only applicable for α = 90°", and the scenes run from 60 to 120°: the symbol is
written all the same (ISO 2553 Annex B gives it to every corner between 30 and 135°), and the
angle is in `joint.included_angle_deg` and `seams[].dihedral_deg`. And there is ONE symbol per
seam: along a tilted pipe or a saddle the local angle between the walls changes, and a
workshop changes the weld detail with it (EN 1993-1-8 7.3.1(2): "a butt weld, a fillet weld, or
combinations of the two"); the label does not.

### 2.6 `reject_reason` vocabulary — frozen

| Value | Meaning |
|---|---|
| `null` | seam is weldable (`weldable: true`) |
| `fixture_contact` | one or both faces belong to a `role: "fixture"` object (§2.5) |
| `interior_face` | one or both faces have no exterior support (HPR / construction) |
| `bisector_blocked` | no admissible torch axis clears the nozzle cone (§2.6.1) |
| `degenerate_dihedral` | dihedral angle outside `[dihedral_min_deg, dihedral_max_deg]` |
| `no_contact` | faces separated by more than `contact_tol_mm` along the candidate line |
| `too_short` | shorter than `min_seam_length_mm`, or running across the joint rather than along it (§2.6.2) |
| `toe_of_centreline` | an intersecting line bounding a coplanar centreline's gap — the weld's toe, not a separate seam |
| ~~`wrong_class_for_joint`~~ | **retired 2.3.0.** Off-class seams now carry `matches_joint_type: false` and stay `weldable`. Kept in the enum so it remains append-only; nothing emits it |

Adding a member is a **minor** bump (§0). Precedence when several apply is the table order,
top to bottom, and the applied order is recorded so it is never ambiguous.

#### 2.6.1 `bisector_blocked` — the torch may tilt off the bisector

The bisector is where a torch *wants* to sit, not the only place it may sit. A welder
tilts the gun off it when something is in the way, up to a **work angle** beyond which the
arc no longer reaches both members. So the test is: try the bisector, then progressively
larger tilts, and accept the first axis whose whole nozzle cone clears at every sample
point along the seam. The accepted axis — not the bisector — is what `approach_dir`
stores and what defines the `joint` frame's `+Z` (§1.1).

Two bounds keep it physical:

- `max_work_angle_deg` (45°) caps the tilt outright;
- the axis must keep a **positive component along both face normals** — the torch still
  has to face both members it is fusing. This is what does the real work on acute joints:
  in a 30° nook the two normals are 150° apart, so almost no tilt is admissible, while on
  a coplanar edge joint the two normals coincide and a whole hemisphere opens up.

Pinning the axis to the bisector was not a conservative simplification but a wrong one.
An edge joint's two faces are coplanar, so its bisector runs horizontally — exactly
tangent to the fixture the parts lie on — and the lower half of the cone was buried in
the table. With D12's fixture switched on, **39 of 40 edge scenes lost their only seam**.

#### 2.6.2 `too_short` — cross-runs are told by direction, not by length

A joint has a direction and its welds run along it; the runs across the plate at either
end are real geometry but are not what anyone means by "the seam". A shorter candidate
more than `cross_run_tol_deg` (45°) off that direction is demoted.

The direction is the **principal axis of the candidate tangents, each weighted by its own
length**, computed over workpiece pairs only and over candidates still in the running at
that point. Every one of those qualifiers fixes a real failure:

- *length instead of direction* — a lap with a deep overlap has end runs as long as its
  toes, so no threshold separates them and the seam count doubles;
- *the longest single candidate instead of the principal axis* — on an edge joint between
  plates wider than their shared run, the longest candidate is itself a cross-run, and
  following it deleted the real seam in 15 scenes out of 40;
- *including fixture pairs* — the table is far larger than the joint, so its contact runs
  set a dominant direction of their own and demoted a quarter of a T-joint's fillets;
- *including already-rejected candidates* — on a plate shorter along the seam than it is
  wide, its own out-of-class lap toes outvoted the edge weld and deleted it.

### 2.7 Seam ids

Assigned after sorting all candidates by

```
(0 if weldable else 1, face_pair[0], face_pair[1], round(start_mm,6), round(end_mm,6))
```

then numbered `0…n-1`. Ids are stable for a given scene but **must not** be used to match
constructed against rediscovered seams in the Phase 2 gate — match those geometrically
(Hungarian assignment on Chamfer distance). Seam id 0 defines the `joint` frame (§1.1),
which is why weldable seams sort first.

---

## 3. Directory layout

### 3.1 A single scene

```
<scene_id>/
  scene.json          # everything in §4
  cloud.npz           # §5.1
  seams.npz           # §5.2
  scene.sha256        # §6.2 content hash, one hex line
  mesh_<id>.ply       # convenience only (--emit-meshes / scripts/emit_meshes.py), unhashed
  render.json         # TIER 2 (Phase 8): render_id, draws, twin-gate report, view list
  render.sha256       # tier 2: sha256 over every view's depth + masks + resolved render config
  views/<k>/          # tier 2: k = 0 is the tier-1 camera (the twin), 1..N-1 are drawn
    rgb.png           #   8-bit RGB  (D10: stored, never benchmarked on)
    depth.png         #   uint16, 0.05 mm per unit, 0 = no return (z along the optical axis)
    depth_valid.png   #   uint8 {0,255}
    mask_seam.png     #   uint8: seam id + 1 for weldable seams (maskrule-0.1: 2 mm physical width,
                      #   analytic ray-cast visibility, no blind zone)
    mask_tack.png     #   uint8: tack index + 1 (D38 intervals on the seam polyline)
    mask_object.png   #   uint8: object_id + 1 workpieces, 255 fixture, 254 environment, 0 none
    mask_clutter.png  #   uint8, clutter renders only: clutter instance 1..n, 0 none (clutter is
                      #   254 "environment" in mask_object)
    view.json         #   K, T_world_cam, width, height, view_kind, draw record, per-file hashes
```

**The tier-2 layer never touches tier 1.** `scene.json`, the `.npz` files and `scene.sha256`
are byte-identical whether or not a scene has been rendered; `scene.json`'s reserved `rgb` and
`depth` keys stay `null` and the render layer lives entirely in `render.json`
(`docs/render.schema.json`). That is what keeps `generate(config, seed)` on a clean machine
reproducing the released hash (§6.2) after rendering, and it is why a tier-1-only user can
ignore tier 2 completely. The full design is `notes/dataset_plan.md` Phase 8.

**Clutter (render schema 1.1.0, 2026-12-17).** A render config with a `clutter:` block
(`configs/render/lab_v1_clutter.yaml`, rule `clutter-0.1`, and since 2026-12-22 `lab_v2_surface_clutter.yaml`, rule `clutter-0.2`; `weldgen/render/clutter.py`) adds
objects that lie on a welding bench around the assembly: CC0 workshop models, plate, pipe and
box-section offcuts in the dataset's materials, and welding magnets. They exist only in the
render; tier 1 is unchanged. `render.json` then carries `base_render_id`, the render_id of the
same config without its clutter block: the appearance and camera draws come from it, so the
views, lights, materials and substrate are those of the plain render of the scene. The clutter
itself is drawn from `render_id` and recorded object by object under `draws.clutter` (kind,
model and resting pose or offcut dimensions and material, yaw, position, `T_world_model`).
Placement keeps view 0 a twin: no clutter hides, from the tier-1 camera, a point tier 1 sees;
in a drawn view clutter may hide at most half of the visible primary seam, and the masks drop
the hidden part (`masks.seam_points_hidden_by_clutter` per view in `view.json`).

**The look option (render schema 1.3.0, 2026-12-22).** A config with a `look:` block
(`configs/render/lab_v3.yaml`, rule `look-0.2`) changes colour only. `draws.look` names the rule and
the metal library's hash; `draws.textures` then holds that library's stock per part with `tile_mm`,
`lightness` (mean reflectance relative to clean steel) and `roughness`; every view
carries `exposure`: the gain `ev` applied to the linear image before the tone curve, the mean grey
level it aimed for and the one it reached, the share of saturated pixels, `part_level` (median grey
level of the parts) and `drawn_level` (below `target_level` where the view was exposed longer because
its parts were too dark). The key light's
`azimuth_deg` turns about the vertical in these renders (about the world's y axis in the earlier ones).

**The distance option (render schema 1.4.0, 2026-12-23).** A config with a `depth_range:` block
(`configs/render/lab_v3_range.yaml`, rule `range-0.1`) keeps the workpieces out of the sensor's blind
zone in the drawn views. Each of those carries `nearest_part_mm`, the depth of the nearest workpiece
vertex (at least the profile's `min_z_mm` plus `margin_mm`), and, where the camera was moved back for
it, `standoff_before_range_mm`, the distance the framing asked for; a retried view that was moved back also
carries `min_seam_px`, the seam length asked of it. View 0 stays the tier-1 camera. `train_v1` holds
both kinds: 1.3.0 for its `stereo_good` scenes, 1.4.0 for the others.

**Drawn views and the retry stream (`view-retry-1`, 2026-12-17).** Views 1..N-1 are drawn
in order from one stream, each until a primary seam is visible enough (`drawn_views` in the
render config), at most `max_attempts` times. A view still not drawn then is drawn the same
way from its OWN stream, sha256(scene_id | render_id | view-retry | k), up to 2000 times, and
`view.json` records `draw_stream: "retry"` with `retry_attempts`; only a view that fails that
too is `view_kind: "undrawable"` (no files). The main stream is never touched, so every view
drawn before the rule is drawn exactly as before. Before it, `train_v1` had 24 undrawable
views of 36 000 (short seams on a large plate: one attempt in a few hundred succeeds); the
retry draws all of them, in 2 to 380 attempts. The full render of 2026-12-23 (4200 scenes) has
all its 42 000 frames.

Meshes are **not** written per scene. Parts are parametric primitives; `scene.json`
carries the primitive and its dims, and the generator reconstructs the exact mesh. Only
non-primitive geometry (Phase 6) writes a `.ply`, into the shared `assets/parts/` library
keyed by `part_geometry_id`. This avoids duplicating ~20 identical slab meshes across
every scene, and it is what makes the D11 split possible — see §5.4.

A `--emit-meshes` flag writes per-scene `mesh_<id>.ply` for CloudCompare work (Phase 5).
Those are a convenience artifact, excluded from the content hash.

### 3.2 A release

```
release_v<X.Y.Z>/
  README.md               # schema, ranges, baseline numbers
  MANIFEST.json           # generator_version, schema_version, config set, scene count
  index.jsonl             # one flat row per scene — see §5.3
  splits.json             # §5.4
  configs/                # the exact YAML parameter files used
  assets/parts/           # non-primitive meshes, keyed by part_geometry_id
  scenes/
    <shard>/<scene_id>/   # shard = first 2 chars of scene_id, above ~10k scenes
```

`scene_id = "<config_id>-<seed:010d>"`, where `config_id` is the first 8 hex chars of
the sha256 of the canonical config. Self-describing, collision-free across presets, and
regenerable — you can reproduce any single scene from its id alone.

---

## 4. `scene.json`

```jsonc
{
  "schema_version": "1.0.0",
  "generator_version": "0.1.0",
  "scene_id": "3f9a21c4-0008412337",
  "config_id": "3f9a21c4",
  "seed": 8412337,
  "tier": 1,
  "twin_key": "a91cf3e2b7d40518",  // §6.4 — joins ablation arms with identical geometry

  "units": { "length": "mm", "angle": "deg" },

  "joint": {
    "type": "T",                  // T | corner | butt | lap | edge
    "seam_shape": "line",         // line | arc | spline | closed
    "quality_level": "C",         // ISO 5817 level the sampled defects satisfy — PARAMETERS.md §3
    "contact_mode": "flat",       // free | flat | on_edge | propped | line (2.4.0);  "free" ⟺ no fixture (D12)
    "included_angle_deg": 90.0,   // D18 — DESIGN nominal, ISO 9692-1. NOT a defect, NOT dihedral_deg
    "in_plane_yaw_deg": 23.8,     // D28 (Phase 6a) — rotation of B about the contact-face normal,
                                  // T and lap only; 0 elsewhere and in pre-6a corpora. NOT dihedral:
                                  // it rotates the seam within A's face, breaking the
                                  // seam-parallel-to-plate-edge prior. Support-bounded per scene
    "stack_offset_mm": null,      // D18 — lap/edge only; lap: 0 < offset < L, edge: 0. null otherwise
    "prep": "square"              // ISO 9692-1 preparation class; "square" for all of Phases 1–6
  },

  "seam_definition": "nominal",   // D19 §1.3 — which of the three curves seams[] stores

  "accessibility": {              // the parameters that decide `bisector_blocked` — recorded so
    "torch_clearance": {          // every reject_reason is reproducible without rerunning
      "half_angle_deg": 30.0,     // a real nozzle is a cone, not a ray
      "standoff_mm": 15.0
    },
    "dihedral_min_deg": 30.0,
    "dihedral_max_deg": 170.0,
    "max_work_angle_deg": 45.0,   // how far the torch may tilt off the bisector (§2.6.1)
    "contact_tol_mm": 3.0,        // tracks root gap AND linear misalignment; capped by thickness
    "coplanar_tol_mm": 0.5,       // "same plane?", measured AT THE SEAM, not between face centres
    "cross_run_tol_deg": 45.0,    // off-axis angle past which a shorter run is a cross-run (§2.6.2)
    "min_seam_length_mm": 10.0
  },

  "objects": [
    { "id": "A", "role": "workpiece", "object_id": 0,
      "primitive": "slab", "dims_mm": [200.0, 120.0, 8.0], "thickness_mm": 8.0,
      "part_geometry_id": "slab_200.0x120.0x8.0",
      "mesh": null,
      "T_world_part": [[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]] },

    { "id": "B", "role": "workpiece", "object_id": 1,
      "primitive": "slab", "dims_mm": [200.0, 90.0, 8.0], "thickness_mm": 8.0,
      "part_geometry_id": "slab_200.0x90.0x8.0",
      "mesh": null,
      "T_world_part": [[...]] },

    // present in ~50% of scenes from Phase 2 (D12); absent ⟺ contact_mode "free"
    { "id": "F", "role": "fixture", "object_id": 255,
      "primitive": "slab", "dims_mm": [600.0, 400.0, 10.0], "thickness_mm": 10.0,
      "part_geometry_id": "slab_600.0x400.0x10.0",
      "mesh": null,
      "T_world_part": [[...]] }        // tilted ±10°, working surface NOT pinned to z = 0
  ],

  "faces": [
    { "face_id": 0, "ref": "A:+w", "object": "A", "name": "+w",
      "plane": { "n": [0.0, 0.0, 1.0], "d": -8.0 }, "surface": null,
      "area_mm2": 24000.0 }
    // … one entry per face of every object, including the fixture
  ],

  "fit": {
    "root_gap_mm": 1.1,                    // ISO 6520-1 no. 617
    "linear_misalignment_mm": 0.4,         // no. 5071, along w
    "angular_misalignment_deg": 0.8,       // no. 508  (Annex B — see PARAMETERS.md §2.3)
    "throat_thickness_mm": 5.6             // aA, the 617 limit depends on it
  },

  "T_world_joint": [[...4x4...]],

  "seams": [
    {
      "id": 0,
      "weldable": true,
      "reject_reason": null,
      "face_pair": ["A:+w", "B:-v"],
      "parametric": {
        "kind": "line",                    // line | arc | bspline
        "p0_mm": [0.0, 0.0, 0.0],
        "p1_mm": [232.0, 0.0, 0.0]
      },
      "length_mm": 232.0,
      "dihedral_deg": 90.0,          // the SEAM's dihedral — a lap joint has 0° included
                                     // angle and a 90° seam dihedral. Not the same quantity (D18)
      "sampled": { "array": "seam_0", "density_per_mm": 10.0, "n": 2321 },
      "matches_joint_type": true,   // reachability and taxonomy are separate — §2.5.1
      "occluded_fraction": 0.34,    // hidden by ANOTHER PART; near-binary on a straight seam
      "in_frame_fraction": 0.71,    // inside the image and past the blind zone — the graded axis
      "visible_fraction": 0.66      // what the sensor returns = mean(seam_<i>_visible)
    },
    {
      "id": 3,
      "weldable": false,
      "reject_reason": "fixture_contact",  // §2.5 — geometrically indistinguishable from a fillet
      "face_pair": ["A:-w", "F:+w"],
      "parametric": { "kind": "line", "p0_mm": [...], "p1_mm": [...] },
      "length_mm": 200.0,
      "dihedral_deg": 90.0,
      "sampled": { "array": "seam_3", "density_per_mm": 10.0, "n": 2001 },
      "matches_joint_type": false,  // real geometry, but not this joint type's own weld
      "occluded_fraction": 0.12,
      "in_frame_fraction": 1.0,
      "visible_fraction": 0.88
    }
  ],

  "tacks": {                               // Phase 7 (D38); null unless emit_tacks set
    "rule_version": "tackrule-0.1",        // weldgen/tacks.py - versioned rule, D8:
    "params": {                            // convention, never geometric truth; the
      "k_max": 33.0, "d_abs_mm": 400.0,    // block is a PURE function of scene.json +
      "k_min": 10.0, "tack_len_per_t": 4.0,// seams.npz, computable retroactively
      "tack_len_min_mm": 10.0, "tack_len_max_mm": 50.0, "margin_per_t": 2.0,
      "t_mm": 6.0,                         // min(t_A, t_B) - the ISO 5817 reading
      "phase_by_seam": {"0": 0.4173}       // D39: closed loops only - rotation is
    },                                     // sha256(scene_id, seam_id)-derived and
    "points_mm": [[24.0,0.0,0.0], [208.0,0.0,0.0]],  // RECORDED; Phase 4 tack scoring
    "seam_id": [0, 0],                     // must be rotation-invariant on closed seams
    "arclength_mm": [24.0, 208.0],         // effective-end tacks sit AT the margin
    "tack_length_mm": [24.0, 24.0],        // a tack is a short weld, clip(4t, 10, 50)
    "order": [0, 1]                        // scene-global weld sequence: ends->centre->
  },                                       // bisect; opposite pairs on loops; same-class
                                           // seams interleaved round-robin (stagger)

  "camera": {
    "model": "pinhole",                    // no distortion in tier 1; stated, not implied
    "K": [[674.0,0.0,640.0],[0.0,674.0,360.0],[0.0,0.0,1.0]],
    "width": 1280, "height": 720,
    "T_world_cam": [[...4x4...]],          // OpenCV optical convention, §1.1
    "standoff_mm": 750.0,
    "elevation_deg": 55.0
  },

  "noise_model": {                         // params only; the realization is NOT stored — §5.1
    "kind": "stereo_z2",
    "profile": "d435",                     // D16 — d435 | stereo_good | stereo_poor
    "subpixel_px": 0.08,
    "baseline_mm": 50.0,
    "focal_px": 674.0,
    "min_z_mm": 280.0,                     // the sensor's blind-zone bound, not a schema constant
    "lateral_sigma_px": 0.8,
    "grazing_dropout_deg": 75.0,
    "seed": 8412337
  },

  "cloud": {
    "file": "cloud.npz",
    "frame": "world",
    "sampling_mode": "area_uniform",       // area_uniform | camera_raster — §5.1
    "density_per_mm2": 1.0,
    "n_points": 184203
  },

  "rgb": null,                             // tier 2 only
  "depth": null,

  "provenance": {                          // EXCLUDED from the content hash — §6.2
    "created_utc": "2026-08-13T14:31:07Z",
    "git_commit": "9dd4212",
    "python": "3.12.3",
    "numpy": "2.3.5",
    "trimesh": "4.12.2",
    "open3d": "0.19.0"
  }
}
```

### 4.1 Notes on specific fields

- **`weldable: false` seams are kept, never dropped.** Free hard negatives, and they
  document what the accessibility rule rejected. Fixture-present scenes have at least one
  `fixture_contact` on top of whatever the joint geometry rejects (§2.5).
- **`parametric` is the truth; `sampled` is a convenience.** The parametric form is what
  makes "10 dots per mm, or 50 if someone asks" real — resampling needs no regeneration.
  If the two ever disagree, `parametric` wins.
- **Curved seams (Phase 6b, D33).** `parametric.kind` extends to `arc`, `circle`,
  `ellipse` (plane∩cylinder), `saddle` (cylinder∩cylinder, branch-parametrized
  quadratic), `composite` (chained exact segments — the tube-on-plate rounded
  rectangle), and `bspline` (**constructed input only**, never a fitted intersection —
  the swept configurations draw the seam first and sweep the part along it).
  Schema 2.5.0 adds two for the box profile with a cut end: `ellipse_arc` (an open
  elliptical arc, `center_mm`, `u_dir`, `v_dir`, `a_mm`, `b_mm`, `t0`, `t1`; a member
  of the `composite` a MITRED box profile meets a plate along, four lines and four
  quarter ellipses) and `section_trace` (a profile's outline, `section`, in the frame
  `origin_mm`, `e1`, `e2`, `axis`, traced along `axis` onto `target`, a plane or a
  cylinder: the box profile coped onto a pipe, one quadratic per outline point as
  the `saddle` is, parametrized by the OUTLINE's arclength). Per-kind
  parameters are written by `weldgen.curves.to_parametric` and rebuilt by
  `from_parametric`; every position and tangent is analytic, so D1's exactness claim
  carries over unqualified. Conventions: `closed: true` marks full intersection curves;
  the arclength coordinate `s` wraps at `length_mm` and `s = 0` is the curve's own
  parameter origin (φ = 0 in the stored frame) — endpoint-based rules (tacks, MPS) use
  the wrap convention instead of endpoints. `length_mm` is total arclength.
  `dihedral_deg` becomes a `{min, max, mean}` summary on curved seams, with the
  per-sample array stored as `seams.npz:seam_<i>_dihedral`. Non-planar faces populate
  `faces[].surface` (cylinders: `{kind, axis, point_mm, radius_mm}`, written by the
  Phase 6b constructors), and `cloud.max_chord_error_mm` records the worst tessellation
  chord error (D34, gated ≤ 0,25 mm — the label never carries it, only the sampled
  input does).
- **`visible_from_cam` is geometry, not sensor yield.** Framed, in range, front-facing,
  unoccluded — and nothing else. Grazing-incidence dropout is *not* in the mask: a steeply
  viewed surface is visible, the stereo matcher simply fails on it. That is a sensor effect
  and it lives in `noise.apply`, which returns its own validity mask. Keeping the two apart
  is what lets `occluded_fraction` stay a statement about geometry, comparable across the
  three sensor profiles rather than confounded with them.

- **A seam is not subject to the facing test.** A surface point cannot be seen from behind
  its own face; a seam point lies on the crease, on the boundary of *both* solids, and is
  visible from far more than the 90° either side of its bisector. `approach_dir` is used
  only to lift the ray origin off the two faces that form the seam. Treating it as a
  surface normal returned `occluded_fraction: 1.0` for every seam in the first Phase 3
  scenes.

- **`weldable` is reachability; `matches_joint_type` is taxonomy.** A seam that is
  `weldable: true, matches_joint_type: false` is a real weld — a torch reaches it and fusing
  it would join metal — that this joint type does not declare as its own. The lap toe on the
  far side of an unequal-width edge joint is the canonical case. **`primary` = both true**,
  and that is what supervision targets and what the omission policy tests.

  Report against primary seams, against all weldable seams, or both; the gap between those
  two numbers is itself a result, because it measures how often a declared joint type
  under-describes its own scene. `index.jsonl` carries `n_weldable` and `n_primary` so the
  gap is one subtraction.

- **`occluded_fraction` and `in_frame_fraction` are different physics, stored apart.**
  Occlusion is another part in the way: pure geometry, independent of the sensor, and
  **near-binary** on a straight seam because a convex occluder spans the run the two parts
  share to begin with. Framing is the image edge and the blind zone, and it cuts a seam
  *partway* — so `in_frame_fraction` is the field that carries a **graded** visibility axis.
  Keeping them separate lets a consumer filter on one without the other, and it is what
  makes an error-vs-visibility curve a curve rather than two points.

- **`occluded_fraction` is per seam, not per scene.** A scene can have one fully visible
  and one fully hidden seam; that is the point.
- **`throat_thickness_mm` (`aA`)** is in `fit` because the ISO 5817 no. 617 root-gap limit
  is a function of it. See `PARAMETERS.md` §2.4 for the convention used to set it.
- **`contact_mode`** describes how the assembly rests on the fixture — it has to sit in a
  physically consistent way, and *how* it sits changes which seams the camera can see.
  `"flat"` = a face rests on the table (plates, and the base plate / strip of the curved
  families); `"line"` (2.4.0) = a cylinder lies on it (the saddle's main pipe).
  **`"free"` means no fixture in the scene**, and is the only legal value when no
  `role: "fixture"` object is present. Phase 1 is entirely `"free"` (D12).
- **`noise_model.profile`** (D16) names a sensor rather than hard-coding one. `min_z_mm`
  lives here, not in the schema's bounds, because the blind zone is a property of the
  sensor — which is what makes `standoff_mm` legal down to 200 mm for `stereo_good` and
  only 400 mm for `stereo_poor`.

---

## 5. Binary arrays and release-level files

### 5.1 `cloud.npz`

| Array | dtype | shape | Meaning |
|---|---|---|---|
| `xyz` | float32 | (N,3) | **exact, noiseless** surface sample, world frame, mm |
| `normals` | float32 | (N,3) | exact outward unit normals |
| `object_id` | uint8 | (N,) | §2.1; fixture = 255 |
| `face_id` | uint8 | (N,) | index into `faces[]` — free per-point face segmentation |
| `visible_from_cam` | bool | (N,) | Phase 3 ray-cast result (D6) — geometry only, see below |
| `exterior` | bool | (N,) | **perfect multi-view scan reachability** — True where some ray within the sensor grazing cone (70°) of the outward normal escapes every slab. Computed analytically at generation time, once, identical for all methods. This is the Task 1 input condition (`full_exterior`); the full cloud including interior faces is **truth only, never a method input** |

**The noisy cloud is not stored.** `xyz` is the exact sample; the sensor realization is
produced by the released, versioned function

```python
xyz_noisy = weldgen.noise.apply(xyz, normals, T_world_cam, noise_model)   # deterministic in noise_model.seed
```

Same epistemic move as D8 makes for tacks: the exact thing is ground truth, the corruption
is a citable convention anyone can re-run with different constants. It also halves the
release size. **Exception:** the frozen Zenodo release additionally materialises
`xyz_noisy` so cross-paper numbers are bit-comparable without depending on a library
version; the git-based generator does not.

**`sampling_mode` matters more than it looks.** `area_uniform` samples uniformly over
surface area — that is *not* what a depth camera returns. A real single-view cloud is a
pixel raster whose surface density falls off with range and incidence angle. Both modes
are in the schema from day one so the single-view benchmark condition can be made
genuinely camera-like without a schema bump.

**D20 — the raster mode breaks D6's subset assumption, and the fix is in the sampler.**
*Pinned and implemented in Phase 3; what follows is the answer, not a proposal.*
D6 stores one cloud plus a `visible_from_cam` mask, which presumes the single-view cloud is
a *subset* of the full cloud. That holds for `area_uniform`. It fails for `camera_raster`,
because a raster only produces points where a ray hit — there is no natural sample of the
surface the camera cannot see, so the mask would be all-`true` and `occluded_fraction`
would collapse to zero exactly when the scene is hardest.

So under `camera_raster` the hidden surface is sampled **separately, at matched density**,
and flagged `visible_from_cam: false`:

```
visible   points ← raster density (f_px / z)², then the D6 test
invisible points ← the same draw's rejects, kept rather than discarded
```

Both classes come from **one** dense area-uniform pass, split on the mask. That is what
makes them rate-matched: two independent draws would have to reconcile two densities that
were never equal. Raster density goes as `(f_px / z)²` — it falls off with the *square* of
range, which is the first half of why `area_uniform` is not what a depth camera returns.

The union is stored as one cloud, so D6's file layout is untouched and every consumer that
filters on the mask keeps working. What changes is that **point density is no longer
uniform across the mask boundary** — `density_per_mm2` is then a nominal figure, not a
guarantee. Any density-sensitive metric (Chamfer against a fixed-density reference) must be
computed within a mask class, not across it.

### 5.2 `seams.npz`

One group of arrays per seam, named by `sampled.array` (`seam_0`, `seam_1`, …):

| Array | dtype | shape | Meaning |
|---|---|---|---|
| `seam_<i>` | float32 | (M,3) | sampled polyline, world, mm — **`nominal`** (D19, §1.3) |
| `seam_<i>_root` | float32 | (M,3) | derived: the `root` curve (D19) |
| `seam_<i>_gapmid` | float32 | (M,3) | derived: the `gap_mid` curve (D19) |
| `seam_<i>_s` | float32 | (M,) | arc length from start, mm |
| `seam_<i>_tangent` | float32 | (M,3) | unit tangent |
| `seam_<i>_approach` | float32 | (M,3) | unit `approach_dir`, torch-ward (§1.2) |
| `seam_<i>_nA`, `seam_<i>_nB` | float32 | (M,3) | the two face normals |
| `seam_<i>_visible` | bool | (M,) | Phase 3; `occluded_fraction = 1 - mean(visible)` |

The frames are strictly regenerable from `parametric` + `faces[]`, but storing them makes
the file self-contained — the difference between a dataset someone can use and one that
requires your code. They vary along the curve for every Phase 6 seam.

`seam_<i>_root` and `seam_<i>_gapmid` are stored for the same reason, plus one more: they
make the D19 conversion table a subtraction over existing arrays rather than a
re-derivation. They are `null`-equivalent (identical to `seam_<i>`) when `g = 0`.

### 5.3 `index.jsonl`

One flat JSON object per line, one line per scene. Purely denormalised — this is the file
people load into pandas to make the Phase 4 plots without touching 10k scene files.

```jsonc
{"scene_id":"3f9a21c4-0008412337","config_id":"3f9a21c4","seed":8412337,"tier":1,
 "twin_key":"a91cf3e2b7d40518",
 "joint_type":"T","seam_shape":"line","quality_level":"C","contact_mode":"flat",
 "fixture_present":true,
 "t_min_mm":8.0,"t_max_mm":8.0,"root_gap_mm":1.1,
 "linear_misalignment_mm":0.4,"angular_misalignment_deg":0.8,
 "n_seams":4,"n_weldable":2,"n_fixture_contact":1,"total_seam_length_mm":432.0,
 "mean_occluded_fraction":0.34,"n_points":184203,"density_per_mm2":1.0,
 "sensor_profile":"d435","standoff_mm":750.0,"elevation_deg":55.0,
 "part_geometry_ids":["slab_200.0x120.0x8.0","slab_200.0x90.0x8.0"],
 "content_hash":"9c1f…"}
```

`fixture_present`, `sensor_profile` and `twin_key` are denormalised here specifically so
the Phase 4 ablation plots are a `groupby` on this one file — `df.groupby(["twin_key",
"fixture_present"])` is the whole fixture ablation, and swapping the second key for
`sensor_profile` is the D16 plot.

`content_hash` lives here and in `scene.sha256`, **not** in `scene.json` — a file cannot
contain its own hash.

### 5.4 `splits.json`

D11: hold out **part geometries and joint configurations**, never random frames.

```jsonc
{
  "policy": "held_out_geometry_and_joint_config",
  "key": ["part_geometry_id", "joint_type", "seam_shape"],
  "train": ["3f9a21c4-0008412337", "…"],
  "val":   ["…"],
  "test":  ["…"],
  "held_out_part_geometry_ids": ["slab_320.0x150.0x3.0", "…"],
  "held_out_joint_configs": [["lap", "arc"], ["edge", "spline"]]
}
```

`part_geometry_id` is:

| Case | Form | Example |
|---|---|---|
| Primitive (all of Phases 1–5) | `"<primitive>_<dims joined by x>"` | `slab_200.0x90.0x8.0` |
| Phase 6 asset mesh | content hash of the `.ply` | `mesh_3e91a0c7…` |

**Say what this split actually holds out.** Through Phase 5 every part is a plain slab, so
distinct `part_geometry_id`s differ only in *dimensions* — the D11 split is a held-out
**dimensions** split, and describing it as "held-out geometry" would overstate it. It becomes
a genuine geometry split at Phase 6, when `swept_slab` / `cylinder` / `tube` enter, and again
at Phase 9 with the scanned subset (§2.2.1).

This is also the second reason parts are parametric and shared rather than baked per scene
(§3.1).

---

## 6. Reproducibility

### 6.1 RNG substreams

One seed per scene. `numpy.random.SeedSequence(seed).spawn(8)`, `PCG64`, in this **fixed**
order:

| # | Substream | Draws |
|---|---|---|
| 0 | `joint_config` | joint type, part dims, thicknesses |
| 1 | `defects` | root gap, linear/angular misalignment, resulting quality level |
| 2 | `seam_curve` | seam shape, length, curvature / control points |
| 3 | `placement` | assembly world pose, **fixture presence / pose / dims**, `contact_mode` |
| 4 | `surface_sample` | point sampling, density |
| 5 | `camera` | sensor profile, camera pose, intrinsics jitter |
| 6 | `noise` | depth-noise realization |
| 7 | `render` | **Phase 8, tier 2 only**: alloy, surface condition, lighting, substrate photo, drawn cameras for views 1–9. Never consumed by tier 1, so a rendered scene's tier-1 files are byte-identical to an unrendered one |

Substream 7 is seeded like the others but Phase 8 mixes `sha256(scene_id, render_id)` into its
draws (the D39 pattern), so two strata that share a seed index do not share a photo or a camera.

The split between 0–2 and 3–6 is not arbitrary: **substreams 0–2 determine the workpiece
geometry and the seam truth, 3–6 determine everything that is an ablation axis.** That is
exactly what makes `twin_key` (§6.4) well-defined, and it is why fixture presence lives in
3 rather than 0.

**Substreams are appended, never reordered. Within a substream, draws are appended, never
reordered.** This is what lets Phase 3 add camera sampling without changing a single byte
of Phase 1–2 geometry — the single most valuable property in the whole document, given
that "schema churn after Phase 4" is a named risk.

No `random`, no `np.random` global, ever. Only explicit `Generator` objects.

### 6.2 The determinism gate is a content hash, not byte-identity

`np.savez` writes a zip, and zip entries embed a wall-clock timestamp — so re-running the
generator produces a **different file** with identical contents. The Phase 1 gate is
therefore defined on content, which is the stronger property anyway:

```python
h = sha256()
h.update(canonical_json(scene_json_without("provenance")))
for name in sorted(all_arrays):               # "cloud.npz:xyz", "seams.npz:seam_0", …
    h.update(name.encode())
    h.update(str(arr.dtype).encode())
    h.update(str(arr.shape).encode())
    h.update(np.ascontiguousarray(arr).tobytes())
```

`canonical_json` = `json.dumps(obj, sort_keys=True, separators=(",", ":"),
ensure_ascii=True, allow_nan=False)`. Python 3 `float.__repr__` is the shortest
round-tripping representation, so floats survive a write/read cycle exactly.

`provenance` is excluded precisely because it holds a timestamp and library versions —
otherwise re-running next month would "fail" a gate it actually passes.

**Phase 1 gate:** `generate(config, seed)` twice, in separate processes, on different
machines → identical `content_hash`. If this fails, the release-as-a-program argument
collapses, and nothing downstream is worth measuring.

**`render.sha256` (tier 2).** The same idea for the render layer: sha256 over the canonical
resolved render config and, per view in order, the sha256 of the `depth.png` array and the
three mask arrays (and of `mask_clutter.png` when the view has one, so a render without clutter
hashes exactly as before that option existed). Depth is a ray cast and the masks are constructed, so the same
`render_id` on another machine must reproduce it bit for bit; RGB is path-traced, not
bit-stable across GPUs, and its per-view hash is recorded in `view.json` as information
only. `python -m weldgen verify-render --out <dir>` re-hashes a rendered corpus.

### 6.3 Geometric invariants — asserted, not stored (D21)

These have no JSON field. They are preconditions the generator asserts before writing a
scene; a violation **fails the scene** rather than emitting it.

| Invariant | Assertion | Why |
|---|---|---|
| Each object is watertight | `mesh.is_watertight` | Ray-cast visibility, `bisector_blocked` and every `contains` query need a defined interior. Without it they return garbage silently rather than erroring |
| Each object has consistent winding | `mesh.is_winding_consistent` | Outward normals are what `approach_dir` and the exteriority test are built on |
| The **union is not** watertight, and must not be | no assertion — never compute it | At `g > 0` the parts are genuinely disjoint. That is the physical truth, and D3 means no boolean union is ever needed |

On plain slabs (Phases 1–5) these assertions are trivially satisfied and cost nothing. Put
them in anyway: they are what catches **Phase 6**, where swept and revolved primitives produce
degenerate caps and duplicated seam vertices that a box never could. An unchecked generator
ships those silently, and the failure surfaces much later as inexplicable visibility
artifacts. Assert at construction.

### 6.4 `twin_key` — how paired-ablation arms are joined

D12 needs fixture-on and fixture-off scenes with *identical* geometry; D16 needs the same
scene across three sensor profiles; Phase 8 needs a tier-2 scene and its tier-1 twin. All
three are the same requirement, so they get one mechanism instead of three ad-hoc ones.

```python
twin_key = sha256(canonical_json(config_geometry_part) + seed.to_bytes(8, "big"))[:16]
```

where `config_geometry_part` is the subset of the config consumed by **substreams 0–2**
only. Scenes sharing a `twin_key` have bit-identical workpiece geometry and bit-identical
seam truth; they differ only in placement, sampling, sensor or tier. The ablation variable
is then read from the existing fields — `fixture_present`, `sensor_profile`, `tier`,
`density_per_mm2` — so no per-ablation bookkeeping field is ever needed.

**Generation strategy, not just a field.** A ~50% marginal fixture rate does *not* arise
from sampling presence independently — that gives random on/off with no guaranteed partner.
Arms are emitted **deliberately in pairs**: for each geometry seed, one scene with the
fixture forced on and one forced off. The marginal comes out at 50% and every scene has an
exact twin. Same pattern for sensor profiles (one scene per profile per geometry seed).

A consequence to respect in Phase 9: **`twin_key` must not straddle a split boundary.**
Splitting on `part_geometry_id` (D11) already keeps twins together, since twins share their
part geometries by construction — but if the split policy ever changes, check this again,
because a twin pair split across train and test leaks geometry perfectly.

---

## 7. Open items carried into Phase 1

| Item | Status |
|---|---|
| `camera_raster` sampling mode | **implemented (Phase 3)** — D20 semantics are pinned in §5.1; `sampling_mode` is a config key and both modes are exercised by the suite |
| `surface` block for non-planar faces | schema slot reserved; fill in Phase 6 |
| Phase 6 `bspline` parametric form (knots, degree, control points) | slot reserved, exact encoding to be pinned before Phase 6 starts |
| ~~`tacks` block~~ | **FILLED 2026-09-01** (Phase 7, D38/D39): `tackrule-0.1` in `weldgen/tacks.py`, emitted under `emit_tacks`; the frozen shape took `tack_length_mm` + `order` as optional additions, the patch-bump it was frozen for |
| Confirm the `d435` profile against the real camera | `PARAMETERS.md` §4. Under D16 this gates only that profile's claim to match the lab hardware, not the release |
