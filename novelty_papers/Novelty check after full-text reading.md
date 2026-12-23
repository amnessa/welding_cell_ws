# Novelty check after full-text reading

*18 December 2026. Follow-up to `reports/Tack welding cell novelty search.md`. The page-cited quotes behind every verdict are in `_reading_notes/G1`–`G4`; the papers are in this folder, indexed in `README.md`.*

## Update of 21 December 2026: 18 more full texts and 52 dataset audits

Read since 18 December: every paper of the "still to fetch" list except Kuss et al. ISR 2016, plus the four that were downloaded but unread (Neural Shape Mating, JoinABLe, PhysPart, Tuna et al.), and the 52 public datasets and generators audited in `dataset_audits/`. The page-cited quotes are in `_reading_notes/G5` (seam chain), `G6` (contact and look-alike parts) and `G7` (dataset audits). Grimson's memo is a scan without a text layer; its two deciding sentences were checked on the page images (memo pp. 1 and 3).

The ranking changes in one place: **the look-alike contribution drops from moderate to modest**, because Grimson already computed the geometric difference between competing interpretations in 1985 and chose where to sense from it. The other three stand, with sharper wording.

| | Contribution | 18 Dec | 21 Dec | What decided it |
|---|---|---|---|---|
| 1 | Contact fixes the pose direction no view constrains | strongest, narrowed wording | **unchanged, strongest** | Bauer's dissertation, Schleich & Wartzack, NSM, JoinABLe, PhysPart and Tuna et al. are related work; none estimates the pose of a part actually placed and observed |
| 2 | Look-alike parts decided on their geometric difference | moderate | **modest** | Grimson 1985/86: the "volume difference" between interpretations, sensing directions chosen where they differ by more than sensor and pose error, different objects allowed, an offline per-pair table |
| 3 | Seams and tacks from registered scans of the individual parts | moderate, conditional on Jiaqi Sun 2026 | **moderate, no longer conditional** | Sun 2026 uses per-component CAD STL meshes, registered one by one (PPF, then ICP), and seams from feature edges within 3 mm of the other parts. It names model-to-part mismatch as its main limitation |
| 4 | The generator with analytic ground truth | moderate, scoped | **holds, reworded** | No public item combines closed-form seam truth with sampled fit-up; two competitors were missing from the check |

### Contribution 1: unchanged

Every verdict of 18 December stands, and two get support:
- **(b) thin walls.** Bauer's dissertation sets its penetration threshold at ε = 1 cm (p. 75 [70]), which cannot fire through any sheet or pipe wall of the cell.
- **(c) framing.** Tuna et al. (2024) leave the value of an equality constraint on a degenerate direction open (p. 10); the mating fit supplies it.

Add to the disclaimers: physical plausibility resolving ambiguity from occluded discriminative parts is Bauer's thesis (2021) and Desingh et al. (2016), but there support fixes the out-of-plane directions and vision the in-plane rotation, the converse of the cell. JoinABLe sets the rotation about a joint axis from contact and overlap, at design time.

### Contribution 2: modest

Grimson (MIT AI Memo 855, 1985; IEEE J. Robot. Autom. 1986) undermines the core of the view choice:
- "consider constructing the volume difference, consisting of all points contained in one but not both of the interpretations" (memo p. 3);
- sensing directions are kept where the expected normals or depths of the competing poses differ by more than the sensor's resolution plus pose error, and the best direction is chosen;
- "the set of poses could include poses corresponding to different objects" (memo p. 1), though he tests one object only;
- pairs that no direction separates are "identical solutions" relative to the sensor;
- a precomputed table of sensing rays per pose pair, transformed online.

Verdicts: (c) view utility **undermined in its core**; (d) identity and flip in one mechanism **undermined in principle**; (b) sensor rule **narrowed** to a range- and incidence-dependent noise model (Grimson's error is constant); (a) evidence confined to the region **narrowed further**. "None represents the difference as explicit 3D geometry" and a free-standing "undecidable" outcome must not be written. Yang, Gai & Da (2026) already weight views by incidence and range, filter them by the robot's workspace and report "unresolved", for registering one object.

What remains, with its safe sentence:
> To our knowledge, no published method restricts dense depth-camera hypothesis verification to the explicit geometric difference between two registered candidate models, or combines it with reachability-limited view selection that can end in "undecidable from reachable views".

Credit Grimson as the origin. In practice this is "a 1985 sensing strategy carried to a dense eye-in-hand depth camera on a robot arm, tested on real look-alike parts and flips": worth building for the cell, thin as a thesis contribution.

### Contribution 3: no longer waits on Sun

Jiaqi Sun et al. 2026 (RCIM 100, 103243), read in full (deciding sentences checked in the text):
- per-component CAD models in STL, registered one by one with an improved PPF and ICP;
- candidate seams are one component's feature edges kept where they lie within τd = 3 mm of another placed component, "the maximum allowable gap"; no gap is measured;
- no contact or non-penetration constraints; eye-in-hand laser line scanner; path RMSE 0.53 to 0.66 mm against taught points;
- no tacks; torch collision probing, but no weldability label; "Data will be made available on request".

Verdict changes:
- **g1 (scans of the individual parts) is confirmed and is now the main differentiator.** Sun: "Deviations in component manufacturing may introduce errors in the planned trajectory" (p. 17).
- **g6 (per-part poses, seam between them) is undermined except in combination with g1.** Per-part registration with seams from the placed parts is Sun's method; the gap from per-part registered CAD is Kuss et al., Procedia CIRP 62 (2017).
- **g2 is reworded** to "tested for seam-position invariance under deliberately varied gaps": Kuss (CIRP 62) already varied the gap (about 0, 2 and 3 mm), but to study weld quality. Sun's edge-based seam rises with the gap; the extended-wall seam does not.
- **g4 (automatic tack placement) is intact without condition.** Kiani & Saeed 2019 only read spot welds a designer drew in CAD. Add "or computed from a BIM design model" (dataset A30) to the list of where tacks come from elsewhere.
- **The primitive-seam objection to contribution 1 is confirmed from full texts** (Rao 2024, Liu & Tang 2024, Geng 2024): the pipe-on-pipe seam is computed without the branch's spin, and the fitted-cylinder seam is only a prior corrected by local measurement. The thesis's answer must rest on the fit-up gap along the designed rim, not on the seam.

Wording to defend (full version in `G5`, last section):
> Registering a model of each part and taking the seams from the placed parts is established (Kuss et al. 2016, 2017; Jiaqi Sun et al. 2026), with CAD models assumed to match the parts. We register each hand-placed, not yet tacked part to a 3D scan of that part, transfer Kuss et al.'s extended-wall joint from B-Rep to scan meshes so that root gap and small interpenetration do not move the seam, test that invariance with deliberately varied gaps, check construction error against a primitive-fitted twin, and place tacks automatically.

Watch item: dataset A04 points to per-part clouds fused from several views in an unreleased pipeline of the tancilon group. No paper or file yet; it would touch g1 if published.

### Contribution 4: the claim holds, the sentence must change

No audited item meets every clause; none even combines public release, closed-form truth and varied fit-up. But:
- **Two competitors were missing:** A02 CAD-Welding-Syn (rendered pre-weld RGB-D, 58,000 frames, a CAD-derived 3D seam per view, zero gap) with its real companion A04 (same classes and camera, no seam labels, no per-scene twins); and A43 generative-welding (released 27 November 2026: closed-form seams across five joint types, a fixed root gap, no sensor data). So "a rendered RGB-D tier" and "a matched real set" are not differentiators by themselves.
- **The Trieste generator (A01) is weaker than the check said:** its truth is its own edge detector run on fused solids, 86 % of seams are two end points, there are no butt joints, the gap is zero, and the 3 September date is unconfirmed.
- **"Peer-reviewed" fences out every real competitor**, and the claim is true without it. **"Modelled fit-up"** is partly met by A43's fixed gap; the separating word is *sampled*. **Tack and accessibility labels** exist in a looser sense (physical tacks in 2D images, A39, A51; tack targets from an IFC model, A30; clearance attributes, A41, A43); the separating features are a planned tack layout and a rule-based verdict with its reason.
- **The real-set clause** can be claimed only once the set is captured, and the real set does not sample fit-up (no gap is set by hand).

Safest wording (G7 §3):
> To our knowledge, no public dataset or generator constructs pre-weld seam ground truth in closed form while sampling fit-up (root gap on every joint family; linear and angular misalignment on plate joints) across several joint types. WeldSet adds, for every candidate seam, a rule-based torch-accessibility verdict with its reason and a planned tack layout, and a real test set of N scanned configurations with constructed truth and a synthetic twin each.

Cite A01, A02 with A04, A05, A41 and A43 beside it.

**What a reviewer would find in WeldSet itself** (from the audits of 12-13 December; G7 §4 has the full list, and marks what the desktop has fixed since):
- Fixed since: the 24 missing frames (retry stream), the edge cap, the T angle row, the limits audit; the counts are now 840 / 761 / 4200, so every count in `WeldSet.md` and the fact sheet is out of date.
- Still open: not public and no licence or split file; fixture twins do not cover every benchmark scene (761 for 840); the arc butt's `thickness_mm` holds the band width (50 to 150 mm) while the form says 1 to 20 mm, so the field needs a sentence; the distinct-part counts in the form do not add up from the per-stratum counts; misalignment is zero on all curved strata and the curved gap is 0.1 to 1.2 mm, narrower than the headline ranges; seams are often hidden from the tier-1 camera (median visible fraction 0.001 on edge and lap); mask id conventions (global ids, the value 254) and per-stratum seam keys are undocumented; the twin gate's 0.05 mm equals the mesh chord error; the camera is a D435, the noise profile is named `d435i` (renamed `d435` on 2026-12-23).

### Still unread

- **Kuss et al., ISR 2016** (VDE Verlag; not in the folder). It would only add to g6, which is already undermined except with g1.
- Nothing else in the list can move a verdict.

---

## The check of 18 December (kept as written)

Reading 32 of the previously unread papers and patents in full, and the data-availability statements of 15 more, kills none of the four contributions, but it moves several boundaries:

- **The gap-invariant seam construction is prior art.** Kuss et al. 2017 already extend the wall face down to the base and measure the gap from the wall's edge.
- **The dataset can no longer be called the first public pre-weld seam generator.** A public generator with "constructive ground truth" has existed since September 2026.
- **Contributions 1 and 2 survive with tighter wording.**
  - Contact fixing a hidden pose direction, and computing the difference between two hypotheses, both have named ancestors (Zhang, Kaess & Singh 2016 and AmodalMate for the first; Callari & Ferrie 2001 and Laporte & Arbel 2006 for the second).
  - What remains yours is the specific mechanism: the designed mating fit to a registered neighbour, and the difference computed as explicit 3D geometry between two registered models.
- **Tack placement from perceived geometry still has no precedent in anything read.**

Four unread papers could still move a claim: Jiaqi Sun et al. 2026 (RCIM), Grimson 1986, Kuss et al. 2017 (Procedia CIRP 62), and Schleich & Wartzack 2015.

Verdict labels below:
- **intact**: nothing read touches the claim.
- **narrowed**: the claim survives only with the wording given.
- **undermined**: the mechanism exists in prior work.

## Contribution 1: contact fixes the pose direction no view constrains

| Sub-claim | Verdict | Deciding source |
|---|---|---|
| (a) Designed mating fit to a registered neighbour fixes the unobservable spin | narrowed | AmodalMate 2026 solves an assembly pose from mating features with a free subgroup ("rotation about a bore axis", pp. 4–5) and does not reuse the camera pose (p. 11). It is single-image, synthetic and occlusion-driven, and its free spin is the converse of your case. |
| (b) Overlap rules fail on thin walls; directional remedy | intact, sharper | Bauer et al. 2020's overlap test (depth > ε) cannot fire through a 2 mm wall. Codimensional IPC needs an intersection-free start and leaves "tangled" starts to future work (p. 21), so it does not repair a pose already through a wall. |
| (c) Detect the degenerate direction, then fill it from contact | narrowed to framing | Zhang, Kaess & Singh 2016 state the principle (constraints "in degenerate directions only", p. 1). Only the fill source, the mating fit, is new. |

Wording to defend:

> To our knowledge, the first use of the designed mating fit to a registered neighbouring part as the constraint that fixes a pose direction multi-view registration cannot observe (spin when the symmetry-breaking cut is hidden in the joint), in vision-only pose estimation of physically placed fit-up assemblies with known part models.

Use "constraint", not "measurement". The method assumes the part sits in its designed seat, so state that assumption and validate against independent spin ground truth. Present (c) as solution remapping (Gelfand 2003, Zhang 2016, X-ICP) with the mating fit replacing the prior, not as a contribution of its own.

Changes to the report:
- **The section heading "Contact supplies the pose direction that no view can see" is not new as a general statement.**
  - Desingh et al. 2016 place even fully unseen objects by physics simulation (pp. 3–4, with 30–40° orientation errors).
  - Zhu et al. (IROS 2026, arXiv 2512.05079) use contact points to constrain unseen shape.
  - Both need citing. The claim rests on the designed fit to a known-model neighbour.
- **AmodalMate is not "shape, not pose".** It computes an assembly pose (above).
- **Sui et al. 2017 has no contact or support** ("every object is independent", p. 3). Remove it from the physical scene-understanding list.
- **Petrovskaya & Khatib 2011 is touch only.** Vision fusion is only proposed (p. 15) and symmetries are divided out as unresolvable (p. 9).
- **Add to (b):** penetration readings through a wall are capped at half its thickness.

## Contribution 2: look-alike parts decided on their geometric difference

| Sub-claim | Verdict | Deciding source |
|---|---|---|
| (a) Two-directional depth evidence only inside the explicit 3D difference region | narrowed | Papazov & Burschka 2010 and Aldoma et al. 2012 already have both evidence directions per hypothesis, over the whole model. Aldoma's wrong hypothesis is "not significantly penalized" when its outliers are occluded (pp. 516–517). What is new is the restriction to the difference region. |
| (b) Sensor-aware decidability rule | intact | Laporte & Arbel 2006 show the failure it prevents: the planner expects "useful information where this information is not present" (p. 284). |
| (c) Training-free view utility on the exposed difference, with an "undecidable" outcome | narrowed | Callari & Ferrie 2001 "actively looks for differences" by measuring where a classifier's decision would change. The difference lives in superquadric-parameter space, reachability is named but not modelled, and there is no undecidable outcome. Laporte & Arbel 2006 weight views by pairwise discriminability in a learned appearance space. |
| (d) One mechanism for identity and flip | narrowed | Laporte & Arbel already put (class, pose) pairs in one set; the unification is new only through the explicit geometry. |

Wording to defend:

> For each confusable pair of registered hypotheses (an end-for-end flip treated as a second model), the established support and free-space-violation terms (Papazov 2010; Aldoma 2012) are accumulated only inside the explicitly computed 3D difference region. A sensor rule (range, incidence) gates them. Views are scored without training by the resolvable difference they expose under occlusion and reachability, and the test can return "undecidable from reachable views".

Credit Callari 2001 and Laporte 2006 for aiming at differences. The contribution is computing the difference as geometry between two registered models instead of with a trained classifier.

Changes to the report:
- **"None represents the difference as explicit 3D geometry"** stands, but name Callari & Ferrie as the nearest exception.
- **The surgical-instrument quote is verbatim** (Hein et al. 2026, p. 914), but those false positives are 2D detections with "weak similarities", checked across fixed cameras. Cite it as weak support only. Its Fig. 5, a pose flipped along the instrument axis that multi-view scoring did not fix (p. 915), is the better citation.
- **CALIPER is a baseline, not a threat.** It adds a size cue when the top-two margin is small, has no 3D region and never moves the camera. It is prior art for the margin-triggered size fix.
- **Shilane & Funkhouser 2007's distinctiveness map is class-level, alignment-free and offline.** It is prior art for the offline confusability map, not for (a).
- **Yang et al. (IJRR 2025) supports (c) and (d).** Its planner "cannot resolve" multiple pose modes (p. 20) and uses predefined views with no motion cost.

Grimson 1986 is now the only unread paper that could undermine the explicit-geometry core. Its free MIT AI Memo 855 is the first thing to read.

## Contribution 3: seams and tacks from registered scans of the individual parts

| Gap | Verdict | Deciding source |
|---|---|---|
| g1. Scans of the individual parts as seam models | intact, stronger | Every source uses CAD or designed models. The report misdescribed Fang & Tian 2024: their "basic model" is built from CAD in OpenCascade, with the seam extracted offline (pp. 2, 7, 11). |
| g2. Gap-invariant seam by continuing the wall to the base | undermined as a construction | Kuss et al., Procedia CIRP 60 (2017), p. 124, rule C1: a wall face "is extended tangentially ... the intersection curve is a joint PosSegment". The gap height is the distance from that joint to the wall's own edge curve, and the paper motivates it for "manually prepared parts". Dahao Sun et al. 2026 do the scene-side equivalent per cross-section. |
| g3. Primitive twin as a cross-check | intact | No source compares two seam constructions. |
| g4. Automatic tack placement from perceived geometry | intact, stronger | Elsewhere tacks are made by hand (D. Sun p. 3; Sarivan 2024 p. 1943; Fraunhofer IPA sheet) or annotated in CAD (Path US 12,508,665 [0064], [0159], [0184]); no Path claim mentions tacks. Tack ordering is prior art: WO 2010/051381 sequences weld points over inverse-kinematics branches with a joint-motion cost (claims 7–8). |
| g5. Human fits, robot perceives the fit-up and tacks | intact | Path's robots do the fitting (claims 1, 15, 19); elsewhere people fit and tack before robot welding. |
| g6. Per-part poses and fit-up gap profile | narrowed | Path claims registering each object to its own model and a separation-threshold check after fit-up (claims 20–21); Kuss defines a gap height along the joint. What survives is your setup (each hand-placed part registered to a scan of that part, seam between independently registered parts) and an ablation against a single rigid pose (Xiao 2026, D. Sun) and non-rigid registration (Fang & Tian). The gap profile is a seating check. |

Wording to defend:

> Seams from registered part models are established, but there the models are CAD. We register each hand-placed part to a scan of that part, and adapt Kuss et al.'s extended-wall joint from nominal B-Rep to scan meshes (a band above the cut end, invariant to root gap and interpenetration, tested with deliberately varied gaps). A primitive-fitted twin checks construction error, not accuracy. The robot places tacks automatically along these seams; elsewhere tacks are hand-made, CAD-annotated, or given and only sequenced.

Changes to the report:
- **Drop "sensor class" as a differentiator.** Dahao Sun et al.'s preprint reaches 0.16 / 0.14 / 0.17 mm mean error per axis against TCP touch-off points with an eye-in-hand Kinect V2 and planned views (Table 2).
- **Any view-planning claim must cite Dahao Sun et al. 2026 and Path [0157].**
- **Ray-cast accessibility is already in Tran et al. 2021** (pp. 2152–2153). Only its use as a dataset label is new.
- **New citations:**
  - Kuss et al. 2017 (CIRP 60)
  - Dahao Sun et al. 2026 (Research Square rs-10268457; a different group from the RCIM paper)
  - Xiao et al. 2026 (IJAMT)
  - Tran et al. 2021
  - Sarivan et al. 2024
  - The Fraunhofer IPA product sheet
  - Path US 12,508,665 claims 20–21
  - WO 2010/051381

When you get Jiaqi Sun et al. 2026 (RCIM 100, 103243), check:
- Are its models CAD or scanned?
- Are its candidate seams single-part edges or intersections of placed parts?
- Is the pose per part or for the whole assembly, and does it use contact constraints?
- How does it handle gaps?
- What are its sensor and ground truth, who fits and tacks, and is its data available?

## Contribution 4: the generator with analytic ground truth

**The "on request" pattern is confirmed from full texts** (table in `README.md`). It holds for:
- Yi 2026, Zhang 2025, LWSNet, PAEAR, the Wang 2026 pipe paper, the Sci. Rep. PPF paper, SANet, YOLO-LaserGalvo and the D. Sun preprint: on request or not public.
- Geng 2023 and Fang & Tian 2024: "No data was used".
- Two others give no data or decline to share.

**Public releases, inspected rather than assumed:**
- Huang et al.'s GitHub release holds 14 raw scans (x, y, z and normals, about 2 million points each); the per-posture archive inspected has no seam or reference file.
- The Lin et al. coating repository holds three sample scenes, not the full set.

**"First public pre-weld seam generator" does not hold.** `RoboticsNetworkTrieste/weldment-dataset` (MIT, since 3 September 2026, no paper):
- generates CAD weldments with "constructive ground truth";
- labels seams per edge (joint type, ISO 2553 symbol, throat or leg, seam polyline, and non-weld edges);
- simulates D435 and Zivid scans, which carry no labels.

`XIAODUOLU/SeamForge3D` (no licence, no paper) generates labelled T-joint and profile scenes by ray casting.

Neither generator, from its README, has:
- root-gap or fit-up modelling, nor a convention for which curve is "the seam" under a gap;
- tack labels or torch-accessibility weldability labels;
- a rendered RGB-D tier;
- a real scanned twin set;
- a paper.

Those are WeldSet's differentiators. Two of them need prior-art citations: the nominal-curve convention (D19) is Kuss et al. 2017's joint definition, and ray-cast accessibility is Tran et al. 2021.

Defensible sentence:

> To our knowledge, no peer-reviewed public dataset or generator provides closed-form pre-weld seam ground truth under modelled fit-up (root gap, misalignment) across multiple joint types, together with tack and torch-accessibility labels and a real scanned test set with constructed truth.

Cite `weldment-dataset` and `SeamForge3D` beside it.

## Engineering directions

No claim is undermined; two are narrowed (notes in `G4`).

- **Base-frame gesture direction from kinematics: intact.** NVP-HRI and Großmann et al. 2014 use fixed or base-mounted cameras.
- **Fingertip cursor: narrowed.** Großmann et al. 2014 already seed segmentation from the pointing hit point with a live on-screen dot (pp. 209, 213). What remains is the frozen eye-in-hand frame with the fingertip as a SAM2 prompt.
- **Kinematics as the tracker's motion prior: intact.** ROFT is tested with a stationary camera and leaves ego-motion to future work. Add ROFT as prior art for slow-estimator, fast-filter bridging.
- **Cable winding as job-level state: intact.** Wang et al. 2026 wrap joint differences modulo 2π, so a full turn costs nothing.
- **Tack ordering with configuration cost: prior art.** WO 2010/051381 covers home → welds → home sequencing over all IK branches with total joint motion, so leave it unclaimed.
- **Joint choice of view, roll and configuration: narrowed.** Wang et al. 2026 already choose them jointly for a single eye-in-hand view. What remains is pose-refinement accuracy as the objective over a multi-view job.
- **"No inspection paper treats roll": needs rewording.** Wang et al. 2026 treat roll about the optical axis as free (p. 4). Your claim rests on the operator-facing image side.
- **Tack length:** TWI's summary of EN 1090-2 clause 7.5.7 says "a maximum length of 4x the thickness of the thicker part or 50mm", yet quotes the exception "unless a shorter length can be demonstrated". That exception only makes sense for a minimum. Read the standard itself before encoding the rule.
- **MediaPipe:** the gesture guide says only that the model was trained on about 30K real images plus synthetic hands. "Trained on upright hands" remains an inference.

## Still unread, and what each could change

| Priority | Paper | Could change |
|---|---|---|
| 1 | Jiaqi Sun et al., RCIM 2026 | g1, g6, the whole seam chain |
| 1 | Grimson 1986 (MIT AI Memo 855 is free) | the explicit-difference core of contribution 2 |
| 1 | Kuss et al., Procedia CIRP 62 (2017), adaptive gap model | g2, g6 (gap from registered models) |
| 1 | Kuss et al., ISR 2016 | per-part ICP of CAD parts (g6) |
| 1 | Pauwels & Kragic 2016 | camera-offset wording only |
| 2 | Schleich & Wartzack 2015; Yang, Gai & Da 2026 | (a) and (c) of contribution 1 |
| 2 | Kiani & Saeed 2019 | g4, if spot-weld locations are computed from geometry |
| 2 | Rao et al. 2024; Liu & Tang 2024 | the primitive-seam objection to contribution 1 |
| 2 | Geng 2024, Li 2025, He 2025, Liu 2025 | data statements, scene-side seam methods |
| 3 | De Maeyer 2017, Kovács 2016, Kovačič 1998, Censi 2007, Eidenberger 2010, Kim & Medioni 2011, Birdal & Ilic 2015 | wording of minor claims |

Downloaded but not yet read (open access, surfaced by AmodalMate and the degeneracy work): Neural Shape Mating (CVPR 2022), JoinABLe (CVPR 2022), PhysPart (ICRA 2025), Tuna et al. "Informed, Constrained, Aligned" (arXiv 2408.11809). The first three predict assembly poses of separate parts and are expected to be related work for contribution 1, not threats. The last bears on the (c) framing.
