# G6: Contact and look-alike claims, checked against the papers obtained on 21 December

Date: 2026-12-21. Follow-up to `G1_contact_hidden_direction.md`, `G2_lookalike_difference_region.md` and `Novelty check after full-text reading.md` (18 Dec). Scope:

- **Contribution 1**, contact fixes the pose direction no view constrains:
  - (a) the designed mating fit to a registered neighbour fixes the unobservable spin;
  - (b) overlap rules fail on thin walls, and a directional rule fixes it;
  - (c) the framing: detect the degenerate direction, then fill it from contact.
- **Contribution 2**, look-alike parts decided on their geometric difference:
  - (a) two-directional depth evidence gathered only inside the explicit 3D difference region;
  - (b) a sensor-aware rule for when a difference is decidable;
  - (c) a training-free view utility on the exposed difference, with an "undecidable" outcome;
  - (d) one mechanism for identity and flip.
- **The camera-offset remark** and three engineering items: cable winding as a job-level cost, tack ordering with configuration cost, and free tool-axis rotation.

**Method.**
- Text copies `<key>.txt` were made with `pdftotext -layout` for the eight new PDFs that lacked one. The Grimson memo is a scan with no text layer, so pdftotext returned nothing. I read it from the page images instead and removed the empty text file. Grimson quotes are my transcriptions of those images.
- "p. N" is the PDF page, counted by form feeds. The printed page follows in brackets. Offsets:
  - Grimson: the cover is unnumbered, so p. N [N−1].
  - Kovačič: p. N [1406+N].
  - Schleich: p. N [17+N].
  - Yang: p. N [10641+N].
  - Bauer dissertation: [N−6] up to p. 15, [N−5] from p. 16 to p. 88, [N−4] from p. 89.
  - Bauer chapter: p. N [80+N].
  - Pauwels: p. N [2331+N].
  - Kovács: p. N [1208+N]; p. 1 is the publisher's cover.
  - The arXiv copies (NSM, JoinABLe, PhysPart, Tuna) and De Maeyer have PDF pages only.
- Quotes are verbatim, apart from ligatures and line breaks. "[...]" marks a symbol or formula that was lost in extraction or left out.
- "Inference" marks my reasoning, not the paper's.
- Coverage of the long documents:
  - **Grimson:** PDF pp. 1–24 read in full and pp. 27–29 viewed. Pp. 25–26 (references) and 30–36 (rest of the appendix error derivation) were not read.
  - **Bauer dissertation:** searched for symmetry, occlusion, support, contact, thin, wall and ε. Read sections 1.2–1.3, 3.2, 4.1–4.3, chapter 7 (pp. 70–76) and chapter 9.
  - **Tuna:** read the abstract, the contributions, the active-mitigation methods, the cylinder experiment and the conclusions.
  - **NSM, JoinABLe, PhysPart:** read the abstract, the problem statement, the method framing and the limitations.

## Verdicts at a glance

| Paper | C1 (a) | C1 (b) | C1 (c) | C2 (a) | C2 (b) | C2 (c) | C2 (d) | Other |
|---|---|---|---|---|---|---|---|---|
| Grimson 1985/86 | not touched | not touched | not touched | **NARROWED further** | **NARROWED** (was intact) | **UNDERMINED** (core) | **UNDERMINED** in principle | Per-pair precomputed view table is prior art |
| Kovačič et al. 1998 | – | – | – | intact | intact | slightly narrowed ("cannot be determined" leaf) | already narrowed (another instance) | – |
| Schleich & Wartzack 2015 | INTACT (tolerancing; free DOFs locked by assumption) | not touched | not touched | – | – | – | – | – |
| Yang, Gai & Da 2026 | intact | not touched | narrowed as before (fills by another view) | not touched | weak contrast | utility terms exist for observability | not touched | – |
| Bauer 2021 dissertation | narrowed as before (general statement exists) | INTACT, sharper (ε = 1 cm) | not touched | – | – | – | – | – |
| Bauer et al. 2022 chapter | as the dissertation | as the dissertation | not touched | – | – | – | – | – |
| Neural Shape Mating 2022 | related work, not a threat | – | – | – | – | – | – | – |
| JoinABLe 2022 | related work; design-time analogue of "turn until the fit is best" | – | – | – | – | – | – | – |
| PhysPart 2025 | related work, not a threat | – | – | – | – | – | – | – |
| Tuna et al. 2024/25 | not touched | not touched | narrowed as before; supports the framing | – | – | – | – | – |
| Pauwels & Kragic 2016 | – | – | – | – | – | – | – | Camera offset: not a novelty claim, confirmed |
| De Maeyer et al. 2017 | – | – | – | – | – | – | – | Free tool-axis rotation: prior art. Cable winding: intact |
| Kovács 2016 | – | – | – | – | – | – | – | No configuration cost. Tack ordering stays prior art (WO 2010/051381) |

**Headline.** Grimson's memo hits the core of contribution 2. In 1985 it already computed, from the competing interpretations in their poses, where their predicted measurements differ by more than sensor and pose error. It then chose the sensing ray that observes that difference. The "explicit geometry instead of a trained classifier" contrast drawn on 18 Dec is therefore Grimson's, not the thesis's. What survives is the dense depth-camera version: verification terms restricted to the difference region, with reachability, occlusion by other parts and a formal "undecidable from reachable views" verdict. Contribution 1 keeps all its 18 Dec verdicts.

---

## 1. Grimson 1985/86: the difference between interpretations as geometry, used to choose the sensing ray

**Citation.** W. E. L. Grimson, "Sensing Strategies for Disambiguating Among Multiple Objects in Known Poses", MIT A.I. Memo 855, August 1985. The journal version is in *IEEE Journal of Robotics and Automation*, 1986, doi:10.1109/JRA.1986.1087057. I read the memo; I did not compare it with the journal version.

**Mechanism.**
- **Input.** A small set of interpretations from an earlier recognition step (Grimson & Lozano-Pérez's interpretation tree).
  - Each interpretation is a model plus a transformation into sensor coordinates.
  - The data are sparse points, each with a position and a surface normal.
  - The models are polyhedra (p. 5 [4]).
- **Projection.** For one sensing direction, the visible faces of each interpretation are projected onto a "sensing line" (2D) or "sensing plane" (3D), with hidden-surface removal. Each segment is labelled with its face normal and its range of depths along the ray (pp. 8–10 [7–9]).
- **Distinguishable region.** The partitions of all interpretations are intersected. A segment is marked distinguishable where the expected normals, or the expected depths, differ by more than the sensor's accuracy (p. 10 [9]).
- **Choice of ray.** The chosen ray passes through the Chebyshev point of the largest distinguishable polygon, so that pose error does not move the ray onto another face. This is repeated over all given directions and the best one is kept (pp. 10–11 [9–10]).
- **Implementation.** A grid on the sensing plane. Each cell carries a depth range that widens with the incidence angle (p. 12 [11]).
- **Error analysis.** Bounds on the rotation and translation error of the computed transformation, from normal and position error. These bounds are added to the distinguishability thresholds (pp. 14–22 [13–21]).
- **Two online modes.** Either compute a ray for the current pair, or precompute a lookup table of rays indexed by the relative transformation between two poses (pp. 22–23 [21–22]).
- **Tests.** Simulated: one object, sensing from three orthogonal directions, 1000 ambiguous cases.
  - Deciding from one extra point against the predicted ranges: 633 correct, 31 wrong, 336 indistinguishable.
  - Adding the point and rerunning recognition: all 664 decidable cases correct, with 1–3 extra points (p. 24 [23]).

**Gate 1: does it compute the difference between competing interpretations as explicit geometry, and aim the next sensing action at it? Yes.**
- It names the difference volume explicitly: "Given two possible interpretations of the data, consider constructing the volume difference, consisting of all points contained in one but not both of the interpretations. [...] if the relative volume is small, then one would expect that a large number of additional sense points would be needed before one of them struck this volume difference. In this case, a more directed sensing strategy is likely to be more effective" (p. 4 [3]).
- It defines "distinguish" geometrically: "By distinguish, we mean that for all pairs of possible poses, either the difference in the expected normals of the faces that intersect the ray, or the difference in the expected positions of the points of intersection of the ray with the corresponding faces of the poses, is greater than the sensitivity of the sensing device" (p. 7 [6]).
- It locates the region: "the respective partitions are tested for distinguishability, based on differences in expected surface orientation and differences in expected position, and the distinguishable regions of the sensing line are marked. Using a sensing ray through the midpoint of either of the two marked regions would enable one to disambiguate the two poses" (Fig. 5 caption, p. 9 [8]).
- It selects the view: "We repeat this process over all sensing directions ŝi, choosing the direction that best distinguishes the feasible poses" (p. 11 [10]).
- It extends to 3D: "the visible faces are projected into polygons on a sensing plane, and the intersection of the projections over all poses gives a partition of this plane, which can be tested for distinguishability" (p. 11 [10]).
- Inference: the distinguishable polygon is the projection, along one direction, of where the two posed models' visible surfaces differ beyond sensor resolution. That is the thesis's difference region, seen from one direction and computed without training.

**Gate 2: two library models, or only poses of one? Both in principle; only poses of one in the tests.**
- "Note that the set of poses could include poses corresponding to different objects" (p. 2 [1]).
- "the problem to be addressed in this paper is finding effective and rigorous sensing strategies for deciding between a set of possible poses of an object, or multiple objects" (p. 5 [4]).
- The motivating case is a pose ambiguity of one non-symmetric object: "more than one pose of the object will be consistent with the data, even for non-symmetric objects and even if the object is known (see Figure 1)" (p. 3 [2]). Fig. 1 shows the same part in two poses.
- The tests use one object: "we are only dealing with the simple case of data from a single known object" (p. 4 [3]); "an object in arbitrary orientation relative to the sensors and with simulated sensing from three orthogonal directions" (p. 23 [22]).

**Gate 3: modality.** Generic position-and-normal sensing, with tactile probing as the main case.
- "some sensing modalities, for example, tactile sensing, are inherently sparse, and require considerable expense to obtain additional sensing points" (p. 3 [2]).
- The random baseline senses "for contact along them, much as might occur in tactile sensing" (p. 4 [3]).
- Vision is listed among the possible sources: tactile sensing, binocular stereo, photometric stereo, laser range-finding and structured light (p. 5 [4]).
- One ray is planned at a time, from a given set of directions: "we assume that the two rotational degrees of freedom are restricted to a small set of possibilities by the sensing geometry, such as the given camera orientations. We then optimize over the remaining two degrees of freedom" (p. 5 [4]).
- Robot reachability, dense images and occlusion by other objects: not stated.

**Gate 4: sensor-noise gating? Yes, with pose error included. Incidence enters; range does not.**
- The sensor bounds are εn for normals and εd for positions (p. 7 [6]). A segment's normals are distinguishable if their dot products fall below 2εn, and its depth ranges if they are separated by more than 2εd (p. 10 [9]).
- "errors in the computed transformation associated with a pose will affect the threshold needed to determine distinguishability. [...] When error is present in the transformation, its effect on the expected surface normals must be added to this threshold, thereby reducing the set of distinguishable normals" (p. 14 [13]).
- "Clearly, the expected normals must differ by an amount that is bigger than the sensitivity of the measurements themselves" (p. 20 [19]). The final rule is α ≥ 2φ + 2ρφ: measurement error plus the error of the expected normal at a chosen reliability ρ (p. 20 [19]).
- "two poses are distinguishable if their expected points of intersection are large enough, |α1 − α2| ≥ 2εd + r1 + r2" (p. 21 [20]).
- Incidence enters twice:
  - The depth label of a grid cell is "α0 ± √2h/2 tan θ", "where [...] θ is given by cos θ = ˢn̂ · ŝ" (p. 12 [11]).
  - The Chebyshev value on the sensing plane is scaled by |n̂′m · ŝ| (p. 22 [21]).
- Range dependence: not stated. εn and εd are constants.

**Gate 5: an "undecidable" outcome? Reported, but not as a formal verdict.**
- "if there are many possible poses, it may not be possible to find one sensing ray that will distinguish between all of them. Instead, we may have to use a series of measurements" (p. 8 [7]).
- A false negative "implies that the poses are not distinguishable" (p. 23 [22]).
- In the tests: "It was found in 336 of these cases that, due to the large errors inherent in the sensory data, the algorithm could not distinguish reliably between the possible solutions. [...] Relative to the error resolution of the sensing devices, these can be considered to be identical solutions" (p. 24 [23]).
- Not stated: a verdict tied to the set of reachable views, or to occlusion by other objects. The remedy offered is more sense points and voting: "a simple voting scheme will arrive at the correct answer" (p. 23 [22]).

**Gate 6: how is the decision made, and is free space used?**
- One sensed point is compared with the predicted range of each pose: "we predicted ranges of expected values for the sensory data along that ray. We then acquired an additional sense point along the chosen sensing ray, and compared the recorded value with the expected ranges to choose a pose" (pp. 23–24 [22–23]).
- A ray that would hit only one pose is welcome: "We note that a sensing ray which does not intersect exactly one of the possible poses is acceptable. Indeed, in the case of two possible poses, sensing rays that would contact only one of the poses are likely to be among the best candidates for disambiguating the two poses" (pp. 7–8 [6–7]). Inference: "contact or no contact where only one pose predicts surface" is the sparse form of the free-space-violation test. It is not written as a scoring term.
- Not stated: a support score or a free-space score accumulated over a region or across views.

**Two further passages the thesis must cite.**
- **The per-pair precomputed table.** "one can precompute optimal sensing rays as a function of the difference in transformation associated with two poses. [...] We compute the optimal sensing direction for this pair of poses, and insert it into a lookup table, whose dimensions are indexed by the parameters of the relative transformation" (p. 22 [21]).
  - Online use: "one simply computes the difference in the transformations, looks up of the precomputed sensing ray in the appropriate slot of the table, transforms that ray by the transformation associated with the first pose, and then senses along that ray" (p. 23 [22]).
  - Grimson offers the table "In situations involving a single object" (p. 22 [21]), so it is indexed by pose pairs of one part, not by pairs of library parts.
- **Inspection use.** "Suppose we are given an object pose, and a set of distinctive points defined on the object model. In this case, we may be able to use the techniques developed below to choose the sensing rays needed to test that the designated distinctive model points are in fact present in the sensed object" (p. 4 [3]). This is the twin-check question, "is the cut end where the model says?", posed in 1985.

**Verdicts on contribution 2.**
- **(a) NARROWED further.**
  - Already Grimson's: the difference between two interpretations as a region, and deciding from a measurement placed inside it.
  - Not in Grimson: dense depth frames, where every pixel is observed and confining the evidence to the region becomes a deliberate choice; the support and free-space-violation terms (Papazov 2010, Aldoma 2012) accumulated over that region and across views; occlusion by other parts; scanned part models.
- **(b) INTACT → NARROWED.**
  - Already Grimson's: "a difference is decidable only if the predicted measurements differ by more than sensor error plus pose error", with incidence entering through the geometry.
  - Still open: a depth-camera noise model that depends on range and incidence (Grimson's ε is constant), applied to the size of a 3D region rather than to one ray.
- **(c) NARROWED → UNDERMINED (core).**
  - Already Grimson's: a training-free, geometric score for each candidate direction, computed on the distinguishable region exposed after hidden-surface removal, made robust to pose error, with the best direction chosen. Pairs that are identical "relative to the error resolution" are reported.
  - Still open:
    - views limited by the reachability of an arm-mounted camera (Grimson's set of directions is simply given);
    - occlusion by the other placed parts;
    - signed evidence accumulated over whole depth frames across views;
    - an explicit "undecidable from reachable views" verdict.
- **(d) NARROWED → UNDERMINED in principle.**
  - Interpretations of different objects sit in the same set and pass the same geometric test (p. 2 [1]; p. 5 [4]).
  - Grimson never tested two different objects, only poses of one part. What remains is the empirical test on real look-alike library parts and on end-for-end flips of near-symmetric parts.
- **Motivation the thesis can borrow.** The p. 4 [3] argument, that random sensing fails when the difference volume is small relative to the object, is the published form of the cell's "95 % shared surface" argument.

**Answer to the brief.** Yes, Grimson undermines the explicit-geometry core of contribution 2 for view selection. It does not undermine it for the verification evidence. The sentence "the contribution is computing the difference as geometry between two registered models instead of with a trained classifier" (18 Dec) must go. Grimson did that in 1985, for polyhedral models in known poses, with sensor and pose-error gating.

## 2. Kovačič, Leonardis & Pernuš 1998: an offline view plan in feature space, with an explicit "cannot be determined" leaf

**Citation.** S. Kovačič, A. Leonardis, F. Pernuš, "Planning sequences of views for 3-D object recognition and pose determination", *Pattern Recognition* 31(10):1407–1417, 1998.

**Mechanism.**
- **Learning stage.** Each object is imaged from N views on a turntable (one degree of freedom). Each view becomes a feature vector of two contour moment invariants of the silhouette.
- **Clustering.** Views are clustered by a minimal spanning tree, with edges longer than d deleted.
- **Next view.** For each ambiguous cluster, the feature vectors from each relative next view are clustered again. The view that splits the cluster into the most clusters is kept. This builds a recognition-pose-identification (RPI) tree, which is traversed online (pp. 4–6 [1410–1412]).

**Gates.**
- **Representation: feature space, not geometry.** "The clustering should satisfy the requirement that one can reliably distinguish between the views that belong to different clusters but not among the views that belong to the same cluster" (p. 3 [1409]). "Among the N[−]1 possible next views, the one yielding the largest number of clusters can be selected as the “best” one" (p. 5 [1411]).
- **Identity and pose in one set.** "let each object m being observed from view n, represent a class which uniquely characterises the object and its position" (p. 3 [1409]).
- **Modality and scope.** "One object at a time is placed on a motorized turntable, and its pose is varied about a single axis"; "the features used in this experiment were based on the silhouettes of the objects" (p. 7 [1413]). The authors "restricted ourselves to a rather simple situation where the objects have only one degree-of-freedom and extracted features are simple features" (p. 10 [1416]).
- **Noise gating.** Only through the cluster distance d: "there is a trade-off between the dissimilarity d which influences the reliability of the recognition, and the complexity of the recognition-pose-identification plan" (p. 7 [1413]). There is no sensor model.
- **"Undecidable" outcome, offline.**
  - The recursion runs "until only clusters with one feature vector remain, or a transformed cluster cannot further be partitioned into more clusters" (p. 5 [1411]).
  - "However, if a leaf contains a set of views, the identity of these views cannot be determined by the selected features and the selected clustering method" (p. 6 [1412]).

**Verdicts.**
- **(a) intact** and **(b) intact.**
- **(c) slightly narrowed.** An explicit "cannot be determined" outcome exists in a published view plan. It is offline, in feature space, on a turntable, and has no reachability or occlusion model.
- **(d)** already narrowed by Laporte & Arbel 2006. Kovačič is a second instance in feature space.
- Laporte's description in G2 ("maximally separate measurements which originally belonged to the same cluster") is confirmed. Cite Kovačič next to Laporte and Gremban & Ikeuchi 1994.

## 3. Schleich & Wartzack 2015: tolerance analysis of simulated deviating parts; the free DOFs are locked, not observed

**Citation.** B. Schleich, S. Wartzack, "Approaches for the assembly simulation of skin model shapes", *Computer-Aided Design* 65:18–33, 2015, doi:10.1016/j.cad.2015.03.004.

**Mechanism.** Point-cloud "Skin Model Shapes" with form deviations are positioned relative to each other in two ways (p. 1 [18]):
- **Constrained registration.** Distances projected along an assembly direction w are minimised, subject to non-interference constraints (pp. 3–5 [20–22]).
- **Difference surface.** Distances to the mating part are ray-traced along w. The convex hull of this "difference surface" is intersected with the force line, and the part is fitted to the resulting contact points (pp. 5–6 [22–23]).

The case studies are 3-2-1 positioning of planar parts, a pin in a hole, a tolerance stack-up and an over-constrained two-pin assembly.

**Gate 1: does it fix a symmetric or unobservable DOF of a measured part from the mating fit? No.**
- The DOFs that one assembly step does not set are locked by assumption: "In real assembly processes, certain degrees of freedom are kept invariant by assembly fixtures. [...] for a straight plane-to-plane assembly in z-direction with three degrees of freedom (tz, rx, ry), the remaining translations along the x- and y-direction as well as the rotation around the z-direction are constrained" (p. 4 [21]).
- In 3-2-1 positioning, each DOF is locked by a designed contact step (p. 7 [24]). That fixes DOFs by design; nothing is estimated where data are missing.
- Rotation about the pin axis, and symmetry in general: not stated.

**Gate 2: perception or tolerance analysis? Tolerance analysis.**
- Correspondences start from a nominal placement: "these correspondences are not determined iteratively, but based on a pre-assembly position" (p. 3 [20]).
- The parts are simulated: "random geometric deviations are considered, which are modelled by a random field approach" (p. 14 [31]); "Skin Model Shapes, which are gathered from an injection moulding simulation" (p. 15 [32]).
- Measured data are possible in principle, "gathered from tactile or optical measurement systems" (p. 2 [19]), but none is used, and no observed pose appears.

**Verdicts.**
- **C1 (a) INTACT.** Cite it beside Liu et al. 2025 as the tolerancing precedent for computing where a part seats on its mating surfaces along an assembly direction. It predicts the seated pose of a simulated part; it never estimates the pose of an observed one.
- **(b), (c) not touched.**
- Its "difference surface" lies between two mating surfaces. It is unrelated to contribution 2's difference region, so the shared name should not confuse a reviewer.

## 4. Yang, Gai & Da 2026 (TVCG): degeneracy detected, then filled by another view

**Citation.** J. Yang, S. Gai, F. Da, "Visibility-Constrained Model-Based Point Cloud Registration With Degeneracy-Aware View Planning for Robotic Manipulation", *IEEE TVCG* 32(12), December 2026, from p. 10642, doi:10.1109/TVCG.2026.3741083.

**Mechanism.**
- **Registration.** Model-based registration of one object from an eye-in-hand depth view. The reference surface is restricted to points that pass depth-range, field-of-view, incidence (θn = 70°) and z-buffer self-occlusion tests (p. 3 [10644]). It is followed by region screening and 3-clique hypotheses.
- **Degeneracy test.** The current match counts as insufficient if any of three scores falls below its threshold (p. 6 [10647]):
  - Dobs = λmin(H)/λmax(H) of the Gauss-Newton information matrix;
  - the effective overlap;
  - the normal diversity.
- **Next view.** Chosen to maximise novel surface plus the predicted gain λmin(H+ΔH(V)) − λmin(H), minus a motion cost (pp. 6–7 [10647–10648]).
- **Results.** Tests on ModelNet40, BoD5, U3M and a real eye-in-hand inspection cell. In the qualitative example, the error falls from 3.1°/3.2 mm to 1.4°/2.5 mm (Fig. 9, p. 13 [10654]).

**Gate: how is a degenerate direction filled? By another view only.**
- "Once degeneracy is detected, a next-best view (NBV) is planned by jointly maximizing novel visibility and observability improvement while penalizing robot motion" (p. 1 [10642]).
- "a small Dobs indicates that at least one geometric direction is weakly constrained by the current view-to-model correspondences" (p. 6 [10647]).
- "This process is repeated only if the updated registration remains degenerate or until the maximum allowed number of supplementary views is reached" (p. 7 [10648]). Cases still degenerate when the budget runs out are counted as "unresolved": "the 84.6% initial trigger rate equals the unresolved rate at Mmax = 0" (p. 12 [10653]).
- A prior, a constraint or contact as the fill: not stated.
- Symmetry is handled only as PCA sign ambiguity in region screening (p. 4 [10645]).
- Several objects are future work: "extending the framework to more complex industrial environments, including multi-object scenes, clutter, and dynamic changes, remains an important step toward practical deployment" (p. 14 [10655]).
- Inference: for the cell's spin, no reachable view constrains the direction, because the cut is inside the joint. Every candidate would give Gobs ≈ 0, and this planner would end "unresolved". That is the gap the mating fit fills.

**Verdicts.**
- **C1 (c) unchanged (narrowed to framing).** The 2026 paper adds an eye-in-hand manipulation instance of "detect with λmin, fill with another view". Cite it with Zhang 2016 and X-ICP.
- **C1 (a) intact.**
- **Bearing on C2 (c) and (b).** The utility terms the thesis lists already exist for single-object observability:
  - an incidence-and-range weight, ωi(V) = max(0, (nri)⊤vi(V))^κ / (ri(V)² + ε) (p. 6 [10647]);
  - candidate views that are "a discrete set of feasible candidate viewpoints generated under camera field-of-view, sensing range, robot workspace, and collision constraints" (p. 6 [10647]);
  - a motion cost;
  - an "unresolved" outcome.

  These terms score how well one object's registration is constrained. None decides between two models. Only their use on a pairwise difference region is new.

## 5. Bauer 2021 dissertation: the general principle is stated; symmetry is absorbed; ε = 1 cm

**Citation.** D. Bauer, *Visually and Physically Plausible Object Pose Estimation for Robot Vision*, Dr. techn. dissertation, TU Wien, December 2021 (supervisor M. Vincze).

**Mechanism.** The dissertation defines visual plausibility (a rendering-based depth-and-normal score) and physical plausibility (feasibility from contact and intersecting point sets, plus static equilibrium). It then enforces them in four estimators:
- stable-pose hypotheses checked by rendering (chapter 4);
- VeREFINE, physics simulation inside refinement (chapter 5);
- ReAgent (chapter 6);
- SporeAgent, reinforcement-learning refinement with a plausibility reward (chapter 7).

**Gate 1: symmetric or unobservable directions? Named as a cause of ambiguity, then absorbed, not resolved.**
- "Symmetrical objects may also lead to ambiguity as the object would align to the same observation under multiple poses. Such symmetry ambiguity may also be introduced by (self-)occlusion, hiding discriminatory parts of the object" (p. 10 [4]). This is the cell's case, named in general terms.
- In the methods, symmetric poses are treated as equivalent: "The expert should follow the shortest trajectory and thus move towards the symmetrical pose that is closest to the current estimate" (p. 73 [68]). Evaluation uses symmetry-aware metrics (MSSD, p. 24 [19]; ADI, p. 75 [70]).

**Gate 2: is support or contact used to fix a DOF that vision cannot see? Stated as a principle; used only for generic support and non-penetration.**
- The principle:
  - "Visual alignment alone may lead to ambiguity under partial observability. We argue that physical plausibility is able to resolve visually ambiguous cases – and vice-versa" (p. 12 [6]).
  - "Visual information alone might still be ambiguous due to occlusion or observational noise. However, assuming the observed scene is static, physically plausible interactions between an object and its support limit the space of admissible object poses within the scene" (p. 73 [68]).
  - "This additional source of information exploits the pose estimates of other scene objects, limiting the possible object interactions" (p. 70 [65]).
- In chapter 4 the division of labour is the converse of the thesis. Support fixes the stable-pose DOFs, and vision fixes the rest: "To compute an object pose estimate using the stable poses, we have to estimate the in-plane rotation and in-plane translation from the observation" (p. 36 [31]). Support constrains a cube's pose only "up to in-plane translation and in-plane rotation" (p. 29 [24]).
- Not stated: a shaped or designed interface, an analysis of which direction is unobservable, or a fill of one named direction.

**Gate 3: thin walls? Not discussed. Two concrete facts support (b).**
- The SporeAgent threshold: "The threshold ε for computing the critical points for plausibility is experimentally determined with 1cm" (p. 75 [70]).
- The inside test: "The point lies within the corresponding scene object if cos(ny(xi) · (y − xi)) > 0, that is, if the normal of the nearest neighbor ny(xi) points in the same direction as the vector from xi to the nearest neighbor y", with a k-nearest-neighbour quorum (p. 32 [27]). Intersecting points are those inside another object with d > ε (eq. 3.8, p. 31 [26]).
- Inference: a surface point of an intruding part can be at most t/2 inside a wall of thickness t. With ε = 1 cm, the intersecting set stays empty for any wall thinner than 2 cm. Every sheet and tube in the cell falls under this, at any penetration.
- The outlook names shiny metal as a gap: "partial depth data, e.g., on metallic surfaces such as caps of cans" (p. 91 [87]).

**Verdicts.**
- **C1 (a) unchanged (NARROWED).** Bauer's dissertation already says, in general terms, that physical plausibility resolves visual ambiguity, including ambiguity caused by occlusion of discriminative parts. Add it to the disclaimers next to Desingh 2016. The thesis's specific claim (the designed fit to a registered neighbour fixes one named direction) is not in it.
- **C1 (b) INTACT, sharper.** Cite eq. 3.8 with ε = 1 cm as a published working value that can never fire on sheet metal or tube walls.
- **C1 (c) not touched.**

## 6. Bauer, Patten & Vincze 2022 chapter: a summary of the dissertation

**Citation.** D. Bauer, T. Patten, M. Vincze, "Visual and Physical Plausibility of Object Poses for Robotic Scene Understanding", book chapter, TU Wien Academic Press, 2022, pp. 81–103, doi:10.34727/2022/isbn.978-3-85448-052-5_4 (CC BY-SA 4.0).

**Content.**
- It restates the definitions with a signed distance δ and a slack ε "accounting for inaccuracy due to the mesh representation and random sampling" (p. 5 [85]). No value is given.
- The intersecting set is I = {x̂ ∈ X̂ : δ(x̂) < −ε} (p. 6 [86]).
- The principle is repeated: "Visual alignment alone may result in ambiguity under partial observability. We suggest that physical plausibility is able to resolve visually ambiguous cases" (p. 5 [85]).
- Symmetry is handled as in the dissertation: "we adapt the expert policy to consider symmetrical objects by following the shortest trajectory to any symmetrical pose" (p. 17 [97]).
- Thin walls, hidden contact features, unobservable directions: not stated.

**Verdict.** It adds nothing to section 5. Cite the dissertation, or Bauer et al. 2020 and SporeAgent, instead.

## 7. Neural Shape Mating (Chen et al., CVPR 2022): predicts a mating pose, explicitly not the current pose

**Citation.** Y.-C. Chen, H. Li, D. Turpin, A. Jacobson, A. Garg, "Neural Shape Mating: Self-Supervised Object Assembly with Adversarial Shape Priors", CVPR 2022 (arXiv:2205.14886v1).

**Gates.**
- **What is estimated.** A mating pose, not an observed one: "Rather than independently estimating the current pose of a single observed object, our method leverages cross-shape information to predict a new pose for each observed shape that assembles them into a whole object" (p. 2).
- **Sensor data.** Synthetic only, with added noise: "Real-world point cloud data, e.g., captured by depth cameras, contains measurement error that the point clouds in our training set do not. [...] we train and test each model on a noise-augmented version of our dataset" (p. 8).
- **Limits.** "our method currently assumes access to full point clouds. A limitation of our method is mating two shapes given only partial point clouds. Furthermore, if there are multiple possible mating configurations for a given pair of shapes, our model will only predict one solution" (p. 12).

**Verdict. Confirmed: related work for C1 (a), not a threat.**

## 8. JoinABLe (Willis et al., CVPR 2022): the spin about a joint axis set by a contact and overlap search, at design time

**Citation.** K. D. D. Willis et al., "JoinABLe: Learning Bottom-up Assembly of Parametric CAD Joints", CVPR 2022 (arXiv:2111.12772v2).

**Gates.**
- **Input.** B-Rep CAD parts. The network predicts the joint axis entities. A search then sets the remaining parameters: "An offset distance along the joint axis, rotation about the joint axis, and a flip parameter to reverse the joint axis direction" (p. 6).
- **Search criterion.** "minimizing the cost function should encourage a larger contact area while penalizing the overlap volume to prevent penetration" (p. 6).
- **Scope.** "we automate the pair-wise assembly of real-world CAD parts" (p. 2); "Reliance on B-Rep CAD data is another limitation of the current work" (p. 8). There is no sensor data and no placed part.

**Verdict. Confirmed: not a threat.** It is the closest design-time analogue of "turn the part about its axis until the fit is best": the rotation about a joint axis is chosen by contact area and overlap volume. Cite it with AmodalMate as mating-from-geometry work. The thesis applies the same idea to the observed pose of a physically placed part, with the other five directions fixed by registration.

## 9. PhysPart (Luo et al., ICRA 2025): generates part geometry, not an observed pose

**Citation.** R. Luo, H. Geng et al., "PhysPart: Physically Plausible Part Completion for Interactable Objects", ICRA 2025 (arXiv:2408.13724v3).

**Gates.**
- "Given the full point cloud of an articulated object O that has a missing part, we aim to generate a replacement part p that integrates seamlessly into the object while adhering to geometric and physical constraints" (p. 3).
- Its only "pose" is the bounding box of the part to be generated: "We propose a diffusion-based pose estimator to determine the bounding box of the part to be generated from the object point cloud P" (p. 3).

**Verdict. Confirmed: related work (shape completion under contact constraints), not a threat for C1.**

## 10. Tuna et al. 2024/25, "Informed, Constrained, Aligned": every fill is a prior or a frozen value

**Citation.** T. Tuna, J. Nubert, P. Pfreundschuh, C. Cadena, S. Khattak, M. Hutter, "Informed, Constrained, Aligned: A Field Analysis on Degeneracy-aware Point Cloud Registration in the Wild", arXiv:2408.11809v3, 14 July 2025.

**Mechanism.** The paper sorts mitigation into active and passive methods. It compares, inside a LiDAR-SLAM pipeline:
- active methods: equality constraints (X-ICP), inequality constraints, solution remapping, truncated SVD, linear and non-linear Tikhonov regularisation, and "Prior Only";
- passive methods: robust norms and sampling.

**Gate: how are degenerate directions handled?**
- "Current solutions primarily focus on utilizing additional sources of information, such as external odometry, to either replace the degenerate directions of the optimization solution or add additional constraints in a sensor-fusion setup afterward" (p. 1).
- Equality constraints hold the degenerate eigen-directions at a value. That value is left open: "In practice, these constraint values can be set to any predetermined value to steer the optimization to the correct minima to improve convergence. The determination of this value is an active research topic and is not covered in this work" (p. 10). In the paper the value is set to zero, which freezes the update.
- Prior Only "relies on external odometry estimates during degeneracy to propagate the solution" (p. 14).
- Their recommendation shows the same dependence: the Eq. Con. method "performed reliably throughout the experiments with good accuracy however, the performance of this method is tied to the accuracy of the motion prior" (p. 28).
- The exactly symmetric case is tested: point clouds "sampled from a simulated, perfectly cylindrical, and symmetric mesh", in a "rotation-only (rotation around the Z-axis), one DoF, degenerate setting" (p. 17).
- Another sensor as the fill: "multi-modal sensor-fusion solutions are not covered in this work" (p. 29).
- A geometric relation to another object as the fill: not stated.

**Verdicts.**
- **C1 (c) unchanged (narrowed to framing), and the framing is supported.** The thesis can write that the equality-constraint value, which Tuna et al. leave open, is supplied by the mating fit.
- **Correction to G1.** G1 said Zhang et al. assume full rank, so the thesis should apply remapping "in that limit". Tuna et al. already test the exactly symmetric cylinder. Do not present the zero-eigenvalue case as untreated in the degeneracy literature.

## 11. Pauwels & Kragic 2016: the full hand-eye extrinsic, online, from one tracked object's position

**Citation.** K. Pauwels, D. Kragic, "Integrated On-line Robot-camera Calibration and Object Pose Estimation", ICRA 2016, Stockholm, pp. 2332–2339, doi:10.1109/ICRA.2016.7487383.

**What is estimated, and from what.**
- **Unknowns.** For an arm camera, the 6-DOF camera-to-arm transform plus the static object's world position: "The unknowns are TCA = [...] and pW and appear as a product in the error function" (p. 3 [2334]). For a static camera, the camera-to-world transform plus the object's position in the gripper (p. 6 [2337]).
- **Measurements.** Only the tracked object's 3D position, plus forward kinematics: "we only use the estimated 3D position of the calibration object in our calibration method, and not its orientation" (p. 3 [2334]).
- **Tracker and weights.** The pose comes from their real-time model-based tracker, which uses textured meshes with motion, depth and feature cues (p. 2 [2333]). Samples are weighted by inverse depth (p. 4 [2335]).
- **Scene assumption.** One object at a time, assumed static: "The calibration object is assumed static in the scene. Determining whether or not this is actually the case is outside the scope of this work" (p. 5 [2336]).

**In the loop? Yes.**
- "Since we update the calibration in each frame, the improvements can be incorporated immediately in the pose estimation itself to facilitate object tracking" (p. 1 [2332]).
- A set of 20 samples is kept and updated greedily to maximise an observability index, at about 100 µs per frame (pp. 4–5 [2335–2336]).
- The calibration is fed back into motion prediction and into predicting where the gripper occludes the object (p. 3 [2334]; p. 8 [2339]).

**Accuracy.**
- Only the residual is reported: "The RMSE quickly drops below one centimeter" (p. 5 [2336]). Calibrations "typically" converge "in 10 to 20 seconds" (p. 1 [2332]).
- No comparison with an independent ground-truth extrinsic is reported. The runs start 1 m and 90° away from the solution (p. 5 [2336]).

**Wording left for the cell.** The camera offset stays "not a novelty claim", as on 18 Dec. The defensible description is a reduced case of Pauwels & Kragic and RegHEC:

> "a per-run correction of the three translation parameters of the hand-eye extrinsic, estimated jointly with the poses of all parts in the same multi-view registration of the parts themselves, with the rotation kept from offline calibration".

Three things differ from Pauwels and may be stated as facts, not as novelty:
- several static known parts, registered on their full surfaces from depth, are used instead of one tracked object's position;
- the correction is translation only;
- it is checked against independent touch-off truth, which Pauwels does not report.

The 18 Dec condition still applies: state the orientation spread of the views, because translation is observable only when the views differ in orientation.

## 12. De Maeyer, Moyaers & Demeester 2017 (ETFA): Descartes documented; the free tool axis is prior art; cables are not modelled

**Citation.** J. De Maeyer, B. Moyaers, E. Demeester, "Cartesian Path Planning for Arc Welding Robots: Evaluation of the Descartes Algorithm", ETFA 2017, doi:10.1109/ETFA.2017.8247616.

**Mechanism and gates.**
- **Free rotation about the torch axis, sampled into a graph.**
  - "rotations of the welding torch around its axis do not negatively impact welding quality" (p. 1).
  - "a so-called axial-symmetric point, which allows free rotation around one axis and no tolerance on the others, is available in the software" (p. 3).
  - Task A allows "a tolerance of ±π rad [...] around the tool's z-axis" (p. 4).
- **Ladder graph and search.** Each sample is turned into joint solutions by inverse kinematics. "If the edge is added, the cost is set proportional to joint motion", with edge cost ‖θn+1 − θn‖1, and Dijkstra searches the graph (p. 3).
- **Joint range.** "the IKFast solver does not return solutions with joint values outside the interval [−π, π], whereas the joint limits on joint 4 and 6 go up to [−2π, 2π]" (p. 5).
- **Memory.** Sampling the free axis at 1° over 30 points needs "around 1 GB of required RAM" (p. 5).
- **Cables.** "The wire feeder and cables are not included in the model, because they do not have a big influence on the welding tasks that are simulated" (p. 4, Fig. 5 caption).
- **Scope.** One Cartesian path per plan. Ordering between seams or tacks: not stated. The improved cost penalises deviation from the preferred torch angles (pp. 6–7).

**Bearing.**
- **Free tool-axis rotation: prior art.** This is Descartes (2015, documented here), and matches report line 3.
- **Cable winding as a job-level cost: intact.** Cables are left out of the model, and IKFast folds joints 4 and 6 into [−π, π], so the winding state is invisible to the planner.
- **Tack ordering: not touched.**

## 13. Kovács 2016 (IJPR): path-coupled sequencing with a Cartesian cycle-time cost, not a configuration cost

**Citation.** A. Kovács, "Integrated task sequencing and path planning for robotic remote laser welding", *International Journal of Production Research* 54(4):1210–1224, 2016, doi:10.1080/00207543.2015.1057626.

**Mechanism and gates.**
- **Model.** Remote laser welding is modelled as a TSP with neighbourhoods and durative visits. The stitches are ordered, and a scanner-point path is computed through their access volumes, both in Cartesian space. A GRASP heuristic solves it.
  - The stitches are "disjoint linear or circular welding stitches with a length of 15–30 mm each" (p. 3 [1211]).
  - "finding the appropriate order of welding tasks is crucial [...] and this can be achieved only if the robot path is considered already at the time of sequencing" (p. 2 [1210]).
- **Cost.** "The objective is minimising the cycle time, i.e. the time required for the robot to travel the computed path while welding the stitches", with small path-length terms added. "Potential collisions are disregarded at this phase of the planning hierarchy" (p. 6 [1214]).
- **Joint configurations come after sequencing.** "a path can be mapped to different robot joint motion plans with different cycle times". In the case study the joint-level plan took longer than predicted (p. 14 [1222]).
- **Second-hand pointer.** Kovács cites Saha et al. 2006 for spot-weld sequencing in which "the robot can execute each effective task from a relatively small set of candidate configurations, e.g. at most 10 robot configurations per task" (p. 5 [1213]).
- Cables, winding and joint-limit windows: not stated.

**Bearing.**
- **"Tack ordering with configuration cost": the verdict stays prior art, but not because of Kovács.** Kovács prices Cartesian travel time and resolves inverse kinematics afterwards. WO 2010/051381 (joint motion over IK branches, G4) remains the deciding source, and Saha et al. 2006 is a likely second one (unread).
- The reading-list description of Kovács ("tack sequencing with configuration cost") is wrong and should become "path-coupled weld-stitch sequencing with a Cartesian cycle-time cost".
- **Cable winding: intact.**

---

## Changes to the verdicts of 18 Dec

Only real changes are listed. All of them concern contribution 2. No verdict of contribution 1, the camera-offset remark or the engineering directions changes; the confirmations are in sections 3–13.

1. **C2 (c), the view utility: narrowed → UNDERMINED in its core.** A training-free, geometric score per sensing direction on the exposed, sensor-resolvable difference between interpretations is Grimson's.
   - Deciding quotes: "for all pairs of possible poses, either the difference in the expected normals of the faces that intersect the ray, or the difference in the expected positions of the points of intersection of the ray with the corresponding faces of the poses, is greater than the sensitivity of the sensing device" (Grimson, p. 7 [6]); "We repeat this process over all sensing directions ŝi, choosing the direction that best distinguishes the feasible poses" (p. 11 [10]).
   - What remains:
     - views limited by robot reachability;
     - occlusion by the other placed parts;
     - signed evidence accumulated over whole depth frames across views;
     - the explicit "undecidable from reachable views" verdict.
   - The utility terms themselves (incidence and range weight, a reachable candidate set, an "unresolved" outcome) exist for single-object observability in Yang, Gai & Da 2026 (p. 6 [10647]; p. 12 [10653]).
2. **C2 (b), the sensor rule: intact → NARROWED.**
   - Deciding quote: "two poses are distinguishable if their expected points of intersection are large enough, |α1 − α2| ≥ 2εd + r1 + r2" (Grimson, p. 21 [20]). Pose error is "added to this threshold" (p. 14 [13]).
   - What remains: a range- and incidence-dependent depth-noise model (Grimson's ε is constant), applied to the size of a 3D region.
3. **C2 (d), identity and flip in one mechanism: narrowed → UNDERMINED in principle.**
   - Deciding quote: "Note that the set of poses could include poses corresponding to different objects" (Grimson, p. 2 [1]), with the same geometric test for all interpretations.
   - What remains: the empirical test on real look-alike library parts and end-for-end flips. Grimson tested "data from a single known object" only (p. 4 [3]).
4. **C2 (a), evidence confined to the region: narrowed → narrowed further.**
   - Deciding quote: "consider constructing the volume difference, consisting of all points contained in one but not both of the interpretations" (Grimson, p. 4 [3]). The decision comes from a measurement placed inside the distinguishable region (Fig. 5 caption, p. 9 [8]).
   - What remains: the established support and free-space-violation terms (Papazov 2010; Aldoma 2012), accumulated from dense depth only inside the explicit 3D difference region, across views.
5. **The statement "None represents the difference as explicit 3D geometry" (kept on 18 Dec with the Callari exception): no longer true.**
   - Deciding quote: "the visible faces are projected into polygons on a sensing plane, and the intersection of the projections over all poses gives a partition of this plane, which can be tested for distinguishability" (Grimson, p. 11 [10]).
6. **The "undecidable" outcome is no longer free-standing; only "from reachable views" remains.**
   - Deciding quotes: "Relative to the error resolution of the sensing devices, these can be considered to be identical solutions" (Grimson, p. 24 [23]); "if a leaf contains a set of views, the identity of these views cannot be determined by the selected features and the selected clustering method" (Kovačič, p. 6 [1412]).
7. **The engineering fix "offline table of the best object-relative view per confusable pair, transformed online by the current pose" is prior art. Credit it; do not claim it.**
   - Deciding quote: "one simply computes the difference in the transformations, looks up of the precomputed sensing ray in the appropriate slot of the table, transforms that ray by the transformation associated with the first pose, and then senses along that ray" (Grimson, p. 23 [22]). Grimson indexes the table by pose pairs of one part; Sipe & Casasent 2002 index it by pairs of objects.

One correction that changes no verdict: the reading list describes Kovács 2016 as "tack sequencing with configuration cost". It is path-coupled stitch sequencing with a Cartesian cycle-time cost (p. 6 [1214]). Tack ordering with configuration cost stays prior art through WO 2010/051381.

## Wording to defend now

### Contribution 1

The 18 Dec wording stands. Recommended:

> To our knowledge, the first use of the designed mating fit to a registered neighbouring part as the constraint that fixes a pose direction which multi-view registration cannot observe (spin about a part's axis when the symmetry-breaking cut is hidden in the joint), in vision-only pose estimation of physically placed fit-up assemblies with known part models.

Keep these disclaimers in the same paragraph:
- That physical plausibility resolves visual ambiguity, including ambiguity caused by occlusion of discriminative parts, is a published thesis (Bauer 2021, pp. 10 [4], 12 [6] and 73 [68]; Desingh et al. 2016). In that work support fixes the out-of-plane DOFs and vision fixes the in-plane rotation, which is the converse of the cell.
- Mating geometry already sets the rotation about a joint axis at design time (JoinABLe: contact area and overlap volume, p. 6) and gives an assembly pose from one synthetic image (AmodalMate). Tolerance analysis computes where simulated deviating parts seat, and locks the remaining DOFs by assumption (Schleich & Wartzack 2015, p. 4 [21]). None of them estimates the pose of a part that has actually been placed and observed.

For (c), write it as method design:

> Following Zhang et al. (2016) and Tuna et al. (2024), the direction left unconstrained by the multi-view problem is found from the eigen-decomposition of its information matrix. Where solution remapping and equality-constrained ICP hold that direction at a prior, or at a constraint value that Tuna et al. leave open (p. 10), and where Yang, Gai & Da (2026) plan another view, which cannot help when no reachable view sees the cut, we take the value from the mating fit.

For (b), keep "a documented failure mode with a simple directional remedy". Cite Bauer et al. 2020 (eq. 3) and the dissertation's ε = 1 cm (p. 75 [70]): penetration through a wall of thickness t cannot exceed t/2.

### Contribution 2

The claim drops from "existing verifier improved with a borrowed idea" (moderate) to "a 1985 sensing strategy carried to dense depth cameras on a robot arm" (modest). Recommended:

> Following Grimson (1985/1986), who chose sensing rays where the predicted measurements of competing interpretations differ by more than sensor and pose error, we compute the difference between each confusable pair of registered hypotheses (two library parts, or one part and its end-for-end flip treated as a second model) as explicit 3D geometry in the scene frame, and carry the idea from sparse probing to a dense eye-in-hand depth camera. The established support and free-space-violation terms (Papazov & Burschka 2010; Aldoma et al. 2012) are accumulated only inside that region and across views. A range- and incidence-dependent depth-noise rule states whether the region is resolvable. Candidate views are scored by the resolvable difference they expose under occlusion by the other placed parts and robot reachability, and the test returns "undecidable from reachable views" when no reachable view suffices.

Safe novelty sentence:

> To our knowledge, no published method restricts dense depth-camera hypothesis verification to the explicit geometric difference between two registered candidate models, or combines it with reachability-limited view selection that can end in "undecidable from reachable views".

Credit Grimson (1985/86) as the origin of the geometric difference for sensing. Credit Callari & Ferrie (2001), Laporte & Arbel (2006) and Kovačič et al. (1998) for the learned and feature-space versions. Credit Yang, Gai & Da (2026) for range- and incidence-weighted, reachability-filtered view scoring in registration.

Must no longer be written:
- that computing the difference as geometry, rather than with a trained classifier, is the contribution;
- "training-free geometric view selection for disambiguation";
- "one mechanism for identity and pose" as a method claim;
- "a sensor-resolvability threshold for distinguishing hypotheses" without "range- and incidence-dependent";
- "an offline per-pair view table" as anything but an engineering choice credited to Grimson and to Sipe & Casasent.
