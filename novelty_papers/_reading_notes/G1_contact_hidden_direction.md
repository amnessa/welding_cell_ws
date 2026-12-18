# G1: Contact and the hidden pose direction, checked against seven full texts

Date: 2026-12-18. Scope: contribution 1 in `reports/Tack welding cell novelty search.md`, section "Contact supplies the pose direction that no view can see" (lines 21-43):
- (a) the designed mating fit fixes the spin that no view observes;
- (b) overlap rules fail on thin walls, and a directional rule fixes it;
- (c) the formal framing: eigen-analysis to find the direction, then fill it from contact.

**Method.** Full texts were read from the pdftotext copies in `novelty_papers/<id>/<id>.txt`.
- "p. N" is the PDF page, counted by form feeds. Where the copy prints a different journal page, it follows in brackets, e.g. p. 2 [649].
- Quotes are verbatim, apart from ligatures and line breaks.
- "Inference" marks my reasoning, not the paper's.
- C-IPC was read only for thickness, thin-shell and non-penetration content: abstract, section 1, section 2.3, section 5, the noodle and sprinkle examples in section 6, and section 7.

**Not obtainable; content not guessed.** Pauwels & Kragic ICRA 2016; Schleich & Wartzack CAD 2015; Yang, Gai & Da TVCG 2026; Rao et al. 2024; Liu & Tang 2024; Bauer 2021 dissertation.

## Verdicts at a glance

| Paper | (a) mating fit fixes hidden direction | (b) thin-wall overlap failure | (c) detect-then-fill framing |
|---|---|---|---|
| Bauer, Patten, Vincze 2020 | INTACT | INTACT (its intersection test is the kind that fails) | INTACT (cite as the antecedent for evaluation) |
| AmodalMate, Fan et al. 2026 | **NARROWED** | not touched | not touched |
| Desingh et al. 2016 | safe wording INTACT; the section headline is not new | INTACT (loosely related) | not touched |
| Sui et al. 2017 (SUM) | INTACT (loosely related, no contact) | not touched | not touched |
| Petrovskaya & Khatib 2011 | INTACT, with a wording caution | not touched | loosely related |
| Zhang, Kaess, Singh 2016 | not touched | not touched | **NARROWED** |
| Codimensional IPC 2021 | not touched | INTACT, and the argument is sharper | not touched |

No paper UNDERMINES a sub-claim.

---

## 1. Bauer, Patten, Vincze 2020

**Citation.** D. Bauer, T. Patten, M. Vincze, "Physical Plausibility of 6D Pose Estimates in Scenes of Static Rigid Objects." In A. Bartoli, A. Fusiello (eds.), *ECCV 2020 Workshops*, LNCS 12536, Springer, 2020, pp. 648-662. doi:10.1007/978-3-030-66096-3_43.

**Mechanism.**
- This paper evaluates pose estimates; it does not estimate poses: "these methods' goal is to estimate physically consistent and, thereby, accurate object poses from observation, we propose a means to evaluate given estimates" (p. 4 [651]).
- A pose is *feasible* if both of these hold:
  - the object has at least one contact point, meaning its surface distance is below ε;
  - it has no intersecting points, meaning no surface points lie inside another object deeper than ε.
- A pose is *stable* if static equilibrium with friction cones holds at the contacts (pp. 4-5 [651-652]).
- Implausibility is the distance to the closest plausible pose, taken from poses sampled near the ground truth. Two pose-error functions (e_PP, e_OP) add this term to MSSD, MSPD and VSD (pp. 6-7 [653-654]).
- Experiments use artificial YCB scenes. In Klampt the target is a PointCloud and the scene objects a VoxelGrid (p. 9 [656]).

**Gate: is contact discussed as a way to break symmetry or fix an unobservable direction? No.**
- Plausibility and alignment are complementary only for *scoring*: "Under ambiguous surface alignment, the physically more plausible pose should be preferred – under ambiguous physical plausibility, the closer surface alignment should be preferred" (p. 2 [649]).
- The paper shows that support contact leaves rotation about the support normal free. A convex-hull face "describes a stable pose up to in-plane translation and in-plane rotation" (p. 7 [654]). "In-plane rotation (left) and in-plane translation (right) do not increase implausibility of the estimate" (p. 11 [658]). "There is a practically infinite number of plausible poses for an apple to rest on a plane" (p. 2 [649]).
- Symmetries are absorbed by the metric, not resolved: "We extend this metric to consider symmetric poses, analogous to, e.g., MSSD" (p. 10 [657]); "the used metric is symmetry-aware" (p. 11 [658]).

**Thin walls.** The paper does not discuss them.
- The intersection set is I(O) = {x in bd O ∩ int S | d(x, S) > ε} (eq. 3, p. 4 [651]).
- ε is "a small constant to account for the finite accuracy of the approximation of the surfaces" (p. 5 [652]). No value is given.
- Inference: no point inside a wall of thickness t is farther than t/2 from the wall's surface. Any ε of t/2 or more therefore leaves I(O) empty. This is the cell's failure, written in Bauer's own formalism.

**Verdicts.**
- **(a) INTACT.** Bauer neither estimates poses nor uses contact against a shaped interface. Its in-plane-rotation result supports the thesis premise that support plus non-penetration leaves the spin free.
  - Inference: a reviewer may object that contact plus non-penetration, with vision fixing the other five directions, already rejects a wrong spin, because a wrongly spun saddle pushes part of its rim into the mate.
  - The answer is the baseline comparison the report already plans (rigid settle as in VeREFINE, NPICP, PhysPose). With 2 mm walls the penetration reading is capped by the wall, which is failure (b). With real gaps of 1-2.5 mm, a contact tolerance admits a range of spins. Do not drop this baseline.
- **(b) INTACT.** Cite eq. 3 as a concrete example of a depth-thresholded test that cannot fire on a thin wall.
- **(c) INTACT.** Cite the "should be preferred" sentence as the statement of complementarity at evaluation time. The thesis must not claim the complementarity idea itself.

## 2. AmodalMate (Fan et al., December 2026)

**Citation.** H. Fan, Z. Huang, X. Wang, C. Hu, L. Sheng, "AmodalMate: Amodal 3D Completion for Assembly via Mating-Guided Interface Repair," arXiv:2612.10420v1 [cs.CV], 7 Dec 2026 (preprint).

**Mechanism.**
- Inputs are one calibrated image of a partly occluded part A, with masks given, and the complete mesh of its mating part B "in its own coordinate frame" (p. 3).
- Stage 1 builds a candidate shape. It inpaints the occluded region and lifts the image to 3D with TRELLIS.2. It then fixes scale from the silhouette and regularises primitives.
- Stage 2 repairs the interface and places the part. LLM agents (GPT-6 Astra) locate the interface and measure B. They then create, reshape or reposition interface features inside a bounded region, using Boolean geometry programs. Finally they compute an assembly pose and verify it by trial assembly. A skill library reuses past repairs (pp. 3-6).
- The benchmark has 100 Fusion 360 Gallery CAD pairs, rendered synthetically, with the interface 20-100 % occluded. AmodalMate reaches 59 % assembly accuracy against at most 12 % for baselines, with a 3 % interpenetration rate (pp. 5-7).

**Gate 1: does it use the mating part to fix pose, or only shape? Both. The report's "recovers shape, not pose" is wrong.**
- The goal is "the complete metric solid A of the target part and a rigid assembly pose T ∈ SE(3) mapping A into the frame of B such that (i) A agrees with the visible evidence in I outside M and (ii) the placed part T(A) forms a valid assembly with B" (p. 3).
- The pose comes from the mating features: "T = T_align(f_A′, f_B) ◦ G, G ∈ G_free ⊆ SE(3), where T_align aligns the matched mating features (f_A′, f_B) and the program resolves G within the remaining unconstrained subgroup G_free (e.g., rotation about a bore axis)" (pp. 4-5).
- This is the pose A *would take when mated*. It is not the observed pose of a part that has been placed, and the image is not used for it: "the camera-fit pose is not reused as the assembly pose" (p. 11, supplement). How G is resolved is not described further.

**Gate 2: does it handle a hidden interface the way (a) does? It splits the work the same way, but solves for a different unknown.**
- "The image constrains its visible regions, while the known geometry of its mating part constrains the unobserved interface" (p. 2). This is the thesis's insight, but applied to hidden *geometry* (the shape is unknown) under *occlusion*. The thesis applies it to a hidden *pose direction* under *symmetry*, with the models known.
- The structure is the converse of the thesis. In AmodalMate the mating features leave a free spin ("rotation about a bore axis") because the interface is symmetric. In the thesis the body is symmetric and the interface breaks the symmetry.
- AmodalMate counts the leftover ambiguity as error. Its evaluation is "accepting exact symmetries; unresolved cases count as failures" (p. 5). Its own failure case: "single-view occlusion leaves the mating end and axial orientation ambiguous" (p. 13).
- Its scope is "pairwise rigid fits against a complete counterpart" with "synthetic benchmark evaluation"; "in-the-wild scenes with joint perception" are left to future work (p. 8).
- One sentence the thesis can quote in support: "avoiding overlap alone does not ensure that the target seats at the intended interface" (p. 12).

**Related work it surfaces (not read; check before citing).**
- Pose from the mating geometry of complete parts, p. 3:
  - Neural Shape Mating "predicts poses that tightly mate two point clouds" (Chen et al., CVPR 2022);
  - JoinABLe (Willis et al., CVPR 2022);
  - AutoMate (Jones et al., TOG 2021);
  - CMNet (Lee et al., ICCV 2025);
  - Rectified Point Flow (Sun et al., NeurIPS 2025).
- Contact for hidden geometry:
  - Zhu et al., IROS 2026, "guide occluded 3D generation with sparse contact points from physical interaction" (pp. 2-3);
  - PhysPart (Luo et al., ICRA 2025), which completes parts "under contact, collision, and motion constraints" (p. 3).

**Verdicts.**
- **(a) NARROWED.** Using the mating part to constrain what the camera cannot see is now published in vision (December 2026), for both the shape and the mating pose. A shape-assembly line of work also computes the poses that make parts mate.
  - What remains is narrower: using the designed fit as the constraint on *one* pose direction of a *physically placed, observed* part. Multi-view registration cannot observe that direction but fixes the other five, and the models are known models of real hand-cut parts.
  - The wording must therefore name "physically placed" and "known part models", and cite AmodalMate as the closest work, with the contrast above.
- **(b), (c):** not touched.

## 3. Desingh, Jenkins, Reveret, Sui 2016

**Citation.** K. Desingh, O. C. Jenkins, L. Reveret, Z. Sui, "Physically Plausible Scene Estimation for Manipulation in Clutter." *2016 IEEE-RAS 16th International Conference on Humanoid Robots (Humanoids)*, Cancun, 2016, pp. 1073-1080.

**Mechanism.**
- This is generative scene estimation with a physics-informed particle filter (PI-PF) and an MCMC variant (PI-MCPF). Each particle is a whole scene of object poses. One filter step (pp. 3-5 [1075-1077]):
  - the particle is diffused;
  - it is "projected" to a stable state by running Bullet physics in Blender;
  - it is rendered to depth;
  - it is weighted by the sum of squared depth differences against a Kinect image.
- The objects are known cuboids (p. 5 [1077]). The test cases are touching, stacking, slant and complete occlusion, and a PR2 manipulates the estimated scenes.
- Scenes with several objects restrict poses to x, y, z and yaw (p. 7 [1079]).

**Gate: is contact or support used to resolve pose ambiguity? Any symmetric direction resolved?**
- **Contact and support: yes.** Physics is "essential to reject such implausible hypotheses and converge to the ground truth scene" (p. 3 [1075]).
- Support contact even places an object that is *completely unseen*: "Occluded objects will have multiple pose hypotheses that generate scenes to best match the observation. Our Bayesian filter approach maintains a distribution over these possible poses" (pp. 3-4 [1075-1076]).
- The hidden object's orientation is not recovered. For the occluded small object, PI-PF errors are 4.23 cm in position, 29.9° roll, 30.0° pitch and 40.0° yaw (Table I, p. 7 [1079]). The paper notes "higher position errors for the smaller object that is not visible to the sensor", and its ground truth "was generated to just make sure physical plausibility of the scene" (p. 7 [1079]).
- **Symmetric directions: no.** Symmetry is not discussed.

**Verdicts.**
- **(a) Safe wording INTACT; headline NARROWED.** Desingh already let contact supply pose information, coarsely, for an object that no view sees. The section title "Contact supplies the pose direction that no view can see" therefore must not be offered as new.
  - Desingh uses no designed fit, no shaped interface and no symmetric direction.
  - Cite it in the paragraph on physics-aware estimation, tagged [read] (it was [unverified]).
- **(b) INTACT.** Only closed cuboid rigid bodies are used.
- **(c)** not touched.

## 4. Sui, Zhou, Zeng, Jenkins 2017 (SUM)

**Citation.** Z. Sui, Z. Zhou, Z. Zeng, O. C. Jenkins, "SUM: Sequential Scene Understanding and Manipulation," arXiv:1703.07491v1 [cs.RO], 2017. The venue is not printed on the copy on disk; I recall IROS 2017, but this needs verifying.

**Mechanism.**
- R-CNN detection and recognition seed one particle filter per object.
- The likelihood is the fraction of inliers between a rendered point cloud and the observed one.
- A Gaussian action model carries beliefs across pick-and-place actions on a Fetch robot (pp. 3-5).

**Gate.** Only loosely related: SUM uses no contact or support.
- "Assuming that every object is independent with each other, we estimate the state of the scene by estimating the state of each object individually" (p. 3, Fig. 2 caption).
- Physics appears only as a cited aspiration: "incorporation of physical and contextual constraints [10]" (pp. 1-2), where [10] is Desingh 2016.
- Rotation error is a plain roll/pitch/yaw difference, with no handling of symmetry (p. 6).

**Verdicts.** (a), (b), (c) INTACT. SUM need not be cited for this claim. In report line 33, which lists earlier physical scene-understanding work, remove Sui 2017.

## 5. Petrovskaya & Khatib 2011

**Citation.** A. Petrovskaya, O. Khatib, "Global Localization of Objects via Touch," *IEEE Transactions on Robotics*, 2011. The copy on disk is the accepted manuscript, pp. 1-17. I recall vol. 27, no. 3, pp. 569-585; verify.

**Mechanism.**
- Global 6-DOF localisation of a known mesh object from touch alone. Each measurement is a contact point plus a surface normal, sensed by a probe with a force/torque sensor (p. 4).
- A proximity measurement model scores the Mahalanobis distance, in position and normal, to the closest model point (p. 4).
- "Scaling Series" anneals and refines a particle posterior, and keeps multi-modal posteriors with an even-density cover (pp. 5-8).
- On real robots, the average error over nine trials with three objects (cash register, guitar, toaster) is 5.2 mm and 3°. The initial uncertainty is 400 mm with unrestricted orientation (Table I, p. 11). Free-standing objects are tracked in simulation only (p. 13).

**Gate: how close is it to (a)?** It is contact-based pose estimation, but the contact is *sensed physically on the target's own surface*. The thesis uses no probe; it takes the designed fit to the neighbour's model as a constraint.

**Gate: does it combine with vision?** Only as a proposal:
- touch "could be used in combination with vision to improve overall perception" (p. 1);
- "if a prior pose estimate is available from a vision system, it can be used to initialize samples of Scaling Series. If several sensing modalities are to be used simultaneously, one can perform sensor updates for each sensor within the same Scaling Series filter" (p. 15).

**Gate: does it treat directions vision cannot see?** No.
- Touch data that do not constrain the pose give ridges in the posterior: "These data sets do not fully constrain the problem, and so the modes of the resulting posterior form ridges in the state space" (p. 12).
- Symmetries are declared unresolvable and divided out: "Many man-made objects have symmetries that can not be resolved no matter how much data is collected. … a simple strategy is to take each state X modulo the symmetries" (p. 9).
- Relevant to the welding context: touch-based "workpiece localization" with CMM or on-machine probes is established manufacturing practice (p. 2).

**Verdicts.**
- **(a) INTACT, with a wording caution.** Do not describe the thesis mechanism as "contact sensing", "touch" or "fusing vision with contact"; the fusion is already proposed on p. 15.
  - A useful contrast for the thesis: their symmetries are true object symmetries and are divided out. The thesis's pipe is not symmetric; only its visible surface is. That is why the hidden cut can, and must, fix the spin.
- **(b)** not touched. One loose link: the mesh "was inflated by the radius of the spherical end-effector" (p. 11). That is an offset surface, not a thin-wall rule.
- **(c)** loosely related. Their remedy for directions the data do not constrain is more touches, the tactile analogue of "another view".

## 6. Zhang, Kaess, Singh 2016

**Citation.** J. Zhang, M. Kaess, S. Singh, "On Degeneracy of Optimization-based State Estimation Problems." *IEEE ICRA 2016*, Stockholm, pp. 809-816. The DOI 10.1109/ICRA.2016.7487211 is taken from the report's reading list.

**Mechanism.**
- For the linearised least-squares step min ||Ax - b||², the degeneracy factor is D = λ_min + 1 of AᵀA (p. 3 [811]). D measures how stiff the solution is against an inserted constraint.
- Eigenvectors whose eigenvalues fall below a threshold are the degenerate directions (p. 3 [811]).
- "Solution remapping" updates the state only in the well-conditioned directions and keeps a prediction in the degenerate ones (p. 4 [812]).
- The threshold is set empirically, "at the mid-point of the margin between both groups" of degenerate and well-conditioned scenes (p. 4 [812]).
- The method is tested on camera-plus-lidar ego-motion. On flat ground "translation parallel to the ground and rotation perpendicular to the ground are poorly constrained" (p. 7 [815]). This is the planar analogue of spin about a cylinder's axis.

**Gate: how do they detect degenerate directions, what do they do with them, and is "fill from a different source" already their idea?**
- **Detection:** eigen-decomposition of AᵀA. "The degeneracy is only determined by directions of the constraints, represented by A, and irrelevant to positions of the constraints, b" (Lemma 1, p. 3 [811]).
- **Treatment:** "use x_p in the degenerate directions, v1,..., vm, and x_u in the well-conditioned directions" (p. 4 [812]). Here x_p is a "best guess", e.g. "prediction is provided by a constant velocity model" (p. 6 [814]).
- **The general idea is theirs.** They state the principle of applying extra information only in degenerate directions: "additional constraints or assumptions do not need to apply in well-conditioned directions, but degenerate directions only, to maximally reduce their negative effect" (p. 1 [809]).
  - They criticise adding artificial constraints in all directions, because doing so "brings in unnecessary errors even when the problem itself is well-conditioned" (p. 1 [809]).
  - "We consider the solution to be completely unusable in the degenerate directions and simply take the prediction instead" (p. 7 [815]).
- **What is not theirs:** their fill is always a motion prior or an upstream module's estimate. It is never a geometric relation to another object.
- They assume "the problem is full rank, i.e. not under-constrained" (p. 2 [810]). The thesis case is the exactly symmetric limit, where λ is about 0, so the thesis should say it applies remapping in that limit.

**Verdicts.**
- **(c) NARROWED.** The thesis cannot claim the detect-then-fill framing.
  - Its scheme is solution remapping with a new filler: the mating-fit constraint replaces the prediction.
  - Cite Zhang et al. 2016 next to Gelfand et al. 2003 and X-ICP.
  - Practical value of Lemma 1: the spin eigenvalue can be computed from the registered models and the geometry of the five views alone. The empirical mid-margin threshold gives a citable way to set the cut-off.
- **(a)** not undermined, because no constraint between objects or from the design is used. Their vocabulary ("constraints or assumptions", "best guess") does bear on how (a) should be worded; see the final section.
- **(b)** not touched.

## 7. Codimensional IPC (Li, Kaufman, Jiang 2021): thickness and non-penetration only

**Citation.** M. Li, D. M. Kaufman, C. Jiang, "Codimensional Incremental Potential Contact," arXiv:2012.04457v3, May 2021 (the copy on disk). Published in *ACM Transactions on Graphics* 40(4), 2021, doi 10.1145/3450626.3459767, per the report's reading list.

**Mechanism (thickness part).**
- IPC keeps simulation trajectories free of intersections. It uses log barriers on unsigned distances between surface primitives, together with continuous collision detection.
- C-IPC extends this to shells, rods and particles. Each element gets a thickness ξ, and the method enforces d_k(x) > ξ_k = (ξ_i + ξ_j)/2 between mid-surfaces, so that "geometries are then guaranteed to be separated from each other by ξ" (p. 9).
- Where thickness matters it is set to the true material thickness (p. 9). For example, 2 mm "sprinkles" are modelled with a 1.5 mm offset (p. 20).

**Gate: what transfers to (b)?** Three statements.
1. **Distance alone is not enough for thin geometry.** Requiring positive unsigned distance "is suitable for volumetric contact … For codimensional models, however, this constraint is no longer sufficient" (p. 9). Thickness parameters in contact code are "generally applied as a nonphysical failsafe" (p. 2), because "It is thus tempting (and common) to ignore thickness in contact" (p. 4).
2. **The guarantee depends on the trajectory and needs a clean start.** "IPC requires an initial non-interpenetrating geometry at start of simulation … loosening these constraints to achieve guarantees from a starting tangled state is an important and exciting direction of future exploration" (p. 21). Also: "(C-)IPC can not progress with boundary conditions that impose infeasible (e.g., intersecting …) trajectories" (p. 21).
3. **Once thin geometry has crossed, distance reasoning cannot recover it.** "Steps that permit even slight intersections of a codimensional geometry can and will produce tangles that simulations can not recover from" (p. 2).

Inference: a registration result that leaves a branch already 3-5 mm inside the run pipe is exactly such a "tangled" start. A thickness offset is therefore not a drop-in static fix. It would only help in a settle that starts from a non-penetrating pose and moves continuously.

**Verdicts.**
- **(b) INTACT, and the argument is sharper.** Handling thickness for thin geometry is established in simulation. The claim must therefore stay "a documented failure mode in plausibility-based pose refinement, plus a simple directional remedy", and must not become a new collision model.
  - The clean-start condition explains why a static depth test fails, and why a sided ("solid downward") rule is needed when the pose has already crossed the wall.
  - The report's phrase "a thickness offset on the mid-surface that forbids crossing" holds only along continuous trajectories from a start with no intersections.
- **(a), (c):** not touched.

---

## Wording to defend after this reading

### (a) The mating fit

Recommended:

> "To our knowledge, the first use of the designed mating fit to a registered neighbouring part as the constraint that fixes a pose direction which multi-view registration cannot observe — rotation about a part's symmetry axis when the symmetry-breaking cut is hidden in the joint — in vision-only pose estimation of physically placed fit-up assemblies with known part models."

Changes from the report's version, and why:
- **Add "physically placed", "registered neighbouring part" and "known part models".** AmodalMate already uses the mate to recover hidden geometry and an assembly pose. But it predicts where the part *should* go, from one synthetic image, and never uses the observed pose.
- **Scope the claim by symmetry.** It holds when the visible body is symmetric and the hidden interface is not. That is the converse of AmodalMate's free spin about a bore axis.
- **Prefer "constraint" to "measurement".** This is my inference, from Zhang et al.'s "constraints or assumptions" and AmodalMate's "constrains".
  - The spin is fixed by assuming that the part sits in its designed seat. A part placed out of its seat would be silently "corrected".
  - State this assumption. Validate against independent spin ground truth (touch probe or seam position), as the report's experiment section already plans.
  - If the thesis keeps "measurement", it must justify it: the gap is computed from the registered neighbour and the five observed directions, not observed directly.
- **Keep the disclaimers in the same paragraph.** It is not the first use of:
  - contact or physics in pose estimation (Desingh et al. 2016; Wada et al. 2020; Zhang & Hauser 2022);
  - touch-based localisation (Petrovskaya & Khatib 2011, who also propose fusing vision with touch);
  - mating-guided recovery of hidden interfaces and assembly pose (Fan et al. 2026, and the shape-mating methods);
  - degeneracy detection (Zhang et al. 2016; Tuna et al. 2024).
- **Do not offer the headline as the novelty.** "Contact supplies the pose direction that no view can see" is not new: Desingh et al. already inferred an unseen object's pose from support contact.

### (b) Thin walls

Recommended:

> "A documented failure mode of depth-thresholded non-penetration tests in plausibility-based pose refinement on sheet-metal and thin-walled parts — the penetration depth through a wall cannot exceed half its thickness, so a 1 mm threshold never fires on a 2 mm wall — with a simple directional remedy that also covers poses already through the wall, a starting state outside the guarantees of offset-based thin-shell contact (Li et al. 2021)."

The substance is unchanged, but the claim is now backed twice: by Bauer's eq. 3 as an example of the failing rule, and by C-IPC's clean-start condition as the reason the graphics fix does not transfer as-is. Keep "not a new collision model".

### (c) The formal framing

Present this as method design built on prior work, not as a contribution:

> "Following Gelfand et al. (2003), Zhang et al. (2016) and Tuna et al. (2024), we find the direction left unconstrained by the multi-view point-to-plane problem from the eigen-decomposition of its information matrix. Where solution remapping and X-ICP hold that direction at a prior, we fill it with the mating-fit constraint."

All the novelty sits in (a): the source of the fill and the application.

### Corrections the report needs
- **Line 29.** AmodalMate "recovers shape, not pose" is wrong. It computes an assembly pose from mating features (pp. 3-5), though not the observed pose (p. 11). Tag it [read].
- **Line 33.** Desingh 2016 is now [read]; it confirms contact-based estimation of an unseen object's pose. Sui 2017 is [read], uses no physics, and should be removed from that list.
- **Line 37.** C-IPC is now [read] for its thickness parts. Its offset forbids crossing only along trajectories that start without intersections; it is not a static test.
- **Line 27.** "No source fills a degenerate direction with a mating constraint against a neighbouring part" is still literally true, but must sit next to AmodalMate and Zhang et al. 2016.
- **Reading-list rows (report lines 171, 172, 180).** Bauer 2020, AmodalMate, Zhang 2016 and C-IPC are done. Bauer's 2021 dissertation is still unread.

### New citations the thesis must add
**Read and required:**
- Zhang, Kaess, Singh 2016, for (c);
- Fan et al. 2026 (AmodalMate), for (a);
- Desingh et al. 2016, for the disclaimer in (a);
- Petrovskaya & Khatib 2011, for the disclaimer in (a);
- Bauer et al. 2020, for (b) and the plausibility definitions;
- Li, Kaufman, Jiang 2021 (C-IPC), for (b).

**Surfaced through AmodalMate but not read; check before citing:**
- Neural Shape Mating (Chen et al., CVPR 2022) and JoinABLe (Willis et al., CVPR 2022), as representatives of pose-from-mating for complete parts;
- Zhu et al., IROS 2026: contact-induced constraints for occluded reconstruction;
- PhysPart (Luo et al., ICRA 2025).

**Recalled, not read:** Tuna et al., "Informed, Constrained, Aligned" (arXiv 2408.11809, 2024), a field study of degeneracy-aware registration strategies. If it covers filling degenerate directions with constraints from external information, it narrows (c) further.

### Still open
These papers could not be obtained, and their content is not guessed:
- Pauwels & Kragic 2016;
- Schleich & Wartzack 2015, the closest to "contact fixes directions" in tolerance analysis;
- Yang, Gai & Da 2026, on degeneracy-aware view planning, the closest to (c);
- Rao et al. 2024 and Liu & Tang 2024, behind the objection that a primitive-intersection seam does not need the spin;
- Bauer's 2021 dissertation.

Of these, Schleich & Wartzack and Yang, Gai & Da are the two that could still narrow (a) or (c).
