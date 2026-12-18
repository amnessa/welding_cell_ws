# G2: Look-alike parts. Does prior work already verify on the explicit difference?

Reading notes for contribution 2 (the pairwise difference-region test). The claim under test is in `reports/Tack welding cell novelty search.md`, section "Look-alike parts: verification on the difference is open, view planning is not", lines 45 to 67.

- Date: 2026-12-18.
- Sources: the pdftotext copies in `novelty_papers/`. All nine papers below were read in full as text and count as [read]. Only the figure captions were read, not the figures. No web search was done.
- Page convention: "p. 194 [PDF 6]" is the printed journal page followed by the PDF page (form feeds + 1). For CALIPER, Drost and Yang, the PDF page is the only page number.
- Quotes are verbatim. Ligatures are normalised, and "[ε]" marks a symbol that pdftotext dropped.

The four sub-claims tested:

- (a) A pairwise difference region between two registered candidates (or a model and its flipped self), with two-directional depth evidence (surface where predicted, plus observed free space where a candidate predicts surface) gathered only inside that region.
- (b) A sensor-aware rule for when a difference can be decided at a given range and incidence.
- (c) A geometric, training-free view utility. It scores views by the difference region they expose under range, incidence, occlusion and reachability, accumulates signed evidence across views, and returns "undecidable from reachable views" when no reachable view decides the pair.
- (d) One mechanism for identity and flip: the flipped part is treated as a second model.

## Verdict at a glance

| Paper | (a) | (b) | (c) | (d) | Role for the thesis |
|---|---|---|---|---|---|
| Callari & Ferrie 2001 | intact | intact | NARROWED | not touched | Must cite: origin of "look for differences" in view selection |
| Laporte & Arbel 2006 | intact | intact (supports) | NARROWED | NARROWED | Must cite: pairwise, posterior-weighted view utility over class and pose |
| Papazov & Burschka 2010 | NARROWED | not touched | not touched | not touched | Must cite: support term plus free-space penalty per hypothesis |
| Aldoma et al. 2012 | NARROWED | intact (supports) | intact (supports) | not touched | Must cite: global verification, model-to-model cue, failure when the difference is occluded |
| CALIPER (Gupta et al. 2026) | intact | intact | intact | intact | Baseline; prior art for a margin-triggered second cue |
| Shilane & Funkhouser 2007 | intact | not touched | concept slightly narrowed | not touched (supports) | Must cite for the offline difference/distinction map |
| Drost et al. 2010 | intact | not touched | not touched | not touched | Loosely related; PPF base only |
| Yang et al. 2025 | not touched | intact (contrast) | intact (supports) | intact (supports) | Recent NBV that leaves pose-mode disambiguation open |
| Hein et al. 2026 | intact | not touched | intact (supports) | intact (supports) | Quote verified but needs reframing; adds a flip failure |

**No paper undermines any sub-claim.** Four of them move the boundary:

- Callari & Ferrie (2001) already place the next measurement where the competing interpretations diverge, and map that place onto 3D points on the fitted surface.
- Laporte & Arbel (2006) already weight views by pairwise hypothesis discriminability, over class and pose together.
- Papazov & Burschka (2010) and Aldoma et al. (2012) already use both depth-evidence directions and hypothesis-to-hypothesis interaction, but over the whole surface.

What survives is the explicit geometric difference between two registered models as the support for both the verification evidence and the view utility. Around it sit the sensor-resolvability rule, reachability, and the "undecidable" verdict.

---

## 1. Callari & Ferrie 2001: the title is the claim, the representation is not

**Citation.** F. G. Callari and F. P. Ferrie, "Active Object Recognition: Looking for Differences", *International Journal of Computer Vision* 43(3):189–204, 2001.

**Mechanism.**
- Each of ten clay objects (two parts each) is modelled as two superellipsoids fitted to laser range data.
- A trained MLP maps the 12 view-independent superellipsoid parameters to class posteriors, marginalised over the fit covariance.
- The next measurement location maximises ‖G_a′ C_n g_S‖² / (g_S′ C_n g_S): the squared correlation between the classifier's sensitivity to the model parameters (the normal of its decision boundary) and the fitted surface's sensitivity at a candidate 3D point, divided by the predicted variance of the surface at that point.
- Candidates are sampled on a small circle around the current fixation point on the fitted model, and the sensor steps toward the best one.
- Experiments used a gantry robot with a laser striper: 5 steps and 100 runs per strategy per object. Entropy and KL divergence fell faster than under a random walk. Results are given as plots only (Fig. 6, p. 200).

**Gating question: does it compute where hypotheses differ, in what representation, and does it aim views at it?**

- *Where they differ* is the classifier's decision boundary in superellipsoid-parameter space:
  - "What we really need to know for an unambiguous recognition is how far the “true” S is from the decision border" (p. 194 [PDF 6]).
  - Uncertainty components are weighted by "“how orthogonal” they are to the classifier decision boundary" (p. 195 [PDF 7]).
  - Classification uses "only the 6 view-independent ones" of the superellipsoid parameters (p. 198 [PDF 10]).
- *It is mapped back to 3D measurement points*, but on one fitted scene model and through derivatives:
  - The denominator is "the representation back in the physical 3-D space of the model uncertainty, itself defined in an abstract model parameter space" (p. 195 [PDF 7]).
  - "The “best” gaze location is a 3-D point whose position is predicted on the model" (p. 196 [PDF 8]).
- The classifier itself is blind to location: it "has no notion of “measurement locations,” since it operates on models only" (p. 194 [PDF 6]).
- Self-description and stopping rule:
  - The agent "“actively looks for differences” among the objects in the scene" (p. 201 [PDF 13]).
  - "Take further measurements in neighboring locations that maximize the ratio ... until the recognition entropy ceases decreasing" (p. 194 [PDF 6]).
- *Not done:*
  - Reachability is named but not modelled: "quite possibly additional constraints as well, e.g. on the reachability of those locations and/or the cost involved in moving the agent there. Our experimental solution is a simple one: we sample in a circle on the model centered at the current fixation point" (p. 196 [PDF 8]).
  - Sensor noise is assumed i.i.d. and approximated away, so they "compute this quantity without having to actually estimate the noise level itself" (p. 203 [PDF 15]).
  - There is no free-space or occlusion evidence and no pair of registered library models.
  - Pose discrimination is left as future work: "Pose and color discrimination ... are the subject of ongoing research" (p. 201 [PDF 13]).

**Verdicts.**

- **(a) INTACT.** There is no verification restricted to any region, and recognition uses all merged data. There are no two registered library models whose geometric difference could be taken.
- **(b) INTACT.** It is a useful contrast: Callari's criterion removes the sensor-noise term, while the thesis rule makes resolvability depend on range and incidence.
- **(c) NARROWED.** The idea "put the next measurement where data would move the decision between competing objects, located as 3D points on the predicted surface" is published.
  - The report's sentence "In every pairwise method found, 'where the two objects differ' lives implicitly in a feature space" (line 57) needs an exception. Callari & Ferrie (2001) map the normal of a classifier's decision boundary, defined in superquadric-parameter space, back onto 3D measurement points of a single fitted model.
  - What (c) can still claim:
    - the difference is computed without training from two registered library models;
    - whole candidate views are scored for range, incidence, occlusion and reachability, instead of taking a local gaze step on a view sphere;
    - the test ends in an explicit "undecidable" verdict, not in "stop when entropy ceases decreasing".
- **(d) not touched.**
- **Wording consequence.** Never use "looking for differences" or "measure where the hypotheses differ" as a novelty phrase. Cite Callari & Ferrie where the idea is introduced.

## 2. Laporte & Arbel 2006: a pairwise view utility over class and pose, in appearance space

**Citation.** C. Laporte and T. Arbel, "Efficient Discriminant Viewpoint Selection for Active Bayesian Recognition", *IJCV* 68(3):267–287, 2006, doi:10.1007/s11263-005-4436-9.

**Mechanism.**
- Sequential Bayesian recognition runs over tuples of (object, discrete pose, light source). Appearance models are Gaussians in a PCA eigenspace learned from training images.
- The next viewpoint maximises a sum over hypothesis pairs of P(h_i)·P(h_k) times the Jeffrey divergence between the two hypotheses' predicted measurement distributions at that viewpoint.
- Pairs with negligible posterior are dropped, which makes the criterion much cheaper than mutual information.
- Stopping is an entropy threshold of 0.1, or a fixed number of views in some runs.
- Results:
  - On synthetic aircraft, about 10% fewer views than random (p. 277 [PDF 11]).
  - On real "house" objects with a non-repeating heuristic, 6.85 against 9.36 views, with 94% against 93% recognition (Table 3, p. 284 [PDF 18]).

**Gating question: where do hypotheses differ, in what representation, and is there a stopping rule or undecidable outcome?**

- *Pairwise by construction:*
  - The utility rewards "observations that predictably facilitate distinction between pairs of competing hypotheses" (p. 267 [PDF 1]).
  - "a shift in viewpoint must be chosen such that competing hypotheses will appear as different as possible ... Considering the recognition task as a series of pairwise discrimination subtasks" (pp. 272–273 [PDF 6–7]).
  - "each term of the sum is achieving a pairwise comparison of two possible hypotheses (oi , θj ) and (ok , θm )" (p. 273 [PDF 7]). The index set in Eq. 4 includes pairs of the same object in different poses.
- *Representation is appearance feature space:* "an appearance-based object representation based on the popular principal component analysis (PCA)" (p. 276 [PDF 10]).
- *Stopping, with no undecidable outcome:*
  - "Convergence of the recognition process was considered attained when the entropy of the posterior distribution over object class and pose reached a confidence threshold of 0.1" (p. 277 [PDF 11]).
  - Under model error the stop still fires, "performed on distributions calculated from erroneous a priori information as though it were valid" (p. 283 [PDF 17]).
- *Failure on a look-alike pair:*
  - Object 10 "was only classified correctly in 36% of cases, often being confused with object 12 in the same pose". The planner "consistently led the sensor to observe the 90 degree canonical view of object 10" (pp. 282–283 [PDF 16–17]).
  - "too much reliance on the poor model causes the observation selection strategy to expect useful information where this information is not present" (p. 284 [PDF 18]).
- *Critique of top-two pairwise planners*, aimed among others at Sipe and Casasent 2002: they "rely on the assumption that prior estimates of one or two of the most probable hypotheses are sufficient to make a good decision as to the next observation, which is usually not the case in complex recognition problems" (p. 269 [PDF 3]).

**Verdicts.**

- **(a) INTACT.** There is no geometry and no region; the evidence is whole-image features.
- **(b) INTACT, and supported.** The object-10 analysis is a ready-made motivation for (b): a planner that predicts discriminability without a model of resolvability expects information that is not there.
- **(c) NARROWED.** A pairwise, posterior-weighted view utility is published.
  - Do not write "pairwise view utility" or "views that maximise the difference between the predictions of competing hypotheses" without qualification.
  - Still claimable: the difference is explicit geometry from two registered models with no training, it is scored under a sensor, occlusion and reachability model, and the test can say "undecidable".
  - Pre-empt Laporte's top-two objection. State that the test runs for every pair inside a confusable group above a score threshold, and how large those groups are in the roughly 25-part library.
- **(d) NARROWED.** Identity and pose hypotheses are already compared by one pairwise mechanism; Atanasov et al. 2014 is already conceded in the report. The flip-as-second-model unification is new only through the explicit geometric region, as the report already says (line 57).

## 3. Papazov & Burschka 2010: both evidence directions, per hypothesis, whole model

**Citation.** C. Papazov and D. Burschka, "An Efficient RANSAC for 3D Object Recognition in Noisy and Occluded Scenes", *ACCV 2010*, Part I, LNCS 6492, pp. 135–148, Springer, 2011.

**Mechanism.**
- Oriented point pairs of fixed width are hashed offline.
- Online, RANSAC-like sampling of scene pairs retrieves model pairs and rigid transforms.
- Each hypothesis is accepted by thresholding a support term and a penalty term. Both come from back-projecting the transformed model into the range image.
- Accepted hypotheses that explain overlapping scene points form a conflict graph, which is cleaned by non-maximum suppression.
- One range image is used.

**Gating question: is any acceptance term restricted to a region or a pair, and how are free space and occlusion used?**

- *Two terms over the whole model:*
  - μ "consists of a support term and a penalty term" (p. 141 [PDF 7]).
  - Support counts transformed model points "which fall within a certain [ε]-band of the scene. More precisely, μS (M, T ) = mS /m, where m is the number of model points" (p. 142 [PDF 8]).
- *Free space:*
  - The penalty "is proportional to the size of the transformed model parts which occlude the scene. It is clear that in a scene viewed by a camera a correctly recognized (non-transparent) object can not occlude scene points reconstructed from the same viewpoint" (p. 142 [PDF 8]).
  - It counts "model points which are between the projection center of the range image and a valid range image pixel" (p. 142 [PDF 8]).
  - Model points behind the observed surface, or on invalid pixels, count for neither term. That is an implicit three-state reading of the depth image.
- *Pairs only at the end, winner-take-all on whole-hypothesis quality:*
  - "Two hypotheses are conflicting if the intersection of the point sets they explain is non-empty".
  - "a node is removed if it has a better neighboring node" (p. 142 [PDF 8]).
- *Single view:* "our method copes with a single view of the scene" (p. 137 [PDF 3]).
- Nothing on look-alike objects. In passing: "A cylinder, for example, will have too many points with similar descriptors" (p. 137 [PDF 3]).

**Verdicts.**

- **(a) NARROWED.** Both directions of depth evidence have been an acceptance function since 2010: surface where predicted, and observed free space where a candidate predicts surface. The third, no-evidence state is implicit.
  - Write: "restricts the established support and free-space-violation terms to the explicit difference region of a pair of registered hypotheses, and accumulates them across views".
  - Never write "adds free-space evidence to verification".
  - The report's phrase "three-state free-space reasoning from mapping" (line 59) should add that single-view verification already uses it (Papazov & Burschka 2010).
- **(b), (c), (d) not touched.**
- The report's tag at line 49 changes from [snippet] to [read]. Its description there is accurate.

## 4. Aldoma et al. 2012: global verification with model-to-model cues, blind when the difference is hidden

**Citation.** A. Aldoma, F. Tombari, L. Di Stefano and M. Vincze, "A Global Hypotheses Verification Method for 3D Object Recognition", *ECCV 2012*, Part III, LNCS 7574, pp. 511–524.

**Mechanism.**
- All hypotheses are verified jointly: the method picks a Boolean subset that minimises a cost built from four cues:
  - explained scene points, weighted by distance and normal agreement;
  - visible model outliers;
  - scene points explained by two or more active hypotheses;
  - unexplained points on the same smooth segment as explained ones (clutter).
- Simulated annealing solves the selection.
- Model points hidden behind the observed depth are removed before scoring.
- On their Kinect set (35 household models, 50 scenes), recognition is 79.5%, against 73.8% for Papazov's verifier and an 84.1% upper bound for the pipeline (p. 522 [PDF 12]).

**Gating question: are terms restricted to a region or a pair, how are free space and occlusion used, and how is similar-object confusion discussed?**

- *Whole surface, global:*
  - "Instead of verifying one hypothesis at a time ... we determine object and pose instances according to a global optimization stage" (p. 511 [PDF 1]).
  - The cues take into account "model-to-scene/scene-to-model fitting, occlusions and model-to-model interactions" (p. 512 [PDF 2]).
  - "the number of explained scene points should be maximized; and ii) the number of outliers associated with all active hypotheses should be minimized" (p. 516 [PDF 6]).
  - The interaction cue works "by penalizing scene points explained by two or more hypotheses" (p. 516 [PDF 6]).
- *Occlusion:* a model point "is considered occluded if its back-projection into the rendered range map of the scene falls onto a valid depth point and its depth is bigger than the corresponding one of the model" (p. 515 [PDF 5]).
- *Free space* is not a separate term. On my reading of the definitions, free-space violators fall among the visible outliers, together with points that project onto missing data.
- *The failure the thesis targets, in their own example:* outliers "might turn out occluded or outside the field of view of the 3D sensor. This is the case, e.g., of the chicken in Fig. 2-b) being wrongly fitted to the rhino (in particular, the bottom left image shows that the potential outliers turn out indeed occluded and hence the wrong hypothesis not significantly penalized)" (pp. 516–517 [PDF 6–7]).
- *Similar objects* are in the dataset but not analysed: models "characterized by a high similarity (e.g. different kinds of glasses, different kinds of mugs, ..)" (p. 522 [PDF 12]).
- *Sensor dependence is handled by tuning:* "Kinect data is noisier than Laser Scanner data, especially as the distance to the camera increases – parameters were slightly tuned to accommodate the algorithms to the underlying data" (p. 521 [PDF 11]).
- *Single view* (p. 520 [PDF 10]).
- A supporting-plane cue is proposed as a plug-in: "penalize hypotheses having object parts lying below - or intersecting with - this surface" (p. 519 [PDF 9]).

**Verdicts.**

- **(a) NARROWED, as for Papazov.** Joint verification with explicit hypothesis-to-hypothesis interaction is published. The claim is only that the evidence is restricted to the explicit geometric difference of a registered pair. The chicken–rhino passage is the best published statement of why whole-surface verification fails when the deciding part is hidden; cite it as motivation.
- **(b) INTACT.** The range-dependence quote shows the gap: thresholds are tuned per sensor, and there is no rule.
- **(c) INTACT.** It is single-view. The occluded-outlier failure supports aiming views at the difference and supports an "undecidable" outcome.
- **(d) not touched.**
- The report's cheap fix "only one registered model rests on the table without a gap or penetration" (line 67) has a published cousin in Aldoma's supporting-plane cue (p. 519); cite it.
- The ECCV 2012 tag changes from [snippet] to [read].

## 5. CALIPER (Gupta et al. 2026): metric size, margin-triggered, no geometry region, no view planning

**Citation.** A. Gupta, C. Tao and S.-K. Choi, "CALIPER: Metric-Grounded Model-Free Recognition of Visually Similar Industrial Parts", arXiv:2609.17820v1, 15 Sep 2026.

**Mechanism.**
- CAD-free recognition of 18 parts (gears, nuts, screws) with a RealSense D455. The parts are 3D-printed and uniformly coloured.
- YOLOv8n-seg localises coarse categories.
- DINOv2 with a trained embedding head matches crops against support banks rendered from a turntable 3D Gaussian Splatting reconstruction.
- Each class also has a metric size profile: log-normal major and minor extents from a PCA of the back-projected, masked depth.
- When the top-two appearance margin falls below θ, the size log-posterior is added to the score.
- Results:
  - 88.2% closed-set accuracy on 16 classes.
  - 85.7% after training-free enrollment of two unseen screws.
  - Size fusion adds 23.2 to 37.4 points on the unseen pair (Table 4, p. 9).
  - 17/18 parts correct in a robot-arm demo.

**Gating: cue, trigger, any 3D difference region, any view planning, results.**

- *Cue:* "principal component analysis of the resulting planar point set yields major and minor extents (ai , bi )" (p. 5).
- *Trigger:*
  - "Metric evidence is activated only when the pre-fusion appearance margin md falls below θ" (p. 6).
  - The margin is "the absolute difference between the two largest class scores" (p. 6).
  - A reliability gate exists, but it is binary: "If metric measurement is unreliable, Lc (d) is made constant across classes" (p. 6).
- *No 3D difference region, no registration, no CAD.*
- *No view planning:* "At each cycle, the arm returns to a home pose, CALIPER classifies the scene" (p. 9).
- *Offline pairwise confusability, in embedding space:* "a directional separability index" S(A→B) (p. 4).
- *Its stated limit is the cell's regime:*
  - It "remains limited when classes overlap in both appearance and size" (p. 10).
  - "residual errors occur mainly where both appearance and measured-size distributions overlap" (p. 9).

**Verdicts.**

- **(a), (b), (c), (d) INTACT.** By construction, global extents cannot separate a part from its own end-for-end flip, because the extents are identical. They separate cut-end variants only if the cut moves an extent beyond the class spread. This is my inference; the paper does not test it.
- **Consequences for the report:**
  - The engineering fix "a direct metric measurement ... invoked only when the top-two margin is small" (line 67) is CALIPER's margin-conditioned fusion. Cite it and present it as a baseline, not a contribution.
  - CALIPER's separability index joins Shilane & Funkhouser as prior art for an offline confusability map.
  - The tag changes from [abstract] to [read]. The summary at line 53 is accurate; add "3D-printed, uniformly coloured parts; no view selection".

## 6. Shilane & Funkhouser 2007: a class-level distinction map, not a registered pairwise difference

**Citation.** P. Shilane and T. Funkhouser, "Distinctive Regions of 3D Surfaces", *ACM Transactions on Graphics* 26(2), Article 7, 15 pp., June 2007, doi:10.1145/1243980.1243981.

**Mechanism.**
- Spherical regions at four scales (0.25 to 2 times the object radius), centred on random surface points, are described by rotation-invariant Harmonic Shape Descriptors.
- Each region is used as a query against a database partitioned into classes. Its "distinction" is the discounted cumulative gain of retrieving its own class.
- Scores are mapped onto vertices with Gaussian weights.
- Uses:
  - Retrieval with the most distinctive descriptors: nearest-neighbour 74.3% against 66.5% for random selection (K = 3, p. 10).
  - Mesh simplification weighted by distinction.
  - Icons that frame the most distinctive region.

**Gating: a database-relative difference map. How close is it to (a), is it pairwise or class-level, and is it offline only?**

- *Class-level and database-relative:*
  - "we select regions that distinguish a shape from objects of a different type", by "performing a shape-based search using each region as a query into a database" (p. 1).
  - "the distinctive area of the biplane changes depending on the database under consideration" (p. 7).
- *No alignment:* the descriptors "can be compared quickly without a priori alignment" (p. 4). There is no pose and no registration.
- *Offline only:* computed "during an offline processing phase ... This process takes 37 hours for 128 points at four scales for 907 meshes ... it must be done only once per-database" (p. 5).
- *Not a geometric difference:*
  - Distinction is a retrieval rank in descriptor space, computed under "an independence assumption" per descriptor (p. 4).
  - "the distinctive regions may not correspond to semantic parts" (p. 6).
- *Views, for display only:*
  - "the viewpoint might be chosen so that the important regions of an object are maximally visible" (p. 1).
  - Icons are zoomed "such that the view frustrum exactly covers that most distinctive region", with the camera angle chosen by heuristics or by the user (p. 12).

**Verdicts.**

- **(a) INTACT.** This is the nearest published "where this shape differs" map, but it is class-level, descriptor-based, free of pose, and offline. Claim (a) is pairwise and geometric, computed at runtime in the scene frame between two registered hypotheses. Because the map ignores pose, a part's own flip shows no distinction at all (my inference). That supports (d).
- **(c) slightly NARROWED, in concept only.** Framing a view on the distinctive region exists for icons. Claim the sensing utility (range, incidence, occlusion, reachability), not "aim the view at the distinguishing region".
- **(b), (d) not touched.**
- The report's engineering item "A database-relative difference map computed once over the library yields the confusable groups" (line 67) is Shilane & Funkhouser's idea. Cite it and do not claim it.

## 7. Drost et al. 2010: loosely related

**Citation.** B. Drost, M. Ulrich, N. Navab and S. Ilic, "Model Globally, Match Locally: Efficient and Robust 3D Object Recognition", *CVPR 2010*.

**Verdict: loosely related.** It has nothing on verification, discriminative weighting or free space, so (a) to (d) are INTACT.

- The pose score is a vote count. Local coordinates are chosen "such that the number of points in the scene that lie on the model is maximized", and "the score of a pose is the number of votes it recived" (p. 4).
- "the pose was not refined by way of, for example, ICP" (p. 5).
- "Each object was searched in every scene" separately (p. 7).

Cite it only as the PPF base. Per-feature weighting is Tuzel et al. 2014, already in the report.

## 8. Yang et al. 2025: entropy-driven NBV that explicitly does not resolve pose modes

**Citation.** J. Yang, W. Xue, S. Ghavidel and S. L. Waslander, "Active 6D Pose Estimation for Textureless Objects using Multi-View RGB Frames", *International Journal of Robotics Research*, 2025. Read as preprint arXiv:2503.03726v2 (15 Dec 2025); pages refer to the preprint.

**Mechanism.**
- RGB only, with a known CAD model and known camera poses.
- A trained network (MEC-Net) gives the object centre, mask and edge map in each frame.
- Translation is solved by multi-view least squares. Orientation then comes from LINE-2D template matching on re-cropped edges, fused by a max-mixture of Gaussians with known symmetries folded in.
- NBV picks, from a predefined viewpoint set, the view that minimises a weighted sum of:
  - the predicted translation entropy, and
  - an upper bound on the orientation-mixture entropy.
  Both come from Fisher-information approximations built on edge-point reprojection Jacobians.
- The NBV gain is small: on ROBI with four views, ADD* is 89.6 for NBV, 88.3 for max-distance and 85.5 for random (Table 8, p. 18).

**Gating: entropy-driven view choice, motion cost, symmetric or ambiguous objects, and whether views are aimed at a geometric difference.**

- *Entropy-driven:*
  - "We determine our NBV from the candidate viewpoint set, V, by minimizing the weighted sum of the translation and orientation entropy" (p. 11).
  - Orientation covariance comes from re-projecting "the 3D edge points (from model templates) into the image space" (p. 10).
- *No motion cost:*
  - "we operate with a predefined set of camera viewpoints", mapped "to a corresponding robot pose (joint configuration) using the robot's kinematics" (p. 10).
  - Continuous motion is future work (p. 20).
- *Symmetric objects:* "there exists a set of orientations that leave the object's appearance unchanged". Measurements are snapped to the nearest symmetric equivalent (p. 7).
- *Ambiguous objects:* modes are represented, not resolved.
  - "we focus on modeling pose uncertainty rather than explicitly resolving visual ambiguities" (p. 4).
  - The NBV works "under the assumption that the initial object pose has no view ambiguity" (p. 11).
  - "if the object exhibits inherent visual ambiguity (e.g., from occlusion), this approach cannot resolve it, since it does not explicitly account for disambiguating between multiple plausible modes" (p. 20).
  - It also lists "a cylindrical object with both ends occluded" as a failure case (p. 20).
- *Sensor model:* "For measurement uncertainties, we assume that they remain constant across different future viewpoints" (p. 11).
- *Not aimed at a geometric difference.* The utility shrinks covariance over the whole model's edges.

**Verdicts.**

- **(a) not touched.** There is one known object and no identity verification.
- **(b) INTACT.** The constant-uncertainty assumption is a clean contrast to (b).
- **(c) INTACT, and supported.** A 2025 IJRR system names disambiguation between pose modes as open, and its view set is predefined with no motion cost.
- **(d) INTACT, and supported.** An end-for-end flip is exactly an unresolved mode in this framework.
- **Caution.** This paper does not remove the limiter the report already names: ActivePose (Liu et al. 2025) does NBV for pose ambiguity of symmetric metal parts.

## 9. Hein et al. 2026 (surgical instruments): quote verified, context narrower than the report implies

**Citation.** J. Hein, L. Calvet, M. Seibold, S. Tang, M. Pollefeys and P. Fürnstahl, "Training-free detection and 6D pose estimation of unseen surgical instruments", *International Journal of Computer Assisted Radiology and Surgery* 21:909–917, 2026, doi:10.1007/s11548-026-03598-z.

**Mechanism.**
- SAM2 masklets in each view are scored against rendered CAD templates with DINOv2 (CNOS-style).
- Detections are triangulated across 2 or 5 fixed, calibrated cameras and clustered into 3D instances. The paper calls this the "multi-view verification".
- A multi-view FoundationPose refines and scores pose hypotheses, averaging scores across views.
- A contour-based multi-view refinement follows.
- Evaluation is on MVPSP (two instruments) and a synthetic set of 27 instruments.

**Gating: the quotation.**

- Exact text, p. 914 [PDF 6], Discussion, "Detection stage": "the model remains confused by other objects that share weak similarities with the target instrument, such as other instruments or camera tripod legs. As these false positives are often consistent across views, they pass the multi-view verification. Compared to the monocular baseline, the multi-view verification yields minor improvements in terms of AP, which can be mainly attributed to rescored detections."
- Both fragments the report quotes are verbatim and on p. 914. Two points of framing need correcting:
  - The confusers are 2D masklets of objects with "weak similarities" to the target, including tripod legs. They are not near-identical library parts.
  - The "multi-view verification" is a cross-view consistency check of detections from fixed cameras (pp. 911–912). It is not a vote over pose hypotheses, and the views are not chosen.
- *Extra evidence for (d).* The Fig. 5 caption (p. 915 [PDF 7]) says: "The coarse pose estimate is flipped along the instruments axis and unrecoverable for the refinement stage". This flip survives multi-view FoundationPose scoring, where "The pose with the highest average score across all views is selected" (p. 912 [PDF 4]).

**Verdicts.**

- **(a) to (d) INTACT.**
- The paper supports two arguments: extra views that are not chosen do not remove a systematic confusion, and FoundationPose-style multi-view scoring can lock onto a flip.
- Suggested replacement for report line 61: "A training-free multi-view pipeline for surgical instruments reports that misclassified detections of similar-looking objects 'are often consistent across views' and therefore 'pass the multi-view verification' (Hein et al. 2026, p. 914). The same pipeline shows a coarse pose 'flipped along the instruments axis and unrecoverable' after scoring across five views (p. 915)."

---

## Final assessment

### Contribution 2: wording I would defend after this reading

> **Telling near-identical parts, and a part's own end-for-end flip, apart by evidence on their explicit geometric difference** (an existing method improved with a borrowed idea).
>
> After registration, each confusable pair of hypotheses is compared only where the two registered surfaces differ. A pair is either two library parts, or one part and its flipped pose treated as a second model. The region where they differ is computed explicitly as 3D geometry in the scene frame.
>
> Inside that region, and only there, the two established verification terms of Papazov and Burschka (2010) and Aldoma et al. (2012) are accumulated as signed evidence across views: observed surface where a candidate predicts surface, and observed free space where a candidate predicts surface. A sensor rule states whether a difference of a given size can be resolved by the D435-class camera at the view's range and incidence.
>
> Candidate views are scored, with no training, by how much resolvable difference they would expose under occlusion and robot reachability. When no reachable view can decide the pair, the test returns "undecidable from reachable views".
>
> Placing the next measurement where competing interpretations diverge comes from Callari and Ferrie (2001). Pairwise, posterior-weighted view selection over class and pose comes from Laporte and Arbel (2006). This work computes that divergence as explicit geometry between two registered models, instead of through a trained classifier or a learned appearance model, ties it to sensor resolvability and robot reachability, and reports when the pair cannot be decided.

A safe novelty sentence, pending the unread items below: "To our knowledge, no published method confines hypothesis-verification evidence to the explicit geometric difference between two registered candidate models, or returns an explicit 'undecidable from reachable views' verdict." In the thesis, name the sources this rests on.

Treat (b) as a component of the contribution, not a separate novelty claim. None of the nine papers has such a rule, but it is defensible only together with (a) and (c).

### Must not be written

- "First to look for differences between hypotheses", or "measuring where hypotheses differ" presented as new. This is Callari & Ferrie 2001.
- "First pairwise or discriminant view selection". This is Laporte & Arbel 2006 and Sipe & Casasent 2002.
- "First single mechanism for identity and pose (or flip)", unless qualified with "through explicit geometry". This is Laporte & Arbel 2006 and Atanasov et al. 2014.
- "First use of free-space or occlusion evidence in verification", or "two-sided verification" as new. This is Papazov & Burschka 2010 and Aldoma et al. 2012.
- "First to aim the camera at the distinguishing region". This is Shilane & Funkhouser 2007 (for display) and Callari & Ferrie 2001 (for sensing, via a trained classifier).
- "Size or extent cue used only for ambiguous decisions" as a contribution. This is CALIPER 2026.
- "Multi-view voting is shown to fail on look-alikes" with Hein et al. as the citation. That paper did not test chosen against unchosen views on near-identical parts.

### Corrections to the report section (lines 45–67)

- **Line 49:** upgrade Papazov & Burschka ACCV 2010 and Aldoma et al. ECCV 2012 to [read]. Add the chicken–rhino sentence (pp. 516–517) as the published mechanism of failure.
- **Line 53:**
  - Add Callari & Ferrie 2001 and Laporte & Arbel 2006 to the ancestors of view planning.
  - Upgrade CALIPER to [read] and add "3D-printed, uniformly coloured parts; robot returns to a fixed home pose; no view selection".
- **Line 57:** amend "lives implicitly in a feature space" with the Callari exception, which maps a parameter-space decision boundary onto 3D measurement points of one fitted model. The rest of the sentence stands.
- **Line 59:** say that Papazov & Burschka 2010 already use three-state depth reasoning in single-view verification. The borrowed part is the multi-view accumulation, not the three states.
- **Line 61:** upgrade the surgical paper to [read] and reframe it as in section 9 above. Add the flip failure (p. 915).
- **Line 65:** Yang et al. 2025 is a concrete published entropy-driven NBV baseline. It is RGB-only, uses predefined views, and does not resolve modes.
- **Line 67:** cite the engineering fixes to their sources:
  - the margin-triggered metric cue: CALIPER, p. 6;
  - the supporting-plane cue: Aldoma et al., p. 519;
  - the offline confusability map: Shilane & Funkhouser 2007, plus CALIPER's S(A→B), p. 4.

### Citations the thesis must add

- **New, all [read]:**
  - Callari & Ferrie 2001 (IJCV 43(3)).
  - Laporte & Arbel 2006 (IJCV 68(3)).
  - Shilane & Funkhouser 2007 (TOG 26(2)).
  - Yang, Xue, Ghavidel & Waslander 2025 (IJRR; arXiv:2503.03726).
  - Hein et al. 2026 (IJCARS 21:909–917). Use this full author list in place of the report's bare link.
- **Upgrade to [read]:** Papazov & Burschka 2010; Aldoma et al. 2012 (ECCV); Gupta, Tao & Choi 2026 (CALIPER).
- **Keep as the PPF base only:** Drost et al. 2010.
- **Second-hand pointers, seen only in reference lists. Check before citing:**
  - Kovačič, Leonardis & Pernuš 1998, "Planning sequences of views for 3-D object recognition and pose determination", *Pattern Recognition* 31(10):1407–1417. Laporte describes it as choosing views "such that they maximally separate measurements which originally belonged to the same cluster" (pp. 269–270). This is a pairwise-separation planner relevant to (c).
  - Whaite & Ferrie 1997, "On the sequential determination of model misfit", *IEEE TPAMI* 19(8):899–905. Callari's reference list cites it; check it only against the "undecidable" wording. Low priority.

### Is Grimson 1986 still the main open risk?

**Yes. After this reading it is the only unread item that could hit what remains of the core.**

- The read ancestors either define the difference in a learned or parameter space (Callari, Laporte, Sipe, Safronov), or score whole surfaces (Papazov, Aldoma).
- The one element none of them has is the explicit 3D difference between candidate models in known poses, used to direct sensing.
- Grimson's title, "sensing strategies for disambiguating among multiple objects in known poses", names exactly that setting. With known poses, the natural computation is geometric: find where the candidate models' surfaces differ and sense there.
- The only on-disk trace of Grimson's work is Petrovskaya & Khatib (T-RO 2011, `R_petrovskaya2011`). It cites Grimson & Lozano-Pérez 1983, "Model-based recognition and localization from sparse range or tactile data", as an interpretation-tree tactile method. That places the 1986 paper in a sparse-probe tradition, so the report's fear that it intersects sensing rays with the non-overlapping parts of candidate models is plausible. It is not verified.

What would happen in each case:

- **If Grimson does this,** the explicit geometric difference as a concept for choosing a sensing action would be **undermined**. Contribution 2 would narrow to:
  - (a) as the evidence support for depth-camera verification, with two-directional and free-space evidence;
  - (b), the resolvability rule;
  - the reachability-aware, multi-view utility with the "undecidable" verdict;
  - (d) on registered library models and scans.
  
  This is my expectation of what a 1986 sparse-sensing method would not contain, not a finding.
- **If Grimson only reasons over discrete features or interpretation trees,** the wording above stands.

### Still unobtained (for the user to retry)

1. W. E. L. Grimson, "Sensing strategies for disambiguating among multiple objects in known poses", *IEEE Journal of Robotics and Automation*, 1986, doi:10.1109/JRA.1986.1087057 (DOI as given in the report). **Highest priority.**
2. R. Eidenberger and J. Scharinger, "Active perception and scene modeling by planning with probabilistic 6D object poses", IROS 2010; reference as printed in Yang et al. 2025, p. 21.
   - Yang et al. say only that it relies on local features (p. 3), models orientation as a Gaussian mixture (p. 5), and bounds the mixture's entropy (p. 9).
   - Its handling of occlusion and action cost is unknown. That matters for the "occlusion and reachability" wording of (c).
3. Kim & Medioni, IROS 2011, "visibility context". The title is not on disk; it is named here as in the brief. It matters for the free-space wording of (a).
4. Birdal & Ilic, 3DV 2015. The title is not on disk; it is named as in the brief. It matters for PPF verification and occlusion, and so for the wording of (a).
5. Kovačič, Leonardis & Pernuš 1998 (see above). It matters for (c).
