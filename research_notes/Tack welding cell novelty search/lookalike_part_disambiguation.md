# Telling near-identical rigid parts apart: hypothesis verification, discriminative regions, and view selection

Scope of these notes. The candidate idea being checked has three parts:

- (a) when the top two candidates score close, register both and compare them ONLY on the surface where the two models differ, with two-directional evidence: measured points one model cannot explain, and model surface a view should have seen but did not (free-space / visibility violation);
- (b) if still undecided, pick the next camera view that best exposes the differing region (next-best-view for identity), with a stopping rule;
- (c) the same machinery for one part's near-symmetries (a pipe registered end-for-end).

"Applied to" labels used below: (i) = part-identity disambiguation in an industrial / welding / assembly cell; (ii) = something adjacent (household objects, benchmarks, pose only, other sensors).

Verification labels used below:

- **[opened]** = full text (or, where stated, the abstract page) was opened and read in this search.
- **[metadata]** = title, authors and date confirmed from the arXiv API or a bibliographic listing; method description taken from the abstract.
- **[snippet]** = only a search-result summary was seen; treat details as provisional.
- **[unverified]** = detail recalled from background knowledge, not confirmed from a source opened in this search.

Search date: 2026-12-18. About 50 searches and page reads. Full texts read directly (PDF text extracted locally): Safronov et al. 2021, Aldoma et al. 2013, Sipe and Casasent 2002, Hutchinson and Kak 1989, Atanasov et al. (arXiv version), Tuzel et al. 2014 (MERL report copy), Shilane and Funkhouser 2007 (first pages). Other page reads were summarised by an automatic reader.

Access note. Publisher and repository pages for several older papers (Springer for Aldoma ECCV 2012, Papazov and Burschka, Callari and Ferrie, Laporte and Arbel; TUM mediaTUM; DTIC and MIT DSpace for Grimson) answered automated requests with bot-check pages even from the university network, so those works are still described from abstracts or secondary descriptions. They need a manual read in a browser before the related-work chapter is final; the ones that matter most for the gap statements are flagged "read in full before claiming".

---

## 1. Hypothesis verification in 3D object recognition: who verifies or re-ranks pose/identity hypotheses, and does anyone restrict the comparison to discriminative regions or use free-space evidence?

### Takeaway

Two-directional verification (scene points explained + model points that should be visible but are not, including "model would occlude what the sensor actually saw") is well established since 2010 to 2012 and is NOT new on its own. No work found restricts that evidence to the surface where two competing models differ; every verifier found scores each hypothesis over its whole visible surface, which is exactly why parts sharing almost all their surface score nearly the same. The one discriminative-weighting method for point pair features (Tuzel et al. 2014) weights features to separate the correct pose from wrong poses of the same object, not one library model from another.

### Cited Findings

**Classical geometric verification (whole-surface, two-directional)**

- **Papazov and Burschka, "An Efficient RANSAC for 3D Object Recognition in Noisy and Occluded Scenes", ACCV 2010 (LNCS 6492), DOI 10.1007/978-3-642-19315-6_11.** — [Springer](https://link.springer.com/doi/10.1007/978-3-642-19315-6_11), [PDF](https://mediatum.ub.tum.de/doc/1287471/4402.pdf). [snippet, described through Aldoma et al.'s related-work text; read in full before claiming]
  - Method: hypotheses are accepted by an acceptance function with a support term (transformed model points within a distance of a scene point) and a penalty term counting model points that would occlude other scene points, i.e. model points far from any scene point but lying on the line of sight of one. Accept by thresholding support and occlusion sizes.
  - Overlap with (a): this penalty term IS a free-space / visibility-violation test, and it is paired with a support term, so "two-directional evidence" already exists here.
  - Difference: computed over the whole model for one hypothesis at a time; no comparison between two candidate models, no restriction to a difference region. No view planning (b), no symmetry handling (c).
  - Applied to: (ii) household-object recognition in clutter.

- **Aldoma, Tombari, Di Stefano, Vincze, "A Global Hypothesis Verification Method for 3D Object Recognition", ECCV 2012, DOI 10.1007/978-3-642-33712-3_37.** — [Springer](https://link.springer.com/chapter/10.1007/978-3-642-33712-3_37); journal version "A Global Hypothesis Verification Framework for 3D Object Recognition in Clutter", IEEE TPAMI 2016 ([catalogue record](https://katalog.dhi-paris.fr/vufind/Record/NLM253861969/Description); volume/pages unverified); PCL implementation [tutorial](https://github.com/PointCloudLibrary/pcl/blob/pcl-1.14.1-rc1/doc/tutorials/content/global_hypothesis_verification.rst). [snippet for ECCV; cost terms confirmed from the ICRA 2013 follow-up, which was opened]
  - Method: all hypotheses are verified jointly by minimising a global cost over a boolean accept/reject vector (simulated annealing). The cost has four cues: scene fitting (scene points explained), model outliers (visible model points with no scene counterpart), multiple assignment (scene points claimed by several hypotheses), and clutter. Occlusion reasoning decides which model points count as visible.
  - Overlap with (a): the two-sided score (scene explained x visible model explained) is the same structure as the PPF verification score already used in the cell. The multiple-assignment term already says "two hypotheses cannot both own the same points".
  - Difference: when two near-identical models are registered to the same segment, both explain almost all scene points and have almost no model outliers; the cost difference is carried by a few percent of points and is not isolated or amplified. There is no pairwise difference-region term. No view planning.
  - Applied to: (ii) household objects, Kinect.

- **Aldoma, Tombari, Prankl, Richtsfeld, Di Stefano, Vincze, "Multimodal Cue Integration through Hypotheses Verification for RGB-D Object Recognition and 6DOF Pose Estimation", ICRA 2013.** — [PDF](https://www.acin.tuwien.ac.at/fileadmin/acin/v4r/v4r/icra13-2.pdf). [opened]
  - Method: several recognition pipelines (SIFT, SHOT, OUR-CVFH) generate identity+pose hypotheses that go through one verification stage with cost F(X) = f_S + lambda*f_M + f_C + f_E (scene fitting, model outliers, colour, environment constraints).
  - Useful fact for the thesis: on the "Challenge" dataset, the single false positive reported is exactly the look-alike failure. Figure caption: "The single False Positive yielded by our method: a very similar object with respect to the correct one is recognized." The Willow dataset is described as including "distracting objects with shapes and colors similar to those in the 35 objects to be recognized".
  - Overlap/difference: same as ECCV 2012; shows that whole-surface global verification does not solve look-alikes.
  - Applied to: (ii).

- **Narayanan and Likhachev, "PERCH: Perception via Search for Multi-Object Recognition and Localization", ICRA 2016, arXiv:1510.05613; Agarwal, Han, Likhachev, "PERCH 2.0: Fast and Accurate GPU-based Perception via Search for Object Pose Estimation", arXiv:2008.00326 (2020).** — [PERCH](https://arxiv.org/abs/1510.05613), [PERCH 2.0](https://arxiv.org/abs/2008.00326). [metadata + snippet]
  - Method: generative; searches over rendered scenes for the one that best explains the observed depth image. The cost counts unexplained points in the observed cloud and unexplained points in the rendered cloud, so occlusion is handled by construction.
  - Overlap with (a): symmetric "observed-not-explained" + "rendered-not-observed" cost is two-directional evidence in depth space.
  - Difference: whole-scene cost, not restricted to model differences; identity confusion between near-identical models is not addressed. No view planning.
  - Applied to: (ii) tabletop clutter; motivated by "flexible automated manufacturing" in the abstract but not evaluated on look-alike parts.

- **Wüthrich, Pastor, Kalakrishnan, Bohg, Schaal, "Probabilistic Object Tracking using a Range Camera", arXiv:1505.00241 (IROS 2013, venue unverified).** — [arXiv](https://arxiv.org/abs/1505.00241). [metadata]
  - Method: particle-filter tracking with a depth observation model that explicitly models self-occlusion and occlusion by the environment, which gives a strongly non-linear likelihood per pixel.
  - Overlap with (a): a principled per-pixel depth likelihood that separates "occluded" from "contradicted"; the right building block for a likelihood ratio between two models.
  - Difference: tracking one known object; no identity comparison, no difference region.
  - Applied to: (ii).

- **Gothoskar et al., "3DP3: 3D Scene Perception via Probabilistic Programming", NeurIPS 2021, arXiv:2111.00312; Zhou et al., "3D Neural Embedding Likelihood: Probabilistic Inverse Graphics for Robust 6D Pose Estimation", ICCV 2023, arXiv:2302.03744.** — [3DP3](https://arxiv.org/abs/2111.00312), [3DNEL](https://arxiv.org/abs/2302.03744). [metadata]
  - Method: probabilistic generative models over RGB-D images; pose and scene hypotheses are scored by a likelihood, which "quantifies uncertainty in a principled way" and jointly models multiple objects.
  - Overlap with (a): likelihood-based comparison of hypotheses; could in principle compare two object identities.
  - Difference: not used or evaluated for near-identical model disambiguation; no difference-region restriction; no view planning.
  - Applied to: (ii) YCB-Video.

- **Bauer, Patten, Vincze, "VeREFINE: Integrating Object Pose Verification with Physics-guided Iterative Refinement", arXiv:1909.05730 (RA-L 2020, venue unverified); Mitash, Boularias, Bekris, "Improving 6D Pose Estimation of Objects in Clutter via Physics-aware Monte Carlo Tree Search", arXiv:1710.08577.** — [VeREFINE](https://arxiv.org/abs/1909.05730), [Mitash](https://arxiv.org/abs/1710.08577). [metadata]
  - Method: verification + refinement with physical plausibility (objects must rest stably, not interpenetrate); efficient allocation of refinement budget among multiple hypotheses.
  - Overlap: adds a different kind of evidence (support/stability) to hypothesis ranking. A tube standing on its cut end versus its square end is in principle a physical-plausibility cue.
  - Difference: poses of known identities; no model-versus-model comparison.
  - Applied to: (ii).

- **Doumanoglou, Kouskouridas, Malassiotis, Kim, "Recovering 6D Object Pose and Predicting Next-Best-View in the Crowd", CVPR 2016, arXiv:1512.07506.** — [arXiv](https://arxiv.org/abs/1512.07506). [metadata] Includes "an improved joint registration and hypotheses verification module as a final refinement step to reject false detections" (global, whole-surface). See section 3 for its NBV part.

**Point-pair-feature pipelines and their verification stages**

- **Drost, Ulrich, Navab, Ilic, "Model Globally, Match Locally: Efficient and Robust 3D Object Recognition", CVPR 2010.** — described in [Hodan's thesis, arXiv:2112.15075](https://arxiv.org/abs/2112.15075) as coupling PPFs with a voting scheme and still among top depth-based methods in 2020. [snippet; original not opened]
  - Overlap/difference: the base matcher of the cell. Voting counts matching point pairs over the whole model, so two models sharing most of their surface collect nearly equal votes. No discriminative restriction.

- **Tuzel, Liu, Taguchi, Raghunathan, "Learning to Rank 3D Features", ECCV 2014 (LNCS 8689, pp. 520-535), DOI 10.1007/978-3-319-10590-1_34; MERL TR2014-078.** — [MERL PDF](https://merl.com/publications/docs/TR2014-078.pdf), [Springer](https://link.springer.com/chapter/10.1007/978-3-319-10590-1_34). [opened: MERL copy]
  - Method: observes that PPF voting "degrades when the objects are (self-)similar or exhibit degeneracies, such as large planar surfaces ... or due to heavy object and background clutter", and that "not all the pairs of points have similar discriminative power or repeatability". A max-margin framework learns a non-negative weight per model point-pair feature so that, on sampled training scenes, "the true pose of the object ... should have more weighted votes than any other poses". The motivating figure is a circle with a line: the learned weights concentrate on "the line segment that resolves rotation ambiguity". Evaluated on synthetic data and industrial objects in cluttered bins.
  - Overlap with (c): this is a direct precedent for making a PPF matcher concentrate on the symmetry-breaking surface of ONE object, so that near-symmetric wrong poses lose votes. Overlap with (a): the mechanism "weight model surface by discriminative power" exists inside PPF voting.
  - Difference: the margin constraints compare the true pose against other poses of the same model (and clutter); nothing in the formulation or experiments trains against a second, near-identical library model, so inter-model identity is not addressed. Weights are learned from rendered training scenes, not derived geometrically from a model difference; they act in voting, not as a verification test; no free-space evidence; no extra views.
  - Applied to: (i)-adjacent, industrial bin picking, pose only.

- **Birdal and Ilic, "Point Pair Features Based Object Detection and Pose Estimation Revisited", 3DV 2015.** — [PDF link (now redirects)](https://campar.in.tum.de/pub/tbirdal20153dv/tbirdal20153dv.pdf); summarised in [Abbeloos and Goedemé, arXiv:1612.01288](https://arxiv.org/abs/1612.01288). [snippet]
  - Method: coarse-to-fine scene segmentation with disjoint pose estimation per segment, weighted Hough voting (model point pairs weighted using visibility / ambient-occlusion maps), interpolated pose recovery, and a fast ranking and verification stage.
  - Overlap with (a): weights on model points during voting and an occlusion-aware verification.
  - Difference: weights encode how likely a point is to be visible, not how well it separates one library model from another.

- **Hinterstoisser, Lepetit, Rajkumar, Konolige, "Going Further with Point Pair Features", ECCV 2016, arXiv:1711.04061.** — [arXiv](https://arxiv.org/abs/1711.04061). [snippet] Improves sampling and voting to cope with sensor noise and background clutter. No inter-model discrimination.

- **Vidal, Lin, Lladó, Martí, "A Method for 6D Pose Estimation of Free-Form Rigid Objects Using Point Pair Features on Range Data", Sensors 18(8):2678, 2018.** — [MDPI](https://mdpi.com/1424-8220/18/8/2678), [BOP entry](https://bop.felk.cvut.cz/method_info/45/). [snippet; author list unverified]
  - Method: PPF voting with improved preprocessing, matching and clustering, plus "a novel view-dependent re-scoring process" and "two scene consistency verification steps".
  - Overlap with (a): view-dependent re-scoring = rendering the model from the camera and scoring only what should be visible; again a whole-surface score.

- **Kim and Medioni, "3D Object Recognition in Range Images Using Visibility Context", IROS 2011.** — [listing](https://cs.reviewer.ly/app/publication/ae1771d9-eaa2-4172-ad7b-962352917de4); summarised in [arXiv:1612.01288](https://arxiv.org/abs/1612.01288). [snippet]
  - Method: extends the PPF vector with a "visibility context" (free space around a point pair), making the feature more descriptive.
  - Overlap with (a): free-space information inside a PPF-style matcher.
  - Difference: used as a descriptor for matching, not as verification evidence between two candidate models.

**Learned render-and-compare scoring (2018 to 2024)**

- **Li, Wang, Ji, Xiang, Fox, "DeepIM: Deep Iterative Matching for 6D Pose Estimation", ECCV 2018, arXiv:1804.00175; Labbé, Carpentier, Aubry, Sivic, "CosyPose: Consistent multi-view multi-object 6D pose estimation", ECCV 2020, arXiv:2008.08465.** — [DeepIM](https://arxiv.org/abs/1804.00175), [CosyPose](https://arxiv.org/abs/2008.08465). [metadata] Refiners that compare a rendering of a known model with the image; identity comes from an upstream detector trained on the objects.

- **Labbé et al., "MegaPose: 6D Pose Estimation of Novel Objects via Render & Compare", CoRL 2022, arXiv:2212.06870.** — [arXiv](https://arxiv.org/abs/2212.06870). [metadata] The abstract states that at inference the method "only assumes knowledge of (i) a region of interest displaying the object in the image and (ii) a CAD model of the observed object". The coarse stage is a network "trained to classify whether the pose error between a synthetic rendering and an observed image of the same object can be corrected by the refiner".
  - Difference from (a): identity is an input, and the scorer is trained on pose error for the same object, not on model-versus-model differences.

- **Wen, Yang, Kautz, Birchfield, "FoundationPose: Unified 6D Pose Estimation and Tracking of Novel Objects", CVPR 2024, arXiv:2312.08344.** — [arXiv](https://arxiv.org/abs/2312.08344). [metadata] Applicable to a novel object "as long as its CAD model is given, or a small number of reference images are captured"; pose hypotheses are refined and ranked by a learned scorer (ranking details unverified here).
  - Difference: identity is given. No published use found of the pose-ranking score to choose between two CAD models, and no difference-region mechanism.

- **Lin, Liu, Lu, Jia, "SAM-6D: Segment Anything Model Meets Zero-Shot 6D Object Pose Estimation", CVPR 2024, arXiv:2311.15707; Nguyen et al., "CNOS: A Strong Baseline for CAD-based Novel Object Segmentation", ICCV 2023 R6D Workshop, arXiv:2307.11067.** — [SAM-6D](https://arxiv.org/abs/2311.15707), [CNOS](https://arxiv.org/abs/2307.11067). [metadata] CNOS assigns an object ID by matching SAM proposals to DINOv2 descriptors of CAD renderings; SAM-6D keeps proposals through "object matching scores in terms of semantics, appearance and geometry". These are the foundation-era equivalents of "which model is it?"; both use whole-object similarity. See section 6.

### Inferences

- The two-sided score used in the cell (fraction of scene points explained x fraction of visible model points explained) is the standard GHV-style score. Its failure on look-alikes is structural, not a tuning problem: if two models share 95% of their visible surface in the registered pose, at most ~5% of either term can differ, and sensor noise and registration error are of the same order. Aldoma et al.'s own reported false positive is this case.
- "Free-space / visibility-violation evidence" cannot be claimed as new in itself (Papazov and Burschka 2010; PERCH 2016; Wüthrich 2013). What was not found is its use as a pairwise test confined to the set difference of two registered models.
- "Discriminative weighting of PPF model features" cannot be claimed as new in itself either (Tuzel et al. 2014), and Tuzel already targets self-similarity. The open part is inter-model: weights or a test derived from the difference between two library models.
- Learned render-and-compare scorers are trained to rank poses of one object. Nothing found suggests they are calibrated across different object models, so comparing FoundationPose scores between two CAD candidates is unsupported by the literature (and is a testable baseline for the thesis).

### Gaps

- Papazov and Burschka 2010, Aldoma et al. ECCV 2012 and Kim and Medioni 2011 were not read in full (publisher pages blocked automated access).
- Krull et al., "Learning Analysis-by-Synthesis for 6D Pose Estimation in RGB-D Images" ([arXiv:1508.04546](https://arxiv.org/abs/1508.04546)) was only confirmed by title; its learned comparison of rendered and observed images was not checked for region weighting.
- Mian, Bennamoun, Owens (2006) and Bariya and Nishino style "active space violation" tests from range-image recognition are recalled from background knowledge but no source was opened [unverified]; a search for the literal term "free space violation" returned nothing usable.

---

## 2. Fine-grained / "similar object" / near-identical part recognition in industrial settings: how is it solved?

### Takeaway

The problem is acknowledged repeatedly (T-LESS was built around it; 2025 to 2026 industrial datasets name "visually similar parts" as a core difficulty), and current answers are learned appearance embeddings, extra modalities (metric size from depth, weight, text), and more views. No work found derives the discriminating geometry from the difference between two CAD/scan models and tests only that.

### Cited Findings

- **Hodan, Haluza, Obdrzalek, Matas, Lourakis, Zabulis, "T-LESS: An RGB-D Dataset for 6D Pose Estimation of Texture-less Objects", WACV 2017, arXiv:1701.05498.** — [arXiv](https://arxiv.org/abs/1701.05498). [metadata] Thirty industry-relevant objects with "no significant texture and no discriminative color or reflectance properties"; "The objects exhibit symmetries and mutual similarities in shape and/or size"; "some of the objects are parts of others".
  - Relevance: the benchmark precedent for inter-object similarity. Whether the standard evaluation isolates identity confusion was not checked (protocol detail unverified here).
  - Applied to: (ii) benchmark, though objects are industrial.

- **Sipe and Casasent, "Feature Space Trajectory Methods for Active Computer Vision", IEEE TPAMI 24(12):1634-1643, 2002, DOI 10.1109/TPAMI.2002.1114854.** — [PDF](https://www.cse.buffalo.edu/courses/cse668/peter/readings/Sipe_2003.pdf), [DBLP](https://dblp.uni-trier.de/rec/journals/pami/SipeC02.html). [opened] Tested on "a set of metal machined parts" with models rendered from CAD; two brackets are "very similar in some aspect ranges" and can only be told apart when "the circular bosses" are visible. Details in section 3; this is the closest industrial precedent.
  - Applied to: (i) machined-part identification (laboratory, conveyor-style setting).

- **Gupta, Tao, Choi, "CALIPER: Metric-Grounded Model-Free Recognition of Visually Similar Industrial Parts", arXiv:2609.17820 (Sept 2026, preprint).** — [arXiv](https://arxiv.org/abs/2609.17820). [opened: abstract page]
  - Method: model-free RGB-D recognition. Each class is onboarded from one turntable RGB-D video; a YOLOv8n-seg localiser and a frozen DINOv2 backbone with an embedding head do appearance matching; a class-specific metric size profile from aligned depth is fused "only for appearance-ambiguous decisions, via margin-conditioned probabilistic fusion". 18 visually similar parts; 88.2% closed-set accuracy; robot-arm deployment identifies 17 of 18 parts.
  - Overlap with (a): the trigger logic is the same idea (invoke the extra, more specific evidence only when the top candidates are close). The cue (metric size) would directly separate e.g. two arc lengths.
  - Difference: no CAD/scan-model differencing, no registration of both candidates, no free-space evidence, no active view selection. Size is a global scalar profile, not a localised difference region.
  - Applied to: (i) industrial part identification with a robot arm. This is the most recent direct competitor on the "job"; it limits any claim that look-alike industrial parts are an untouched problem.

- **"CAD-free fine-grained industrial part recognition via 3D Gaussian Splatting", Machine Vision and Applications, 2026, DOI 10.1007/s00138-026-01945-3.** — [Springer](https://link.springer.com/article/10.1007/s00138-026-01945-3). [snippet; authors not confirmed] Builds a 3DGS twin from one turntable video, renders 360 views per part, trains a small head over frozen DINOv2 and recognises a real part by its most similar reference view. Learned appearance; no difference regions, no view planning. Applied to: (i)/(ii) industrial part recognition.

- **Koch, Schlüter, Krüger, "MVIP: A Dataset and Methods for Application Oriented Multi-View and Multi-Modal Industrial Part Recognition", IMPROVE 2025, arXiv:2502.15448.** — [arXiv](https://arxiv.org/abs/2502.15448). [metadata] States that industrial applications "must deal with a small amount or increased number of training data, visually similar parts, and varying object sizes, while requiring a robust near 100% top 5 accuracy"; combines calibrated multi-view RGB-D with physical properties (e.g. weight) and text.
  - Overlap with (b): multi-view as the remedy for similar parts.
  - Difference: fixed multi-camera station, learned fusion, no view planning, no model differencing.
  - Applied to: (i) industrial part recognition (logistics / spare parts).

- **Zhu, Bilal, Mårtensson, Hanson, Björkman, Maki, "Towards Sim-to-Real Industrial Parts Classification with Synthetic Dataset" (SIP-17), CVPR Workshops 2023, arXiv:2404.08778.** — [arXiv](https://arxiv.org/abs/2404.08778). [metadata] 17 objects of six industrial use cases; "A few subsets of objects exhibit large similarities in shape and albedo for reflecting challenging cases of industrial parts". Learned classifiers trained on synthetic data. Applied to: (i)/(ii).

- **Liu et al., "Efficient Fine-grained Image Retrieval with Vision Foundation Models for Industrial ..." (title truncated in the listing), CVPR Workshops 2026 (FGVC13).** — [CVF PDF](https://openaccess.thecvf.com/content/CVPR2026W/FGVC13/papers/Liu_Efficient_Fine-grained_Image_Retrieval_with_Vision_Foundation_Models_for_Industrial_CVPRW_2026_paper.pdf). [snippet] Spare-parts retrieval dataset of more than 17k instances; structural similarity between parts is named as what makes retrieval hard. Learned retrieval. Applied to: (i)/(ii).

- **Sapoutzoglou, Vaggelis, Zacharia, Sartinas, Pateraki, "IndustryShapes: An RGB-D Benchmark dataset for 6D object pose estimation of industrial assembly components and tools", ICRA 2026, arXiv:2602.05555.** — [arXiv](https://arxiv.org/abs/2602.05555). [metadata] New industrial dataset; evaluation of instance-level and novel-object methods shows "there is room for improvement in this domain". Does not target look-alike identity. Applied to: (ii) benchmark.

- **Tang, Nagabhirava, Liu, "CAD-Prompted SAM3: Geometry-Conditioned Instance Segmentation for Industrial Objects", arXiv:2602.20551 (2026).** — [arXiv](https://arxiv.org/abs/2602.20551). [metadata] Argues appearance exemplars "primarily encode appearance cues such as color and texture, which are often unrelated to a part's geometric identity" and prompts segmentation with CAD renderings. Supports the framing "identity is geometric in industry"; not a look-alike method. Applied to: (ii).

- **"6D Pose Estimation of Industrial Parts Based on Point Cloud Geometric Information Prediction for Robotic Grasping", Entropy 26(12):1022, 2024, DOI 10.3390/e26121022.** — [DOI](https://doi.org/10.3390/e26121022). [snippet] Claims combining semantic information with instance features "effectively distinguishes instances of similar objects"; learned point-cloud network. Applied to: (ii) grasping.

- **Browatzki, Tikhanoff, Metta, Bülthoff, Wallraven, "Active In-Hand Object Recognition on a Humanoid Robot", IEEE T-RO 30(5):1260-1269, 2014, DOI 10.1109/TRO.2014.2328779.** — [record](https://publikationen.uni-tuebingen.de/xmlui/handle/10900/60315). [snippet] Recognition as localisation on the view spheres of all objects with a particle filter fusing visual cues and motor actions; shows "the benefit of perception-driven exploration over passive, vision-only processes at discriminating between highly similar objects". Applied to: (ii) humanoid, in-hand.

- **Safronov, Piga, Colledanchise, Natale, "Active Perception for Ambiguous Objects Classification", IROS 2021, DOI 10.1109/IROS51168.2021.9636414, arXiv:2108.00737.** — [arXiv](https://arxiv.org/abs/2108.00737). [opened] Notes that "existing datasets do not contain pairs of objects with substantial ambiguity" and builds its own pairs (two food boxes, two bottles identical except one side). See section 3.

- **Welding-specific.** A search for workpiece identification in robotic welding returned seam-type identification and workpiece/component segmentation, not look-alike part identity: e.g. "Point Cloud-Based Weld Seam Recognition and Localization for Robotic Welding", Applied Sciences 16(17):8879 ([MDPI](https://www.mdpi.com/2076-3417/16/17/8879), [snippet]) uses PointNet++ to identify the workpiece and segment its components; "An Identification and Localization Method for 3D Workpiece Welds Based on the DBSCAN Point Cloud Clustering Algorithm" ([DOI](https://doi.org/10.3390/jmmp8060287), [snippet]) extracts path points by joint type; "Object Detection and Motion Planning for Automated Welding of Tubular Joints" ([arXiv:1809.10470](https://arxiv.org/abs/1809.10470), [snippet]) registers a CAD-derived cloud to depth data with ICP.

### Inferences

- Within (i), the nearest existing "same job" work is Sipe and Casasent 2002 (machined brackets, 2D eigenspace, active view) and CALIPER 2026 (similar industrial parts, RGB-D appearance + metric size, no active view). Neither uses 3D model differencing or depth free-space evidence.
- The dominant 2023 to 2026 answer to look-alike parts is "better learned embedding + more data/modalities". A geometric, training-free, model-differencing answer fits the user's second novelty definition (an existing verifier improved by borrowing an idea) rather than the first (nobody did the job).
- No published welding-cell pipeline was found that selects among a library of near-identical tube/arc parts before seam extraction; the welding literature found treats the workpiece as known or classifies coarse joint types.

### Gaps

- Industrial vendors' bin-picking products (variant checks, presence checks) were not searched in the patent/white-paper literature; commercial systems may do model-difference checks without publishing.
- The Springer 3DGS paper, the CVPRW 2026 retrieval paper and the Entropy paper were not opened.

---

## 3. Active object recognition and next-best-view for identity or pose ambiguity: does anyone plan views to reveal where two candidate models differ?

### Takeaway

Yes, in spirit, and since the 1980s: choosing a sensing action to separate the leading object hypotheses is classical (Grimson 1986; Hutchinson and Kak 1989; Sipe and Casasent 2002; Laporte and Arbel 2006; Atanasov et al. 2014; Safronov et al. 2021). What these works do NOT do is compute the 3D region where two registered models differ and score candidate depth-camera views by how much of that region they would expose; they score views by predicted feature sets, appearance-feature separation, entropy, or classifier ambiguity.

### Cited Findings

**Classical: sensing to separate competing object hypotheses**

- **Grimson, "Sensing Strategies for Disambiguating Among Multiple Objects in Known Poses", IEEE Journal of Robotics and Automation 2(4):196-213, 1986, DOI 10.1109/JRA.1986.1087057 (MIT AI Memo 855, 1985).** — [MIT DSpace](https://dspace.mit.edu/entities/publication/affb2a94-c5d7-46b5-8f72-516a075408e0), [DTIC PDF](https://apps.dtic.mil/sti/pdfs/ADA165912.pdf). [snippet: abstract; read in full before claiming]
  - Method: after recognition leaves a small set of feasible interpretations (possibly different objects in known poses), derive which additional sparse sensory points to acquire so the interpretation becomes unique; "under some simple assumptions about the sensing geometry" a technique for predicting optimal sensing positions is derived, implemented and tested.
  - Overlap with (b): this is the same question as (b), posed 40 years ago: given competing registered models, where should the next measurement be taken to tell them apart.
  - Difference (provisional): sparse point/tactile-style range probes and polyhedral models, not a dense RGB-D view; no reachability, no visibility-violation likelihood, no statistical stopping rule. Must be cited as the root of the idea.
  - Applied to: (i)/(ii) robotics, generic parts.

- **Hutchinson and Kak, "Planning Sensing Strategies in a Robot Work Cell with Multi-Sensor Capabilities", IEEE Trans. Robotics and Automation 5(6):765-783, 1989 (earlier: Hutchinson, Cromwell, Kak, ICRA 1988).** — [PDF](https://faculty.cc.gatech.edu/~seth/ResPages/pdfs/HutKak89.pdf). [opened]
  - Method: the system holds hypotheses about object identity and pose with Dempster-Shafer belief ("It is possible that each such hypothesis will correspond to a different object"). For each candidate sensing operation and each hypothesis, it "determines the set of features that would be observed by the candidate sensing operation if that hypothesis were correct", forms the hypothesis set that would result, and computes its ambiguity (entropy); "The sensing operation which minimizes this maximum ambiguity is then selected". Equivalent viewpoints are grouped with the aspect graph. Sensors include a 3D range scanner, overhead cameras, a manipulator-held camera and a wrist force/torque sensor.
  - Also useful: its related-work section already describes earlier systems that select a "disambiguating feature" and reposition the sensor to observe it, and criticises them because the feature is "chosen based on its ability to discriminate between only two sets of hypotheses".
  - Overlap with (b): identity+pose disambiguation in a robot work cell by predicting, per hypothesis, what a candidate view would observe; minimax criterion; wrist-mounted sensing.
  - Difference: predictions are discrete feature sets (faces/edges per aspect), not a 3D difference region or a depth likelihood; polyhedral toy objects; no free-space evidence.
  - Applied to: (i) robot work cell (assembly context).

- **Gremban and Ikeuchi, "Planning Multiple Observations for Object Recognition", IJCV 12(2):137-172, 1994.** — [CMU RI](https://www.ri.cmu.edu/publications/planning-multiple-observations-for-object-recognition-2). [snippet] Objects are represented by aspects (sets of views indistinguishable with the available features); when an image matches more than one aspect, a tree search plans sensor repositioning to reduce the ambiguity ("aspect resolution"). Overlap with (b) and (c): planned views to resolve indistinguishable views of one object. Difference: aspect/feature level, pose only. Applied to: (ii).

- **Borotschnig, Paletta, Prantl, Pinz, "Appearance-based active object recognition", Image and Vision Computing, 2000, DOI 10.1016/S0262-8856(99)00075-X.** — [PDF](https://www.cse.buffalo.edu/courses/cse668/peter/readings/Borotschnig.pdf). [snippet] Parametric eigenspace with probability distributions; next view chosen by expected entropy reduction over object and pose hypotheses. Generic information gain; no pairwise region. Applied to: (ii).

- **Callari and Ferrie, "Active Object Recognition: Looking for Differences", IJCV 43(3):189-204, 2001, DOI 10.1023/A:1011135513777.** — [Springer](https://link.springer.com/article/10.1023/A:1011135513777). [snippet; read in full before claiming] An information-based optimal view-selection strategy using model and object contexts (prior knowledge of the objects that might appear). Title and framing overlap with (b); method details not confirmed. Applied to: (ii).

- **Denzler and Brown, "Information Theoretic Sensor Data Selection for Active Object Recognition and State Estimation", IEEE TPAMI 24(2):145-157, 2002.** — [record](https://pub.inf-cv.uni-jena.de/bib/denzler2002information), [PDF](https://inc.ucsd.edu/mplab/~marni/Igert/Denzler_2002.pdf). [snippet] Chooses camera actions that maximise mutual information between observation and state (class, pose) in a sequential decision process. Generic; no pairwise region. Applied to: (ii).

- **Sipe and Casasent, "Feature Space Trajectory Methods for Active Computer Vision", IEEE TPAMI 24(12):1634-1643, 2002.** — [PDF](https://www.cse.buffalo.edu/courses/cse668/peter/readings/Sipe_2003.pdf). [opened]
  - Method: each object's views (rendered from CAD) form a trajectory in a global eigenspace. Offline, for every PAIR of objects (i, j) the system stores the view of i whose feature vector is farthest from j's trajectory: "The values of θc(i, j) (computed offline and stored for each pair of objects) form a matrix that specifies the best camera view for resolving class ambiguity between any pair of objects". Online, if classification confidence is too low, "the system notes the two most likely classes, looks up the best view for distinguishing them, and then drives the camera to that viewpoint using the pose estimate from the current observation". A separate per-object best view is stored for pose ambiguity. Observations are fused across views with known camera motion.
  - Results: on real bracket/socket parts, only 27.5% of 360 tests were confident after the first observation; "In all cases, the object was classified correctly and with high [confidence] after a maximum of three observations". The paper notes bracket 1 versus bracket 2 is decidable only when "the circular bosses" are visible, and that for a socket "the object features which distinguish the front of the object from the back are subtle, resulting in significant 180° ambiguity".
  - Overlap with (b): top-two trigger, pairwise best-view lookup, confidence-threshold stopping, CAD-derived, machined metal parts. Overlap with (c): same system handles 180-degree pose ambiguity with a best-view-for-pose table.
  - Difference: 2D intensity images and global eigenspace features (no depth, no registration of both candidates, no geometric difference region, no free-space evidence); camera motion is one aspect angle around a part in a known stable rest position; "best view" is a stored model view, not planned under reachability/occlusion.
  - Applied to: (i). This is the single strongest limit on any claim for (b).

- **Laporte and Arbel, "Efficient Discriminant Viewpoint Selection for Active Bayesian Recognition", IJCV 68:267-287, 2006, DOI 10.1007/s11263-005-4436-9 (shorter version: Laporte, Brooks, Arbel, ICPR 2004).** — [DBLP](https://dblp.dagstuhl.de/rec/journals/ijcv/LaporteA06.html), [summary](https://www.bohrium.com/paper-details/efficient-discriminant-viewpoint-selection-for-active-bayesian-recognition/812085799087505408-2473). [snippet: abstract; read in full before claiming]
  - Method: a cheap viewpoint-selection criterion that gives high utility to observations "predicted to help distinguish between pairs of competing hypotheses" under a Bayesian classifier; comparable recognition to mutual-information approaches "at a much lower computational cost".
  - Overlap with (b): pairwise discriminability as the view utility, explicitly.
  - Difference: appearance/feature observation models (aircraft models), not 3D difference regions; no depth free-space evidence.
  - Applied to: (ii).

- **Dutta Roy, Chaudhury, Banerjee, "Active recognition through next view planning: a survey", Pattern Recognition, 2004.** — [PDF](https://www.cse.iitd.ac.in/~sumantra/publications/pr04_active_recognition.pdf). [snippet] Survey; frames the goal as choosing the move that best separates competing identity hypotheses and notes some objects can only be told apart from a sequence of views.

**2010s: information gain, POMDPs, learned NBV**

- **Atanasov, Sankaran, Le Ny, Pappas, Daniilidis, "Nonmyopic View Planning for Active Object Classification and Pose Estimation", IEEE T-RO 30(5):1078-1090, 2014, DOI 10.1109/TRO.2014.2320795 (arXiv:1309.5401, "Nonmyopic View Planning for Active Object Detection").** — [arXiv](https://arxiv.org/abs/1309.5401), [T-RO PDF](https://am.is.mpg.de/uploads_file/attachment/attachment/371/Atanasov_ActiveObjectRecognition_TRO14_vol30_no5_oct14.pdf). [opened: arXiv version]
  - Method: the sensor decides among hypotheses H(c, r) "the object class is c ... with orientation r" plus a null hypothesis (object not of interest). The problem statement is to "choose a stopping time τ, a sequence of viewpoints ..., and a hypothesis" minimising expected movement cost plus λ times decision cost; solved with a point-based POMDP. The observation model is learned offline from a static detector (a "VP-Tree", a vocabulary tree over depth point-cloud templates rendered on a view sphere), i.e. for each viewpoint and hypothesis the distribution of detector outputs. Experiments use a "Handlebottle" with discrete yaw hypotheses on a PR2 with an Asus Xtion; the method "outperforms the widely-used greedy" selection. Stated limitation: occlusions are not handled at the planning stage.
  - Overlap with (b): depth camera, movement cost, explicit stopping time, sequential hypothesis test. Overlap with (c): class and orientation live in one hypothesis set, and the main experiment is disambiguating yaw of one object, so "identity and pose ambiguity in one test" exists here in principle.
  - Difference: hypotheses are a small discrete set; evidence is the output of a whole-view detector with a pre-learned confusion model, not geometric evidence on a model-difference region; no registration of both candidates; views restricted to a sphere pointing at the centroid.
  - Applied to: (ii) household objects, mobile manipulator.

- **Wu, Song, Khosla, Yu, Zhang, Tang, Xiao, "3D ShapeNets: A Deep Representation for Volumetric Shapes", CVPR 2015, arXiv:1406.5670.** — [arXiv](https://arxiv.org/abs/1406.5670). [metadata] A volumetric deep belief network that "enables active object recognition through view planning" from 2.5D depth maps (category level). Applied to: (ii).

- **Johns, Leutenegger, Davison, "Pairwise Decomposition of Image Sequences for Active Multi-View Recognition", CVPR 2016, arXiv:1605.08359.** — [arXiv](https://arxiv.org/abs/1605.08359). [metadata] CNN classifies image pairs and a second CNN maps "directly from an observed image to next viewpoint"; ModelNet categories. Learned, category-level. Applied to: (ii).

- **Doumanoglou et al., CVPR 2016 (above); Sock, Kasaei, Lopes, Kim, "Multi-View 6D Object Pose Estimation and Camera Motion Planning Using RGBD Images", ICCV Workshops 2017, pp. 2228-2235.** — [arXiv](https://arxiv.org/abs/1512.07506), [CVF](https://openaccess.thecvf.com/content_ICCV_2017_workshops/w31/html/Sock_Multi-View_6D_Object_ICCV_2017_paper.html). [metadata/snippet] Doumanoglou: Hough-forest leaves are used to "estimate the reduction of uncertainty in other views" (bin-picking-like crowd scenes). Sock: entropy-based next-best-view with a motion planner weighing view entropy against movement cost. Both reduce generic pose/detection uncertainty; neither targets a specific confusable pair. Applied to: (ii), bin-picking flavoured.

- **Sock, Garcia-Hernando, Kim, "Active 6D Multi-Object Pose Estimation in Cluttered Scenarios with Deep Reinforcement Learning", arXiv:1910.08811 (IROS 2020, venue unverified).** — [arXiv](https://arxiv.org/abs/1910.08811). [metadata] An RL agent moves the camera toward the object it is most uncertain about, using a verification score that does not need ground truth, under time/distance budgets. Applied to: (ii).

- **Korbach, Solbach, Memmesheimer, Paulus, Tsotsos, "Next-Best-View Estimation based on Deep Reinforcement Learning for Active Object Classification", arXiv:2110.06766 (2021).** — [arXiv](https://arxiv.org/abs/2110.06766). [metadata] A robot arm holds the object and learns (Soft Actor-Critic) object poses that lead to "a viewpoint that provides a more accurate prediction to distinguish such an object from other objects better". Learned per object set. Applied to: (ii).

**2021 to 2026: closest recent work**

- **Safronov, Piga, Colledanchise, Natale, "Active Perception for Ambiguous Objects Classification", IROS 2021.** — [arXiv](https://arxiv.org/abs/2108.00737), [code](https://github.com/safoex/aoc). [opened]
  - Method: for a pair (or group) of look-alike objects with scanned 3D models, a joint augmented autoencoder is trained on renderings; the "ambiguity" of orientation R of object A is the maximum embedding similarity between A's view at R and any view of B (Definition 1). Views are ranked by ambiguity; a classifier is trained only on non-ambiguous views. Online: detect, estimate orientation with the autoencoder under each hypothesis, compute ambiguity; if above threshold, move to the reachable camera orientation minimising the mean expected ambiguity rank over hypotheses (Eq. 9), and repeat. Termination: "when we achieved a view with an ambiguity lower than the desired threshold or when the current view is least ambiguous among the possible robot poses".
  - Setup and result: Franka Panda with a wrist-mounted RealSense D415 (RGB used), objects scanned with a Shining 3D scanner; pairs of food boxes and bottles identical except on one side; 230 real experiments, 20 wrong, about 91% accuracy.
  - Overlap with (b): the same loop as (b): pairwise, eye-in-hand, scanned models, per-view discriminability computed offline from the two models, reachability-constrained next view, threshold stop.
  - Difference: discriminability is a learned 2D appearance similarity (texture/printing differences), requiring network training per ambiguous group; no depth, no geometric difference region, no registration of both candidates, no free-space/visibility-violation evidence, no evidence accumulation across views (it stops at the first unambiguous view and classifies that view), and no handling of the object's own symmetries. Authors list clustering groups of ambiguous objects as future work.
  - Applied to: (ii) household packaging; robot arm. This is the strongest modern limit on (b).

- **Yang and Waslander, "Next-Best-View Prediction for Active Stereo Cameras and Highly Reflective Objects", arXiv:2202.13263 (ICRA 2022, venue unverified).** — [arXiv](https://arxiv.org/abs/2202.13263). [metadata] Uses the CAD model and current pose estimate to predict surface normals/depth and choose views that complete depth on reflective parts. Overlap: predicting, from the registered model, what a candidate view would measure. Difference: goal is depth completion, identity known. Applied to: (i)/(ii) reflective industrial parts.

- **Yang, Xue, Ghavidel, Waslander, "Active 6D Pose Estimation for Textureless Objects using Multi-View RGB Frames", arXiv:2503.03726 (v2 Dec 2025); journal version on SAGE, DOI 10.1177/02783649251411922 (2026; journal name not confirmed on an opened page).** — [arXiv](https://arxiv.org/abs/2503.03726), [SAGE](https://journals.sagepub.com/doi/full/10.1177/02783649251411922), [project](https://trailab.github.io/ActiveODPE/). [opened: arXiv HTML, first half]
  - Method: decoupled translation then orientation estimation from multi-view RGB; orientation as a Gaussian mixture with rotational symmetries considered explicitly; next view minimises predicted pose entropy using a Fisher-information approximation; stops when "the predicted entropy falls below a user-defined threshold" or at a maximum number of views.
  - Stated limitation: the NBV criterion assumes "the initial object pose has no view ambiguity, reducing uncertainty only in such cases".
  - Overlap with (b)/(c): entropy-driven NBV with a stopping rule on industrial textureless parts.
  - Difference: identity given (CAD + trained detector); explicitly does not resolve view ambiguity; RGB only.
  - Applied to: (i)/(ii) industrial bin-picking parts (ROBI), pose only.

- **Liu, Li, Wang, Sun, Zhang, Chen, Qin, Ajoudani, Wang, "ActivePose: Active 6D Object Pose Estimation and Tracking for Robotic Manipulation", arXiv:2509.11364 (2025; v2 Mar 2026).** — [arXiv](https://arxiv.org/abs/2509.11364). [opened]
  - Method: offline, render the CAD model densely and compute a per-view entropy from the weights of FoundationPose's top-N pose hypotheses; build a VLM prompt with low- and high-entropy exemplars. Online, the VLM scores the live image for ambiguity; if ambiguous, virtual views at candidate camera poses are rendered and scored by "a weighted combination of VLM ambiguity probability and FoundationPose entropy", and the camera moves to the best one. Loop repeats "until the newly acquired image yields p_amb < τ or the budget L is exhausted" (τ = 0.5, L = 3).
  - Setup and result: Franka Panda with wrist-mounted RealSense D435; three objects from the MP6D metal-parts dataset plus a peg-in-hole part; real-robot success (5 mm / 5°) 92.5% to 95.0% versus 21.8% to 57.8% for fixed-view, random-NBV, and entropy-only NBV baselines.
  - Overlap with (c): the same hardware class and the same base estimator (FoundationPose) as the cell, used for NBV to resolve pose ambiguity of symmetric, textureless metal parts, with a threshold + budget stop.
  - Difference: object identity "assumed known"; ambiguity is a per-view scalar (entropy / VLM judgement), and the paper "does not describe analyzing which model surfaces break symmetry" (reader's summary); no two-directional geometric evidence; depends on an external VLM API (response delay named as a limitation).
  - Applied to: (i)/(ii) industrial metal parts, pose only. Strongest modern limit on (c).

- **Jin, Funk, Prasad, Li, Franzius, Peters, Chalvatzaki, "SE(3)-PoseFlow: Estimating 6D Pose Distributions for Uncertainty-Aware Robotic Manipulation", arXiv:2511.01501 (2025).** — [arXiv](https://arxiv.org/abs/2511.01501). [metadata] Flow matching on SE(3) gives sample-based pose distributions; demonstrated for "active perception for disambiguating uncertain viewpoints". Pose only; learned. Applied to: (ii).

- **Cui, Liu, Han, Liu, Chen, Niu, "Imagine then Verify: Affordance-Targeted Active Perception for Task-Oriented Grasping in Cluttered Scenes" (ATAP), arXiv:2609.23504 (2026).** — [arXiv](https://arxiv.org/abs/2609.23504). [metadata]
  - Method: hypothesise the occluded geometry with a generative shape prior, predict where the task-relevant region (e.g. a handle) is under each hypothesis, and choose views that jointly optimise "expected entropy reduction over these competing hypotheses and expected affordance verification gain from real observations"; iterate until verified. Over 57% fewer NBV steps than reconstruction-based active perception.
  - Overlap with (b): the planning principle is the same: do not scan the whole object, aim the view at the region where competing hypotheses disagree, then verify with real data.
  - Difference: the region is a functional (affordance) region, hypotheses come from a shape prior, not from two library models; no identity decision.
  - Applied to: (ii) grasping.

- **Zheng, Caddeo, Jalba, IJsselsteijn, Natale, Cuijpers, "Bayesian Active Object Recognition and 6D Pose Estimation from Multimodal Contact Sensing", arXiv:2603.21410 (2026).** — [arXiv](https://arxiv.org/abs/2603.21410). [metadata]
  - Method: particle-filter belief over object class and pose from force/torque, GelSight and "free-space constraints"; "By combining contact and non-contact evidence, the framework reduces ambiguity"; next touches chosen from the belief under reachability; 11 YCB objects, Franka Panda.
  - Overlap with (a) and (b): joint class+pose belief, positive and negative (free-space) evidence, active choice of next measurement.
  - Difference: tactile, not vision; evidence is over the whole object; household objects.
  - Applied to: (ii) other modality.

### Inferences

- The loop "top-two trigger → pairwise best view → move → re-decide → stop at confidence" exists in the literature at least twice in recognisable form (Sipe and Casasent 2002 on machined parts; Safronov et al. 2021 with an eye-in-hand RealSense), and "predict what each hypothesis would show from a candidate view, pick the view that leaves least ambiguity" exists for a robot work cell since 1989 (Hutchinson and Kak). A thesis cannot claim next-best-view for identity disambiguation as a new concept.
- In all pairwise methods found, "where the two objects differ" is implicit in a feature space (aspect features, eigenspace distance, autoencoder similarity, detector confusion). None represents the difference as explicit 3D geometry on the registered models, and none uses depth-sensor visibility reasoning to score a candidate view (visible area of the difference region, incidence angle, range, occlusion by the table or the part itself, robot reachability).
- None of the pairwise methods accumulates signed geometric evidence for one model against the other across views as a likelihood ratio; they either re-classify from the best single view (Safronov) or fuse class posteriors of whole-view features (Sipe, Atanasov).
- 2025 to 2026 work (ActivePose, Yang et al., SE(3)-PoseFlow) shows active disambiguation with foundation pose estimators is a currently active topic, but it is confined to pose ambiguity with identity known.

### Gaps

- Grimson 1986 was not read in full (both repositories refused automated access); the degree to which it explicitly intersects sensing rays with the non-overlapping parts of the candidate models (which would be very close to (b) geometrically) is unconfirmed and should be checked by hand before writing the related-work section.
- Callari and Ferrie 2001 and Laporte and Arbel 2006: method details beyond the abstract not confirmed.
- Eidenberger and Scharinger, "Active perception and scene modeling by planning with probabilistic 6D object poses" (IROS 2010) and Potthast et al. (2016) are recalled from background knowledge but no source was found in this search [unverified].
- A haptic object-identification paper that selects the grasp with the highest information gain "among the remaining possible candidates in the object set" ([PMC8358325](https://pmc.ncbi.nlm.nih.gov/articles/PMC8358325)) could not be opened; citation details missing.

---

## 4. Pose ambiguity from symmetry and near-symmetry: is anything done to resolve near-symmetries with extra views?

### Takeaway

Near-symmetry ("quasi-symmetry", a small detail breaks the symmetry) is a named problem since 2019, and the mainstream response is to represent the ambiguity (multi-hypothesis outputs, pose distributions, symmetry-aware losses) rather than resolve it. Resolving it exists in three forms: learned PPF weights that favour symmetry-breaking surface (Tuzel et al. 2014, single view), passive multi-view fusion, and since 2025 active NBV (ActivePose). The notion of a "symmetry-breaking element that must be visible" is formalised in BOP-Distrib (2024), but only for ground-truth annotation.

### Cited Findings

- **Pitteri, Ramamonjisoa, Ilic, Lepetit, "On Object Symmetries and 6D Pose Estimation from Images", 3DV 2019, arXiv:1908.07640.** — [arXiv](https://arxiv.org/abs/1908.07640). [snippet + metadata] Analytic treatment of how symmetries create identical images for different poses; maps rotations to a canonical representative. Explicitly notes objects "from industrial contexts exhibit symmetries, or at least 'quasi-symmetries' when only a small detail prevents the object to have a perfect symmetry", and claims the approach helps objects for which only a detail breaks the symmetry.
  - Overlap with (c): names the problem. Difference: single RGB image, training-time normalisation, no extra views, no verification on the detail region. Applied to: (ii) T-LESS.

- **Tuzel et al., "Learning to Rank 3D Features", ECCV 2014 (section 1).** — [MERL PDF](https://merl.com/publications/docs/TR2014-078.pdf). [opened] Learned PPF weights concentrate on "the line segment that resolves rotation ambiguity"; i.e. single-view resolution of self-similarity inside the matcher when the breaking feature is visible. No verification test, no extra views. Applied to: (i)-adjacent bin picking.

- **Manhardt, Arroyo, Rupprecht, Busam, Birdal, Navab, Tombari, "Explaining the Ambiguity of Object Detection and 6D Pose From Visual Data", ICCV 2019, arXiv:1812.00287.** — [arXiv](https://arxiv.org/abs/1812.00287). [metadata + snippet] The network predicts multiple 6D hypotheses per instance to capture the distribution caused by symmetries and (self-)occlusion; when the view is unambiguous the hypotheses collapse, and the spread serves as a confidence measure.
  - Overlap with (c): detects that a view is ambiguous (a trigger). Difference: does not resolve it; no view planning. Applied to: (ii).

- **Hodan, Barath, Matas, "EPOS: Estimating 6D Pose of Objects with Symmetries", CVPR 2020, arXiv:2004.00605.** — [arXiv](https://arxiv.org/abs/2004.00605). [metadata] Surface fragments allow "handling symmetries in a systematic manner", including "global or partial symmetries"; many-to-many 2D-3D correspondences + PnP-RANSAC. Represents ambiguity; single view. Applied to: (ii).

- **Haugaard and Buch, "SurfEmb: Dense and Continuous Correspondence Distributions for Object Pose Estimation with Learnt Surface Embeddings", arXiv:2111.13489 (CVPR 2022, venue unverified); Murphy, Esteves, Jampani, Ramalingam, Makadia, "Implicit-PDF: Non-Parametric Representation of Probability Distributions on the Rotation Manifold", arXiv:2106.05965 (ICML 2021, venue unverified); Deng, Bui, Navab, Guibas, Ilic, Birdal, "Deep Bingham Networks: Dealing with Uncertainty and Ambiguity in Pose Estimation", arXiv:2012.11002.** — [SurfEmb](https://arxiv.org/abs/2111.13489), [Implicit-PDF](https://arxiv.org/abs/2106.05965), [DBN](https://arxiv.org/abs/2012.11002). [metadata] Learned correspondence or rotation distributions that are multi-modal under symmetry; DBN "report[s] a family of poses which capture the nature of the solution space". Represent, not resolve. Applied to: (ii).

- **Deng, Mousavian, Xiang, Xia, Bretl, Fox, "PoseRBPF: A Rao-Blackwellized Particle Filter for 6D Object Pose Tracking", RSS 2019, arXiv:1905.09304.** — [arXiv](https://arxiv.org/abs/1905.09304). [metadata] Maintains a full rotation distribution over time, so symmetric ambiguity is carried through tracking and can sharpen as views change (behaviour under symmetry recalled, not re-read). Passive. Applied to: (ii).

- **Haugaard, Hagelskjær, Iversen, "SpyroPose: SE(3) Pyramids for Object Pose Distribution Estimation", ICCV Workshops 2023 (R6D), arXiv:2303.05308.** — [arXiv](https://arxiv.org/abs/2303.05308). [metadata + snippet] Pose distributions on a hierarchical SE(3) grid; multi-view extension where "the unnormalized log likelihoods are simply averaged across views"; evaluated on T-LESS with up to four views.
  - Overlap with (c): fusing per-view pose likelihoods across views is the statistical core of resolving a near-symmetry with extra views. Difference: views are given, not planned; learned per object. Applied to: (ii).

- **Haugaard and Iversen, "Multi-view object pose estimation from correspondence distributions and epipolar geometry", ICRA 2023, arXiv:2210.00924.** — [arXiv](https://arxiv.org/abs/2210.00924). [metadata] Aggregates learned 2D-3D correspondence distributions (which respect symmetry) from several views; "reduces pose estimation errors by 80-91% compared to the best single-view method" on T-LESS with four views. Passive multi-view. Applied to: (ii).

- **Labbé et al., CosyPose (ECCV 2020, above); Duffhauss, Koch, Ziesche, Vien, Neumann, "SyMFM6D: Symmetry-aware Multi-directional Fusion for Multi-View 6D Object Pose Estimation", RA-L 2023, arXiv:2307.00306; Merrill et al., "Symmetry and Uncertainty-Aware Object SLAM for 6DoF Object Pose Estimation", CVPR 2022, arXiv:2205.01823.** — [CosyPose](https://arxiv.org/abs/2008.08465), [SyMFM6D](https://arxiv.org/abs/2307.00306), [Merrill](https://arxiv.org/abs/2205.01823). [metadata] Multi-view methods that explicitly handle object symmetries when matching hypotheses across views (CosyPose), in keypoint training (SyMFM6D), or by using the SLAM camera pose as a prior for keypoints on symmetric objects (Merrill). Passive; treat symmetry as something to be tolerated consistently rather than a hypothesis pair to be tested. Applied to: (ii).

- **Meden, Brazi, Mayran de Chamisso, Bourgeois, Lepetit, "BOP-Distrib: Revisiting 6D Pose Estimation Benchmarks for Better Evaluation under Visual Ambiguities", arXiv:2408.17297 (2024).** — [arXiv](https://arxiv.org/abs/2408.17297). [opened: HTML v2]
  - Method: per-image ground-truth pose distributions. Offline, each model vertex gets an "elementary symmetry pattern" (which candidate symmetry transforms leave it in place within 1 mm). Per image, visible surface points are found by Z-buffering with the ground-truth pose, and a symmetry candidate survives only if the visible points do not contradict it by more than τ points; τ is the "minimum size (expressed in number of 3D points) of the symmetry-breaking elements", set to 28 points at 0.5 mm sampling, about 2.5 x 2.5 mm.
  - Stated limitation: visibility analysis is purely geometric and does not model "sensor resolution, sensor noise, field of view, or motion blur".
  - Overlap with (a) and (c): this is the closest formalisation found of "the two hypotheses differ only on a small surface region, and the decision depends on whether that region is visible in this view, above a minimum size". It is the self-symmetry analogue of the inter-model difference region.
  - Difference: used to annotate benchmark ground truth given the true pose; not a runtime verifier, not used for identity between two models, no measured-versus-expected evidence, no view planning. The abstract's motivation matches (c) closely: ambiguity arises "when occlusions of symmetry-breaking elements happen, depending on the viewpoint".
  - Applied to: (ii) benchmark annotation (T-LESS).
  - Follow-ups: "BOP-Distrib++: Local Symmetry Discovery for 6D Pose Benchmarking Under Visual Ambiguities" ([Research Square preprint](https://www.researchsquare.com/article/rs-10935425/v1), [snippet]) derives local symmetries from the mesh; Brazi et al., "Corr2Distrib" ([arXiv:2505.02501](https://arxiv.org/abs/2505.02501), 2025) and Jung et al., "X-Net: Generative Dense Correspondences for Ambiguity-Aware 6D Object Pose Distributions" ([arXiv:2612.05910](https://arxiv.org/abs/2612.05910), Dec 2026) estimate pose distributions and are evaluated on BOP-Distrib; X-Net notes that single-hypothesis estimators "commit to one pose when key features are unobservable".

- **Sipe and Casasent 2002 (section 3).** — [PDF](https://www.cse.buffalo.edu/courses/cse668/peter/readings/Sipe_2003.pdf). [opened] Stores a best view per object for pose estimation and moves there when pose uncertainty is high; reports a socket whose front/back distinguishing features are "subtle, resulting in significant 180° ambiguity ... even at the best viewpoints". Early active resolution of near-symmetry, in 2D.

- **Atanasov et al. 2014 (section 3).** — [arXiv](https://arxiv.org/abs/1309.5401). [opened] Main experiment plans views to decide among discrete yaw hypotheses of one object with a depth camera; active resolution of orientation ambiguity as hypothesis testing.

- **ActivePose 2025, Yang et al. 2025, SE(3)-PoseFlow 2025 (section 3).** Active NBV for pose ambiguity; ActivePose directly targets symmetric textureless metal parts with FoundationPose and a wrist D435.

- **Kriegler, Beleznai, Gelautz, "Towards Symmetry-sensitive Pose Estimation: A Rotation Representation for Symmetric Object Classes", IJCV 134, 212 (2026), arXiv:2604.18208.** — [arXiv](https://arxiv.org/abs/2604.18208). [metadata only] Recent representation-side work; not read.

### Inferences

- A pipe registered end-for-end is, formally, a two-hypothesis test between a model and a rigidly transformed copy of itself. BOP-Distrib's per-vertex symmetry patterns already define "the surface that distinguishes pose T from pose T∘S"; the candidate idea (c) amounts to turning that annotation tool into a runtime verifier with measured evidence and a view planner. That reframing (identity ambiguity and near-symmetry as one pairwise difference-region test on registered meshes) was not found stated anywhere, although Atanasov et al. already place class and orientation in one discrete hypothesis set.
- ActivePose shows the application-level result (active views fix FoundationPose on symmetric metal parts) already exists, so a thesis claim for (c) must rest on the mechanism (explicit symmetry-breaking geometry, geometric evidence, no VLM, shared with identity disambiguation) rather than on "first to use NBV for symmetric industrial parts".
- BOP-Distrib's stated limitation (no sensor noise/resolution model in deciding whether a disambiguating element is observable) is an opening: a consumer depth camera at 0.3 to 0.5 m is unlikely to resolve a 2.5 mm element (sensor figure not sourced here), so a sensor-aware minimum observable difference size is a concrete, checkable contribution.

### Gaps

- No source found that actively plans views specifically toward a computed symmetry-breaking surface patch. The absence is from ~8 targeted queries, not an exhaustive review.
- Whether FoundationPose's own hypothesis ranking is stable under near-symmetry was only seen through ActivePose's baseline numbers (fixed-view success 21.8% to 60%), not from the FoundationPose paper.

---

## 5. CAD model differencing / change detection between two similar models, used for recognition or inspection

### Takeaway

Model differencing exists in CAD/PLM (feature-level difference identification, key-point matching), in shape retrieval (distinctive regions), and in mapping/inspection (ray-cast free-space change detection), but no work found connects model-to-model differencing to object identity verification or to view planning.

### Cited Findings

- **Shilane and Funkhouser, "Distinctive Regions of 3D Surfaces", ACM Transactions on Graphics 26(2), Article 7, 2007, DOI 10.1145/1243980.1243981.** — [PDF](https://gfx.cs.princeton.edu/pubs/Shilane_2007_DRO/distinctive.pdf). [opened: abstract and introduction]
  - Method: "we select regions that distinguish a shape from objects of a different type"; "Distinctive regions of a surface have shape consistent with objects of the same type and different from objects of other types", measured by running a shape-based search with each region as the query into a database. Extended in Shilane's dissertation "Shape Distinction for 3D Object Retrieval" (Princeton TR-817-08) and "Selecting Distinctive 3D Shape Descriptors for Similarity Retrieval" (SMI 2006).
  - Overlap with (a): a database-relative, per-region measure of discriminative power on a 3D surface; the conceptual ancestor of a "difference map" over a part library.
  - Difference: class-level retrieval with local descriptors on complete meshes; not pairwise geometric differencing of two registered near-identical instances; no sensor visibility, no free space.
  - Applied to: (ii) shape retrieval / graphics.

- **Ghaffarishahri, thesis on CAD model difference identification for aerospace sheet-metal parts, École de technologie supérieure (Montréal).** — [PDF](https://espace.etsmtl.ca/id/eprint/3201/1/GHAFFARISHAHRI_Seyedmorteza.pdf). [snippet; exact title/year not confirmed] Represents the differences between two CAD models through engineering features after automated feature recognition on B-rep models; motivated by information reuse in product lifecycle processes. Differencing for PLM, not perception. Applied to: (ii).

- **US Patent 12118278, "Difference analysis method for 3D CAD models based on key-point matching".** — [PDF](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12118278). [snippet] Matches nodes/links on NURBS representations, rigidly aligns, and scores similarity by an average matching distance. CAD-to-CAD comparison. Applied to: (ii).

- **"Accurate Instance-Level CAD Model Retrieval in a Large-Scale Database", arXiv:2207.01339.** — [arXiv](https://arxiv.org/abs/2207.01339). [snippet; authors/venue not confirmed] Learned features narrow the search to the right semantic class, then a modified Chamfer distance, more robust to outliers, compares the partial scan with candidate CAD models to find the closest instance. Overlap with (a): geometric re-ranking of near-neighbour CAD candidates against a partial scan. Difference: whole-surface distance; no difference-region restriction; no views. Applied to: (ii) scan-to-CAD retrieval.

- **"Automatic Inspection of Aeronautical Mechanical Assemblies by Matching the 3D CAD Model and Real 2D Images", Journal of Imaging 5(10):81, 2019.** — [MDPI](https://www.mdpi.com/2313-433X/5/10/81). [snippet; authors not confirmed] Chooses the inspection viewpoint by rendering the CAD model and selecting the view showing the most pixels of the element to be inspected, then checks conformity against the CAD. Overlap with (b): view utility = visible amount of a designated model region. Difference: the region is given by the inspection task, not computed as a model difference; identity is known. Applied to: (i)-adjacent (assembly inspection).

- **Inspection view planning in general.** Staderini, "Integrated Planning and Optimization Framework for Robotic Visual Inspection", TU Wien, 2026 ([PDF](https://repositum.tuwien.at/bitstream/20.500.12708/226537/1/Staderini%20Vanessa%20-%202026%20-%20Integrated%20Planning%20and%20Optimization%20Framework%20for...pdf), [snippet]) and "Viewpoint Generation using Feature-Based Constrained Spaces for Robot Vision Systems" ([arXiv:2306.06969](https://arxiv.org/abs/2306.06969), [snippet]) generate candidate viewpoints from CAD surface features under field-of-view, depth-of-field, incidence-angle and reachability constraints. Provide the sensor-constraint machinery (b) needs. Applied to: (i)-adjacent (inspection).

- **Ray-cast free-space change detection (mapping).** Schauer and Nüchter use ray traversal through a voxel grid to find change where one scan observes as free a volume another scan observes as occupied, and state that apparent change created by occlusion is suppressed ([PDF](https://robotik.informatik.uni-wuerzburg.de/telematics/download/icca2017.pdf), [snippet; exact title not confirmed]); Gehrung et al., ISPRS Annals IV-2, 2018, p. 97 ([ISPRS](https://isprs-annals.copernicus.org/articles/IV-2/97/2018/), [snippet; title not confirmed]) use an octree so that "free and occupied space" and "unseen areas" are all represented; a stereo V-SLAM change-detection benchmark ([arXiv:2207.00246](https://arxiv.org/abs/2207.00246), [snippet]) casts free-space rays for empty depth pixels.
  - Overlap with (a): the exact three-state logic the "should have been seen but was not" term needs (occupied / free / unknown), with occlusion not counted as contradiction.
  - Difference: scan-versus-scan of environments; never model-versus-model for identity.
  - Applied to: (ii) mapping.

### Inferences

- "Difference between two models" appears as an explicit object in CAD/PLM and in benchmark annotation (BOP-Distrib), and "designated region visibility" appears in inspection planning, but the chain model differencing → verification evidence → view utility was not found assembled anywhere.
- For scanned meshes (as opposed to clean CAD), the difference region must be computed with a tolerance that absorbs scan noise and registration error between the two models; none of the differencing works found address scan-to-scan model differencing for a recognition library. That robustness question is thesis-relevant and apparently open.

### Gaps

- Dedicated CAD-comparison literature (e.g. feature-based model comparison surveys in CAD journals) was sampled only lightly; the claim here is "no link to recognition found", not "no differencing methods exist".
- Assembly-state / missing-part verification by comparing a scan with CAD (a neighbouring inspection topic) was not searched in depth.

---

## 6. State of the art 2022 to 2026 (foundation-model era) on distinguishing similar unseen objects; do BOP reports discuss failure on similar objects?

### Takeaway

The BOP 2023 and 2024 reports do not discuss confusion between similar objects at all; they identify 2D detection/identification of unseen objects as the main bottleneck in aggregate. Identity in foundation-era pipelines is decided by whole-object descriptor similarity (CNOS, SAM-6D, MUSE, NIDS-Net) and pose estimators (MegaPose, FoundationPose, GigaPose, FoundPose, FreeZe) take the model identity as given, so near-identical library models are a blind spot that is acknowledged only anecdotally.

### Cited Findings

- **Hodan, Sundermeyer, Labbé, Nguyen, Wang, Brachmann, Drost, Lepetit, Rother, Matas, "BOP Challenge 2023 on Detection, Segmentation and Pose Estimation of Seen and Unseen Rigid Objects", arXiv:2403.09799 (2024).** — [arXiv](https://arxiv.org/abs/2403.09799). [opened: HTML v2] No discussion of similar-looking objects, object confusion or identity ambiguity was found; the explicit failure mode mentioned is heavy occlusion (GenFlow "tends to fail on challenging cases with heavy object occlusion"). Best unseen-object 6D localisation 67.4 AR (GenFlow-MultiHypo16) versus 85.6 AR for seen objects (GPose2023); best unseen-object 2D detection 42.8 AP (CNOS-FastSAM) versus 79.8 AP for seen objects (GDet2023). Symmetry transformations are not available for the objects used to train unseen-object methods.

- **Nguyen, Tyree, Guo, Hodan, et al., "BOP Challenge 2024 on Model-Based and Model-Free 6D Object Pose Estimation", arXiv:2504.02812 (2025).** — [arXiv](https://arxiv.org/abs/2504.02812). [opened: HTML v2] Similar-looking objects, identity confusion and distractors are not discussed. States that "the 2D detection stage is consequently the main bottleneck of existing pipelines"; best unseen 2D detection is MUSE at 52.0 AP on BOP-Classic-Core, "still -35% behind the best method for seen objects"; MUSE "introduces a novel similarity metric that leverages both class and patch tokens, whereas CNOS only uses class tokens". Best unseen 6D localisation: FreeZeV2.1, 82.1 AR. The report motivates 3D-model-based methods as "relevant for warehouse or factory settings where 3D models of target objects are typically available".

- **BOP Challenge 2025.** — [challenge page](https://bop.felk.cvut.cz/challenges/), [BOP-Industrial leaderboard](https://bop.felk.cvut.cz/leaderboards/pose-detection-bop24/bop-industrial/). [snippet] Adds BOP-Industrial datasets (XYZ-IBD, ITODD-MV, IPD) on which "single-view and multi-view methods are both evaluated"; associated with the OpenCV Perception Challenge for Bin-picking. Leaderboard snapshot: top seen-object entries around 0.84 AP are multi-view methods. No official 2025 report was found.

- **Nguyen, Groueix, Ponimatkin, Lepetit, Hodan, CNOS (ICCV 2023 R6D Workshop).** — [arXiv](https://arxiv.org/abs/2307.11067). [metadata] "By matching proposals with reference descriptors created from CAD models, we achieve precise object ID assignment". Identity = nearest DINOv2 descriptor.

- **Lin, Liu, Lu, Jia, SAM-6D (CVPR 2024).** — [arXiv](https://arxiv.org/abs/2311.15707), [CVF PDF](https://openaccess.thecvf.com/content/CVPR2024/papers/Lin_SAM-6D_Segment_Anything_Model_Meets_Zero-Shot_6D_Object_Pose_Estimation_CVPR_2024_paper.pdf). [metadata + snippet] Proposals are kept through "object matching scores in terms of semantics, appearance and geometry"; the appearance score is described as distinguishing objects that are semantically similar but differ in appearance; the geometric term is a coarse size/shape consistency (exact form unverified). Closest foundation-era nod to the problem; whole-object scores.

- **Lu, Jaykumar P, Guo, Ruozzi, Xiang, "Adapting Pre-Trained Vision Models for Novel Instance Detection and Segmentation" (NIDS-Net), arXiv:2405.17859.** — [arXiv](https://arxiv.org/abs/2405.17859). [metadata] Stronger proposals and adapted embeddings for instance identification; whole-object embedding similarity.

- **"Training-free detection and 6D pose estimation of unseen surgical instruments", International Journal of Computer Assisted Radiology and Surgery, 2026, DOI 10.1007/s11548-026-03598-z.** — [Springer](https://link.springer.com/article/10.1007/s11548-026-03598-z). [snippet; authors not confirmed] Using a CNOS-style pipeline, the model "remains confused by other objects that share weak similarities with the target instrument, such as other instruments"; "As these false positives are often consistent across views, they pass the multi-view verification."
  - Relevance: independent evidence that (1) foundation-descriptor identity confuses similar objects and (2) naive multi-view voting does not fix it because the error is consistent across views. This matches a consistently wrong classifier on look-alikes and supports the argument that views must be chosen to expose the difference, not merely multiplied.

- **Hu, Xu, Huang, Yu, Ilic, Busam, "BioDet: Boosting Industrial Object Detection with Image Preprocessing Strategies", ICCV 2025 R6D Workshop, arXiv:2510.21000.** — [arXiv](https://arxiv.org/abs/2510.21000). [metadata + snippet] Industrial unseen-object detection; analysis that CNOS-style pipelines are dominated by the proposal stage.

- **Pose estimators that take identity as given.** MegaPose ([arXiv:2212.06870](https://arxiv.org/abs/2212.06870), CoRL 2022), FoundationPose ([arXiv:2312.08344](https://arxiv.org/abs/2312.08344), CVPR 2024), GigaPose (Nguyen, Groueix, Salzmann, Lepetit, CVPR 2024, [arXiv:2311.14155](https://arxiv.org/abs/2311.14155)), FoundPose (Örnek, Labbé, Tekin, Ma, Keskin, Forster, Hodan, [arXiv:2311.18809](https://arxiv.org/abs/2311.18809); ECCV 2024, venue unverified), FreeZe (Caraffa, Boscaini, Hamza, Poiesi, ECCV 2024, [arXiv:2312.00947](https://arxiv.org/abs/2312.00947)). [metadata] Abstracts of MegaPose and FoundationPose state the CAD model of the observed object is an input.

- **Surveys.** Liu et al., "Deep Learning-Based Object Pose Estimation: A Comprehensive Survey", IJCV 2026, [arXiv:2405.07801](https://arxiv.org/abs/2405.07801); Sahin, Garcia-Hernando, Sock, Kim, "A Review on Object Pose Recovery: from 3D Bounding Box Detectors to Full 6D Pose Estimators", Image and Vision Computing, [arXiv:2001.10609](https://arxiv.org/abs/2001.10609); Hodan, "Pose Estimation of Specific Rigid Objects" (PhD thesis, 2021), [arXiv:2112.15075](https://arxiv.org/abs/2112.15075). [metadata only; not searched for look-alike discussion]

### Inferences

- BOP's protocol and reports measure aggregate detection/pose accuracy; the specific failure "right pose, wrong one of two near-identical models" is not isolated by any reported metric found. A small, reproducible look-alike benchmark (pairs with a controlled difference size, per-view visibility of the difference) would itself be a defensible thesis contribution, in the way Safronov et al. had to build their own pairs because "existing datasets do not contain pairs of objects with substantial ambiguity".
- A pipeline that decides identity by geometric PPF classification after segmentation differs from the BOP unseen-object pipeline in where identity is decided (DINOv2 descriptor matching there); both decide on whole-object similarity, so the same blind spot applies and a pairwise difference-region verifier would be estimator-agnostic.

### Gaps

- No official BOP 2025 report was found; whether it discusses similar industrial parts is unknown.
- Leaderboard per-object results (e.g. T-LESS objects known to be near-duplicates) were not analysed.
- No paper was found that feeds two candidate CAD models to FoundationPose/MegaPose and compares their scores; absence of evidence only.

---

## Gaps a thesis could claim

Each statement is worded to be defensible against the closest prior work listed. "Not found" means not found in this search (about 50 queries and reads); wording such as "to the best of our knowledge" is advisable. Four older papers that bear directly on claims 1 and 3 could not be read in full (Papazov and Burschka 2010, Grimson 1986, Callari and Ferrie 2001, Laporte and Arbel 2006) and should be read by hand first.

1. **Pairwise difference-region verification (idea a).** Claim: a verification step that, for two competing registered models, precomputes the surface belonging to one model but not the other (within a tolerance) and decides identity from evidence gathered only there, combining (i) measured points explained by one model and not the other and (ii) expected-but-unobserved difference surface that the current view had line of sight to.
   - Limits: two-directional whole-surface evidence is old (Papazov and Burschka 2010; Aldoma et al. 2012/2013; PERCH 2016); learned discriminative weighting of PPF model features exists and already targets self-similarity (Tuzel et al. 2014), but only against other poses of the same model; per-vertex "symmetry-breaking element" visibility exists for benchmark annotation (BOP-Distrib 2024); database-relative distinctive regions exist in shape retrieval (Shilane and Funkhouser 2007).
   - What remains new: the restriction to the pairwise geometric difference of two library models, used at runtime as a likelihood-ratio-style test with free-space evidence. Category: existing algorithm (GHV-style two-sided verification) improved with an idea from other domains (model differencing, change detection).

2. **Sensor-aware observability of the difference (supports a and c).** Claim: a rule for whether a difference region is decidable from a given view with a consumer depth camera, i.e. minimum visible difference area and depth offset relative to the sensor's noise at that range and incidence angle, and relative to registration uncertainty.
   - Limits: BOP-Distrib fixes a purely geometric threshold (28 points, about 2.5 x 2.5 mm) and names the lack of a sensor model as a limitation; inspection view planners model field of view, depth of field and incidence angle for coverage, not for discrimination.
   - What remains new: tying the decision threshold to measured depth noise and scan/registration error for scanned (not CAD) models.

3. **Difference-region-driven next-best-view for identity (idea b).** Claim: next-view selection whose utility is the expected decisive evidence on the explicit 3D difference region (visible area, incidence, range, self-occlusion and table occlusion, reachability of a wrist camera), rather than an appearance-space separation or a generic entropy.
   - Limits (strong): Sipe and Casasent 2002 (offline pairwise best-view matrix, top-two trigger, machined parts, up to three observations); Safronov et al. 2021 (pairwise ambiguity ranking from scanned models, eye-in-hand RealSense, threshold stop, about 91%); Hutchinson and Kak 1989 (per-hypothesis prediction of what a view would observe, minimax ambiguity, robot work cell); Grimson 1986 (optimal sensing positions to disambiguate objects in known poses); Laporte and Arbel 2006 (pairwise discriminant view utility); Atanasov et al. 2014 (active hypothesis testing over class and orientation with a depth camera and a stopping time).
   - What must NOT be claimed: "first next-best-view for telling similar objects apart", "first pairwise view selection", "first in an industrial setting or robot cell".
   - What remains new: the geometric, training-free utility on depth data for texture-less parts whose only difference is shape (cut end, arc length), where appearance-embedding methods such as Safronov's have nothing to key on; and accumulation of geometric evidence across views instead of single-best-view classification.

4. **Stopping rule as a sequential test (idea b).** Claim: accumulate signed evidence across views and stop when a likelihood-ratio bound is crossed or when no reachable view exposes more of the difference region (then report "undecidable" rather than guess).
   - Limits: confidence-threshold stops are standard (Sipe and Casasent; Safronov; ActivePose τ and budget L; Yang et al. entropy threshold); an explicit stopping time inside active hypothesis testing is in Atanasov et al. 2014, built on Chernoff 1959 and Naghshvar and Javidi 2013.
   - What remains new: only the specific combination (sequential ratio on difference-region evidence with an explicit "undecidable from reachable views" outcome). This is a modest claim; present it as design, not as a main contribution.

5. **One mechanism for identity ambiguity and near-symmetry (idea c).** Claim: treating a part's near-symmetric alternative pose (pipe end-for-end) as a second "model" (the same mesh under the symmetry transform), so the same difference-region evidence and view planning resolve both identity and flip ambiguity.
   - Limits: quasi-symmetry is named (Pitteri et al. 2019); PPF weights that favour symmetry-breaking surface are learned in Tuzel et al. 2014; visibility of symmetry-breaking elements is formalised for annotation (BOP-Distrib 2024); active NBV already resolves pose ambiguity for symmetric metal parts with FoundationPose and a wrist D435 (ActivePose 2025), and earlier in 2D (Sipe and Casasent 2002); Atanasov et al. put class and orientation in one hypothesis set and plan views to decide yaw.
   - What remains new: the unification through an explicit geometric difference region and geometric evidence on registered meshes, without a VLM or per-object training, and the runtime use of symmetry-breaking surface for verification and for aiming the camera.

6. **Application gap: welding/tack cell with a library of near-identical tube and arc parts.** Claim: no published welding-cell perception pipeline was found that disambiguates near-identical library parts before seam extraction; the welding literature found assumes the workpiece or classifies coarse joint/workpiece types.
   - Limits: industrial look-alike identification exists outside welding (Sipe and Casasent 2002; CALIPER 2026; MVIP 2025; SIP-17 2023). The absence in welding rests on two queries and should be re-checked in welding-specific venues before being written as a claim.

7. **Evaluation gap: a look-alike benchmark.** Claim: no benchmark found isolates "right pose, wrong near-identical model" or reports accuracy as a function of the visible size of the difference; BOP 2023/2024 reports do not discuss the failure. Safronov et al. built their own pairs for the same reason. A small real set (pairs such as box tube with/without cut end, 150° versus 170° arcs, with per-view difference visibility) plus baselines (whole-surface two-sided score, FoundationPose score comparison between candidates, naive multi-view voting, metric-size cue as in CALIPER, Tuzel-style weighted voting) would be a defensible contribution.
   - Limits: T-LESS contains mutually similar objects; BOP-Distrib provides per-image symmetry ground truth.

8. **Evidence that "more views" is not enough without choosing them.** Supporting observation rather than a claim: the surgical-instrument study reports look-alike false positives that are "consistent across views" and "pass the multi-view verification"; ActivePose's random-NBV and entropy-only NBV baselines reach only about 48% to 58% on ambiguous metal parts. These back the design argument for views aimed at the difference region.

## Ideas worth borrowing from other domains

1. **Sequential design of experiments / active hypothesis testing (statistics).** Chernoff, "Sequential design of experiments", Annals of Mathematical Statistics 30(3):755-770, 1959, and Naghshvar and Javidi, "Active sequential hypothesis testing", Annals of Statistics 41(6), 2013 ([Project Euclid](https://projecteuclid.org/journals/annals-of-statistics/volume-41/issue-6/Active-sequential-hypothesis-testing/10.1214/13-AOS1144.pdf), [arXiv:1203.4626](https://arxiv.org/abs/1203.4626v4)). Choose the next experiment that best separates the current leading hypothesis from its nearest rival, and stop by a likelihood-ratio threshold with controlled error. Already imported to active object recognition by Atanasov et al. 2014; borrowing it for a two-mesh difference-region test gives the stopping rule a principled form.

2. **Per-vertex symmetry patterns and minimum disambiguating element size (benchmark annotation).** BOP-Distrib ([arXiv:2408.17297](https://arxiv.org/abs/2408.17297)): precompute for each surface point which alternative hypotheses it is compatible with, then intersect over the visible points with a soft threshold. Generalise "alternative hypothesis" from a symmetry transform of one model to a second library model in its registered pose; replace the fixed 2.5 mm threshold with a sensor-noise-dependent one.

3. **Three-state free-space reasoning (mapping / change detection).** Ray-cast change detection that separates occupied, observed-free and unseen space and suppresses occlusion-induced change ([Schauer and Nüchter](https://robotik.informatik.uni-wuerzburg.de/telematics/download/icca2017.pdf); [Gehrung et al. 2018](https://isprs-annals.copernicus.org/articles/IV-2/97/2018/)). Needed so that "model surface that should have been seen but was not" is counted only where the ray actually passed through, and missing depth (holes on shiny metal) is treated as unknown rather than as evidence.

4. **Explicit occlusion-aware depth likelihoods (probabilistic tracking / inverse graphics).** Wüthrich et al. ([arXiv:1505.00241](https://arxiv.org/abs/1505.00241)), 3DP3 ([arXiv:2111.00312](https://arxiv.org/abs/2111.00312)), 3DNEL ([arXiv:2302.03744](https://arxiv.org/abs/2302.03744)). Replace the product of two fractions with a per-pixel likelihood under each model; the log-likelihood ratio summed over difference-region pixels is the natural decision statistic and plugs directly into idea 1.

5. **Distinctive regions relative to a database (shape retrieval).** Shilane and Funkhouser 2007 ([PDF](https://gfx.cs.princeton.edu/pubs/Shilane_2007_DRO/distinctive.pdf)). Compute offline, for the whole part library, a per-model map of which surface is shared with which other model; this yields the confusable groups automatically (Safronov et al. name such clustering as future work) and tells in advance which pairs can never be separated by geometry at the sensor's resolution.

6. **Max-margin feature weights trained against the look-alike (PPF literature itself).** Tuzel et al. 2014 ([MERL PDF](https://merl.com/publications/docs/TR2014-078.pdf)) constrain the true pose to out-vote other poses of the same model. Adding constraints "the true model must out-vote its look-alike model at the registered pose" is a small, well-defined extension of an existing PPF algorithm, and its learned weights could be compared with (or initialised from) the geometric difference region.

7. **Offline pairwise best-view table (classical active vision).** Sipe and Casasent 2002 ([PDF](https://www.cse.buffalo.edu/courses/cse668/peter/readings/Sipe_2003.pdf)). Precompute, per confusable pair and per stable resting pose, the object-relative views that best expose the difference; online only transform them by the current pose estimate and filter by reachability. Keeps runtime planning cheap for a library of about 25 parts.

8. **Minimax ambiguity and aspect grouping (robot work-cell sensor planning).** Hutchinson and Kak 1989 ([PDF](https://faculty.cc.gatech.edu/~seth/ResPages/pdfs/HutKak89.pdf)). Choose the sensing action that minimises the worst-case remaining ambiguity instead of the expected one, which is the conservative choice when a wrong part identity leads to a wrong weld; group equivalent views by aspect to shrink the candidate set.

9. **Margin-conditioned use of a secondary cue, and metric size as that cue (industrial part recognition).** CALIPER 2026 ([arXiv:2609.17820](https://arxiv.org/abs/2609.17820)). Invoke the expensive disambiguation only when the top-two margin is small; and note that for pairs differing in extent (arc length 150° versus 170°, tube length) a direct metric measurement from depth along the part's axis is a cheap, strong difference-region cue.

10. **Aim the view at the region where hypotheses disagree, then verify (task-oriented grasping).** ATAP 2026 ([arXiv:2609.23504](https://arxiv.org/abs/2609.23504)): joint objective of expected entropy reduction over competing hypotheses and expected verification gain on the target region, with over 57% fewer views than reconstruct-everything planning. Same objective structure with "affordance region" replaced by "difference region".

11. **Inspection view planning constraints (metrology / inspection).** CAD-feature-based viewpoint generation with field-of-view, depth-of-field, incidence-angle and reachability constraints ([arXiv:2306.06969](https://arxiv.org/abs/2306.06969); [J. Imaging 2019](https://www.mdpi.com/2313-433X/5/10/81), which picks the view showing the most pixels of the element to inspect). Supplies the feasibility filter and a simple baseline utility (visible pixels of the difference region).

12. **Free-space (non-contact) evidence in tactile recognition (haptics).** Zheng et al. 2026 ([arXiv:2603.21410](https://arxiv.org/abs/2603.21410)): a joint class-and-pose particle belief updated by contact and by "free-space constraints", with next-touch selection from the belief. The same belief structure applies to depth views; Murali, Dahiya, Kaboli ([arXiv:2205.04697](https://arxiv.org/abs/2205.04697)) compare information-gain criteria (KL, Rényi, Wasserstein) for next-measurement selection and, per the search summary, find similar performance across criteria, which suggests the choice of criterion matters less than the observation model.

13. **Physical plausibility as identity evidence (scene-level pose verification).** VeREFINE ([arXiv:1909.05730](https://arxiv.org/abs/1909.05730)) and physics-aware search ([arXiv:1710.08577](https://arxiv.org/abs/1710.08577)). When two candidates differ at the supporting end (square versus mitred cut), only one registered model rests stably on the table plane without penetration or a gap; table contact is free extra evidence located exactly at the difference region.

14. **Visibility-aware discrepancy metric (benchmark evaluation).** The BOP Visible Surface Discrepancy idea of comparing only what is visible in rendered and observed depth ([BOP, arXiv:1808.08319](https://arxiv.org/abs/1808.08319); metric details recalled, not re-read [unverified]). A VSD-style comparison masked to the difference region is a ready-made implementation pattern for idea (a) in depth-image space.

15. **Pairwise comparison in fine-grained visual classification (computer vision).** Methods that learn to look at a pair of confusable classes together and attend to the contrastive cues (e.g. attentive pairwise interaction networks) are recalled from background knowledge [unverified, no source opened]. They would be the learned counterpart to geometric differencing and a possible comparison baseline or future-work direction.
