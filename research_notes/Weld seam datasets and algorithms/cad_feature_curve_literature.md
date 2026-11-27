# CAD / geometry-processing literature on feature curves, primitive intersection and assembly joints (as a mirror of weld-seam extraction)

Research date: 2026-11-27. Scope: datasets and algorithms OUTSIDE the robotic-welding literature that solve the same geometric problem as weld-seam extraction.

Verification legend used on every entry:
- **[V]** = the primary page (paper, repo, dataset page or official docs) was opened in this session and the stated facts were read from it.
- **[S]** = existence, title and URL confirmed through search-result listings only; details come from the search summary and were not read on the primary page.
- **[M]** = stated from background knowledge, not confirmed in this session. Treat as a lead, not a citation.

Recurring terms: "sharp flag" = the per-curve boolean in ABC feature files. "Intra-part crease" = an edge between two faces of the same solid. "Inter-part boundary" = a curve where exterior faces of two different solids meet (what WeldSet calls a seam).

---

## A1. ABC dataset: what it provides, size, licence, download, derived benchmarks

### Takeaway
ABC is about one million Onshape CAD models with exact B-rep curves and patches, a per-curve `sharp` boolean and analytic normals/curvature; nothing in it is human-annotated, and it ships no sharp-feature benchmark of its own. Every derived edge benchmark (PIE-NET, PCEDNet-ABC, DEF-Sim, NerVE, ABC-NEF, ABCParts, PI3DETR) labels the intra-part crease, so plate rims are positives and inter-part seams have no label at all.

### Cited Findings
- **ABC: A Big CAD Model Dataset for Geometric Deep Learning** — Koch, Matveev, Jiang, Williams, Artemov, Burnaev, Alexa, Zorin, Panozzo; CVPR 2019; arXiv 1812.06216. [V] About one million models gathered from Onshape's public collection; "each model is a collection of explicitly parametrized curves and surfaces". — [CVF](https://openaccess.thecvf.com/content_CVPR_2019/html/Koch_ABC_A_Big_CAD_Model_Dataset_for_Geometric_Deep_Learning_CVPR_2019_paper.html), [arXiv/ar5iv](https://ar5iv.labs.arxiv.org/html/1812.06216)
- Per-model files [V]: STEP and Parasolid B-rep, STL per part (`stl`), STL merged (`stl2`), OBJ with ground-truth normals and curvature, `feat` YAML (surface patches and curves), `stats`, `meta`, FeatureScript (`ofs`), PNG renders. "The formats that are always available are meta, step, para, stl2." Distributed as chunks of 10,000 models per format, fetched with wget/curl from URL lists; current version v00. — [ABC dataset page](https://deep-geometry.github.io/abc-dataset/)
- Feature-file content [V]: curve types Line, Circle, Ellipse, BSpline, Other; surface types Plane, Cylinder, Cone, Sphere, Torus, Revolution, Extrusion, BSpline, Other; each curve has a `sharp` field; `vert_indices`, `vert_parameters`, `face_indices` link curves/patches to the OBJ mesh (YAML 0-indexed, OBJ 1-indexed). The paper says "Sharp features are explicitly encoded in the topological description of our models" and gives no separate geometric definition. — [ABC paper](https://ar5iv.labs.arxiv.org/html/1812.06216)
- Ground truth origin [V]: STEP loaded with Open CASCADE, patches sampled and triangulated with Gmsh; differential quantities computed from the continuous parameterisation at the sample locations; no human annotation is described. The collection is uncurated: a small share of models have broken boundaries, self-intersections or duplicate vertices, and many models are duplicates. — [ABC paper](https://ar5iv.labs.arxiv.org/html/1812.06216)
- Benchmark in the paper [V]: surface-normal estimation only (12 methods). Sharp-feature detection is listed as a supported application but not benchmarked. — [ABC paper](https://ar5iv.labs.arxiv.org/html/1812.06216)
- Licence [V]/[S]: the dataset page states "The copyright of the CAD models is owned by their creators" and refers to Onshape Terms of Use 1.g.ii; per-chunk records in the NYU archive are described as MIT-licensed (search summary, not opened). How far MIT extends to the models themselves is unresolved. — [ABC dataset page](https://deep-geometry.github.io/abc-dataset/), [NYU archive record](https://archive.nyu.edu/handle/2451/43778)
- Sharp-flag threshold as used downstream [V]: DEF defines sharp features as curves between two CAD regions whose normals differ by more than 18 degrees, "following the original ABC construction". — [DEF paper](https://ar5iv.labs.arxiv.org/html/2011.15081)
- Derived benchmarks (all labels inherited from the ABC B-rep):
  - **PIE-NET data** — ABC subset with edge/corner points and parametric lines, circles, B-splines. [S] — [NeurIPS 2020](https://papers.nips.cc/paper/2020/hash/e94550c93cd70fe748e6982b3439ad3b-Abstract.html)
  - **PCEDNet ABC set** — chunk 0000 (7,167 models), 200 train / 50 validation models; sharp label = vertices tied to sharp curves; smooth-edge label absent. [V] — [PCEDNet supplement](https://storm-irit.github.io/pcednet-supp/abc.html), [paper](https://arxiv.org/html/2011.01630v4)
  - **DEF-Sim** — patches from the first five ABC chunks (37,945 shapes), 16,384 to 262,144 training patches, simulated range scans with controlled noise. [V] — [DEF paper](https://ar5iv.labs.arxiv.org/html/2011.15081)
  - **ABCParts (ParSeNet)** — ABC models with at least one B-spline patch and at most 50 patches: about 32k shapes (24k/4k/4k), per-point primitive instance and type labels. [S] — [ParSeNet arXiv](https://arxiv.org/pdf/2003.12181v4), [project page](https://hippogriff.github.io/parsenet)
  - **NerVE64Dataset** — ABC-derived volumetric edge grids at 64^3. [V] — [NerVE repo](https://github.com/uhzoaix/NerVE)
  - **ABC-NEF** — 115 ABC models, each with 50 rendered views and ground-truth parametric edges; later work uses an 82-model subset that drops cylinder/sphere shapes whose silhouette edges are view-inconsistent. [S] — [NEF arXiv](https://arxiv.org/pdf/2303.07653), [EMAP arXiv](https://arxiv.org/pdf/2405.19295)
  - **BRepDetNet annotations** — boundary/junction/face labels on about 45K ABC meshes and about 50K CC3D scans. [S]/[V repo] — [arXiv 2409.14087](https://arxiv.org/abs/2409.14087v1), [repo](https://github.com/saali14/Scan-to-BRep)
  - **PI3DETR test set** — ABC-derived curve instances, released on Zenodo with the checkpoint. [V] — [Zenodo](https://zenodo.org/records/16918246), [repo](https://github.com/fafraob/pi3detr)
  - **STEP-Parts labels** — deterministic geometric instance partitions from STEP B-reps for the DeepCAD subset of ABC (about 180,000 models). [V abstract] — [arXiv 2604.14927](https://arxiv.org/abs/2604.14927)
- Relation to weld seams: the ABC sharp flag marks a crease between two faces of one solid, so it labels every plate rim, hole edge and chamfer as positive and carries no notion of "two different parts"; it is the exact label of WeldSet's false-positive class, not of the seam class.

### Inferences
- A model trained on ABC sharp labels is, by construction, an intra-part crease detector. On a welded assembly it should fire on plate rims and on fillet-type seams alike (both are normal discontinuities) and cannot separate them. This predicts the same failure the requester measured for welding-literature extractors, and it is the correct framing to offer a reviewer: ABC-style methods are stronger crease detectors, not seam detectors.
- ABC is the precedent for WeldSet's central methodological claim. ABC's ground truth is read from the generating CAD kernel rather than annotated, exactly as WeldSet's seams are computed from the generating parametric parts. WeldSet differs in that the label is a relation between two solids, which ABC does not encode.
- ABC ships parts both separately (`stl`) and merged (`stl2`), so multi-body ABC models could in principle be mined for inter-part contact curves, but no such labels are provided and I found no work that does this.

### Gaps
- The share of ABC models that are multi-body is not reported in the paper.
- The exact rule Onshape/ABC used to set `sharp` is not stated in the ABC paper itself; the 18 degree figure comes from DEF's description.
- I found no published audit of ABC sharp-flag error rates.

---

## A2. Datasets pairing REAL scans with CAD-derived edge/curve ground truth

### Takeaway
Only one dataset found pairs physically real scans with CAD-derived sharp-feature labels: DEF-Scan (84 printed ABC objects, structured-light scans, manual three-point alignment plus ICP). CC3D-PSE, often described as "real scans", is virtually scanned according to its own paper. Real-scan ground truth is always limited by scan-to-CAD registration, and DEF had to widen its recall tolerance fourfold to absorb it.

### Cited Findings
- **DEF-Scan** — Matveev, Rakhimov, Artemov, Bobrovskikh, Egiazarian, Bogomolov, Panozzo, Zorin, Burnaev; "DEF: Deep Estimation of Sharp Geometric Features in 3D Shapes", ACM TOG (SIGGRAPH) 2022; arXiv 2011.15081. [V] 84 ABC models printed in PLA (Ultimaker 3 and S5, 0.1 mm layers), scanned with a RangeVision Spectrum structured-light scanner; 1,928 depth images from 166 sequences, about 0.5 mm sampling distance; split 42/21/21 objects. — [paper](https://ar5iv.labs.arxiv.org/html/2011.15081), [repo](https://github.com/artonson/def)
- DEF-Scan ground truth [V]: each scan aligned to its CAD model by marking three point pairs in MeshLab, then ICP; the scanner's automatic alignment was "too coarse". No direct alignment error is reported. For real scans the recall tolerance was widened from r to 4r "to account for scan misalignments". — [DEF paper](https://ar5iv.labs.arxiv.org/html/2011.15081)
- DEF results on real scans [V]: DEF recall 91.7% at 4r versus 29.5% for VCM, but with a higher false-positive rate (20.1% versus 10.2%). — [DEF paper](https://ar5iv.labs.arxiv.org/html/2011.15081)
- **CC3D-PSE** — Cherenkova, Dupont, Kacem, Arzhannikov, Gusev, Aouada; "SepicNet: Sharp Edges Recovery by Parametric Inference of Curves in 3D Shapes", CVPR 2023 Workshops (StruCo3D); arXiv 2304.06531. [V] About 50k scan/CAD pairs; CAD models are "virtually scanned and reconstructed using a proprietary 3D scanning pipeline"; sharp edges taken from the B-rep with OpenCascade where adjacent patches exceed a normal-deviation threshold; scan points labelled as edge within 0.005 of the bounding-box diagonal; edge primitives are lines, circles, splines. Scan-to-CAD alignment accuracy is not discussed. The paper's text and Table 1 disagree on edge counts. — [paper](https://ar5iv.labs.arxiv.org/html/2304.06531), [CVF](https://openaccess.thecvf.com/content/CVPR2023W/StruCo3D/html/Cherenkova_SepicNet_Sharp_Edges_Recovery_by_Parametric_Inference_of_Curves_in_CVPRW_2023_paper.html), [dataset](https://cvi2.uni.lu/cc3d-pse/), [CC3D page](https://cvi2.uni.lu/cc3d/)
- Conflict on CC3D: the SepicNet paper states the scans are virtual [V]; a 2026 preprint (CADonatello, arXiv 2610.33575) is summarised in search results as describing CC3D as "paired real-world scans" / "realistic CC3D scans" [S, not opened]. The primary source says virtual. — [SepicNet](https://ar5iv.labs.arxiv.org/html/2304.06531); contradicted by [CADonatello](https://arxiv.org/html/2610.33575)
- CC3D variants [V]: CC3D (50k+ scan/CAD pairs as triangular meshes), CC3D-PSE (parametric sharp edges), CC3D-Ops (37k+ B-reps with per-face CAD operation labels). The page gives no licence text; the BRepDetNet repo says CC3D requires a "download+license agreement" process. — [CC3D page](https://cvi2.uni.lu/cc3d/), [Scan-to-BRep repo](https://github.com/saali14/Scan-to-BRep)
- **EC-Net training data** — Yu, Li, Fu, Cohen-Or, Heng; ECCV 2018; arXiv 1807.06010. [S] Edges were manually annotated on 12 everyday objects and 24 CAD models; SepicNet's authors call this "a very limited set". — [project page](https://yulequan.github.io/ec-net), [supplement](https://yulequan.github.io/files/ECCV18_EC-Net_supp.pdf), [SepicNet](https://ar5iv.labs.arxiv.org/html/2304.06531)
- **PC2WF real-world set** — Liu, D'Aronco, Schindler, Wegner; ICLR 2021; arXiv 2103.02766. [S] Validated on a synthetic ABC-based set with accessible ground-truth wireframes "as well as on a new real-world dataset"; whether the real set is released was not confirmed. — [arXiv](https://arxiv.org/abs/2103.02766v1), [code](https://github.com/YujiaLiu76/PC2WF)
- **PI3DETR real tests** — [V project page] real-world tests on 3D-printed models scanned by a 7-DOF robotic system with a structured-light sensor; the page gives no quantitative real-scan ground truth. — [project page](https://fafraob.github.io/pi3detr)
- **Building3D** — Wang, Huang, Yang; ICCV 2023; arXiv 2307.11914. [S] More than 160 thousand buildings in 16 Estonian cities, aerial LiDAR paired with mesh and wireframe models; CC BY-NC-SA 4.0. Real data, but the wireframe is a roof model, not an exact CAD of the scanned object. — [project](https://building3d.ucalgary.ca/), [ICCV PDF](https://openaccess.thecvf.com/content/ICCV2023/papers/Wang_Building3D_A_Urban-Scale_Dataset_and_Benchmarks_for_Learning_Roof_Structures_ICCV_2023_paper.pdf)
- 2026 preprints surfaced by search, none opened [S]: OmniMech (251K real mechanical drawings paired with parametric CAD; drawings, not scans) — [arXiv 2608.05539](https://arxiv.org/pdf/2608.05539); RealCAD/OpenRealCAD (392 CAD models with photos of printed parts; images, not scans) — [arXiv 2608.30617](https://arxiv.org/html/2608.30617v1); Sioux-Scans in R3PM-Net (seven objects, event-camera scans registered to CAD) — [arXiv 2604.05060](https://arxiv.org/pdf/2604.05060).
- Relation to weld seams: DEF-Scan is the closest methodological precedent for a real-scan evaluation of a curve detector, and its 4r tolerance widening is direct evidence that registration error, not the detector, sets the floor on real-scan curve metrics; all of these label creases on single parts, never inter-part curves.

### Inferences
- If WeldSet adds a real-capture tier, DEF-Scan is the citation for how ground truth degrades: manual alignment plus ICP, no stated alignment error, evaluation tolerance loosened by a factor of four. Reporting an explicit registration residual would already exceed what DEF published.
- CC3D-PSE's edge-point labelling threshold (0.005 of the bounding-box diagonal) is scale-relative. On a 300 mm weldment that is about 1.5 mm, less than a typical plate thickness, but the label band still cannot say which side of a plate an edge point belongs to.

### Gaps
- No dataset found with real scans of multi-part assemblies and CAD-derived inter-part curve labels.
- No dataset found that reports a measured scan-to-CAD registration error for its edge labels.
- The original CC3D paper (Cherenkova et al., ICIP 2020, PVDeConv) was not opened [M].

---

## A3. Other CAD-derived datasets: Fusion 360 Gallery, DeepCAD, MFCAD++, CADParser, SHREC tracks, PCEDNet sets, wireframe sets

### Takeaway
These datasets give exact B-reps with per-face or per-sequence labels (modelling operation, machining feature, construction history) and are single-part, with the exception of the Fusion 360 Gallery Assembly set (Part C). None labels inter-part curves; SHREC's feature-curve track is the one place where the labels are human-annotated and where authors complain about annotation variability.

### Cited Findings
- **Fusion 360 Gallery** — Willis et al.; reconstruction dataset paper at SIGGRAPH 2021 (arXiv 2010.02392). [V repo] Three sets: Reconstruction (8,625 sketch-extrude sequences), Segmentation (35,680 parts, faces labelled by the modelling operation that created them; extended STEP set s2.0.1 has 42,912 files [S]), Assembly (8,251 assemblies / 154,468 parts). Licence is in LICENSE.md, not read. — [repo](https://github.com/AutodeskAILab/Fusion360GalleryDataset), [arXiv](https://arxiv.org/abs/2010.02392v1)
- **DeepCAD** — Wu, Xiao, Zheng; ICCV 2021; arXiv 2105.09492. [S] 178,238 CAD designs as command sequences from Onshape (ABC links), 90/5/5 split. — [arXiv](https://arxiv.org/pdf/2105.09492)
- **MFCAD / MFCAD++** — Colligan, Robinson, Nolan, Hua, Cao; "Hierarchical CADNet", Computer-Aided Design 2022. [S] B-rep models generated with PythonOCC, each face labelled with a machining feature; 70/15/15 split. — [QUB dataset record](https://pure.qub.ac.uk/en/datasets/mfcad-dataset-dataset-for-paper-hierarchical-cadnet-learning-from/), [MFCAD repo](https://github.com/hducg/MFCAD)
- **HybridCAD++** — [S] 161,441 STEP models with per-face labels over 36 additive/subtractive feature classes. — [Mendeley Data](https://data.mendeley.com/datasets/m966nfzrhc/1)
- **BRepFormer / CBF** — [S] transformer B-rep feature recognition with a 20,000-model CBF dataset. — [arXiv 2504.07378](https://arxiv.org/html/2504.07378v3)
- **FilletRec** — [S] graph network for fillet recognition in B-reps. — [arXiv 2511.05561](https://arxiv.org/pdf/2511.05561)
- **CADParser** — Zhou, Tang, Zhou; IJCAI 2023, pp. 1804-1812, DOI 10.24963/ijcai.2023/200. [S] About 40,000 B-rep models with construction sequences including Revolve, Fillet, Chamfer. — [IJCAI](https://www.ijcai.org/proceedings/2023/200)
- **SHREC'19 Feature Curve Extraction on Triangle Meshes** — Moscoso Thompson, Biasotti, Falcidieno, Romanengo et al.; Eurographics 3DOR 2019, pp. 85-92, DOI 10.2312/3dor.20191066. [S] Task: extract the subset of mesh vertices forming feature curves. — [EG digital library](https://diglib.eg.org/handle/10.2312/3dor20191066), [HAL](https://hal.archives-ouvertes.fr/hal-02126739)
- **SHREC 2022: Fitting and recognition of simple geometric primitives on point clouds** — Romanengo, Raffo, Biasotti, Falcidieno et al.; Computers & Graphics 107 (2022) 32-49, DOI 10.1016/j.cag.2022.07.004; arXiv 2206.07636. [S] 46,925 synthetic point clouds of planes, spheres, cylinders, cones, tori with perturbations; six participating methods. — [arXiv](https://arxiv.org/pdf/2206.07636)
- **PCEDNet "Default" and ABC sets** — Himeur, Lejemble, Pellegrini, Paulin, Barthe, Mellado; ACM TOG 41(1), 2022, DOI 10.1145/3481804; arXiv 2011.01630. [V] Default: synthetic models with three classes (sharp-edge, smooth-edge, non-edge) and added Gaussian noise; the paper says 88 models while its Table 10 lists 8 objects. Replication package holds pretrained networks, Default and ABC sets with labels. — [paper](https://arxiv.org/html/2011.01630v4), [Zenodo](https://zenodo.org/record/7230148)
- **PC2WF wireframe data** — ABC-based synthetic point clouds with ground-truth corner/line wireframes. [S] — [arXiv](https://arxiv.org/abs/2103.02766v1)
- **ANSI mechanical component set (SPFN)** — used with ABCParts for primitive segmentation (HPNet reports MIoU on both). [S] — [HPNet repo](https://www.github.com/SimingYan/HPNet), [SPFN repo](https://github.com/lingxiaoli94/SPFN)
- Surveys covering these datasets: Heidari and Iosifidis, "Geometric Deep Learning for Computer-Aided Design: A Survey" — [arXiv 2402.17695](https://arxiv.org/pdf/2402.17695) [S]; "A Survey on Deep Learning in 3D CAD Reconstruction", Applied Sciences 2025 — [MDPI](https://mdpi.com/2076-3417/15/12/6681) [S]; curated list — [awesome-brep-reconstruction](https://github.com/Bigger-and-Stronger/awesome-brep-reconstruction) [S].
- Relation to weld seams: machining-feature and operation labels are per-face semantic classes on one solid; they show that the CAD-learning community treats "label read from the generating program" as standard practice, but none of the label spaces contains a two-part relation.

### Inferences
- MFCAD++ and HybridCAD++ are the closest structural analogues to WeldSet as a generator: procedurally built geometry whose labels fall out of the construction script. They are precedents for the generation method, not for the task.

### Gaps
- Fit4CAD (Romanengo et al., Computers & Graphics 2022) is a primitive-fitting benchmark on CAD point clouds that I believe exists [M] but did not verify.
- The Fusion 360 Gallery segmentation paper (BRepNet, Lambourne et al., CVPR 2021) was not opened [M].
- Fusion 360 Gallery licence terms not read.

---

## A4. Benchmarks whose label is constructed from the generating model, and explicit arguments about annotation error

### Takeaway
Constructing labels from the generating model is the norm in this community, but explicit arguments about annotation error are sparse and scattered. The strongest quotable statements are in PCEDNet (edge definition is subjective, annotators disagree, a network failed to converge on SHREC "due to the high variability of the annotations"), DEF (tolerance widened fourfold for real-scan misalignment) and STEP-Parts (labels from B-rep topology are tessellation-robust). I found no paper that quantifies annotation error in 3D edge ground truth.

### Cited Findings
- PCEDNet [V]: "different persons produced different annotations" in the feature-curve contest; "there is no universal and practical definition of an edge"; SHREC ground truth appears to follow semantics rather than strict geometry; PCPNet failed to converge on SHREC, attributed to "the high variability of the annotations". — [PCEDNet](https://arxiv.org/html/2011.01630v4)
- PCEDNet on ABC [V]: no ground truth exists for the smooth-edge class, so smoother features are labelled non-edge and the "Edge" class is sharp-only. — [PCEDNet](https://arxiv.org/html/2011.01630v4)
- DEF [V]: real-scan labels are transferred by manual alignment plus ICP; recall tolerance widened from r to 4r "to account for scan misalignments"; no alignment error is given. — [DEF](https://ar5iv.labs.arxiv.org/html/2011.15081)
- ABC [V]: labels come from the CAD kernel's topology; no human annotation; a small share of source models are defective (broken boundaries, self-intersections, duplicates). — [ABC paper](https://ar5iv.labs.arxiv.org/html/1812.06216)
- STEP-Parts [V abstract]: Fan, Kida, Musialski; arXiv 2604.14927 (April 2026). Deterministic partitions extracted from raw STEP B-reps and transferred to meshes through retained source-face correspondence; labels are "tessellation-robust"; same-primitive dihedral angles on ABC are strongly bimodal, so the result is insensitive to the merge threshold. Code and precomputed labels are announced; no repository link on the abstract page. — [arXiv](https://arxiv.org/abs/2604.14927)
- EC-Net [S]: edges manually annotated on 12 objects and 24 CAD models. — [supplement](https://yulequan.github.io/files/ECCV18_EC-Net_supp.pdf)
- SHREC 2022 primitives [S]: synthetic clouds generated from known primitive parameters, so type and descriptors are known by construction. — [arXiv 2206.07636](https://arxiv.org/pdf/2206.07636)
- Neural Shape Mating [S]: pairwise mating data "with ground truth" generated by randomly cutting a mesh into two parts; 200K shape pairs, 11 categories. — [arXiv 2205.14886](https://arxiv.org/abs/2205.14886)
- Breaking Bad [S]: more than one million fractured objects simulated from about ten thousand base models. — [arXiv 2210.11463](https://arxiv.org/abs/2210.11463v1)
- BoundED on cross-dataset behaviour [S]: some ABC point clouds show neighbourhood characteristics not represented in the Default set, hurting transfer. — [BoundED](https://www.sciencedirect.com/science/article/pii/S0924271623002642)
- Relation to weld seams: these give the requester three citable points: (1) edge labels are definition-dependent and annotators disagree (PCEDNet), (2) real-scan labels are bounded by registration (DEF), (3) deriving labels from the generating B-rep is deterministic and tessellation-independent (ABC, STEP-Parts).

### Inferences
- WeldSet's "analytic, not annotated" argument is not novel as a principle; ABC made it in 2019. What appears to be new is applying it to a relational label (a curve defined by two solids) and to curve types whose closed form is known (plane-plane, plane-cylinder, cylinder-cylinder). The claim should be scoped that way.
- The absence of any quantified annotation-error study for 3D edge labels is itself worth stating: the community's remedy has been to avoid annotation, not to measure it.

### Gaps
- No source found that measures inter-annotator disagreement on 3D edge/curve labels numerically.
- No audit found of label noise in ABC's sharp flags.

---

## B1. Classical feature/edge detectors and library availability

### Takeaway
The requester's baseline (surface variation, Pauly et al.) is the oldest and weakest member of a well-documented classical family. Voronoi Covariance Measure in CGAL is the standard strong classical baseline that learned papers still compare against; the angle-criterion boundary detector exists in both PCL and Open3D. All of them detect normal discontinuity or open boundary, so none can express a 180 degree butt joint or distinguish a part boundary from a face boundary.

### Cited Findings
- **Surface variation** — Pauly, Keiser, Gross; "Multi-scale Feature Extraction on Point-Sampled Surfaces"; Computer Graphics Forum 22(3), 2003 (Eurographics), pp. 281-289, DOI 10.1111/1467-8659.00675. [S] Multi-scale classification by covariance analysis with neighbourhood size as the scale parameter; hysteresis thresholding and a minimum spanning graph; active-contour smoothing. — [EPFL Infoscience](https://infoscience.epfl.ch/record/149333), [EG](https://diglib.eg.org/handle/10.2312/8748)
  - Relation: this is the requester's own baseline; note the original is multi-scale with persistence, which a single-radius implementation omits.
- **Voronoi Covariance Measure (VCM)** — Mérigot, Ovsjanikov, Guibas; "Voronoi-Based Curvature and Feature Estimation from Point Clouds"; IEEE TVCG 17(6), 2011, pp. 743-756. [S] Convolved covariance of Voronoi cells; provable robustness to noise with guarantees in terms of Hausdorff distance. — [HAL](https://hal.archives-ouvertes.fr/inria-00406575), [PDF](https://www.lix.polytechnique.fr/~maks/papers/voronoi.pdf)
  - CGAL: `compute_vcm` and `vcm_is_on_feature_edge` in Point Set Processing; example uses offset radius R=0.2, convolution radius r=0.1, threshold 0.16. [S] — [CGAL example](https://doc.cgal.org/6.2/Point_set_processing_3/Point_set_processing_3_2edges_example_8cpp-example.html)
  - Relation: drop-in classical baseline; DEF reports VCM at 79.2% recall / 4.8% FPR on complete synthetic models versus DEF 79.0% / 0.5%, and 29.5% recall on real scans. — [DEF](https://ar5iv.labs.arxiv.org/html/2011.15081) [V]
- **Gauss map clustering** — Weber, Hahmann, Hagen; "Sharp Feature Detection in Point Clouds"; SMI 2010, pp. 175-186. [S] Clusters the Gauss map of local neighbourhoods to discard non-feature points, then iterative selection with an adaptive sensitivity parameter. Companion overview: "Methods for Feature Detection in Point Clouds", VLUDS 2010. — [HAL](https://hal.archives-ouvertes.fr/hal-00568051), [VLUDS overview](https://drops.dagstuhl.de/entities/document/10.4230/OASIcs.VLUDS.2010.90)
  - Relation: number of normal clusters distinguishes edge from corner; coplanar butt faces give one cluster, so no detection.
- **Demarsin et al.** — Demarsin, Vanderstraeten, Volodine, Roose; "Detection of closed sharp edges in point clouds using normal estimation and graph theory"; Computer-Aided Design 39(4), 2007, pp. 276-283, DOI 10.1016/j.cad.2006.12.005. [S] First-order segmentation by normals, minimum spanning tree, reconnection to close feature lines. — [record](https://www.sciencegate.app/document/10.1016/j.cad.2006.12.005), [LNCS precursor](https://link.springer.com/chapter/10.1007/11802914_42)
  - Relation: built for reverse-engineering scans; its closed-loop assumption suits plate rims (closed) better than weld seams (often open segments).
- **Bazazian et al.** — Bazazian, Casas, Ruiz-Hidalgo; "Fast and Robust Edge Extraction in Unorganized Point Clouds"; DICTA 2015. [S] Edge detection from eigenvalues of the k-nearest-neighbour covariance matrix. Follow-up: "Segmentation-based Multi-scale Edge Extraction to Measure the Persistence of Features" (2017). — [UPC](https://imatge.upc.edu/web/publications/fast-and-robust-edge-extraction-unorganized-point-clouds), [2017 follow-up](https://scitepress.org/PublishedPapers/2017/60925)
  - Relation: essentially the requester's baseline with k-NN instead of radius; PCEDNet uses it as "CA" and reports median MCC 0.506 on Default versus 0.857 for PCEDNet. — [PCEDNet](https://arxiv.org/html/2011.01630v4) [V]
- **Hackel et al.** — Hackel, Wegner, Schindler; "Contour detection in unstructured 3D point clouds"; CVPR 2016. [S] Per-point contour score from a binary classifier, then selection of an optimal contour set. — [CVF PDF](https://openaccess.thecvf.com/content_cvpr_2016/papers/Hackel_Contour_Detection_in_CVPR_2016_paper.pdf)
  - Relation: learned on hand-crafted multi-scale eigen features; outputs linked contours, closer to a seam polyline than a point mask.
- **Lu et al.** — Lu, Liu, Li; "Fast 3D Line Segment Detection From Unorganized Point Cloud"; arXiv 1901.02532 (2019). [S] Region-growing plane segmentation, plane-based line detection, structural post-processing; C++ code released. — [arXiv](https://arxiv.org/abs/1901.02532v1), [code](https://github.com/xiaohulugo/3DLineDetection)
  - Relation: straight lines on planar segments only; finds plate outlines and plane-plane seams alike with no part awareness, and cannot give ellipses or saddle curves.
- **Robust MLS** — Fleishman, Cohen-Or, Silva; "Robust moving least-squares fitting with sharp features"; ACM TOG 24(3) (SIGGRAPH 2005), pp. 544-552, DOI 10.1145/1073204.1073227. [S] Forward-search robust statistics classify a neighbourhood into multiple local surfaces. — [SIGGRAPH archive](https://history.siggraph.org/?p=113882), [dblp](https://dblp.org/rec/journals/tog/FleishmanCS05)
  - Relation: the "fit several local surfaces and intersect" idea is the local version of plane-intersection seam extraction.
- **Eigenvalue feature sets** — Weinmann, Jutzi, Hinz, Mallet; "Semantic point cloud interpretation based on optimal neighborhoods, relevant features and efficient classifiers"; ISPRS J. Photogramm. Remote Sens. 105, 2015, pp. 286-304. [S] Optimal neighbourhood size selection plus feature relevance. — [TUM record](https://portal.fis.tum.de/en/publications/semantic-point-cloud-interpretation-based-on-optimal-neighborhood/)
  - Relation: source for per-point optimal-radius selection, which directly addresses the fixed-radius limit behind "two seams one plate-thickness apart".
- **Angle-criterion boundary detection**:
  - PCL `pcl::BoundaryEstimation`: "estimates whether a set of points is lying on surface boundaries using an angle criterion", default threshold pi/2, needs normals. [S] — [PCL source](https://pointclouds.org/documentation/boundary_8hpp_source.html)
  - Open3D `open3d.t.geometry.PointCloud.compute_boundary_points(radius, max_nn=30, angle_threshold=90.0)`, tensor API only, "inspired by the PCL implementation". [S] — [Open3D docs](https://www.open3d.org/docs/latest/python_api/open3d.t.geometry.PointCloud.html)
  - PCL `pcl::OrganizedEdgeFromNormals`: for organized (depth-image) clouds; labels NaN boundary, occluding, occluded and high-curvature edges. [S] — [PCL docs](https://pointclouds.org/documentation/classpcl_1_1_organized_edge_from_normals.html)
  - Relation: in single-view depth data a plate rim is an occluding/boundary edge while a fillet seam is a concave high-curvature edge; this label split is the one classical cue that partly separates the two classes, and it only exists for organized or partial scans.
- **Efficient RANSAC** — Schnabel, Wahl, Klein; Computer Graphics Forum 26(2), 2007, pp. 214-226, DOI 10.1111/j.1467-8659.2007.01016.x. [S] Implemented in CGAL Shape Detection together with region growing. — [EG](https://diglib.eg.org/handle/10.2312/CGF.v26i2pp214-226), [CGAL](https://doc.cgal.org/5.6/Shape_detection/index.html)
- **Plane-intersection reconstruction (PolyFit)** — Nan, Wonka; ICCV 2017; in CGAL as Polygonal Surface Reconstruction (candidate faces from pairwise plane intersection, selection by mixed-integer programming). [S] — [CGAL](https://doc.cgal.org/latest/Polygonal_surface_reconstruction/), [project](https://3d.bk.tudelft.nl/liangliang/publications/2017/polyfit/polyfit.html)
- **Learned-but-light descendants of the eigenvalue family**: PCEDNet [V] (about 2.1k weights, multi-scale GLS descriptors, about 500k points/s on CPU) — [paper](https://arxiv.org/html/2011.01630v4); BoundED [S] (Bode, Weinmann, Klein; ISPRS J. 205, 2023, DOI 10.1016/j.isprsjprs.2023.09.023; classes non-edge / sharp-edge / boundary) — [arXiv 2210.13305](https://arxiv.org/abs/2210.13305v1); EDC-Net [S] — [Appl. Sci. 2021](https://doi.org/10.3390/app11041833); FlexLine, winding-number feature lines [S] — [Cardiff ORCA](https://orca.cardiff.ac.uk/id/eprint/180447/1/paper.pdf)

### Inferences
- Library availability summary: CGAL has VCM edge flagging, Efficient RANSAC, region growing and PolyFit; PCL has angle-criterion boundary estimation and organized edge detection; Open3D has the angle-criterion boundary detector. Gauss-map clustering, Demarsin, Hackel and RMLS have no implementation in these three libraries that I found.
- BoundED's explicit three-way split (non-edge / sharp-edge / boundary) is the nearest classical-side analogue of WeldSet's distinction, but its "boundary" means an open surface border (hole in sampling), not a border between two solids.
- Every method in this section thresholds a normal-discontinuity or open-border signal. A butt joint with coplanar faces has neither, so the requester's claim that curvature and plane-intersection mechanisms cannot express butt/edge joints holds for this whole family by definition, not by tuning.

### Gaps
- PCL's `NormalEstimation` curvature field is, as far as I know, the same surface-variation ratio the requester uses [M]; the PCL documentation page was not opened to confirm.
- GlobFit (Li et al., SIGGRAPH 2011) and constrained fitting (Benko, Varady et al.) are relevant to primitive-relation fitting [M] but were not verified.
- No dedicated 2023-2026 survey of point-cloud feature-line extraction was found; closest are the 2010 VLUDS overview and method papers with review sections.

---

## B2. Learned edge / parametric-curve methods; code and weights

### Takeaway
The learned line runs EC-Net (2018) to PIE-NET (2020), PC2WF and PCEDNet (2021-22), DEF and ComplexGen (2022), NerVE and SepicNet (2023), Point2CAD and Split-and-Fit (2024), and PI3DETR (3DV 2026), which is the most recent point-cloud-to-parametric-curve method found and the easiest to run. A parallel line reconstructs parametric edges from posed images (NEF, EMAP, EdgeGaussians, SketchSplat, CurveGaussian) and does not take point clouds.

### Cited Findings
Point-cloud input:
- **EC-Net** — Yu, Li, Fu, Cohen-Or, Heng; ECCV 2018; arXiv 1807.06010. [S] Edge-aware consolidation regressing point-to-edge distance. Code linked from project page; weights not checked. — [project](https://yulequan.github.io/ec-net), [CVF](https://openaccess.thecvf.com/content_ECCV_2018/html/Lequan_Yu_EC-Net_an_Edge-aware_ECCV_2018_paper.html)
- **PIE-NET** — Wang, Xu, Liu, Zhou, Sorkine-Hornung, Wang, Li, Neumann, Mitra et al.; NeurIPS 2020; arXiv 2007.04883. [S] Detects edge and corner points, proposes parametric lines/circles/B-splines; trained on ABC. Repo requires TensorFlow 1.4.1; weights not checked. — [NeurIPS](https://papers.nips.cc/paper/2020/hash/e94550c93cd70fe748e6982b3439ad3b-Abstract.html), [repo](https://www.github.com/wangxiaogang866/PIE-NET)
- **PC2WF** — Liu, D'Aronco, Schindler, Wegner; ICLR 2021; arXiv 2103.02766. [S] Corner detection plus line verification giving a wireframe of straight segments; FCGF backbone, MinkowskiEngine 0.2.9. — [arXiv](https://arxiv.org/abs/2103.02766v1), [repo](https://github.com/YujiaLiu76/PC2WF)
- **PCEDNet** — see B1. [V] Pretrained networks in `networks.zip`. — [Zenodo](https://zenodo.org/record/7230148)
- **DEF** — see A2. [V] Regresses distance-to-nearest-feature on patches and fuses across views; "pre-trained DEF networks (both image-based and point-based)" are provided; the repository is archived/read-only. — [repo](https://github.com/artonson/def)
- **ComplexGen** — Guo, Liu, Pan, Liu, Tong, Guo; ACM TOG 41(4) (SIGGRAPH 2022), Article 129; arXiv 2205.14573. [V repo] Predicts corners, curves, patches and their topology as a chain complex. MIT licence; trained weights and preprocessed ABC data provided; needs Gurobi and Mosek; geometric refinement "compilable only under Windows"; complex extraction about 10 minutes per model. — [arXiv](https://arxiv.org/abs/2205.14573v1), [repo](https://github.com/guohaoxiang/ComplexGen)
- **NerVE** — Zhu, Du, Chen, Zhao, Nie, Han; CVPR 2023, pp. 13601-13610; arXiv 2303.16465. [V repo] Volumetric edge grid (occupancy, orientation, edge point per cube), then graph search and spline fitting. MIT licence; demo data and checkpoints provided; training data only for 64^3 grids. — [CVF](https://openaccess.thecvf.com/content/CVPR2023/html/Zhu_NerVE_Neural_Volumetric_Edges_for_Parametric_Curve_Extraction_From_Point_CVPR_2023_paper.html), [repo](https://github.com/uhzoaix/NerVE)
- **SepicNet** — see A2. [V] Reports IoU 0.586 / ECD 0.037 on CC3D-PSE versus 0.390 / 0.153 for PIE-NET. No code repository given in the paper. — [paper](https://ar5iv.labs.arxiv.org/html/2304.06531)
- **SED-Net** — Li, Liu, Tong, Guo et al.; SIGGRAPH 2023 Conference Proceedings, DOI 10.1145/3588432.3591522. [V repo] Two-branch surface and edge detection for primitive fitting; pretrained models and datasets on OneDrive/Baidu; no licence stated. — [repo](https://github.com/yuanqili78/SED-Net)
- **BRepDetNet** — Ali, Khan, Stricker; ICMI 2024 (not ECCV, as sometimes cited); arXiv 2409.14087. [V repo] Boundary and junction detection on scans with NMS loss; BSD-3; README does not mention pretrained weights or give a label download link. — [arXiv](https://arxiv.org/abs/2409.14087v1), [repo](https://github.com/saali14/Scan-to-BRep)
- **PI3DETR** — Oberweger, Schwingshackl, Staderini (AIT); 3DV 2026; arXiv 2509.03262. [V] End-to-end DETR-style prediction of curve instances (cubic Bezier, line segment, circle, arc) from raw points, optional Snap-and-Fit refinement; claims state of the art on ABC. Pretrained checkpoint and dataset on Zenodo; `predict_pi3detr.py` accepts .ply/.obj/.pt/.xyz; examples sample 32,768 points. — [project](https://fafraob.github.io/pi3detr), [repo](https://github.com/fafraob/pi3detr), [Zenodo](https://zenodo.org/records/16918246), [arXiv](https://arxiv.org/abs/2509.03262v2)
- 2026 per-point edge classifiers [S]: OSFENet, "One Shot Learning for Edge Detection on Point Clouds" (Tu, Zhang, Jia, Li, Cohen-Or; trains on a single target cloud or scene segment to remove scanner domain shift) — [arXiv 2604.22354](https://arxiv.org/abs/2604.22354); EdgeFormer (Xie, Tu, Yang, Zhang, Zhou; patch transformer; journal version in Pattern Analysis and Applications) — [arXiv 2604.21387](https://arxiv.org/abs/2604.21387); "Random Walk on Point Clouds for Feature Detection" — [arXiv 2604.20474](https://arxiv.org/html/2604.20474) (listing only, not confirmed further).
- Related [S]: EdgeMovingNet (CVPR 2025, edge-preserving reconstruction) — [CVF PDF](https://openaccess.thecvf.com/content/CVPR2025/papers/Yang_EdgeMovingNet_Edge-preserving_Point_Cloud_Reconstruction_via_Joint_Geometry_Features_CVPR_2025_paper.pdf); "3D Parametric Wireframe Extraction Based on Distance Fields" (DEF-based wireframes) — [arXiv 2107.06165](https://arxiv.org/pdf/2107.06165); PIRATR (PI3DETR architecture extended to parametric object detection for robotics) — [arXiv 2602.05557](https://arxiv.org/html/2602.05557).

Multi-view image input (not applicable to bare point clouds):
- **NEF** — Ye et al.; CVPR 2023; arXiv 2303.07653; introduces ABC-NEF. [S] — [arXiv](https://arxiv.org/pdf/2303.07653)
- **EMAP, "3D Neural Edge Reconstruction"** — CVPR 2024; arXiv 2405.19295; unbiased UDF edge field from 2D edge maps. [S] — [arXiv](https://arxiv.org/pdf/2405.19295)
- **EdgeGaussians** — 3D Gaussian splatting edge field; cited as prior work by CurveGaussian. Venue not confirmed [S]. — [via CurveGaussian](https://arxiv.org/html/2506.21401v3)
- **SketchSplat** — Ying, Zwicker; ICCV 2025; arXiv 2503.14786; optimises parametric edges by differentiable sketch splatting. [S] — [CVF PDF](https://openaccess.thecvf.com/content/ICCV2025/papers/Ying_SketchSplat_3D_Edge_Reconstruction_via_Differentiable_Multi-view_Sketch_Splatting_ICCV_2025_paper.pdf)
- **CurveGaussian, "Curve-Aware Gaussian Splatting for 3D Parametric Curve Reconstruction"** — ICCV 2025 per search summary; arXiv 2506.21401; one-stage optimisation of parametric curves from 2D edge maps. [S] — [arXiv](https://arxiv.org/abs/2506.21401)
- **3D Edge Sketch from Multiview Images** — WACV 2025. [S] — [CVF PDF](https://openaccess.thecvf.com/content/WACV2025/papers/Zheng_3D_Edge_Sketch_from_Multiview_Images_WACV_2025_paper.pdf); **Curvix** — BMVC 2025. [S] — [PDF](https://bmva-archive.org.uk/bmvc/2025/assets/papers/Paper_656/paper.pdf); **SGCR** — [arXiv 2505.04668](https://arxiv.org/pdf/2505.04668) [S]; **BrepGaussian** (B-rep from multi-view images via Gaussian splatting, RANSAC primitives) — [arXiv 2602.21105](https://arxiv.org/html/2602.21105v1) [S].
- Relation to weld seams: every method here is trained on the ABC/CC3D crease label, so each is expected to return plate rims and fillet seams together; what transfers is the output representation (parametric line/circle/arc/spline instances) and the curve-level metrics, which match WeldSet's closed-form seams better than per-point masks do. The image-based family would need posed RGB views and 2D edge maps, where a weld seam and a plate rim are again both "edges".

### Inferences
- Code plus pretrained weights confirmed in this session: PCEDNet, DEF, ComplexGen, NerVE, SED-Net, PI3DETR, NVDNet (B3), and ParSeNet weights bundled with Point2CAD (B3). Code confirmed but weights not confirmed: PIE-NET, PC2WF, EC-Net, BRepDetNet. No code found: SepicNet.
- Resolution limits bear directly on the "two parallel seams one plate-thickness apart" finding: NerVE works on a 64^3 grid of the normalised shape, and PI3DETR samples a fixed point budget (32,768 in its examples). On a weldment whose plate thickness is about 1-2% of the bounding box, the two seams of a T-joint fall within one or two NerVE cells. This is an inference from the published resolutions, not a measured result.
- DEF's distance-to-feature regression is the cleanest conceptual upgrade over a thresholded per-point score, because it yields a continuous field that can be evaluated against WeldSet's analytic distance-to-seam.

### Gaps
- No learned method found whose label space separates inter-part curves from intra-part creases.
- Quantitative PI3DETR versus NerVE/PIE-NET numbers were not read from the paper.
- 2026 arXiv items marked [S] were not opened; venues and claims are as summarised by search.

---

## B3. Primitive fitting, segmentation and explicit intersection-curve reconstruction

### Takeaway
The mechanism WeldSet uses to build ground truth (fit analytic surfaces, intersect them) is the reconstruction mechanism of Point2CAD and its successors. Point2CAD takes a per-point surface ID as input, so it can be run with oracle segmentation to give the ceiling of the "intersect fitted surfaces" approach; it intersects meshes numerically and does not discuss tangent or coplanar neighbours.

### Cited Findings
- **Efficient RANSAC** — Schnabel, Wahl, Klein; CGF 2007. [S] Planes, spheres, cylinders, cones, tori; in CGAL. — [EG](https://diglib.eg.org/handle/10.2312/CGF.v26i2pp214-226), [CGAL](https://doc.cgal.org/5.6/Shape_detection/index.html)
- **SPFN** — Li, Sung, Dubrovina, Yi, Guibas; CVPR 2019; arXiv 1811.08988. [S] Predicts per-point properties then differentiable fitting of plane/sphere/cylinder/cone. — [repo](https://github.com/lingxiaoli94/SPFN), [arXiv](https://arxiv.org/pdf/1811.08988)
- **ParSeNet** — Sharma, Liu, Kalogerakis, Maji, Chaudhuri, Mech; ECCV 2020; arXiv 2003.12181; DOI 10.1007/978-3-030-58571-6_16. [S] Segments into primitives and B-spline patches; introduces ABCParts; reports segmentation IoU 81.20 versus 69.01 for SPFN with points+normals. — [project](https://hippogriff.github.io/parsenet), [arXiv](https://arxiv.org/pdf/2003.12181v4)
- **HPNet** — Yan, Yang, Ma, Huang, Vouga, Huang; ICCV 2021; arXiv 2105.10620. [S] Hybrid representations with mean-shift clustering; MIoU 91.3 / 78.1 on ANSI / ABCParts with points only; pretrained ABC model and about 69 GB preprocessed data. — [repo](https://www.github.com/SimingYan/HPNet), [CVF PDF](https://openaccess.thecvf.com/content/ICCV2021/papers/Yan_HPNet_Deep_Primitive_Segmentation_Using_Hybrid_Representations_ICCV_2021_paper.pdf)
- **PrimitiveNet** — Huang, Zhang, Sun; ICCV 2021, pp. 15343-15353. [S, citation metadata only] Local primitive embedding with adversarial metric. — [cited in Point2CAD](https://arxiv.org/html/2312.04962v1)
- **Point2Cyl** — Uy, Chang, Sung, Goel, Lambourne, Birdal, Guibas; CVPR 2022; arXiv 2112.09329. [S] Decomposes a point cloud into extrusion cylinders (sketch plus extrude). — [arXiv](https://arxiv.org/pdf/2112.09329), [project](https://point2cyl.github.io)
- **BPNet** — Fu et al.; IJCAI 2023; arXiv 2307.04013. [S] Bezier primitive segmentation. — [arXiv](https://arxiv.org/pdf/2307.04013), [repo](https://github.com/bizerfr/BPNet)
- **SED-Net** — see B2; surface and edge detection jointly for primitive fitting. [V repo] — [repo](https://github.com/yuanqili78/SED-Net)
- **Point2CAD** — Liu, Obukhov, Wegner, Schindler; CVPR 2024, pp. 3763-3772; arXiv 2312.04962. [V] Pipeline: pretrained segmentation (ParSeNet or HPNet), fit plane/sphere/cylinder/cone or a neural freeform surface per cluster, then obtain edges by pairwise surface intersection and corners by intersecting adjacent edges. Intersections are computed numerically on triangle meshes because analytic intersections of freeform surfaces are "extremely complicated, and potentially unstable"; surfaces are trimmed to a margin around supporting points; edges are kept only near input points. Stated limits: sensitive to segmentation quality, not end-to-end, edges only in discretised form. Outperforms ComplexGen on most metrics on ABC. — [paper](https://arxiv.org/html/2312.04962v1), [CVF](https://openaccess.thecvf.com/content/CVPR2024/html/Liu_Point2CAD_Reverse_Engineering_CAD_Models_from_3D_Point_Clouds_CVPR_2024_paper.html)
  - Running it [V repo]: input is `(x, y, z, s)` with `s` the surface ID per point; Docker image `toshas/point2cad:v1`; ParSeNet weights bundled; outputs a `topo` artifact with reconstructed edges and corners. Licence conflict: README text says CC-BY-NC 4.0, repository sidebar says Apache-2.0. — [repo](https://github.com/YujiaLiu76/point2cad)
- **Split-and-Fit / NVD-Net** — Liu, Chen, Pan, Cohen-Or, Zhang, Huang; ACM TOG 43(4) (SIGGRAPH 2024); arXiv 2406.05261. [V repo] Predicts the Voronoi diagram of the B-rep primitives, then fits one primitive per cell; top-down, so primitive count and adjacency come from the partition. GPL-3.0; checkpoint and Docker provided; accepts points with or without normals; full training set (about 1.5 TB) not distributed. — [arXiv](https://arxiv.org/abs/2406.05261), [repo](https://github.com/yilinliu77/NVDNet)
- **Mesh2Brep** — "B-rep Reconstruction via Robust Primitive Fitting and Intersection-aware Constraints", TVCG 2025. [S, via curated list only; paper not opened] — [awesome-brep-reconstruction](https://github.com/Bigger-and-Stronger/awesome-brep-reconstruction)
- **Point2Primitive** — direct primitive prediction for CAD reconstruction from point clouds. [S] — [arXiv 2505.02043](https://arxiv.org/pdf/2505.02043)
- **DualBrep** — dual-field continuous B-rep representation; argues primitive-fitting pipelines struggle with clean boundaries and topological consistency; compares with NVDNet on ABC. [S, not opened] — [arXiv 2606.31579](https://arxiv.org/html/2606.31579)
- **Autoregressive B-Rep Shape Generation with Parametric Surfaces** — builds a 583K-instance point-cloud-to-CAD set from ABC. [S, not opened] — [arXiv 2607.17093](https://arxiv.org/pdf/2607.17093)
- **PolyFit** — plane-intersection hypothesis and selection; in CGAL. [S] — [CGAL](https://doc.cgal.org/latest/Polygonal_surface_reconstruction/)
- **Lu et al. 3D line detection** — plane segmentation then line extraction. [S] — [code](https://github.com/xiaohulugo/3DLineDetection)
- Relation to weld seams: this family reconstructs edges as surface-surface intersections, the same construction as WeldSet's ground truth, so it transfers directly for fillet/T/lap seams between distinct fitted surfaces; it does not transfer to butt or edge joints, where both sides belong to one fitted plane and segmentation merges them, and it returns every surface pair's intersection, including the faces of a single plate.

### Inferences
- A two-row experiment would isolate what limits this mechanism on weld seams: (a) Point2CAD with oracle per-face IDs (upper bound of "fit and intersect"), (b) the same with oracle per-part IDs added to filter intersections to face pairs from different parts. The gap between (a) and (b) is the measured value of object-level segmentation, which is the requester's central claim.
- Primitive-segmentation networks trained on ABCParts segment by surface type and continuity, not by part. Two coplanar plates butted together are one plane to them; two plates in a T are two planes whether or not they belong to different parts. They provide face boundaries, not part boundaries.
- Point2CAD's margin trimming and "keep edges near input points" rule means a seam hidden under a weld bead or in a tight root would be dropped; this matters for post-weld scans but not for pre-weld fit-up scans.

### Gaps
- Whether any 2025-2026 method computes analytic (closed-form) primitive-primitive intersection curves rather than mesh intersections was not established; Mesh2Brep's "intersection-aware constraints" may be relevant but was not read.
- Handling of tangent-continuous or coplanar adjacent surfaces is not discussed in Point2CAD; no paper found that addresses it explicitly.

---

## B4. Which methods could run as an additional baseline on a weld-seam point-cloud benchmark with modest effort

### Takeaway
Three additions cover the reviewer risk at low cost: CGAL's VCM as the strong classical baseline, one pretrained learned detector with a working inference script (PI3DETR, or PCEDNet for a CPU-only per-point classifier), and Point2CAD with oracle segmentation as the ceiling of the fit-and-intersect mechanism. ComplexGen and DEF are verified to exist with weights but are costly to stand up.

### Cited Findings
- CGAL VCM: two function calls (`compute_vcm`, `vcm_is_on_feature_edge`), three parameters (offset radius, convolution radius, threshold). — [CGAL example](https://doc.cgal.org/6.2/Point_set_processing_3/Point_set_processing_3_2edges_example_8cpp-example.html)
- PCL / Open3D boundary detection: one call each with radius and angle threshold. — [PCL](https://pointclouds.org/documentation/boundary_8hpp_source.html), [Open3D](https://www.open3d.org/docs/latest/python_api/open3d.t.geometry.PointCloud.html)
- CGAL Efficient RANSAC and region growing for the plane/cylinder fitting stage. — [CGAL Shape Detection](https://doc.cgal.org/5.6/Shape_detection/index.html)
- PI3DETR: `python predict_pi3detr.py --config configs/pi3detr.yaml --checkpoint checkpoints/checkpoint.ckpt --path your_file.ply`; checkpoint on Zenodo; supports .ply/.obj/.pt/.xyz. — [repo](https://github.com/fafraob/pi3detr)
- PCEDNet: pretrained networks and data on Zenodo; about 2.1k weights; CPU classification about 500k points/s; GLS precomputation dominates runtime. — [Zenodo](https://zenodo.org/record/7230148), [paper](https://arxiv.org/html/2011.01630v4)
- NerVE: MIT, demo checkpoints, 64^3 grid; own-data preparation via `utils/prepare_data`. — [repo](https://github.com/uhzoaix/NerVE)
- Point2CAD: Docker image, input `(x,y,z,s)`, ParSeNet weights included. — [repo](https://github.com/YujiaLiu76/point2cad)
- NVDNet: Docker with checkpoint, GPL-3.0. — [repo](https://github.com/yilinliu77/NVDNet)
- Lu et al.: standalone C++. — [repo](https://github.com/xiaohulugo/3DLineDetection)
- DEF: pretrained point-based and image-based networks; repository archived. — [repo](https://github.com/artonson/def)
- ComplexGen: weights available but needs Gurobi and Mosek licences, a Windows build for refinement, and about 10 minutes per model for complex extraction. — [repo](https://github.com/guohaoxiang/ComplexGen)
- HPNet / SED-Net: pretrained weights, ParSeNet-style environment. — [HPNet](https://www.github.com/SimingYan/HPNet), [SED-Net](https://github.com/yuanqili78/SED-Net)

### Inferences
Effort ranking (my judgement from the verified install requirements):
1. Hours: CGAL VCM; PCL/Open3D boundary; Bazazian-style eigenvalue variant; CGAL RANSAC plus analytic plane/cylinder intersection.
2. A day or two: PI3DETR (checkpoint plus predict script); PCEDNet (pretrained, but needs the authors' GLS descriptor pipeline); Point2CAD with oracle `s`; Lu et al.
3. Several days: NerVE (data preparation to 64^3 grid); NVDNet; HPNet or SED-Net as the segmentation front-end for Point2CAD.
4. Not modest: ComplexGen; DEF (archived, patch/view fusion pipeline); PIE-NET (TensorFlow 1.4); PC2WF (old MinkowskiEngine); SepicNet (no code).
- Expected behaviour to state in advance: all of these should score well on "is there a crease here" and poorly on "is this crease a seam", which converts the reviewer objection into a result. The domain gap should also be stated: all pretrained weights come from ABC single-part shapes normalised to a unit box, not thin-plate assemblies.

### Gaps
- None of these was actually run in this research; effort estimates are from READMEs, not from execution.
- PI3DETR's licence type was not read (a LICENSE file exists).

---

## C1. Assembly / joint / mating datasets: do any label inter-part contact that could be read as weld seams?

### Takeaway
The Fusion 360 Gallery Assembly dataset is the only one found that labels inter-part contact on exact geometry: pairs of B-rep faces from two bodies that are coincident or within 0.1 mm, tied to a joint. Contacts are faces, not curves, and "Rigid" is the nearest joint type to a weld; no dataset labels welds. AutoMate labels mates relative to B-rep topology (62.1% "FASTENED") without contact geometry. Fracture and mating datasets (Breaking Bad, Neural Shape Mating, 2BY2) label poses, not interface curves.

### Cited Findings
- **Fusion 360 Gallery Assembly Dataset / JoinABLe** — Willis, Jayaraman, Chu, Tian, Li, Grandi, Sanghi, Tran, Lambourne, Solar-Lezama, Matusik; "JoinABLe: Learning Bottom-up Assembly of Parametric CAD Joints"; CVPR 2022; arXiv 2111.12772. [V docs] Assembly data: 8,251 assemblies, 154,468 parts. Joint data: 19,156 joint sets, 32,148 joints, 23,029 unique parts. Formats: .smt (native B-rep), .step, .obj (triangles grouped by B-rep face, edges as polylines), .json, graph JSON. — [assembly docs](https://github.com/AutodeskAILab/Fusion360GalleryDataset/blob/master/docs/assembly.md), [joint docs](https://github.com/AutodeskAILab/Fusion360GalleryDataset/blob/master/docs/assembly_joint.md), [arXiv](https://arxiv.org/abs/2111.12772v2)
  - Contacts [V]: "faces that are coincident or within a tolerance of 0.1mm" when the joint is assembled; each contact has `entity_one` and `entity_two` (body, surface type, point on entity, bounding box, face index) and, in joint data, a `joint_index`. No edge-level or curve-level contacts are described.
  - Joints [V]: defined by `BRepFace` or `BRepEdge` entities with indices, an `axis_line`, and a transform to assembled coordinates; seven types: Rigid, Revolute, Slider, Cylindrical, PinSlot, Planar, Ball. No weld type.
  - Holes [V]: found with Autodesk Shape Manager feature recognition; 24 hole types.
  - Relation: a contact entry is a labelled pair of faces from two different parts, which is the relational label WeldSet needs; the seam itself would be the boundary of the contact patch (where it meets exterior faces), which is derivable from the B-reps but not provided. Rigid joints include bolted, glued and press-fit connections, so "rigid plus contact" is necessary but not sufficient for a weld.
- **ASAP** — Tian, Willis et al.; ICRA 2024; arXiv 2309.16909. [S] 2,146 assemblies of 3 to 50+ parts filtered from Fusion 360 Gallery Assembly plus a real mechanical set, for physically feasible sequence planning. — [project](https://asap.csail.mit.edu), [arXiv](https://arxiv.org/abs/2309.16909)
  - Relation: provides watertight multi-part assemblies in assembled pose, useful as extra geometry; labels are sequences, not contacts.
- **AutoMate** — Jones, Hildreth, Chen, Baran, Kim, Schulz; ACM TOG 40(6) (SIGGRAPH Asia 2021); arXiv 2105.12238. [S] Scrape of public Onshape documents: 255,213 assemblies with at least one mate (3,989,164 mates); after deduplication 92,529 unique assemblies and 541,635 unique mates; mate types led by FASTENED 62.1%, REVOLUTE 12.7%, PLANAR 11.8%; mates are "defined relative to BREP topology rather than in world coordinates"; released as parquet tables on Zenodo/Dryad. — [project](https://grail.cs.washington.edu/projects/automate), [arXiv](https://arxiv.org/pdf/2105.12238), [Zenodo](https://zenodo.org/record/7776208), [Dryad](https://datadryad.org/dataset/doi:10.5061/dryad.2547d7wvw)
  - Relation: the largest source of real multi-part B-rep assemblies; a FASTENED mate fixes two parts rigidly but says nothing about contact faces or welding, so seams would have to be computed geometrically from the mated parts.
- **Breaking Bad** — Sellan, Chen, Wu, Garg, Jacobson; NeurIPS 2022 Datasets and Benchmarks; arXiv 2210.11463. [S] More than one million fractured objects simulated from about ten thousand base models. — [site repo](https://github.com/Breaking-Bad-Dataset/Breaking-Bad-Dataset.github.io), [arXiv](https://arxiv.org/abs/2210.11463v1)
  - Relation: fracture surfaces are rough matched interfaces between fragments of one object; the label is a pose, and geometry is unlike machined plate joints.
- **Neural Shape Mating** — Chen, Li, Turpin, Jacobson, Garg; CVPR 2022; arXiv 2205.14886; DOI 10.1109/CVPR52688.2022.01239. [S] 200K shape pairs, 11 categories, made by cutting meshes with different cut types; predicts poses that mate two parts. — [arXiv](https://arxiv.org/abs/2205.14886)
  - Relation: same "ground truth by construction" philosophy; label is pose, mating interface is implicit.
- **2BY2** — Qi et al.; CVPR 2025; arXiv 2504.06961. [S] 1,034 instances / 517 object pairs, 18 everyday pairwise assembly tasks with pose and symmetry labels. — [arXiv](https://arxiv.org/abs/2504.06961)
- **MUSE** — "Benchmarking Assembly Structure and Interface Geometry in Multi-Component Text-to-CAD Generation". [S, title and URL only; not opened] — [arXiv 2605.28579](https://arxiv.org/pdf/2605.28579)
- **Interface computation in CAD assemblies (method, not dataset)** — Jourdes, Bonneau, Hahmann, Leon et al.; "Computation of components' interfaces in highly complex assemblies"; Computer-Aided Design 2014, DOI 10.1016/j.cad.2013.08.029. [S] Takes B-rep models and automatically produces precise geometric interfaces; defines an interface as "the imprint of one component onto another"; ray-casting based; notes that no standard for exporting geometric interfaces is effectively implemented in industrial CAD software. — [CORE PDF](https://core.ac.uk/download/49760706.pdf)
  - Relation: the boundary of an imprint is the candidate weld line; this is the CAD-side formalisation of WeldSet's seam definition and a better citation for it than any welding paper.

### Inferences
- Reading F360 contacts as weld seams requires two steps nobody has published: (1) filter to Rigid joints whose contact is plane-plane, plane-cylinder or cylinder-cylinder, (2) compute the contact patch boundary on exterior faces. This would give a real-design counterpart to WeldSet's synthetic assemblies, with exact geometry, at the cost of not knowing which rigid contacts are actually welded.
- F360's 0.1 mm coincidence tolerance is a concrete, citable precedent for a contact/fit-up threshold when defining which face pairs constitute a joint.
- For a butt joint, the F360 contact entry would be the two abutting end faces; the seam lies on the exterior at the contact patch boundary where the adjacent faces are coplanar. This is the one data representation found in which a 180 degree joint is expressible, which supports the requester's claim that butt joints need a part-level relation, not a surface-level feature.

### Gaps
- Joint-type frequencies in the F360 joint data were not on the documentation pages read.
- How AutoMate mates reference geometry in detail (mate connectors and their owning topology) was not confirmed beyond the abstract-level statement.
- Fabrica and NVIDIA MatchMaker were searched for and not found.
- No assembly dataset found with contact curves as explicit labels.

---

## C2. CAD datasets or standards that label welds specifically

### Takeaway
No public CAD dataset with weld labels was found. Welds appear in three other forms: a rule-based CAD method that recognises weld paths as inter-body intersection curves (Tran et al. 2021), STEP/PMI standardisation work on weld symbols (NIST), and patents on identifying weldment features or seams in B-rep models.

### Cited Findings
- **CAD integrated automatic recognition of weld paths** — Tran, Lobov, Kaasa, Bjelland, Midling; Int. J. Adv. Manuf. Technol. 115 (2021), pp. 2145-2159; DOI 10.1007/s00170-021-07186-0. [S, abstract level] Extracts the curves where solid bodies intersect in an assembly, generates cross-sections along them and uses 2D ray casting to judge accessibility; implemented in Siemens NX with the NXOpen Python API; reports recognising almost all weld lines within minutes; known exceptions are "intersection lines located deep within notched joints and geometries weldable through sequential assembly". A 2023 follow-up in the same journal (vol. 126, pp. 1175-1187) generates robot weld programs from CAD. — [Springer](https://link.springer.com/article/10.1007/s00170-021-07186-0), [SINTEF listing](https://www.sintef.no/en/publications/publication/2132861)
  - Relation: the same seam definition as WeldSet (inter-body intersection curve) applied to real CAD assemblies, in a manufacturing journal rather than a welding-perception one; no dataset is released as far as the abstract shows.
- **STEP weld information model** — NIST GCR 15-988: evaluation of proposed STEP ARM EXPRESS models for screw threads and welds, based on AWS A2.4:2012 and ISO 2553:2013, initiated by the LOTAR consortium to extend ISO 10303-242. [S] — [NIST GCR 15-988](https://nvlpubs.nist.gov/nistpubs/gcr/2015/NIST.GCR.15-988.pdf)
- **AP242 PMI EXPRESS models** — NIST publication on ISO TC 184/SC 4 PMI EXPRESS models; models include representations for "welding symbols" among other PMI symbology. [S] — [NIST](https://www.nist.gov/publications/iso-tc-184sc-4-product-and-manufacturing-information-pmi-express-models)
- **ISO 2553** — welding symbol standard; fifth edition 2019. [S] — [ISO news](https://www.iso.org/news/ref2471.html)
- **CAx-IF PMI recommended practices** for AP242. [S; welding-symbol coverage not confirmed] — [rec. practices v4.0.4](https://www.mbx-if.org/home/wp-content/uploads/2024/06/rec_pracs_pmi_v404.pdf)
- **Patents** [S, titles and snippets only]: "Method and system of identifying a weldment feature" (defines a weldment as joining two different parts, or joining/touching/near-touching regions in a part, on B-rep solids) — [USPTO 12485498](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12485498); "Method and apparatus of identifying welding seams of a welding object" (seams as intersection lines between two bodies found by ray tracing or standard intersection algorithms) — [USPTO 10960483](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10960483).
- Adjacent learning work, not weld-labelled CAD [S]: GNN weld detection and localisation in point clouds for laser-weld inspection (GM / Northwestern) — [PDF](https://pingguo.mech.northwestern.edu/assets/pdf/gnn_weld.pdf); spot-weld position prediction with GANs on 2D images — [Univ. Twente](https://research.utwente.nl/en/publications/generative-adversarial-networks-for-spot-weld-design/).
- B-rep feature-recognition datasets checked for weld classes: MFCAD++, HybridCAD++ (36 additive/subtractive classes), CBF. None lists a weld class in the material read. [S] — [HybridCAD++](https://data.mendeley.com/datasets/m966nfzrhc/1), [BRepFormer](https://arxiv.org/html/2504.07378v3)

### Inferences
- The claim "there is no public CAD dataset with weld or weld-symbol labels" is supported by absence across five targeted searches, not by a source that states it. It should be worded as "we found none".
- AP242 can carry weld symbols as PMI, so weld-labelled CAD could exist in principle wherever companies author semantic weld PMI; the search surfaced no public corpus of such files and no learning work that consumes them.
- The patent definition "joining of two different parts, or touching/near-touching regions in a part" is close to WeldSet's seam definition and broadens it to self-contact within one part (for example a rolled tube's longitudinal seam), a case the two-different-parts definition excludes.

### Gaps
- Whether the proposed weld ARM models were adopted into a published AP242 edition was not confirmed.
- Tran et al. full text was not accessible (publisher redirect); joint-type coverage, including butt joints, is unverified.
- SolidWorks/Inventor weldment feature data in public corpora (for example in ABC's FeatureScript files) was not investigated.

---

## C3. Distinguishing inter-part boundaries from intra-part edges in point clouds of assemblies

### Takeaway
I found no public point-cloud benchmark of mechanical assemblies with part-instance labels or inter-part boundary labels. The nearest work is in CT volumes (boundary detection then graph partitioning into parts), a Dassault patent on segmenting assembly point clouds into parts, and B-rep-side instance partitioning (STEP-Parts). This gap is where WeldSet has no direct competitor.

### Cited Findings
- **Deconstruct to reconstruct: an automated pipeline for parsing complex CT assemblies** — Lippmann, Remme, Hamprecht; Machine Vision and Applications 37 (published November 2025; issue dated 2026). [S] Synthetic, physically accurate CT scans of seven assemblies with up to 3,600 parts (six LEGO car models and a T-Rex as industrial proxies), instance and semantic labels; a 3D boundary-detection network trained only on simulated scans followed by graph partitioning; reported to generalise to real CT. Data on Zenodo, about 39.6 GB. — [Springer](https://link.springer.com/article/10.1007/s00138-025-01717-5), [Zenodo](https://zenodo.org/records/15730445)
  - Relation: the same decomposition WeldSet argues for (detect inter-part boundaries, then partition into parts), but in volumetric CT where interfaces are visible inside the material; in a surface point cloud a tight butt interface leaves no signal.
- **Segmenting a 3D modeled object representing a mechanical assembly** — patent. [S] Segments an assembly so each segment matches a part or group of parts; for point clouds assigns each point to a part. — [USPTO 11893687](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/11893687)
- **STEP-Parts** — [V abstract] deterministic geometric instance partitions from STEP B-reps; merges adjacent faces only when they share an analytic primitive type and meet a near-tangent continuity criterion. — [arXiv 2604.14927](https://arxiv.org/abs/2604.14927)
  - Relation: "instance" here is a geometric region within one solid, not a part of an assembly; useful as a face-level oracle, not a part-level one.
- **Primitive-segmentation benchmarks are single-component**: ANSI mechanical components and ABCParts. [S] — [HPNet](https://www.github.com/SimingYan/HPNet)
- **CAM/CAD Point Cloud Part Segmentation via Few-Shot Learning** — [S, title only] — [arXiv 2207.01218](https://arxiv.org/pdf/2207.01218)
- **Fusion 360 Gallery Assembly** provides per-body geometry in assembled pose, so part-instance labels for sampled point clouds can be generated, though no such point-cloud benchmark is published with it. [V docs] — [assembly docs](https://github.com/AutodeskAILab/Fusion360GalleryDataset/blob/master/docs/assembly.md)
- **BoundED** separates open-surface boundary from sharp edge at point level. [S] — [arXiv 2210.13305](https://arxiv.org/abs/2210.13305v1)

### Inferences
- The geometry-processing literature treats "edge" as a property of one surface; the assembly literature treats "joint" as a property of two B-reps. No work found connects them at the point-cloud level, which is exactly the object-level segmentation dependence the requester's experiments expose.
- A defensible framing for the thesis: weld-seam extraction equals sharp-feature detection plus part-instance segmentation plus a pairing rule, and the middle term is unaddressed in both literatures for scanned mechanical assemblies.
- Sampling F360 or ASAP assemblies into point clouds with per-point body IDs would give a real-design test of whether a learned instance segmenter can recover part boundaries, complementary to WeldSet's parametric parts.

### Gaps
- No source states outright that such a benchmark does not exist; the conclusion rests on targeted searches returning none.
- PartNet-style part segmentation on mechanical assemblies and scan-based assembly inspection literature were not searched in depth.
- The few-shot CAM/CAD part segmentation paper (arXiv 2207.01218) was not opened; it may segment semantic parts of single objects rather than assembly instances.
