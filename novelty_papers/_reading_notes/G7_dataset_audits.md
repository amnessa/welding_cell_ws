# G7 reading notes: the dataset audits against contribution 4

*21 December 2026. Gates the "generator with analytic ground truth" claim in `Novelty check after full-text reading.md` (section "Contribution 4"). Source: every `.md` in `dataset_audits/` (52 public items, A01 to A68, plus `WeldSet.md`), with `WeldSet_facts.json` and the two WeldSet profiles. The audits were made on 12 and 13 December 2026 and were not re-checked here. No sample image was opened for this note.*

Audit ids with no file in the folder, so not covered here: A13, A14, A15, A17 (only A17f exists), A18, A19, A21, A22, A25, A26, A34, A40, A42, A46, A47, A48, A50. The IEEE DataPort pipe set named in `README.md` (Lee 2026) has no audit.

Short forms in the table:
- **twins** = paired real and synthetic data.
- **free login** = a Roboflow account is needed to export.
- "not stated" = the files and paper say nothing. "none" = the thing is absent.

## 1. One row per audited item

| id | name | owner / source | licence | modality | real or synthetic | joint types | size | how truth was made | seam label type | fit-up modelled? | tack labels? | accessibility labels? | twins? | paper? | downloadable? |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| A01 | weldment-dataset | RoboticsNetworkTrieste (GitHub), fork of Ma Fangchang's SMCAD | MIT (copyright line is the upstream's, 2024) | CAD (STEP); simulated scan cloud (D435 and Zivid models) | synthetic generator | T, corner, lap, cruciform, pipe branch, bar on plate; no butt, no edge | 0 shipped; default run 199 parts, 8,133 weld seams | CAD B-rep rule: the repository's own concave-edge detector on one fused solid | 3D polyline per B-rep edge (7,044 of 8,133 are two end points); scans unlabelled | no: members fused, gap 0 on every seam; only a cruciform arm eccentricity | none | welding position (ISO 6947) only; no reach rule | none | none | yes (code only) |
| A02 | CAD-Welding-Syn (`cad_welding_syn_v1`) | Hugging Face user tancilon | not stated | RGB, depth, CAD (STEP, OBJ, USD) | synthetic, rendered | T, corner, flare lap (read from geometry; not labelled) | 3,000 variants, 58,000 frames, 32.9 GB | CAD contact curve (code not shipped) | 3D polyline per view (1 mm) and 2D mask | no: zero gap, 90° | none | none | same classes and intrinsics as A04; no per-scene twin | none | yes |
| A03 | `cad_welding_real_v1` | Hugging Face tancilon | not stated | RGB, depth (EXR), part masks | real; about 60 % are augmented copies | T, corner, flare lap (by eye) | 3,887 files, about 1,469 distinct captures, 1,105 with metric depth | part masks from the ISAT tool | none | no | tacks present, unlabelled | none | same classes as A02; no twin | none | yes |
| A04 | `seamdet-weld-v1` | Hugging Face tancilon | not stated | RGB-D, STEP CAD, CAD-sampled clouds, 15 sensor clouds | real, with CAD | T, corner, flare lap | 559 real frames, 8 CAD workpieces | part masks; poses on 444 frames, origin not stated | none | no: CAD assumes exact contact | tacks present, unlabelled | none | same classes as A02; CAD per workpiece; no per-scene twin | none | yes |
| A05 | SeamForge3D | GitHub XIAODUOLU | none stated | mesh; simulated multi-view scan cloud | synthetic generator | T only | 15 assemblies shipped, no scans; default run 640 scenes, 1,096 seams | closed-form construction | 3D polyline (321 points), full and visible seam, per-point heat, offset, tangent | no: zero gap, 90° | none | none | none (real set planned) | none | yes |
| A06 | SeamTracking | Hugging Face xmuczq (Chu et al., Xiamen) | CC-BY-4.0, plus terms of three Roboflow sources | laser stripe on grey image | real, in-process | butt, lap, inside corner, outside corner, transition (classes 0 to 4, unnamed in files) | 2,222 labelled images plus test extras | hand annotation (LabelMe) | 2D key points with surface directions | no (opening in pixels only) | paper says tacked seams are included; not labelled | none | none | yes, IEEE TII 2026 | yes (rate-limited) |
| A07 | RGB-D Coating Dataset | GitHub Seize-Future (Lin et al.) | none stated | RGB, depth, robot-taught 3D path | real | none: sealant paths, not weld joints | 3 samples public; README claims 130 (1,690 groups) | hand 2D polyline; robot-taught 3D path | 2D polyline and mask; 3D points with tool pose | no | none | none | none | yes, IEEE/ASME TMECH 2026 (not read) | partly (3 samples) |
| A08 | seam-FIND | GitHub Babapei | none stated | depth image and cloud (toy) | synthetic toy | none (a plane with a dent) | 0 shipped | closed-form toy | 3D point labels (binary) | no | none | none | none | none | yes (code only) |
| A09 | `welding_robot_dataset` | Hugging Face zbx111 | Apache-2.0 (README header only) | XYZ cloud (line-scan lidar) | real | not stated | 167 clouds, 59.9 M points | none | none | not stated | not stated | none | none | none | yes |
| A10 | PathGeneration (WeldNet, PointROINet) | GitHub Yunkai-Ma (CASIA) | none stated | RGB images; XYZ clouds (not paired) | real | butt (V groove), lap, fillet | 300 images, 93 clouds, 3 workpieces | hand boxes (2D); 3D band, origin not stated | 2D end-point boxes; 3D binary band about 50 mm wide | no | none | none | none | yes, IEEE TIE 2024 and ESWA 2024 | yes |
| A11 | weld-joint-segments | Kaggle derikmunoz | not stated | RGB | real | butt, T (file names) | 1,619 distinct images | colour threshold (algorithm) | none (workpiece silhouette) | no | none | none | none | none | yes |
| A12 | Point-cloud Edge and Corner Detection | GitHub Merium88 | none stated | one XYZ cloud | real | not stated | 1 cloud | none | none | no | none | none | none | yes, IROS 2018 | yes |
| A16 | Robotic welding Yolov8 segmentation | Zenodo 18790743 (Korichi, Chekir, USTHB) | CC-BY-4.0 | RGB (CAD-viewer screenshots) | synthetic, flat-shaded | not labelled | 450 sources, 1,216 images after augmentation | hand polygons | 2D mask band | no | none | none | none | none | yes (DOI) |
| A17f | welding joint | Roboflow mtech-jbcbo | CC-BY-4.0 | RGB | real | butt | 173 images (62 also in A35) | hand polygons | 2D mask on the gap | no | none | none | none | none | yes (free login) |
| A20 | Tandem-GMAW data, layer-1 scans | Zenodo 21824586 (BAM) | CC-BY-4.0 | laser line-scan cloud and mesh, robot path, process signals | real | butt (V groove) | 5 pre-weld scans (of 30 archives) | robot torch path while welding, not an annotation | 3D polyline (torch path) | no (real flank scatter, unlabelled) | not checked | none | none | yes, Data in Brief 2026 | yes |
| A23 | `seam_detection` | GitHub thillRobot (Tennessee Tech) | GPL-3.0 | lidar XYZ clouds; CAD (SolidWorks, PLY) | real, with CAD | T (fillet) | 84 distinct sweeps; 4 workpieces with CAD | none (config seams are placeholders); nominal poses | none | no | none | none | per-part CAD twin; no per-scene twin | yes, ASME IDETC 2022 | yes |
| A24 | `roboweldar-weld-seam-detection` | GitHub ikh-innovation | Apache-2.0 | code only | none | none | no data | none | none | no | none | none | none | none | yes (code only) |
| A27 | Weld_seam_mlp_6D_4D | GitHub AreSpaceMen | none stated | XYZ cloud | real | not stated | 4 workpieces, 5 seams | hand crops in CloudCompare | 3D point labels (a band) | no | none | none | none | none | yes |
| A28 | RCIM weld seam classes | GitHub anubhav9369 | none stated | RGB | real, post-weld | none (bead on a plate) | 2,000 images | hand masks (inferred) | 2D bead mask | not applicable | none | none | none | bundles a 2019 RCIM paper by other authors | yes |
| A29 | Weld-Seam-Detection | GitHub Xi-Hsu | none stated | RGB with laser stripe | real | none (a block) | 30 images | none (pipeline output) | none | no | none | none | none | none | yes |
| A30 | Mendeley `7zpzx67gpf` | Mendeley Data (authors of a MiC paper) | CC-BY-4.0 | IFC model, DWG, tables | design data, no sensor | T (rectangular hollow sections) | 1 model, 14 beams | computed from the IFC model by the authors' software | nominal weld segments from point pairs | no (nominal) | tack-target points, 4 per side per beam | none | none | yes (paper named; venue not stated) | yes (browser only) |
| A31 | seamplan | GitHub malikwaqas077 | none stated | drawn images, IFC schedules | invented drawings | fillet, square butt, single V | 24 schedules, 119 images | drawing parameters | none as a curve | yes, but only as illustrative gap ranges in drawings | none | none | none | none | yes |
| A32 | distance-measurement-on-the-photo | Kaggle bscalmet | not stated | RGB | real, tacked | pipe butt | 70 distinct photos | none | none | gaps visible, unlabelled | tacks present, unlabelled | none | none | none | yes |
| A33 | IMPROVED_CPDA | GitHub HUGTHAHAHA | none stated | laser stripe on grey image | real | T or corner (one joint) | 120 frames | none | none | no | none | none | none | Applied Sciences 2023 (from the brief; not checked) | yes |
| A35 | welding_joints | Roboflow derik-munoz-solis | CC-BY-4.0 (in the re-export) | RGB | real | butt, "T" (closer to a corner joint) | 1,265 frames of 5 arrangements | hand boxes | box round the whole workpiece | no | none | none | none | none | yes (free login) |
| A36 | Welding Object ROI + Seam Detection | Roboflow, owner not stated | CC-BY-4.0 (JSON only) | RGB | real | butt only (line, arc, S-curve, T-junction shapes) | 741 images, about 500 distinct placements, 4 workpieces | hand polygons | 2D thin polygon on the seam, plus workpiece outline | no | none | none | none | none | yes (free login) |
| A37 | ml2d | Roboflow (López-Fuster et al., from the brief) | CC-BY-4.0 | grey image | real | T, corner | 41 files, 36 distinct pictures | hand boxes | 2D key points (corner start and end) | no | none | none | none | Machines 2024 (from the brief; not checked) | yes (free login) |
| A38 | Welding Joint Detection | Roboflow venkatchand09 (A35 frames) | CC-BY-4.0 (right to relicense unclear) | RGB | real | butt, "T" | 282 frames | hand boxes | box round the workpiece | no | none | none | none | none | yes (free login) |
| A39 | weld-1 | Roboflow, owner not stated | CC-BY-4.0 (JSON only) | RGB | real, mostly tacked | flange to pipe (a circle) | 15,969 images (about 4,000 near-duplicate groups), 61,354 polygons | hand polygons | 2D thin polygons: open seam, tack, bead | no (gaps visible, unmeasured) | yes: 19,114 physical tacks, 2D polygons | none | none | none | yes (free login) |
| A41 | G1ow9711/Dataset | GitHub G1ow9711 (a customer project's data) | none ("grants no licence") | STEP CAD; CAD-sampled clouds | synthetic (116 production CAD, 40 generated) | T (fillet) | 157 workpieces, 8,402 seams | planning-tool export, attributes reviewed by people | 3D polyline per segment (1 mm); start and end rows | no (nominal CAD) | none | attributes: torch-clearance split flags, overhang, stop-plate distances | none | none | yes |
| A43 | generative-welding | GitHub luoyanai (Yan Luo) | none stated | mesh, seam polyline, robot trajectory | synthetic generator | butt, lap, T, corner, pipe to flange | 62 assemblies shipped, 1 seam each | closed-form construction | 3D polyline with per-point torch direction | partly: root gap fixed (1.0 or 0.3 mm on butts, 0 elsewhere), not varied | none | one author-selected accessible seam, plus a collision-check flag | none | none | yes |
| A44 | laser-tracking-weld-seams | GitHub thillRobot | GPL-3.0 | laser stripe on grey image | real, in-process | T (fillet) | 9 recordings, 2,916 frames | tracker output | 2D key point (algorithm) | no | none | none | none | IDETC 2026 named in README (not read) | yes |
| A45 | `aiws5.2-dataset-balanced` | Hugging Face tancilon | not stated | RGB-D | real; 2,563 augmented | not stated (4 workpiece classes) | 4,291 frames | part masks (ISAT) | none | no | not stated (tacked or welded) | none | none | none | yes |
| A49 | robot-version/welding (FR5 twin) | Gitee robot-version | none (own packages say "Proprietary") | code: rendered depth to line-laser profiles | synthetic recipe, post-weld | T (fillet), one panel | 0 shipped | closed-form weld beads, not written to output | none in the output | no | none | none | sensor twin of a real rig; no real scans shipped | none | yes (code only) |
| A51 | data_v3 | Roboflow walnut-ktbgu | CC-BY-4.0 | RGB | real, tacked | T and fillet plate joints | 200 images | hand boxes | box along each seam; end-point boxes | no | yes: 266 physical tacks, 2D boxes | none | none | none | yes (free login) |
| A52 | welding jointb | Roboflow college-izka9 | CC-BY-4.0 | RGB | real | butt | 64 images (56 also in A17f) | hand polygons | 2D mask on the gap | no | none | none | none | none | yes (free login) |
| A53 | Butt welding | Roboflow (UFSM) | CC-BY-4.0 | laser stripe on grey image | real, partly in-process | butt | 203 images | hand boxes | box on the stripe gap | no | none | none | none | none | yes (free login) |
| A54 | weld_key_points | Roboflow master-z1pmu | CC-BY-4.0 | RGB | real | butt | 340 images | hand key points | 2D line from 2 end points | no | none | none | none | none | yes (free login) |
| A55 | Schweißkantenerkennung | Roboflow smams | CC-BY-4.0 | grey thumbnails | real, stage unclear | not stated | 128 images | hand boxes | box | no | none | none | none | none | yes (free login) |
| A56 | Groove welding | Roboflow seon-vtcot | CC-BY-4.0 | RGB (arc camera) | real, in-process | groove | 228 frames | hand polygons | 2D polygon of the groove line | no | none | none | none | none | yes (free login) |
| A57 | SDU irregular workpieces | GitHub zyk17923 (Shandong University) | MIT | RGB | real | not stated (stamped sheet parts) | 316 images | part masks | none | no | none | none | none | yes, RCIM 2025 (Zhang, Geng, Tian et al.) | yes |
| A58 | Sensor-Data-Fusion-for-Welding-Robots | GitHub mk-autonomous-systems | none stated | line-scan RGB, laser cloud, fused cloud | real; 2 of 12 scenes pre-weld | butt (in the pre-weld scenes) | 12 scenes | none | none | no | none | none | none | master's thesis | yes |
| A59 | robotic-sealing | GitHub romi-lab (PolyU) | none at repository level | RGB-D frames, clouds, STL | real | T (one joint) | 6 RGB-D frames | none | none | no | none | none | 2 STL models beside the scans | not stated | yes |
| A60 | roboweldar-votenet (`panel_data.py`) | GitHub ikh-innovation | MIT | sampled clouds | synthetic generator | none (panels) | generator only | 3D boxes round panels | none | no | none | none | none | none | code yes; hosted data broken link (404) |
| A61 | weld_planner | GitHub hyeonukim | none stated | photos, a reconstructed cloud, 2 example seam files | real, plus 2 synthetic examples | not stated | 19 photos, 2 examples | example files only | 2 example seam paths | no | none | none | none | none | yes |
| A62 | robo-weld | GitHub couplet-physical-ai | Apache-2.0 | 1D synthetic offset (optional Isaac scene) | synthetic toy | none | toy | simulated offset | none (a 1D offset) | no | none | none | none | none | yes |
| A63 | Welding_Robot | GitHub Someityhuihui | MIT | 3 mesh scenes, ray-cast lidar frames | synthetic | fillet, lap | 3 scenes | none (method output) | none | no | none | none | none | none | yes |
| A64 | Weld-Seam-Detection `--synthetic` | GitHub Xi-Hsu | none stated | synthetic stripe profiles and images | synthetic | none | generator | analytic stripe centre (2D) | 2D stripe centre | no | none | none | none | none | yes |
| A65 | Blazer | GitHub SebastianGrans | MIT | virtual line-laser scanner (Blender) | simulator | none shipped | tool | whatever the scanned model provides | none | no | none | none | none | arXiv preprint 2104.05430 | yes |
| A66 | reconstruction | GitHub zhangwanyao | none stated | clouds, STEP | 7 synthetic; 8 more (6 field scans, 2 simulated) | plate weldments (tee, oblique, truss, rib grid) | 16 clouds, 15 STEP | plate solids for scan-to-CAD, not seams | none | one synthetic scene is named "gap"; not a labelled parameter | none | none | 6 field scans with reference STEP | none | yes |
| A67 | ModelResource | GitHub Kagurayami1 | none for the workpiece files | STEP, STL, sampled cloud, `welds.json` | synthetic (CAD) | not stated | 1 workpiece, 20 seams | picked by hand on the CAD ("manual") | 3D end points, part ids, face normals | no | none | none | none | none | yes |
| A68 | Point-cloud-data | GitHub Huang-wei1 (Huang et al.) | none | XYZ plus 3 to 9 unnamed columns | real | pipe intersection (saddle) | 14 pose clouds and 1 complete cloud | none (one undocumented 0/1 column) | none | no | none | none | none | README says "in the paper"; the novelty check names Huang et al. | yes |
| ref | **WeldSet** | this thesis | none decided | analytic cloud and meshes; rendered RGB-D with masks; real RGB-D (in progress) | synthetic (2 tiers) and real (in progress) | T, corner, butt, lap, edge | benchmark 720 scenes, 1,556 seams; fixture twins 634; rendered 3,600 scenes, 35,976 frames, 7,816 seams; real 63 + 12 configurations planned | closed-form construction | parametric curve, 3D polyline (0.1 mm), 2D masks, per-point face ids | yes: gap on all strata; misalignment on plate strata | planned positions, lengths, order (a rule on bare parts) | rule applied, reasons stored | per-scene twin planned | ICRA 2027, under review | no (not released) |

## 2. The closest competitors

Four items come closest. A01 and A05 are the two the check already names. A02 (with its real companion A04) and A43 are not named in the check and should be.

### A01 weldment-dataset (Trieste): the closest analytic generator

What it has that WeldSet lacks:
- Large multi-member parts: 1 to 36 members (median 7) and up to 3.6 m, across 46 families. These include I-beams, trusses, tanks, stairs and formed sheet.
- STEP B-rep output. WeldSet ships no STEP.
- Two sensor models, one of them structured light with interreflection and specular dropout. Multi-view scans are fused with a stitching error, using a view planner.
- ISO 2553 sizes and process, position, quality and NDT fields on every seam.
- Negative families (bends, cut-outs, machined blocks) with a reason for every non-weld edge.
- An MIT licence, and it is public now.

What WeldSet has that A01 lacks:
- Fit-up. A01 fuses the members into one solid with a 1.5 mm embed, so the gap is 0 on all 8,133 seams of a run.
- Butt and edge joints, and grooves. A01 hard-codes `is_bevelled` to False and generates no butt seam.
- Truth by construction. A01's truth is its own concave-edge detector. 7,044 of 8,133 seams are just two end points, and one physical weld is split into many B-rep edges.
- Labels on the cloud. A01's scans carry no label.
- A per-point weld frame, an accessibility rule, a tack plan, a rendered tier and a planned real twin set.

Neither has a paper.

### A02 CAD-Welding-Syn, with A04 and A03 (tancilon): the closest rendered set

What it has that WeldSet lacks:
- Rendered RGB-D at scale: 58,000 frames, with a 3D seam polyline per view in three frames, plus a 2D mask.
- Clutter in 34,000 views (bars, props, small boxes).
- CAD as STEP, OBJ and USD.
- Reference episodes that vary how well the CAD matches the part.
- Split files that hold out the environment and the table material, not only geometry.
- A public real companion with the same four classes and the same camera intrinsics:
  - A04: 559 wrist-camera frames, STEP CAD, and poses on 444 frames.
  - A03: about 1,469 distinct captures with part masks.

What WeldSet has that A02 lacks:
- Fit-up. A02 has zero gap and a 90° angle; its "perturbed" copies are ±3 % rescales, not fit-up.
- More than one seam per scene, open seams, and butt and edge joints.
- A weld frame, seam classes, negatives, accessibility and tacks.
- An occlusion-aware visibility flag. A02's flag is true for all 24 million seam points, but 52 % of sampled seam points lie more than 8 mm behind a surface.
- Seam truth on real data. A03 and A04 have none, and A04's poses have no stated origin.
- Per-scene twins. tancilon has only the same classes.
- A licence and documentation. A02 has neither.

In A02, material is tied to family, so a model can read the class from the surface.

### A43 generative-welding (Yan Luo, released 27 November 2026)

What it has that WeldSet lacks:
- Closed-form seams across five joint types, with a per-point torch direction.
- A robot trajectory, a sampled collision check, a GMAW process card and a thermal model per part.
- Assemblies of up to 10 components with fixtures.

What WeldSet has that A43 lacks:
- Any observation: A43 has no cloud, image or sensor model.
- Complete seam lists. A43 labels one seam per assembly, picked as "accessible" by the author.
- Sampled fit-up. A43's gap is a constant, with no misalignment.
- Grooves, tacks and an accessibility rule.
- Scale: 62 assemblies against 4,320 scenes.

A43 has no licence and no paper.

### A05 SeamForge3D

What it has that WeldSet lacks:
- Fused multi-view simulated scans with camera-pose error.
- Structured dropout.
- Two seam truths per scene: the full curve, and the part supported by observed points of both parts.
- Ready per-point regression targets and defined trajectory metrics.

What WeldSet has that A05 lacks:
- Joint variety. A05 has one joint type (a solid profile standing square on a plate) and two curve classes.
- Fit-up. A05 has zero gap and 90°.
- Complete seam lists. A05 leaves the short end contacts unlabelled, with no reason.
- Tacks, accessibility, a rendered tier and a real set.

In a run of A05, 29 % of scenes had no visible seam at all. A05 has no licence and no paper.

### Also worth naming

A41 (G1ow9711) has 157 production ship-structure workpieces with 8,402 seams. It also carries per-seam torch-clearance attributes and a human review trail. But its clouds are noise-free CAD samples, its joints are T fillets only, it has no licence or paper, and its seam counts change between revisions.

## 3. The claim, clause by clause

The sentence: *"To our knowledge, no peer-reviewed public dataset or generator provides closed-form pre-weld seam ground truth under modelled fit-up (root gap, misalignment) across multiple joint types, together with tack and torch-accessibility labels and a real scanned test set with constructed truth."*

| clause | items that satisfy it | partly, or in another sense |
|---|---|---|
| public | every audited item except WeldSet | A07 (3 samples of a claimed 130); A08, A24 and A49 ship code, no data; A60's hosted data is dead |
| peer-reviewed | A06 (TII 2026), A07 (TMECH 2026), A10 (TIE 2024, ESWA 2024), A12 (IROS 2018), A20 (Data in Brief 2026), A23 (IDETC 2022), A57 (RCIM 2025), A30 (paper named) | from the brief, not checked: A33, A37, A44. Not counted: A28 (someone else's paper), A58 (thesis), A65 (preprint). **None of A01, A02, A05, A41 or A43 has a paper.** |
| closed-form ground truth | A05, A43 | toy only: A08, A64 (2D). A49 builds weld beads in closed form but writes no label. Not closed-form: A01 (B-rep heuristic), A02 (CAD contact curve), A41 (tool export), A67 (hand-picked on CAD), A30 (software on IFC) |
| pre-weld | A01, A02, A05, A10, A11, A16, A17f, A23, A30, A35/A38, A36, A37, A41, A43, A52, A54, A57, A63, A66, A67, A68; A20 (layer 1 only); A27 (by eye) | tacked rather than bare: A03, A04, A32, A39, A45, A51. Not pre-weld: A06, A44, A53, A56 (in-process); A28, A49 (post-weld); A07 (not welding) |
| modelled fit-up (gap and misalignment, varied) | none | A43 records a fixed gap (1.0 or 0.3 mm on butts). A01 has a cruciform eccentricity only. A31 varies gaps in invented drawings. Real gaps are visible but unmeasured in A32, A35, A39; A06 has the opening in pixels |
| multiple joint types | A01, A43, A10, A06, A35/A38/A11, A31 | by geometry, not labelled: A02, A03, A04, A16. A37 has T and corner, labelled by point role, not joint type |
| tack labels | A39 (19,114 physical tacks, 2D), A51 (266 physical tacks, 2D) | A30: tack-target points computed from an IFC model. No item plans tack positions, lengths and order on 3D geometry |
| torch-accessibility labels | none with a rule and a verdict | attributes only: A41 (torch-clearance split flags, overhang, stop distances), A43 (one author-selected accessible seam plus a collision-check flag). A01 has welding position only |
| real scanned test set with constructed truth | none | real scans with a non-constructed reference: A20 (robot torch path), A07 (taught path, 3 samples), A10 and A27 (hand bands). Real scans with CAD and pose but no seam: A04, A23, A66 |

**Does the sentence hold as written?** Yes. No audited item meets every clause. In fact none meets even "public, closed-form, with varied fit-up". But the sentence has four weak points a reviewer would find:

1. **"Peer-reviewed" does all the work against the real competitors.** A01, A02, A05 and A43 all lack papers. The sentence stays true without the qualifier, because no public item varies fit-up together with any constructed seam truth (A31 varies gaps only in invented drawings). Keeping it reads as fencing the competition out. WeldSet itself is not yet peer-reviewed or public.
2. **"Modelled fit-up" is met in part by A43,** which models a fixed gap. The word that separates WeldSet is *sampled* (or *varied*).
3. **"Tack labels" and "torch-accessibility labels" are both met in a looser sense.** A39 and A51 label physical tacks in 2D. A30 computes tack targets from a design model. A41 and A43 carry accessibility attributes. The separating features are a *planned tack layout* and a *rule-based verdict with reasons*.
4. **"A real scanned test set with constructed truth" is WeldSet's weakest clause.** It was not built at audit time (see section 4). The real set also does not sample fit-up on purpose. As written, the sentence lets a reader think the real set has modelled fit-up.

**Safest accurate wording** (claim the real set only once it is captured, and give its size):

> To our knowledge, no public dataset or generator constructs pre-weld seam ground truth in closed form while sampling fit-up (root gap on every joint family; linear and angular misalignment on plate joints) across several joint types. WeldSet adds, for every candidate seam, a rule-based torch-accessibility verdict with its reason and a planned tack layout, and a real test set of N scanned configurations whose seams are built from registered part models, each with a synthetic twin. Of the closest public releases, weldment-dataset labels fused zero-gap solids with a B-rep heuristic; SeamForge3D and generative-welding construct seams in closed form at fixed fit-up (one joint type, or one selected seam per assembly without sensor data); CAD-Welding-Syn renders RGB-D at zero gap; none of them has a paper.

Cite A01, A05, A43, A02 (with A04) and A41 beside it. For the tack and accessibility clauses, also cite A39 and A51 (physical tacks labelled in 2D), A30 (IFC tack targets) and A41 (clearance attributes).

## 4. What the audits say about WeldSet itself

### From `WeldSet.md` (stated plainly in the form)

- Not public. No licence decided, no DOI, and the paper is under review. Most other audits list "public now" as the first place where the other dataset is ahead.
- Its own verdict: "Two simple parts per scene on a bare plane with no clutter, no public release or licence yet, and a real tier that is still being built."
- The real tier was planned, not captured: 63 configurations and 315 views, plus 12 extension configurations. A27 adds that nothing was captured "on this machine".
- There is no split file for the rendered set; an 80/20 split is planned.
- The README has stale counts (I6, FS §10).
- The baselines (7 methods, 271,200 rows), the label-noise study (40 scenes) and the render gate are cited from the fact sheet, which is not in this folder. They could not be checked here.

### From `WeldSet_facts.json` and the two profiles (inconsistencies a reviewer would find)

**Counts that do not match the form:**
- **Frames.** The rendered set has 35,976 frames, not 3,600 × 10. 24 views were "undrawable" in 7 scenes (22 butt, 2 lap). Scene `butt/80c0b152-0003000176` has only 2 frames.
- **Fixture twins.** There are 634 twins for 720 benchmark scenes. Coverage is uneven by stratum: corner 36 of 60, square butt 40, lap 40, edge 50, T line 54, grooved butt 54. The twin corpus also mixes two schema versions (2.4.0 in 360 scenes, 2.3.0 in 274).
- **Thickness.** `thickness_mm` for `butt/arc_butt` reads 50 to 150 mm in both corpora. The form says the thickness range is 1.0 to 20.0 mm. Either the field means something else in this stratum, or the stated range is wrong.
- **Distinct part geometries.** The form gives 1,368 (benchmark) and 6,920 (rendered). The per-stratum counts in the facts add up to 1,432 and 7,168. The form does not say how its numbers were counted. `arc_butt` repeats parts: 112 distinct of 120, and 568 of 600.
- **Cloud size.** The form gives "11 thousand to 1.5 million points" per scene. That holds for the benchmark only. Tier-1 clouds in `train_v1` reach 1.8 million (T saddle), and the fixture twins reach 3.5 million.

**Fit-up is narrower than the headline ranges:**
- Linear and angular misalignment are zero on all six curved strata.
- The gap on the curved strata is 0.1 to 1.2 mm (arc butt 0.3 to 2.0).
- On lap and edge, angular misalignment has median = maximum = 0.4°. It looks capped, while the form says "0–8.0° on the plate strata".
- The included angle is stored as 0 for lap and edge, and 180 for butt.

**Selection and visibility:**
- Scenes were rejection-sampled until at least one seam was visible (`NoVisibleSeams`, `NoSeamsFound` in the index files). The rendered set used 2,583 seeds for 1,800 T scenes, 1,401 for 900 butt scenes, and 661 for 300 square-butt scenes.
- Seams are often hidden from the tier-1 camera. The median visible fraction of a labelled seam is 0.001 on edge and lap, and about 0.3 to 0.5 on the T strata. The minimum is 0 in almost every stratum.
- At least one view per stratum has a simulated-sensor valid fraction of 0.

**Label conventions that need documenting:**
- The per-seam keys differ by stratum, in the sampled files. T and square butt carry `_dihedral`. Grooved butt and corner carry `_root` and `_gapmid` instead. Every scene says `seam_definition: nominal`.
- Seam and tack mask values are global ids, so a view holds non-contiguous values (for example tacks 10 to 18).
- `mask_object` uses 0, 1, 2 and 254. The profiles do not define 0 and 254.

**Provenance:**
- The log files name other folders than the ones they sit in: `out/train_v1_v2` and `out/bench_phase4_visfix2`.
- The benchmark holds `retired_butt_line_grooved_scene_ids.json`: 60 grooved-butt scenes were retired on 2026-09-07. The regeneration history needs one line in the data card.

**Rendering choices a welding reviewer may question:**
- Both parts always share one surface condition (3,600 of 3,600).
- Mild steel is only 507 of 3,600 scenes. Titanium, brass, bronze and cast iron are each about as common.

**Twin gate:**
- On the six curved strata, the median per-scene maximum residual is exactly 0.050 mm. That equals the mesh chord error (`max_chord_error_mm` 0.05). So "within 0.05 mm" mostly measures the tessellation, which deserves one sentence.

**Sensor name:**
- The form says the real camera is a D435i. `todo.md` says the camera is a D435 (`camera_calibration/README.md`), and the noise profile is named `d435i` (renamed `d435` on 2026-12-23).

### Changed since the audits (from `todo.md`, desktop progress 17 to 21 December; not from the audits)

- **Frames:** the 24 missing views were redrawn, so `train_v1` has 36,000 frames (`view-retry-1`, 2026-12-17).
- **Limits re-checked** (`LIMITS.md`):
  - The T angle is now 70 to 100°, not the form's 60 to 120°.
  - Edge joints now run 1 to 12 mm, not "at most 2".
  - Two box-profile strata were added, and ISO 2553 symbols are now on every seam.
  - Clutter in tier 2 is now an option.
- **Regeneration of 17 to 19 December:**
  - The benchmark is now 840 scenes (14 strata), with 761 fixture twins and 4,200 `train_v1` scenes.
  - Rendering is on hold: only 1,070 of the 2,100 rebuilt or new scenes are rendered, and the box-profile strata not at all.
  - So every count in `WeldSet.md` and the facts is now out of date. Any count used in the paper must name its version.
- **Real set:**
  - The configuration list is down to 45 (22 profile, 23 plate). "No gap is set by hand in the real set" (2026-12-16), so the real set does not sample fit-up.
  - Records exist. Ten folders were rebuilt on 2026-12-17, with seams 0.06 to 0.21 mm from their twins'.
  - The set is not complete, and some poses are marked provisional.

## 5. Audits that contradict or update the novelty check

1. **The Trieste date and "constructive" truth.**
   - Check (line 8 and the Contribution 4 header): "A public generator with "constructive ground truth" has existed since September 2026." / "`RoboticsNetworkTrieste/weldment-dataset` (MIT, since 3 September 2026, no paper)".
   - A01: the first public date was "not checked: the clone is shallow and holds one commit, dated 2026-09-12. The 2024 in `LICENSE` is the upstream author's".
   - A01, on truth: "the truth for positive families is the output of the repository's own heuristic detector, accepted when the family's minimum count is reached".
   - So 3 September is unconfirmed. "Constructive" is the README's word; the labels come from a rule applied to fused solids. This sharpens WeldSet's "closed-form" distinction.

2. **What the Trieste seam labels are.**
   - Check: "labels seams per edge (joint type, ISO 2553 symbol, throat or leg, seam polyline, and non-weld edges)".
   - A01 run: "Representation: 7,044 of 8,133 seams are two end points"; "A seam is one B-rep edge, so a physical weld run is split into many short seams"; "Corner/Fillet 7,421; Saddle/Branch 508; Lap/Edge 204. No butt seam".

3. **"No fit-up modelling" is almost, but not quite, true.**
   - Check: "Neither generator, from its README, has: root-gap or fit-up modelling".
   - A01 D2: "not varied, except the cruciform coupon: arm eccentricity 0 to the arm thickness (5-8 mm) on half of the draws". The gap itself is 0 everywhere.
   - A43, a third generator the check does not name: root gap "fixed, not varied: 1.0 mm on the 4 butt coupons and 0 on the other 36 parts; 0.3 mm on the 5 butt jobs".

4. **The differentiator list misses two releases.**
   - Check: "a rendered RGB-D tier; a real scanned twin set; a paper. Those are WeldSet's differentiators."
   - A02 is "rendered pre-weld RGB-D with a CAD-derived 3D seam curve in every view". A04 is its real companion: "same classes: A02 renders the same four families with this camera's intrinsics ... No per-scene twin".
   - So a rendered RGB-D tier and a matched real set already exist publicly. What stays WeldSet's is fit-up, per-scene twins and seam truth on the real data.
   - A43 (closed-form, five joint types) is also missing from the check.

5. **Accessibility as a dataset label.**
   - Check (Contribution 3): "Ray-cast accessibility is already in Tran et al. 2021 (pp. 2152–2153). Only its use as a dataset label is new."
   - A41 E7: accessibility "attributes given ... no rule is applied and no verdict stored". Its `IsSplitedForDualRobot` field means "the seam was split because a side standing plate blocks the torch (gap under 35 mm)".
   - A43 E7: "the one seam is 'selected accessible' by the author, and each part records whether a sampled robot collision check passed".
   - Narrow it to: a rule-based weldability verdict, with its reason and thresholds, stored for every candidate seam.

6. **Tacks elsewhere.**
   - Check (Contribution 3): "elsewhere tacks are hand-made, CAD-annotated, or given and only sequenced".
   - A30 E1: "computed from the IFC model by the authors' software: per beam, 4 welding points per side (tack targets)".
   - This is model-derived, not perceived, so g4 survives. Add "or computed from a BIM design model" to the list.
   - A39 and A51 label physical tacks in images, but they do not place them.

7. **Zhang 2025 is partly public.**
   - Check: "Yi 2026, Zhang 2025, LWSNet, ... on request or not public."
   - A57: a GitHub release, MIT, "the dataset used in the paper 'A Novel Weld Seam Extraction Method with Semantic Segmentation and Point Cloud Feature for Irregular Structure Workpieces'". This is the same paper as `lit-lobb.pdf` (RCIM 95, 102987).
   - It holds 316 RGB images with part masks. A57 says "Seam label origin: none" and "No depth or point clouds, although the paper's method uses them".
   - The seam truth and 3D data remain on request.

8. **The Huang scans.**
   - Check: "Huang et al.'s GitHub release holds 14 raw scans (x, y, z and normals, about 2 million points each); the per-posture archive inspected has no seam or reference file."
   - A68: "14 single-pose clouds and one complete cloud (418 MB) with a downsampled copy"; "1.1 to 3.0 million points each"; "text files of 6 to 12 columns (position, then columns of unstated meaning, some of them normals)".
   - A68 also: "One 0/1 column in the downsampled cloud marks 12% of the points; it does not follow the pipe intersection and nothing documents it."
   - Still no seam truth. A68 is the only public scan data of saddle joints found.

9. **The Lin coating set: confirmed, with one addition.**
   - Check: "The Lin et al. coating repository holds three sample scenes, not the full set."
   - A07 confirms this. It adds that intrinsics are missing, "so the depth map cannot be turned into 3D", and that the seams are sealant paths, not weld joints.

10. **SeamForge3D: confirmed, with additions.**
    - Check: "generates labelled T-joint and profile scenes by ray casting."
    - A05 confirms this. It ships 15 assemblies and no scans, and in a run "184 scenes (29%) have no visible seam at all".

11. **A possible threat to g1, unverified.**
    - Check (Contribution 3, g1): "Every source uses CAD or designed models."
    - A04: "For `tancilon_aiws_6`, `seam_batch.json` points to part clouds fused from several views (`../../tmp/tsdf/…_part1.ply`), which are not in the download."
    - This hints that tancilon's unreleased pipeline takes seams from fused per-part scans. There is no paper and no file, so it does not change the verdict. Watch for a tancilon publication.

Also in `README.md` (the index, not the check file):
- "The three `tancilon` Hugging Face sets: no licence or card". The audits found four sets (A02, A03, A04, A45), and A04 has a README that only lists its archives.
- WeldNet is listed with "no statement found". Its code repository (A10) ships 300 images and 93 clouds without a licence.

One check from `todo.md`, not from an audit: the Contribution 3 wording says the seam band was "tested with deliberately varied gaps". The real set has had no hand-set gaps since 2026-12-16. Make sure that phrase refers to synthetic or 3D-print tests, not to the real set.
