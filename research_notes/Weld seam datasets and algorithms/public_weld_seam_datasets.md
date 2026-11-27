# Public welding-specific datasets and synthetic generators for weld seam / joint localisation (checked 2026-11-27)

Verification legend used throughout:
- **[DL-verified]** I fetched files or file listings from the host myself on 2026-11-27 (API or partial download).
- **[page-verified]** The landing page / API record exists and reports open access, but I did not download the payload.
- **[claimed, link dead]** The paper or repo claims public data, and the link failed when I tried it.
- **[search-level]** Seen only in search-engine summaries; the page itself blocked automated access (Roboflow, MDPI, ScienceDirect, Kaggle API). Treat details as unconfirmed.

## Verdict: does "no public benchmark exists for weld seams; every dataset is available on reasonable request" hold?

### Takeaway
As literally written, the claim is false in its second half and too broad in its first: several weld-seam datasets are openly downloadable in 2026, including one CC-BY laser-stripe seam-tracking set tied to an IEEE T-II paper, and three very recent (Aug-Nov 2026) releases that derive seam ground truth from CAD rather than from an annotator. A narrowed claim still appears defensible: I found no documented, licensed, peer-reviewed public benchmark for 3D (point-cloud / RGB-D) pre-weld seam localisation with geometric ground truth and a real test set.

### Cited Findings
- A 2025 Sensors paper (SABE-YOLO) states verbatim that "there is no publicly available benchmark dataset specifically for weld seam instance segmentation", and its own 1,978-image set is not released ("Data are contained within the article") — [PMC12387809](https://pmc.ncbi.nlm.nih.gov/articles/PMC12387809/)
- Counter-example 1 (2D laser-stripe, real, licensed, paper-backed): `xmuczq/SeamTracking` on Hugging Face, CC-BY-4.0, released for Chu et al., IEEE T-II 2026, DOI 10.1109/TII.2026.3661009 — [HF dataset](https://huggingface.co/datasets/xmuczq/SeamTracking) **[DL-verified]**
- Counter-example 2 (procedural CAD generator with constructive seam ground truth and simulated D435 / Zivid scans, MIT licence): `RoboticsNetworkTrieste/weldment-dataset`, created 2026-09-03 — [GitHub](https://github.com/RoboticsNetworkTrieste/weldment-dataset) **[DL-verified README + repo metadata]**
- Counter-example 3 (synthetic RGB-D + CAD-derived seam polylines, about 31 GB, uploaded 2026-11-25/26, no README, no licence, no paper): `tancilon/cad_welding_syn_v1` — [HF dataset](https://huggingface.co/datasets/tancilon/cad_welding_syn_v1) **[DL-verified: config, variant metadata and one seam array extracted]**
- Counter-example 4 (real RGB-D companion, 3,887 frames, about 11 GB, no README/licence): `tancilon/cad_welding_real_v1` — [HF dataset](https://huggingface.co/datasets/tancilon/cad_welding_real_v1) **[DL-verified: metadata and label headers]**
- Counter-example 5 (procedural point-cloud seam generator + network code, no licence, no hosted data): `XIAODUOLU/SeamForge3D`, created 2026-09-01 — [GitHub](https://github.com/XIAODUOLU/SeamForge3D) **[DL-verified README]**
- Two papers that claim public point-cloud data have dead or empty links (details in the 3D section): [Huang-wei1/Point-cloud-data](https://github.com/Huang-wei1/Point-cloud-data) contains only a 66-byte README; `shcpaper/Extracting-weld-seams` returns 404 and the `shcpaper` account has zero public repositories — paper: [Welding in the World, s40194-026-02415-0](https://link.springer.com/article/10.1007/s40194-026-02415-0)
- The 2D construction-welding set WJ3600 is declared "publicly available" in its paper, but the Google Drive folder given in the Data Availability section returned HTTP 404 for me — [arXiv 2607.06150](https://arxiv.org/abs/2607.06150)

### Inferences
- Suggested rewording that survives the evidence: "To our knowledge there is no peer-reviewed public benchmark for 3D weld-seam localisation with geometry-derived ground truth; published 3D datasets are either withheld ('on request'), linked but empty, or unlicensed and undocumented uploads. Public data exists mainly for 2D images (laser-stripe and RGB) with hand annotation."
- The draft must cite and differentiate from `weldment-dataset` (same core idea: constructive/CAD ground truth, pre-weld scans, D435 stereo noise growing with z squared, curved saddle/nozzle seams) and from the `tancilon` uploads (parametric CAD families, perturbed variants, seam polylines at 1 mm spacing, Isaac-style ray-traced rendering, real RGB-D companion). Both appeared within the last three months, so "to our knowledge" claims written earlier are now stale.
- Differentiators that still look unoccupied: (a) closed-form seam truth from surface intersection rather than B-Rep edge detection or CAD contact curves; (b) a real scanned test set whose truth comes from measured dimensions plus registered poses and carries seam-curve labels; (c) a three-tier analytic / rendered / real design; (d) an explicit licence, documentation and a paper. None of the counter-examples has all four (weldment-dataset has no real data and no paper; tancilon has no licence, docs or paper; SeamTracking is 2D).

### Gaps
- I could not open Roboflow Universe, Kaggle, MDPI or ScienceDirect pages programmatically (Cloudflare / 403 / auth), so their contents are reported at search level only.
- Hugging Face and GitHub searches were keyword-based; a dataset uploaded under an unrelated name would be missed.

## Are there public 3D point-cloud or RGB-D datasets of weld joints / seams with seam labels?

### Takeaway
Yes, but only as of late 2026 and none is a documented benchmark: the closest are a CAD-procedural generator with simulated scans (weldment-dataset), three undocumented Hugging Face uploads from one user (seamdet-weld-v1, cad_welding_real_v1, cad_welding_syn_v1), and an unlicensed generator (SeamForge3D). Peer-reviewed 3D seam papers either withhold data or point to dead/empty repositories; the public real point clouds on Mendeley are post-weld beads, not pre-weld joints.

### Cited Findings

**Catalogue (3D / RGB-D, pre-weld joint or seam)**

| Name | Authors / year / venue | Modality | Size | Joint types | Ground-truth origin | Downloadable? | Licence |
|---|---|---|---|---|---|---|---|
| weldment-dataset | RoboticsNetworkTrieste (GitHub org), repo created 2026-09-03, last push 2026-09-12; no paper found | STEP CAD + per-edge weld JSON; simulated fused point clouds (RealSense D435 and Zivid 2 M70 models) | Generator, not a hosted corpus: "about 500 parts in 270 s", 46 families in 7 tiers; no release assets | Corner/Fillet, Butt/Seam, Lap/Edge, Spot, Saddle/Branch, Non-weld edge; curved seams (tank head circles, saddle and nozzle intersection curves) | CAD / constructive: B-Rep re-entrant-edge convexity test, generator truth overrides detector; ISO 2553 labels; seam polylines at 0.2 mm chordal tolerance | Yes (code): https://github.com/RoboticsNetworkTrieste/weldment-dataset **[DL-verified]** | MIT |
| cad_welding_syn_v1 ("CAD-Welding-Syn") | HF user `tancilon`; uploaded 2026-11-25, modified 2026-11-26; no paper, no README | Synthetic RGB-D renders + CAD (STEP/OBJ/USD) + seam polyline `.npy` | 7 parts totalling about 31.1 GB; config: 500/100/150 train/val/test geometry variants, 24/10/10 target views each, 150,000 training episodes | 4 parametric families: F (square tube on plate), G (cover plate on rectangular body), Hbeam (plate on H-beam), L (tube on plate); closed-loop seams with rounded corners | CAD: seam = contact-curve network of the two parts, sampled at 1.0 mm (`seam_assembly_m.npy`, N x 3, metres); also "perturbed" variants | Yes: https://huggingface.co/datasets/tancilon/cad_welding_syn_v1 **[DL-verified]** | None stated |
| cad_welding_real_v1 | HF user `tancilon`; 2026-09-09; no paper, no README | Real RGB (1920x1080) + depth + part masks + per-frame meta | 3,887 frames (1,115 square_tube, 996 bell_mouth, 890 hbeam, 886 cover_plate); about 11.1 GB | Same four workpiece classes | Part masks are ISAT polygon annotations (`part1`/`part2`); meta holds intrinsics, class and physical dimensions; I saw no seam-curve file in the headers I inspected | Yes: https://huggingface.co/datasets/tancilon/cad_welding_real_v1 **[DL-verified]** | None stated |
| seamdet-weld-v1 ("SeamDet") | HF user `tancilon`; 2026-08-02; no paper | Real RGB-D (colour PNG, depth PNG/EXR, mask, meta) + STEP CAD + CAD-sampled point clouds (PLY) | 7 tar archives, about 1.39 GB; largest split 3,119 members | F, G, Hbeam, L families (9 measured workpieces: F101, F120, F150, G93, G113, G140, Hbeam, L75, L148) | Parametric `family.yaml` per class with `seam_topology` (closed loops on contact-profile datums); workpiece clouds are 100,000 points sampled on exact B-Rep with analytic normals | Yes: https://huggingface.co/datasets/tancilon/seamdet-weld-v1 **[DL-verified]** | None stated |
| SeamForge3D | GitHub user XIAODUOLU; 2026-09-01; no paper | Procedural XYZ+normal point clouds (NPZ) generated by ray casting; network + tracing code | Generator only; no hosted data, no releases | T-joint audit set; procedural prisms, cylinders, cones, I-beams, angles, boxes; straight and closed circular seams | Procedural geometry (labels from generator) | Code yes: https://github.com/XIAODUOLU/SeamForge3D **[DL-verified README]** | None (no licence file reported by the API) |
| seam-FIND | GitHub user Babapei; last push 2026-03-17 | Synthetic depth maps / point clouds for V-groove, butt, fillet; PointNet-family training pipeline | Small bundled `seam_train.npy` / `seam_val.npy` | V-groove, butt, fillet | Synthetic generator | https://github.com/Babapei/seam-FIND **[README grep only]** | None |
| welding_robot_dataset | HF users `gonna2brie` (2026-09-14) and `zbx111` (identical copy, 2026-10-12) | Line-scan lidar point clouds, in sensor frame and merged into robot base frame | `merged_base.rar` 971.5 MB + `accumulated_3d.rar` 163.8 MB | Not described | No labels described; README says usable for path planning, seam recognition, reconstruction | Yes: https://huggingface.co/datasets/gonna2brie/welding_robot_dataset **[page-verified, file list]** | Apache-2.0 |
| RoboWeldAR seam proposal | iKnowHow (ikh-innovation), last push 2022-01 | 3D reconstructed welding-panel scenes; VoteNet-based panel detection then seam line proposal | Code + Docker; no dataset described in README | Panel (plate) configurations | Derived from 3D model geometry | Code: https://github.com/ikh-innovation/roboweldar-weld-seam-detection **[DL-verified README]** | Apache-2.0 |
| seam_detection (ROS) | T. Hill group (thillRobot), ASME IDETC 2022; follow-up `laser-tracking-weld-seams` IDETC 2026 | Point clouds + RANSAC/ICP code | Code; no labelled dataset described | Plate/fillet set-ups | n/a | https://github.com/thillRobot/seam_detection **[DL-verified README]** | GPL-3.0 |

- weldment-dataset README: "Procedurally generates welded steel objects as CAD models, detects and classifies their weld seams from B-Rep geometry, and labels them to ISO 2553"; scans are "pre-weld — no bead"; D435 model has "depth noise ~1.1 mm (grows with z squared)" at 500 mm, Zivid about 0.05 mm at 700 mm; "Scans carry no labels; the seams ... are the CAD ground truth"; built on the SMCAD sheet-metal CAD dataset — [GitHub README](https://github.com/RoboticsNetworkTrieste/weldment-dataset)
- weldment-dataset repo metadata: 4 stars, 1 fork, MIT, no releases (so no frozen corpus or DOI) — [GitHub API record](https://api.github.com/repos/RoboticsNetworkTrieste/weldment-dataset)
- cad_welding_syn_v1 `configs/dataset.yaml`: categories [F, G, Hbeam, L]; `seam_spacing_mm: 1.0`; renderer `RaytracedLighting` at 896x504; material ratios carbon_steel 0.45 / stainless 0.25 / galvanized 0.20 / rusted 0.10; held-out environments and table materials for val/test; episode mix exact / same-category mismatch / perturbed = 5/3/2 — [HF dataset files](https://huggingface.co/datasets/tancilon/cad_welding_syn_v1/tree/main)
- cad_welding_syn_v1 example variant `G_v00113`: `seam_points: 464`, `seam_closed: true`, `seam_length_mm: 461.4`, `seam_selection: single_closed_contact_network`; the seam array loads as float64 (464, 3) — [HF dataset files](https://huggingface.co/datasets/tancilon/cad_welding_syn_v1/tree/main)
- seamdet-weld-v1 `class_cad/F/family.yaml`: parametric bounds per dimension flagged `seam_critical`, symmetries, `contact: type coplanar_face, exact: true`, `seam_topology: expected_closed_loops: 2` (outer and inner loop) — [HF dataset](https://huggingface.co/datasets/tancilon/seamdet-weld-v1)
- Public real point clouds that are post-weld (bead), not seam localisation: 110 raw `.ply` RGB-D scans of weld beads on aluminium tubes (Chung & Wu, Measurement 284, 122250, 2026), CC BY 4.0 — [Mendeley Data 10.17632/5ptjcc8fws.1](https://data.mendeley.com/datasets/5ptjcc8fws/1) **[page-verified via API]**
- 36 profile-sensor scans of HFMI-treated/untreated butt welds (Aalborg, 2021), CC BY 4.0 — [Mendeley Data 10.17632/ktcsh7sykv.1](https://data.mendeley.com/datasets/ktcsh7sykv/1) **[page-verified]**
- Robotic GMAW digital twin: 150 process logs, 462 seam panoramas, 18 3D surface scans, CAD reference point clouds, derived seam segments; seam boundaries by "blind annotation"; some files explicitly synthetic; CC-BY-4.0, 231 MB, published 2026-11-25 — [Zenodo 10.5281/zenodo.24541940](https://zenodo.org/records/24541940) **[page-verified]**
- Claimed public, effectively empty: the intersecting-pipe reconstruction paper (Welding in the World 2026) points to `Huang-wei1/Point-cloud-data`; the repo holds a single 66-byte README ("The 14 point cloud files of poses in the paper"), repo size 0, no licence — [GitHub](https://github.com/Huang-wei1/Point-cloud-data); paper: [s40194-026-02707-5](https://link.springer.com/article/10.1007/s40194-026-02707-5) **[claimed, link dead/empty]**
- Claimed public, 404: "A novel method for extracting weld seam by fusing semantic segmentation and point cloud features" (Welding in the World 2026; 120 point-cloud sets, 60 fillet + 60 planar per search summary) cites `github.com/shcpaper/Extracting-weld-seams`; that URL returns 404 and the account lists no public repos — [Springer](https://link.springer.com/article/10.1007/s40194-026-02415-0); preprint: [Research Square rs-8271748](https://www.researchsquare.com/article/rs-8271748/v1) **[claimed, link dead]**
- On request only: BIM-guided seam localisation (Jeong & Ahn, Sensors 26(21):6934, Nov 2026) uses 402 synthetic Isaac Sim depth observations from 30 BIM assets; "The raw data ... will be made available by the authors on request" — [PMC13766532](https://pmc.ncbi.nlm.nih.gov/articles/PMC13766532)
- Not distributed: PTv2 weld point-cloud segmentation deployment repo states the industrial dataset and weights are not publicly distributed — [GitHub realme-max/PTV2-WeldSeg-Deployment](https://github.com/realme-max/PTV2-WeldSeg-Deployment)
- Zenodo dataset search (queries "weld seam", "welding seam point cloud", "weld joint point cloud", "seam tracking", "weld groove", "weld seam synthetic") returned no pre-weld 3D seam dataset; hits were process, metallurgy and post-weld data — [Zenodo search](https://zenodo.org/search?q=weld%20seam&f=resource_type%3Adataset)

### Inferences
- The three `tancilon` repositories look like one project's working data (shared class names, paths such as `seamdet-weld/datasets`, config path `playground/datasets/...`) pushed for storage rather than a curated release: no card, no licence, no citation. They are evidence that data exists publicly, not that a benchmark exists. Without a licence they are not legally reusable by default.
- USD assets plus the `RaytracedLighting` renderer name suggest NVIDIA Omniverse / Isaac Sim was used for cad_welding_syn_v1; the files I read do not name the simulator.
- cad_welding_real_v1 appears to label parts (masks) and dimensions, with the seam implied by CAD after pose estimation, rather than shipping measured seam curves. If so, a real test set with independent seam-curve truth remains a gap WeldSet can fill. This is an inference from archive headers, not from full extraction.
- weldment-dataset is the closest conceptual match to WeldSet's analytic tier (CAD truth, pre-weld, simulated stereo noise, curved seams). Its differences: truth comes from B-Rep edge classification on fused solids rather than closed-form surface intersection; no rendered RGB tier; no real data; no paper or archived release.

### Gaps
- I did not download the full 31 GB / 11 GB archives, so per-frame label contents of the `tancilon` sets (for example whether projected seam masks or 6-DoF poses are included) are unconfirmed.
- No author identity, affiliation or paper could be tied to the `tancilon` uploads or to weldment-dataset.
- Data availability of the papers the requester already knows (LWSNet, Yi et al., WeldNet, SANet, PAEAR, YOLO-LaserGalvo, Zhang et al. RCIM/T-ASE 2025, Wang et al. Sci. Rep. 2024, Fang & Tian 2024, Li et al. JMST 2026, Zhou et al. 2020) was not verified: publisher pages blocked automated access. Keyword searches on GitHub, Hugging Face and Zenodo surfaced no repository under those method names. For Wei et al. (arXiv 2408.10710) the abstract page links only to videos and contains no GitHub link — [arXiv 2408.10710](https://arxiv.org/abs/2408.10710)
- IEEE DataPort and Figshare were covered only through web search plus one DataPort keyword page; no 3D seam dataset appeared, but coverage is partial.

## Are there public laser-stripe / structured-light seam-tracking image datasets?

### Takeaway
Yes, one clear case: `xmuczq/SeamTracking` (2026, CC-BY-4.0), a line-structured-light seam-tracking image set with point annotations released alongside an IEEE T-II paper. Other laser-stripe papers found use self-built sets with no public release.

### Cited Findings
- SeamTracking: released for "A Robotic Laser Welding Seam Tracking Method for Complex 3-D Weld Trajectories Based on Geometric Structure Analysis", Chu, Liu, Que, Yu, Hu, Liu, IEEE Trans. Industrial Informatics 22(6):5438-5449, 2026, DOI 10.1109/TII.2026.3661009 — [HF dataset card](https://huggingface.co/datasets/xmuczq/SeamTracking) **[DL-verified]**
- SeamTracking contents (from the file listing): `exp_ori` train/val/test = 1,559 / 222 / 441 images each with a LabelMe JSON; `exp_ori_enhance/test` 9,989 JSON; `individual_public` 106 test images and `individual_public_enhance` 3,052; unlabeled interference sequences (about 3,700 BMP); extra test folders `pub_fbz` (100), `zj2` (101), `mult_test` (27). 24,918 files, 3,578 downloads, not gated — [HF API record](https://huggingface.co/api/datasets/xmuczq/SeamTracking)
- SeamTracking annotation format: LabelMe 4.5.13, 1088x600 images, `shape_type: point` labels (a sample file has label "4" with two points), i.e. hand-placed feature points — [sample JSON](https://huggingface.co/datasets/xmuczq/SeamTracking/resolve/main/exp_ori/test/1781.json)
- SeamTracking provenance: most images collected by the authors; some taken from three Roboflow Universe projects (UFSM workspace, "weld seam" by Weld Project, "seam detect" by project-h5qe5) and re-annotated from scratch by the authors — [HF dataset card](https://huggingface.co/datasets/xmuczq/SeamTracking)
- Laser-triangulation QA scans (616 scans as 16-bit intensity images) are described in arXiv 2209.13648, but this is post-weld quality assurance and I found no release statement — [arXiv 2209.13648](https://arxiv.org/abs/2209.13648) **[search-level]**
- Laser-stripe papers found with self-built data and no release located: WeldLight (Sensors 25(18):5761, 2025) — [PMC12473589](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC12473589/); Weld Feature Extraction Based on Semantic Segmentation Network (Sensors 2022; 637 + 100 images) — [PMC9185428](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC9185428/); Robust weld seam tracking via laser stripe detection (IJAMT 130, 2024) — [Springer](https://link.springer.com/article/10.1007/s00170-023-12667-5) **[search-level for data status]**
- Code-only laser seam-tracking repositories (no dataset): [bingbogamer/LaserVisionSensor](https://github.com/bingbogamer/LaserVisionSensor) (cross structured-light sensor), [SilentUniverse/Qt_OpenCV_Weld_Tracking](https://github.com/SilentUniverse/Qt_OpenCV_Weld_Tracking), [thillRobot/laser-tracking-weld-seams](https://github.com/thillRobot/laser-tracking-weld-seams) (IDETC 2026, GPL-3.0) **[search-level]**

### Inferences
- The requester's statement should exempt 2D laser-stripe data explicitly: SeamTracking is public, licensed and paper-backed, though its truth is hand-clicked feature points and it has no 3D ground truth.
- SeamTracking's own reliance on Roboflow community images confirms that those Roboflow sets were publicly downloadable in 2026.

### Gaps
- I did not read the T-II paper itself, so joint/groove types in SeamTracking and its evaluation protocol are unknown.
- Whether the numeric labels (for example "4") encode groove type was not determined.

## Are there public 2D RGB image datasets for pre-weld seam detection / segmentation?

### Takeaway
Several exist, all hand-annotated and mostly small or informally hosted: WJ1000/WJ3600 (construction welding; link currently 404), the AAAI 2023 laser seam dataset (announced public; URL not located), a 2023 GitHub set behind a Google Drive login, a 2026 Zenodo YOLOv8 set, and many Roboflow Universe community projects.

### Cited Findings
- WJ1000 / WJ3600: WJ1000 has 1,320 manually annotated RGB images from a robot-mounted camera with four joint classes (L-shaped butt, straight-line butt, round butt, corner) plus plate and background; WJ3600 expands training to 3,600 images by compositing and augmentation. Origin: Lee & Han, Automation in Construction 168 (2024). The paper states "The WJ3600 dataset is publicly available" — [arXiv 2607.06150 (Park, Voeurn, Kweon, Lee, 2026)](https://arxiv.org/abs/2607.06150)
- WJ3600 link status: the Data Availability URL `https://drive.google.com/drive/folders/1z0YAC5MPePm96N0jPgCAqkzIRnbZwaFS` returned HTTP 404 on 2026-11-27 when requested anonymously — [Drive link](https://drive.google.com/drive/folders/1z0YAC5MPePm96N0jPgCAqkzIRnbZwaFS?usp=sharing) **[claimed, link dead]**
- Laser seam dataset (AAAI/IAAI 2023): "Accurate Detection of Weld Seams for Laser Welding in Real-World Manufacturing", Ali, Sarmad, Tayyub, Vogel, AAAI 37(13):15468-15475; abstract: "We make public a large, well-labeled laser seam dataset" for seam-edge detection between two parts before laser welding — [AAAI page](https://ojs.aaai.org/index.php/AAAI/article/view/26834) **[page-verified via Crossref abstract; download URL not located]**
- `chenxiaoyu523/weld-seam-detection-dataset` (GitHub, 2023-08): README gives one Google Drive file link; that link redirected to a Google sign-in page when requested anonymously, no licence, no paper named — [GitHub](https://github.com/chenxiaoyu523/weld-seam-detection-dataset) **[claimed, not anonymously accessible]**
- "Robotic welding Yolov8 segmentation dataset", Korichi & Chekir, 2026-02-26, 51.2 MB zip, CC-BY-4.0; the record's description is only its title, so pre-weld vs bead content is unknown — [Zenodo 10.5281/zenodo.18790743](https://zenodo.org/records/18790743) **[page-verified]**
- Roboflow Universe projects that exist (titles from search; pages returned Cloudflare 403 to me): [weld seam (Weld Project)](https://universe.roboflow.com/weld-project/weld-seam-y6wr5), [seam detect (project-h5qe5)](https://universe.roboflow.com/project-h5qe5/seam-detect), [weld seam segmentation2](https://universe.roboflow.com/weld-q7cmf/weld-seam-segmentation2) and [segmentation7](https://universe.roboflow.com/weld-q7cmf/weld-seam-segmentation7) (instance segmentation, CC BY 4.0), [welding seam detection (test-mjzph)](https://universe.roboflow.com/test-mjzph/welding-seam-detection) (CC BY 4.0), [welding joint (mtech-jbcbo)](https://universe.roboflow.com/mtech-jbcbo/welding-joint) (semantic segmentation, CC BY 4.0), [welding-seam (kangkang)](https://universe.roboflow.com/kangkang-763fv/welding-seam-4g4si/dataset/2) (319 images at 128x128), [weld-groove-detect segment test](https://universe.roboflow.com/weld-groove-detect/segment-test-vopes) **[search-level]**
- Not released: SABE-YOLO's 1,978 pre-weld images (butt, fillet, plug, seam) at 4064x3048; code repo exists — [PMC12387809](https://pmc.ncbi.nlm.nih.gov/articles/PMC12387809/); [GitHub Re-y/sabe-yolo](https://github.com/Re-y/sabe-yolo)
- DSNet (real-time weld seam image segmentation) has a code repo that refers to "the weld seam dataset"; I did not confirm a download link — [GitHub hackerschen/DSNet](https://github.com/hackerschen/DSNet) **[README grep only]**
- Narrow butt joint seam localisation code (DL-NBJL), Apache-2.0, no dataset described — [GitHub QihaoMa/DL-NBJL](https://github.com/QihaoMa/DL-NBJL)
- Post-weld "seam" image sets often confused with pre-weld data: Mendeley 2019 belt-grinding set (2,000 images at 640x480, 5 classes of weld-seam geometry, pixel labels, CC BY NC 3.0) — [Mendeley 10.17632/2pcnt8kpw9.1](https://data.mendeley.com/datasets/2pcnt8kpw9/1); INWELD weld-surface instance segmentation (Zhang, Zheng, Zhu, Ma, Applied Sciences 15(22):12033, 2025), of which only an 18.03 MB subset is on IEEE DataPort behind login/subscription, CC BY — [IEEE DataPort 10.21227/3a9z-w957](https://ieee-dataport.org/documents/inweld); paper: [MDPI](https://www.mdpi.com/2076-3417/15/22/12033)

### Inferences
- Every public 2D seam set found is labelled by hand (LabelMe / Roboflow / polygon tools); none derives labels from geometry. This supports WeldSet's "no annotator" positioning for 2D as well as 3D.
- Hosting on personal Google Drive is the dominant failure mode: two of the three paper-declared public 2D sets were unreachable when checked.

### Gaps
- Image counts, classes and whether images show pre-weld joints or finished beads could not be confirmed for the Roboflow projects.
- A "Welding Seams Dataset" on Kaggle (1,394 images at 448x448 with coarse masks) is mentioned second-hand in search summaries of the INWELD paper; I could not open Kaggle's API or find the page, so it is unverified.
- The download location of the AAAI 2023 laser seam dataset was not found.

## Are there synthetic weld-seam datasets or generators, or sim-to-real papers (2020-2026), and did any release code or data?

### Takeaway
Until mid-2026 I found essentially nothing public; between August and November 2026 four generator-type releases appeared (weldment-dataset, cad_welding_syn_v1, SeamForge3D, seam-FIND), none with a peer-reviewed paper. Sim-to-real welding perception papers that use Isaac Sim exist, but their data is on request or unreleased.

### Cited Findings
- weldment-dataset: procedural B-Rep CAD generation (the README does not name the CAD kernel) with simulated acquisition: order "ray-cast, sensor-space artefacts, world transform, fuse with jitter"; noise applied along the viewing ray; incidence-dependent dropout, specular saturation, flying pixels, interreflection, shadowing, stitching error; view planning from bounding box only — [GitHub README](https://github.com/RoboticsNetworkTrieste/weldment-dataset)
- cad_welding_syn_v1: ray-traced RGB-D renders with material, environment and table randomisation and clean / clutter / hard scene tiers; CAD-derived seam polylines — [HF dataset](https://huggingface.co/datasets/tancilon/cad_welding_syn_v1)
- Same HF user also hosts earlier synthetic sets named `SynthesizeAIWS25` (2025-12) and `synthetic_aiws300k` (2026-01), and a GitHub repo `UnitySynthesizeAIWS`, suggesting a prior Unity-based pipeline; contents not inspected — [HF user datasets](https://huggingface.co/tancilon); [GitHub Tancilon](https://github.com/Tancilon)
- SeamForge3D: offline NPZ generation and "epoch-varying dynamic raycast generation" with sensor, pose, occlusion and dropout augmentation; predicts seam heat, centreline offset, tangent, endpoint and junction heat — [GitHub README](https://github.com/XIAODUOLU/SeamForge3D)
- Isaac Sim rebar-to-plate framework (wwryy): registered intensity images, masks, depth, point clouds, camera and robot state; five training chains including structural randomisation and appearance transfer; README says a manuscript is in preparation and the repo "currently serves as a research portfolio and technical overview" (no data or code release) — [GitHub wwryy/robotic-welding-platform](https://github.com/wwryy/robotic-welding-platform)
- BIM-to-Isaac-Sim synthetic evaluation: 10 Tekla BIM beam-column joints at 3 scales, 201 partial depth views, noise model with incidence-dependent dropout and Gaussian depth noise of 1.8-3.8 mm; data on request — [PMC13766532](https://pmc.ncbi.nlm.nih.gov/articles/PMC13766532)
- robo-weld: toy synthetic seam-tracking correction loop with an optional Isaac Lab primitive scene; explicitly "not a research benchmark"; Apache-2.0 — [GitHub couplet-physical-ai/robo-weld](https://github.com/couplet-physical-ai/robo-weld)
- RoboFin3D (arXiv 2609.37560): Isaac Sim sim-to-real platform for robotic surface finishing using 8,918 welded-workpiece CAD models; targets finishing, not seam detection — [arXiv](https://arxiv.org/html/2609.37560) **[search-level]**
- ABB RobotStudio synthetic multimodal welding-station datasets (camera frames + robot state, CC-BY-4.0, 378.5 MB and 922.8 MB): robot-motion data, no seam labels — [Zenodo 14041416](https://zenodo.org/records/14041416); [Zenodo 14041488](https://zenodo.org/records/14041488) **[page-verified]**
- Fraunhofer IPA slides report generative synthetic weld-seam images for quality control (about 20 % mIoU gain from 202 real images); post-weld inspection — [Scientific VISION Days 2024 PDF](https://www.messe-stuttgart.de/vision/fileadmin/media/02-programm/Scientific_VISION_Days_2024/08.10.2024_PDFs_Praesentationen/08_SVD_IPA_Andreas_Frommknecht.pdf) **[search-level]**
- arXiv API queries combining "weld seam" / "welding seam" / "weld joint" / "seam tracking" / "robotic welding" with synthetic / sim-to-real / dataset / benchmark returned no seam-localisation dataset or sim-to-real paper; the hits were inspection and process papers — [arXiv query](http://export.arxiv.org/api/query?search_query=all:%22weld+seam%22+AND+(all:dataset+OR+all:synthetic+OR+all:benchmark))

### Inferences
- There is still no peer-reviewed sim-to-real study for weld-seam localisation with released data. A WeldSet paper would be first in the archival literature if it cites the 2026 grey-literature generators.
- WeldSet's "no simulator" analytic tier and weldment-dataset's `scan.py` solve the same problem independently; a direct comparison of noise models (both model D435-class stereo error growing with range) would pre-empt reviewer questions.

### Gaps
- No Blender / BlenderProc / Gazebo-based weld-seam generator was found; absence is from keyword search only.
- I did not run any generator, so claimed outputs (for example weldment-dataset's per-seam JSON schema) are from READMEs.

## Are there papers or resources that derive the seam label from CAD or geometry rather than an annotator?

### Takeaway
Yes, but mostly as methods (CAD-prior localisation) rather than as datasets; the dataset-style instances are the 2026 grey-literature releases above plus BIM/IFC-derived welding targets.

### Cited Findings
- B-Rep edge classification as ground truth, with generator truth overriding the detector on negative families — [weldment-dataset](https://github.com/RoboticsNetworkTrieste/weldment-dataset)
- CAD contact-curve seam polylines (`contact_curves`, `seam_selection: single_closed_contact_network`) and parametric `seam_topology` datums — [cad_welding_syn_v1](https://huggingface.co/datasets/tancilon/cad_welding_syn_v1); [seamdet-weld-v1](https://huggingface.co/datasets/tancilon/seamdet-weld-v1)
- BIM-stored nominal seam paths used as evaluation truth, explicitly "without weld-region training labels" — [Jeong & Ahn, Sensors 2026](https://doi.org/10.3390/s26216934)
- IFC model converted to beam attributes, assembly reference points and nominal welding targets, with a small public supporting dataset (0.2 MB zip, CC BY 4.0; nominal coordinates before laser-assisted correction) — [Mendeley 10.17632/7zpzx67gpf.1](https://data.mendeley.com/datasets/7zpzx67gpf/1) **[page-verified]**
- "CAD-prior-driven teaching-free robotic welding trajectory generation for complex structural components": extracts theoretical seams from 3D CAD, then plans sensing — [Research Square rs-10268457](https://www.researchsquare.com/article/rs-10268457/v1) **[search-level]**
- "Weld seam positioning based on CAD model point cloud" (SPIE conference paper, 2024) — [DOI 10.1117/12.3045597](https://doi.org/10.1117/12.3045597) **[title only via Crossref]**
- Seam proposal from 3D models of panel configurations — [roboweldar-weld-seam-detection](https://github.com/ikh-innovation/roboweldar-weld-seam-detection)
- Unity shipyard welding simulator with automatic seam extraction (code) — [GitHub proonan29/Unity-WeldingBot](https://github.com/proonan29/Unity-WeldingBot) **[search-level]**

### Inferences
- "Ground truth from geometry" is no longer unique to WeldSet as an idea; what remains distinctive is using it for a real scanned test set (measured dimensions + registered pose) and stating the seam in closed form.

### Gaps
- I found no paper using the phrases "label-free" or "automatic labelling" for weld-seam training data; search was limited to arXiv, Crossref titles and general web search.

## Does the Lin et al. 2026 T-Mech coating/seam paper's project page host data? Which other welding papers have public code or data?

### Takeaway
I could not locate the Lin et al. T-Mech paper or its project page, so this question is unanswered. Among other papers, the only seam work with confirmed downloadable data is Chu et al. (T-II 2026); several others publish code only, and two publish links that are dead or empty.

### Cited Findings
- Data really public: Chu et al., IEEE T-II 2026 — [HF xmuczq/SeamTracking](https://huggingface.co/datasets/xmuczq/SeamTracking)
- Data really public (post-weld bead point clouds): Chung & Wu, Measurement 2026 — [Mendeley 5ptjcc8fws](https://data.mendeley.com/datasets/5ptjcc8fws/1)
- Code public, no data: SABE-YOLO — [GitHub](https://github.com/Re-y/sabe-yolo); DSNet — [GitHub](https://github.com/hackerschen/DSNet); DL-NBJL — [GitHub](https://github.com/QihaoMa/DL-NBJL); thillRobot seam_detection (IDETC 2022) — [GitHub](https://github.com/thillRobot/seam_detection); 3D seam detection with PCL/ROS/ANN (2019, 70 stars) — [GitHub PatilVrush](https://github.com/PatilVrush/3D_Weld_Seam_Detection_and_Tracking_using_PCL_ROS_ANN)
- Link published but empty or dead: [Huang-wei1/Point-cloud-data](https://github.com/Huang-wei1/Point-cloud-data) (README only); `shcpaper/Extracting-weld-seams` (404) for [s40194-026-02415-0](https://link.springer.com/article/10.1007/s40194-026-02415-0); WJ3600 Drive folder (404) for [arXiv 2607.06150](https://arxiv.org/abs/2607.06150)
- Wei et al., "Coarse-to-Fine Detection of Multiple Seams for Robotic Welding": the arXiv abstract page offers videos only and contains no GitHub link — [arXiv 2408.10710](https://arxiv.org/abs/2408.10710)

### Inferences
- "Available on reasonable request" plus dead personal links is the norm for peer-reviewed 3D seam papers; this pattern, with the specific dead links above as evidence, is a stronger and more accurate framing than "nothing is public".

### Gaps
- Lin et al. T-Mech 2026: Crossref queries filtered to ISSN 1083-4435 and three web searches returned no matching title; the Crossref API intermittently failed. The requester should supply the DOI or project URL for a direct check.
- Data statements of the other papers on the requester's known list were not opened (paywalled or bot-blocked).

## Adjacent category: weld defect / inspection datasets (not seam localisation)

### Takeaway
Defect and process datasets are plentiful and genuinely public; they do not provide pre-weld seam geometry and should be cited only as the adjacent category.

### Cited Findings
- GDXray (X-ray images incl. welds series) — [project page](https://domingomery.ing.puc.cl/material/gdxray/) (URL responded with a redirect)
- RIAWELC (radiographic weld defect classification) — [GitHub](https://github.com/stefyste/RIAWELC) (HTTP 200)
- LoHi-WELD (visual weld defect detection) — [GitHub](https://github.com/SylvioBlock/LoHi-Weld) (HTTP 200)
- TIG Aluminium 5083 (weld-pool images) — [Kaggle](https://www.kaggle.com/datasets/danielbacioiu/tig-aluminium-5083) (HTTP 200)
- SWRD (3,600+ radiographic seam-weld images) — [Research Square](https://www.researchsquare.com/article/rs-5369992/v1)
- X-ray weld seam images, Apache-2.0, about 475 MB — [Zenodo 10618962](https://zenodo.org/records/10618962)
- Intel Robotic Welding Multimodal Dataset (audio/video, defect classification; gated, research-only licence; arXiv 2409.02290) — [HF](https://huggingface.co/datasets/IntelLabs/Intel_Robotic_Welding_Multimodal_Dataset)
- Welding defect object detection (CC0) — [HF rikkarth](https://huggingface.co/datasets/rikkarth/welding-defect-object-detection)
- Laser beam welding multi-modal dataset, 100 welds (Data in Brief 2025) — [PMC11914272](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC11914272/)
- High-speed laser beam welding video with weld/plasma/spatter annotations (CC-BY-NC-4.0) — [Zenodo 22282527](https://zenodo.org/records/22282527)
- Fillet weld macro-section profiles with keypoints (99 images) and masks (49), CC-BY-4.0 — [Zenodo 20298484](https://zenodo.org/records/20298484); [Zenodo 20301441](https://zenodo.org/records/20301441)
- Polarimetric vs RGB weld-seam segmentation for quality control (manual polygons) — [arXiv 2608.25465](https://arxiv.org/abs/2608.25465)

### Inferences
- The contrast (dozens of public inspection sets vs. almost no documented seam-localisation set) is itself a citable motivation for WeldSet.

### Gaps
- These were existence-checked only (HTTP status or API record); sizes and licences beyond those listed were not verified.
