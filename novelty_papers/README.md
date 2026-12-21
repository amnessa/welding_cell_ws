# Papers behind the tack-cell novelty report

Access check of 18 December 2026 for the papers that `reports/Tack welding cell novelty search.md` could only see as abstracts or snippets. Each paper has its own folder: `<key>/<key>.pdf` plus `<key>.txt` (pdftotext output). Reading notes are in `_reading_notes/`; the verdicts are summarised in `Novelty check after full-text reading.md`.

## Why the earlier search could not open them

Docker was not the cause. This machine is on METU's network (AS1967), and from here:

| Source | Scripted download |
|---|---|
| Springer (journals and LNCS chapters, via the METU subscription), arXiv, Google Patents, Research Square, author and institutional pages | works |
| ScienceDirect (Elsevier), IEEE Xplore, MDPI, ACM DL, Taylor & Francis | refused (HTTP 403 or 418) to any non-browser client, also on the university network |
| MIT DSpace and DTIC (Grimson's memo), TU Wien reposiTUm (Bauer) | refused to scripts, free in a browser |

No browser disguise was used. Papers on the refused hosts must be opened in your own browser.

## Downloaded (36)

| Key | Paper | Route | Claim it gates |
|---|---|---|---|
| P1_callari2001 | Callari & Ferrie, IJCV 2001, "Active object recognition: looking for differences" | Springer (METU) | difference-region view utility |
| P1_laporte2006 | Laporte & Arbel, IJCV 2006, discriminant viewpoint selection | Springer (METU) | difference-region view utility |
| P1_papazov2010 | Papazov & Burschka, ACCV 2010 | Springer (METU) | region- or pair-restricted verification |
| P1_aldoma2012 | Aldoma et al., ECCV 2012, global hypotheses verification | Springer (METU) | region- or pair-restricted verification |
| P1_kuss2017features | Kuss et al., Procedia CIRP 60 (2017), task description and feature recognition on CAD | Fraunhofer Publica | seams from models |
| P2_bauer2020 | Bauer et al. 2020, physical plausibility of 6D pose estimates | Springer (METU) | contact and symmetry |
| P2_amodalmate2026 | AmodalMate, arXiv 2612.10420 | arXiv | "must fit the mating part" |
| P2_caliper2026 | CALIPER, arXiv 2609.17820 | arXiv | look-alike industrial parts |
| P3_drost2010 | Drost et al., CVPR 2010 (PPF) | TUM course page | weighting and free space in PPF |
| P3_shilane2007 | Shilane & Funkhouser, TOG 2007, distinctive regions | Princeton | database-relative difference map |
| P3_yang2025active | Yang et al., IJRR 2025, active 6D pose | arXiv | entropy views, motion cost |
| P3_surgical2026 | Training-free unseen surgical instruments, IJCARS 2026 | Springer (METU) | "consistent across views" quote |
| P3_zhangkaess2016 | Zhang, Kaess & Singh, ICRA 2016, degeneracy | CMU | degeneracy framing |
| P3_cipc2021 | Codimensional IPC | arXiv | thin-shell contact |
| P3_taros2014 | Großmann et al., TAROS 2014, pointing gestures | Springer (METU) | pointing as a prompt |
| P3_nvphri2025 | NVP-HRI, arXiv 2503.09335 | arXiv | camera mounting, posture prompts |
| P3_vu2026, P3_wang2026jsvo | Multi-viewpoint inspection planning (2026 preprints) | arXiv | view, roll, configuration |
| P3_roft2022, P3_mbicg2022, P3_srt3d2021 | ROFT, Mb-ICG, SRT3D | arXiv | tracking |
| R_desingh2016 | Desingh et al., Humanoids 2016, physically plausible scene estimation | NSF PAR | recalled-only item, contact |
| R_sui2017 | Sui et al., SUM, IROS 2017 | arXiv | recalled-only item, contact |
| R_petrovskaya2011 | Petrovskaya & Khatib, T-RO 2011, localization via touch | Stanford | recalled-only item, contact for pose |
| U_guidance2026 | IJAMT 2026, autonomous guidance by point cloud registration (doi 10.1007/s00170-026-17415-z) | Springer (METU) | untraced title in the report |
| U_rs10268457 | Dahao Sun et al., Research Square Oct 2026, CAD-prior-driven teaching-free welding | Research Square (CC BY) | untraced preprint; not the RCIM paper by Jiaqi Sun et al. |
| X_tran2021 | Tran et al., IJAMT 2021, CAD integrated automatic recognition of weld paths | Springer (OA) | seam definition from CAD |
| X_ppr2024 | IJAMT 2024, welding-robot programming from product-process-resource models | Springer (OA) | seam definition, tacks |
| X_ipa_sheet | Fraunhofer IPA product sheet, workpiece localization and program generation | IPA | industrial form of the Kuss line |
| PAT_path_us12508665 | Path Robotics US 12,508,665 B2, claims and description (text) | Google Patents | automatic tack location |
| PAT_wo2010051381 | WO2010051381, multi-goal path planning with automatic sequencing (text) | Google Patents | tack sequencing |
| P2_zhu2026contact | Zhu et al., IROS 2026, object reconstruction with generative priors and contact-induced constraints (arXiv 2512.05079) | arXiv | contact resolves what vision cannot see (shape, not pose) |
| P3_nsm2022 | Neural Shape Mating, CVPR 2022 (not yet read) | arXiv | assembly pose from mating geometry |
| P3_joinable2022 | JoinABLe, CVPR 2022 (not yet read) | arXiv | assembly pose from mating geometry |
| P3_physpart2025 | PhysPart, ICRA 2025 (not yet read) | arXiv | mating-guided part completion |
| P3_tuna2024degeneracy | Tuna et al., "Informed, Constrained, Aligned", arXiv 2408.11809 (not yet read) | arXiv | degeneracy-aware registration framing |

Already on disk before this check, and listed as unread in the report: Yi 2026 (`weld_generator/papers/implemented_papers/lit-ransac.pdf`), Zhang 2025 RCIM 95 (`lit-lobb.pdf`), Fang & Tian 2024 (`lit-modelreg.pdf`), Geng et al. 2023 RCIM ("A novel seam extraction and path planning method ... medium-thickness plate ...pdf"), LWSNet and WeldNet (`weld_generator/papers/`).

## Fetched by hand on 21 December 2026

Every paper of the list below except **Kuss et al., ISR 2016** (`P1_kuss2016isr` is still empty) was saved by hand and read; the notes are `_reading_notes/G5` and `G6`, and the verdicts are in the "Update of 21 December" at the top of `Novelty check after full-text reading.md`. Grimson's memo (`P1_grimson1986/AIM-855.pdf`) is a scan with no text layer: read it from page images.

## The list as it stood on 18 December (19 to fetch)

| Priority | Folder | Paper | Link |
|---|---|---|---|
| 1 | P1_sun2026 | Jiaqi Sun et al., RCIM 100 (2026) 103243, vision-guided virtual assembly | https://doi.org/10.1016/j.rcim.2026.103243 |
| 1 | P1_grimson1986 | Grimson, IEEE J. Robot. Autom. 1986; the free MIT AI Memo 855 has the same content | https://dspace.mit.edu/handle/1721.1/6426 (or https://doi.org/10.1109/JRA.1986.1087057) |
| 1 | P1_pauwels2016 | Pauwels & Kragic, ICRA 2016, online robot-camera calibration | https://doi.org/10.1109/ICRA.2016.7487383 |
| 1 | P1_kuss2017cirp | Kuss et al., Procedia CIRP 62 (2017), adaptive gap model (open access) | https://doi.org/10.1016/j.procir.2016.07.008 |
| 1 | P1_kuss2016isr | Kuss et al., ISR 2016, detection of assembly variations (VDE Verlag; may not be in METU's subscriptions) | https://www.vde-verlag.de/proceedings-en/454231090.html |
| 2 | P2_kiani2019 | Kiani & Saeed, IEEE RAEE 2019, automatic spot-welding feature recognition from STEP data (discrete weld locations from CAD; cited by Tran 2021) | https://doi.org/10.1109/RAEE.2019.8886989 |
| 2 | P2_schleich2015 | Schleich & Wartzack, CAD 65 (2015), assembly simulation of skin model shapes | https://doi.org/10.1016/j.cad.2015.03.004 |
| 2 | P2_rao2024 | Rao et al., J. Manuf. Process. 2024 (saddle seams) | https://doi.org/10.1016/j.jmapro.2024.05.024 |
| 2 | P2_liutang2024 | Liu & Tang, Measurement 2024 (intersecting pipes) | https://doi.org/10.1016/j.measurement.2024.115227 |
| 2 | P2_yanggaida2026 | Yang, Gai & Da, TVCG 2026, degeneracy-aware view planning | https://doi.org/10.1109/TVCG.2026.3741083 |
| 2 | P2_bauer2021diss | Bauer, TU Wien dissertation 2021 (open, browser only) | https://repositum.tuwien.at/handle/20.500.12708/19726 |
| 2 | P2_geng2024 | Geng et al., RCIM 2024, parametric intersection curves | https://doi.org/10.1016/j.rcim.2023.102702 |
| 2 | P2_li2025meas | Li T. et al., Measurement 2025 | https://doi.org/10.1016/j.measurement.2025.117587 |
| 2 | P2_he2025autcon | He et al., Automation in Construction 2025, self-adaptive seam detection for steel welding robots | https://doi.org/10.1016/j.autcon.2025.106221 |
| 2 | P2_liu2025meas | Liu et al., Measurement 2025, path planning for medium-thick plate | https://doi.org/10.1016/j.measurement.2025.117365 |
| 3 | P3_demaeyer2017 | De Maeyer et al., ETFA 2017, Descartes | https://doi.org/10.1109/ETFA.2017.8247616 |
| 3 | P3_kovacs2016 | Kovács, IJPR 2016, task sequencing with configuration cost | https://doi.org/10.1080/00207543.2015.1057626 |
| 3 | P3_kovacic1998 | Kovačič, Leonardis & Pernuš, Pattern Recognition 31(10) 1998, planning sequences of views for recognition and pose (cited by Laporte & Arbel) | https://doi.org/10.1016/S0031-3203(98)00012-0 |
| optional | P2_bauer2022chapter | Bauer et al. 2022 book chapter on visual and physical plausibility (open, browser only) | https://repositum.tuwien.at/handle/20.500.12708/139422 |

Lower priority, located but not fetched (IEEE, closed): Censi, ICRA 2007, 10.1109/ROBOT.2007.363961; Eidenberger & Scharinger, IROS 2010, 10.1109/IROS.2010.5651927; Kim & Medioni, IROS 2011, 10.1109/IROS.2011.6094527; Birdal & Ilic, 3DV 2015, 10.1109/3DV.2015.65. Standards: EN 1090-2 (clause 7.5.7, tack length), ISO 10218:2025, ISO/TS 15066.

An alternative to the browser for Elsevier: a free API key from dev.elsevier.com lets a script retrieve the full text of articles METU subscribes to, from the campus network, under Elsevier's text-mining terms.

## Data availability statements (read from the full texts)

| Paper | Statement |
|---|---|
| Yi et al. 2026 (Autom. Constr.) | "Data will be made available on request." |
| Zhang et al. 2025 (RCIM 95) | "Data will be made available on request." |
| LWSNet 2025 | "Data will be made available on request." |
| PAEAR 2026 | "Data will be made available on request." |
| Geng et al. 2023 (RCIM) | "No data was used for the research described in the article." |
| Fang & Tian 2024 (RCIM) | "No data was used for the research described in the article." |
| Wang et al. 2026 (Weld. World, intersecting pipes) | not publicly available, "available from the corresponding author upon reasonable request" |
| Wang et al. 2024 (Sci. Rep., PPF) | "available from the corresponding author on reasonable request" |
| 3D curve seam planning 2025 (RCIM 94) | "The authors are unable or have chosen not to specify which data has been used." |
| Tubesheet seam detection 2023 (Opt. Laser Technol.) | "The authors do not have permission to share data." |
| SANet 2025 | "not publicly available due to privacy restrictions" |
| YOLO-LaserGalvo 2025 | "will be made available by the authors upon request" |
| Dahao Sun et al. 2026 (preprint) | "available on reasonable request" |
| Tran et al. 2021 | code not available (project deliverable) |
| WeldNet, Zhang T-ASE, Zhou 2021, Wei 2024, the 2025 IJAMT coarse-to-fine paper, the 2026 guidance paper | no statement found by text search |

Public data that does exist, checked 18 December 2026:
- Huang et al.'s GitHub release (`Huang-wei1/Point-cloud-data`, v1.0) holds 14 raw scans of pipe intersections (x, y, z and normals, about 2 million points each) and two 7z archives. The per-posture archive inspected has no seam or reference file.
- The Lin et al. coating repository (`Seize-Future/RGBD-Coating-Dataset`) holds three sample scenes, not the full 130-sample set.
- The generators found on 27 November are unchanged:
  - `RoboticsNetworkTrieste/weldment-dataset`: MIT licence, no paper, no release.
  - `XIAODUOLU/SeamForge3D`: no licence.
  - The three `tancilon` Hugging Face sets: no licence or card.
- New: "Industrial Pipe Welding Dataset for Seam Detection" on IEEE DataPort (Lee 2026, 1,476 images, 2D), https://doi.org/10.21227/e8h5-f937.
