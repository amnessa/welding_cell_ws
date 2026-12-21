# G5: seam chain, newly obtained papers (2026-12-21)

This note checks the gaps g1 to g6 of contribution 3 ("seams and tacks from registered scans of the individual parts", `Novelty check after full-text reading.md`) and the primitive-seam objection to contribution 1 (`reports/Tack welding cell novelty search.md`, line 35) against nine full texts obtained on 21 December. It follows `G3_seam_tack_chain.md`. The `<key>.txt` files were made with `pdftotext -layout`.

**Citation conventions**
- "p. N" is the PDF page, counted by form feeds in the pdftotext output.
- Where the printed journal page differs, it follows in brackets: Kuss et al. 2017 is p. N [611+N]; Rao et al. 2024 is p. N [232+N].
- The other journal papers carry article numbers; their printed page equals the PDF page, so no bracket is given. Kiani and Saeed 2019 prints no page numbers.
- Quotes are verbatim. A "[...]" marks a symbol that pdftotext lost. Soft hyphens at line breaks are removed.
- "Not stated" means the paper is silent on the point.

## Verdict overview

| Source | g1 individual-part scans | g2 gap-invariant wall continuation | g3 twin check | g4 automatic tack placement | g5 human fits, robot tacks | g6 per-part poses + gap profile | C1 primitive-seam objection |
|---|---|---|---|---|---|---|---|
| 1 Jiaqi Sun et al. 2026 (RCIM) | INTACT, confirmed (CAD STL meshes) | not touched (seam = the registered part's own edge; no wall extension) | INTACT | INTACT (no tacks at all) | not stated who fits; robot welds | **UNDERMINED** for per-part poses and seams between registered parts | not touched (straight-cut pipe only) |
| 2 Kuss et al. 2017 (CIRP 62) | INTACT (CAD) | unchanged; "deliberately varied gaps" is already here | not touched | INTACT (tacks by hand) | INTACT (supports) | **UNDERMINED** as a concept (per-part ICP, gap from the reassembled CAD) | not touched |
| 3 Kiani and Saeed 2019 | INTACT (CAD) | not touched | not touched | **INTACT, caveat closed** (spot welds read, not computed) | not touched | not touched | not touched |
| 4 Rao et al. 2024 | INTACT (no part models) | scene-side analogue per slice | not touched | not stated | not stated | not touched | **objection confirmed** |
| 5 Liu and Tang 2024 | INTACT (no part models) | scene-side analogue per profile | not touched | INTACT (tacks pre-exist) | INTACT (supports) | not touched | **objection confirmed** |
| 6 Geng et al. 2024 | INTACT (no part models) | not touched | not touched | not stated | not stated | not touched | confirmed (same construction) |
| 7 Li T. et al. 2025 | INTACT (BIM/CAD) | not touched | not touched | INTACT (weld points annotated in BIM; tacks by hand) | INTACT (supports) | INTACT (one rigid pose) | not touched |
| 8 He et al. 2025 | INTACT (CAD used only for pose and seam choice) | scene-side plane intersection | not touched | not stated | not stated | INTACT (one pose) | not touched |
| 9 Liu Z. et al. 2025 | INTACT (no models) | not touched | not touched | INTACT (pre-tacked) | INTACT (supports) | not touched | not touched |

---

## 1. Jiaqi Sun et al. 2026, RCIM 100: the closest work

**Citation.** Sun J, Liu Z, Feng Y, Pan F, Xiang K, Wang X (2026). A novel robotic welding trajectory planning system for steel structure workpieces based on vision-guided virtual assembly. Robot Comput-Integr Manuf 100:103243. doi:10.1016/j.rcim.2026.103243. Zhejiang University and Zhejiang Sunny Optical. Received 23 June 2025, online 22 January 2026. It does not cite Kuss et al. or Path Robotics. It is a different group from Dahao Sun et al. 2026 (G3, source 1).

**Mechanism.**
- **Offline, per component.** Each component of a workpiece is stored as a CAD STL mesh. Candidate seams are the feature edges of that single mesh, found by a dihedral-angle threshold and clustered by "bidirectional growth guided by directional similarity". Clusters shorter than 10 mm are dropped (pp. 3 to 5).
- **Scan.** One eye-in-hand laser line scanner, swept once along a fixed linear path; a seventh axis (linear track) extends the reach (pp. 2, 5, 10).
- **Virtual assembly.** Each component is registered separately to the scene by an improved point pair feature (PPF) method, then ICP. Components are placed in descending order of bounding-box volume. After each placement, the scene points inside that component's occupied region are removed (Eqs. 25 and 26, p. 8).
- **Seams.** For component t, the "constraint scene" is the union of all other placed component meshes (Eq. 28). The seam points of t are the sample points (0.5 mm spacing) of t's candidate edges whose distance to the constraint scene is below τd = 3 mm (Eqs. 27 and 29, p. 8). Segments shorter than 10 mm are filtered out.
- **Torch and path.** The torch axis at a seam point is the sum of the normal of the own facet, the normal of the nearest facet of the neighbouring part and the world z axis (Eq. 30, p. 9). Collisions are found by probing along the torch axis in doubling steps up to 160 mm against the signed distance to the assembled meshes, and the torch axis is tilted towards the collided facet's normal (Eqs. 35 to 38, p. 9). Entry and exit guide points are added. The weld order is a greedy nearest-guide-point search (p. 10).
- **Experiments.** Two bridge and building workpieces (a diaphragm of about 1122 × 853 × 181 mm and a steel beam of about 729 × 261 × 181 mm, three components each), and a hybrid piece made of a small H-section, a steel pipe standing on its end and a purlin plate (Table 3, p. 14; Fig. 23, p. 16). Real welding was done (Fig. 26, p. 17).

**Answers to the brief's questions.**

| Question | Answer | Deciding quote |
|---|---|---|
| CAD or scanned models? | CAD meshes (STL) of each component. The parts are assumed to match them. | "Each workpiece may contain multiple components, with their original CAD models stored in STereoLithography (STL) format. Candidate weld seams are extracted for each component and then integrated into the original CAD model to create CAD-integrated data" (p. 3). "the individual parts produced through casting or cutting strictly adhere to specific dimensional standards [24,25] and closely match their CAD models" (p. 2). |
| Single-part edges or intersections of placed parts? | Single-part feature edges, kept where they lie within 3 mm of another placed part. They are not intersections of the two parts' surfaces. | "The actual weld seam feature points are defined as candidate weld seam refinement points located at the intersection of adjacent components." (p. 8), implemented as a distance test, Eq. (29): "the distance threshold τd is set to 3 mm, which represents the maximum allowable gap for weld seams." (p. 8). "Component 1 serves as the constraint scene of Component 2." (p. 8) |
| Pose per part or whole assembly? | Per part, sequentially. | "The primary challenge in vision-guided virtual assembly is accurately estimating the 6D pose for each component." (p. 5). "During the vision-guided virtual assembly, each component is precisely positioned in the world coordinate system." (p. 3). "Components are virtually assembled in descending order of SSM." (p. 8) |
| Contact or non-penetration constraints? | None. The only interaction between parts is that the scene points inside an already placed component are removed before the next registration (Eq. 26). "contact" occurs only for torch-tip calibration; "penetration" does not occur. | "[...] denotes the occupied spatial region of model point cloud of component n." (p. 8) |
| Root gap and fit-up deviation? | Fit-up deviation between parts is what the per-part registration absorbs. Root gap is only an acceptance threshold of 3 mm; there is no gap measurement or gap profile. Deviation of a part from its CAD is not handled and is named as the main limitation. | "the deviation between the physical workpiece assembly and its CAD model is mainly caused by inaccuracies in the top-level assembly" (p. 2). "it still demands a high degree of precision between the component models and the physical entities. Deviations in component manufacturing may introduce errors in the planned trajectory. Future work will integrate seam tracking technology to improve adaptability to manufacturing deviations." (p. 17) |
| Sensor | Laser structured light (line) sensor, eye-in-hand, 120 fps, 660 nm, single linear sweep. Views are not planned. | "this process relies solely on local 3D visual data acquired through single-view scanning with a 3D sensor" (p. 2). "maintains a z-axis repeatability of 0.02 mm over a measurement range of 200 mm to 1200 mm along the z-axis" (p. 10). |
| Ground truth and accuracy | (a) Registration: ADD-S 0.179 to 0.242 mm per component on real scans (Table 3, p. 14), against a pose fitted to five anchor points picked by hand in the CAD model and in the same cloud. On rendered depth maps (100 views per workpiece) the first component reaches 1.863 / 2.428 mm (Table 1, p. 13). (b) Path: maximum error 1.094 / 0.827 mm and RMSE 0.655 / 0.532 mm against points taught with the robot along 13 and 12 seams (Table 4, p. 15); hybrid piece 0.889 / 0.564 mm (Table 6, p. 17). The baselines are more accurate: per-component location by five taught points gives 0.765 / 0.529 mm maximum error, local laser seam methods 0.593 to 0.698 mm (Table 5, p. 15). | "five points are selected from its CAD model as anchor points, and their corresponding points are selected from the point cloud" (p. 14). "the robot is manipulated to obtain teaching points uniformly distributed along each weld seam" (p. 14). "our method is slightly less accurate than the comparison methods while still meeting the welding accuracy requirements, but possesses a considerable advantage in terms of efficiency" (p. 15). |
| Who fits, who tacks? | The top-level fitter is not stated. Sub-assemblies are made by workers and welded. The top-level assembly is described as random. Whether it is tacked before scanning is not stated. The robot does the full welds. | "The stiffener component consists of four plates, which are precisely assembled by workers on a separate production line and secured through welding." (Fig. 13 caption, p. 11). "the top-level assembly of the workpieces exhibits inherent randomness and does not strictly adhere to specific dimensional standards" (p. 14). |
| Data or code? | Data on request. Code not stated. The signed distance uses the public point-cloud-utils library [33]. | "Data will be made available on request." (p. 18) |
| Does it place tacks? | No. "tack" and "spot" do not occur in the text. | (absence) |
| Weldability or torch accessibility? | Torch-collision checking and pose correction against the assembled meshes, yes. A weldable / not-weldable decision or label, no. | "if a collision between the torch and the workpiece is detected, the welding torch motion should be halted and its pose should be adjusted to maintain the integrity of the welding path" (p. 8). The probe stops at "a maximum of 160 mm, which corresponds to the typical distance from the neck to the tip of the welding torch" (p. 9). |
| Twin or cross-check? | No. | (absence) |
| Kuss cited? | No. | (reference list, p. 18) |

**What the seam definition implies for gap (inference, not discussed by the authors).** In a T-joint the base plate has no feature edge under the wall. So the seam is the wall's own bottom edge in its registered pose. With a root gap g < 3 mm, that edge, and so the seam, sits g above the base. With g ≥ 3 mm the seam is rejected. This follows from Eqs. 27 to 29 and Fig. 9 (p. 9).

**Verdicts.**
- **g1: INTACT, and now confirmed against the closest work.** The models are CAD meshes. The authors name the gap the thesis fills: CAD fidelity is their main limitation (p. 17). Caution: the feature-edge extraction "is sensitive to mesh quality and fine geometric details" (p. 4), so swapping their CAD meshes for scan meshes is not a trivial substitution. That sensitivity is an argument for the thesis's explicit construction, not against g1.
- **g2: not touched as a construction.** There is no wall extension and no gap invariance. By the inference above, the seam rises with the root gap. Sun's definition is a natural baseline for the varied-gap experiment. Kuss et al. (CIRP 60) remain the decisive prior art.
- **g3: INTACT.**
- **g4: INTACT, and supported.** No tacks. The weld order is greedy nearest guide point, which adds to the prior art against any ordering claim.
- **g5: not informative.** It shows workers fitting and welding sub-assemblies and a robot welding the rest. Who fits the top level is not stated.
- **g6: UNDERMINED for per-part poses and seams between independently registered parts.** Both are the core of the paper. What does not appear is: a model of each part built from a scan of that part; contact or non-penetration between parts; a gap measured along the seam. The 3 mm "maximum allowable gap" is an acceptance threshold, which the thesis must cite beside Kuss's h_g,max (CIRP 60, rule C6) and Path's separation threshold (claim 21).

**Other consequences for the thesis.**
- **Contribution 1 is not touched.** The registration is independent per part and uses no contact. The pipe in the hybrid piece stands on a straight-cut end (Fig. 23(b), p. 16), so spin does not matter there. Sun is a baseline: sequential per-part registration with no contact.
- **Metric remark for contribution 1.** Sun evaluates with ADD-S "Due to the symmetry of the workpiece components" (p. 11). ADD-S, like VSD, scores a pose turned about a symmetry axis as correct. Cite it beside the BOP remark in the report.
- **Hidden seams are a known property of model-side seams.** "even in cases where the weld seam lies within a region with sparse or absent point cloud data, the system is still able to generate a feasible welding trajectory based on CAD data and vision-guided virtual assembly" (p. 16). Geng et al. 2024 show the same (source 6). The thesis can use hidden seams as motivation against scene-side methods, but not as a claim against model-side ones.
- **Torch accessibility.** Cite Sun's collision probing (Eqs. 35 to 38) beside Tran et al. 2021. Only the use of an accessibility test as a dataset label remains new.
- **Accuracy framing.** Sun's registration truth is a five-point manual fit in the same cloud, so ADD-S 0.18 to 0.24 mm is agreement, not independent accuracy. The path errors (RMSE 0.53 to 0.66 mm against taught points) come from a 0.02 mm-repeatability laser line scanner. The cell's 2.5 mm comes from a consumer RGB-D camera. State the sensor beside every number.

## 2. Kuss et al. 2017, Procedia CIRP 62: gap from registered per-part CAD

**Citation.** Kuss A, Dietz T, Spenrath F, Verl A (2017). Automated planning of robotic MAG welding based on adaptive gap model. Procedia CIRP 62:612–617 (10th CIRP ICME, 2016). doi:10.1016/j.procir.2016.07.008. Fraunhofer IPA and ISW Stuttgart. Open access (CC BY-NC-ND). It cites ISR 2016 [1] for the registration details. It does not cite CIRP 60.

**Mechanism.**
- **Per-part reference clouds.** The assembly STEP model is split into its parts. A reference cloud (0.2 mm spacing) is generated per part from the CAD, restricted to the sensor's view field and direction (p. 4 [615]).
- **Per-part registration.** Each reference cloud (base, wall) is aligned with the measured cloud by generalized ICP. The transforms reassemble an updated CAD model (p. 4 [615]).
- **Gap and seam.** The existing Fraunhofer programming software detects fillet weld features on the updated B-Rep and extracts gap and orientation changes automatically (p. 4 [615]). How the joint and the gap curve are built is not stated in this paper. That it uses the CIRP 60 rules (extended wall, gap curve) is likely, because it is the same group and software, but this is an inference.
- **Process model.** A gap model maps gap height h_g and apex angle α to the robot welding speed, with constants fitted from two pre-experiments (pp. 3 to 5 [614 to 616]). Welding speed is constant along each seam, so the gap is used as one value per seam.
- **Validation.** Two identical machined parts, tacked by hand with deliberate offsets. The outcome is throat thickness measured on sawn cross-sections, not seam or gap accuracy. The standard deviation of throat thickness fell from 0.71 to 0.4 mm (p. 5 [616]).

**Gating questions.**
- Gap from registered per-part CAD models: yes.
  - "A matching process is performed between computer-aided design model and a measured point cloud of the welding assembly using an Iterative Closest Point algorithm to compute the actual gap geometry." (p. 1 [612])
  - "In step 2, a matching process is performed between each of the derived reference point clouds and a measured point cloud of the real workpiece obtained from a 3D sensor. An Iterative Closest Point (ICP) algorithm is used to compute rigid transformations between the different workpiece parts." (p. 2 [613])
  - "Gaps are detected based on matching 3D sensor data with the workpiece's CAD model. This approach also accounts for changing position and orientation between the parts of a welding assembly as it typically appears in manual tack welding and the resulting gap geometry deviations." (p. 2 [613])
  - "These transformations are then used to reassemble and update the assembly CAD model according to the detected variations." (p. 4 [615])
  - "Based on the boundary representation of the workpieces' CAD model, fillet weld features are automatically detected. Also information about possible gaps or changing orientations between the two parts of the welding assembly are extracted automatically." (p. 4 [615])
- Wall extension: not stated in this paper.
- Per-part ICP: yes, generalized ICP per part: "In order to align each reference point cloud RBase and RWall with the sensor point cloud S, a matching process is performed using the generalized ICP algorithm by [11]." (p. 4 [615])
- Parts match CAD by assumption: "In the proposed approach, the geometry of the single parts of the assembly CAD model is assumed to correspond to the real workpiece. The detection of form deviations is not focus of this contribution." (p. 3 [614]). The parts are "manufactured with tight dimensional tolerances of ± 0.05 mm" (p. 5 [616]).
- Who tacks: "The parts are fixed to each other by manual tack welding." (p. 5 [616]). Motivation: "gaps resulting from manual tack welding or part tolerances" (p. 1 [612]).
- Deliberate gaps: "the parts are assembled with defined position deviations in z-direction and orientation deviations around the y-axis" (p. 5 [616]); "Fig. 5 shows the results for a gap height of around 3 mm and apex angles α of 80°, 90° and 100° with and without process adaption" (p. 5 [616]; α is garbled in the text layer). Fig. 6 also shows h_g ≈ 2 mm and h_g = 0.
- Sensor: an Ensenso stereo camera (Fig. 1 label), eye-in-hand on a REIS RV30-26. "The sensor's z-accuracy is specified with around 0.2 mm within an operating distance of about 280 − 460 mm." "the calibration results enables a workpiece localization with an average translation accuracy of around 0.15 mm" (p. 4 [615]). The accuracy of the gap estimate is not stated.
- Data: not stated.

**Verdicts.**
- **g6: UNDERMINED as a concept.** Per-part ICP registration of CAD parts, a reassembled model, and gap and orientation read from it already existed in 2016/2017. With Jiaqi Sun 2026 (per-part seams) and Path (claims 20 and 21), nothing of g6 survives on its own. Only its combination with g1 survives: hand-placed, not yet tacked parts, each registered to a scan of itself.
- **g2: unchanged (undermined as a construction by CIRP 60).** One wording point: deliberately varied gaps (about 0, 2 and 3 mm) with varied apex angles are already Kuss's experimental design. They tested weld quality. The thesis can claim only the test of seam-position invariance.
- **g1: INTACT** (CAD, machined to ±0.05 mm).
- **g4, g5: INTACT, and supported** (manual tacks, robot finishes).
- g3: not touched.
- **Kuss ISR 2016 drops in priority.** This paper states its method (per-part ICP). Read it only for the exact registration details.

## 3. Kiani and Saeed 2019, IEEE RAEE: spot welds are read, not placed

**Citation.** Kiani MA, Saeed HA (2019). Automatic spot welding feature recognition from STEP data. 2019 International Symposium on Recent Advances in Electrical Engineering (RAEE), IEEE (ISBN 978-1-7281-3073-6). NUST College of E&ME, Rawalpindi. The DOI is not printed in the PDF.

**Mechanism.** A Python program parses a STEP AP 203 file as text. Spot welds that the designer has drawn in Creo 3.0 appear as OPEN_SHELL / shell-based surface entities. The program counts them and reads the centre, radius and plane of each circular face (pp. 2 to 3). No geometry is analysed to decide where a weld should go. The case study is two overlapping B-spline sheets with three drawn spot welds (p. 3). There is no sensor, no accuracy figure and no data statement.

**Gating question: are discrete weld locations computed from geometry, and by what rule?** No. They are read from entities the designer placed.
- "The three main features of spot welding are: (1) Total number of spot welds; (2) Coordinates and diameter of each spot weld; and (3) The plane of weld. Rule-based technique is employed for recognizing these features." (p. 1)
- "Step#4 Check for the shell-based surface model. If it's true, then parse this line number to find the hash tag. Then count the number of hash tags in that line. From this the total number of spot welds in design is found out." (p. 2)
- "In circle the value without hash tag denotes the radius of the spot weld whereas the hash tag value gives the coordinates of the spot weld." (pp. 2 to 3)
- "The case study takes an assembly drawing drawn in Creo 3.0 with three spot welds." (p. 3)
- "In the given case study, the number of spots welds are three, so three open _shells are found" (p. 3)

**Verdict.**
- **g4: INTACT, and the caveat of 18 December is closed.** The "rule-based technique" is a parsing rule for STEP strings, not a placement rule. Tran et al. 2021's phrase "automatic recognition of spot weld locations in CAD" is accurate but means reading annotations.
- Kiani belongs with Path [0159] (tacks annotated in CAD) and Li T. et al. 2025 (weld points as BIM fastener entities, source 7).

## 4. Rao et al. 2024, J. Manuf. Process. 121: saddle seams

**Citation.** Rao M, Liu K, Sheng Z, Xiao R, Yang X, Zhang W, Zhong Z, Lu Y, Chen H (2024). A novel filling strategy for robotic multi-layer and multi-pass welding based on point clouds for saddle-shaped weld seams. J Manuf Process 121:233–245. doi:10.1016/j.jmapro.2024.05.024. Shanghai Jiao Tong University with DEC (boiler maker).

**Mechanism.**
- **Analytic groove model.** The seam of a boiler header and a tube seat is modelled analytically from nominal radii, wall thickness and groove angle. The intersection line is x = r cos θ, y = r sin θ, z = √(R² − r² cos² θ) (Eq. 2), with the groove's upper edge offset by h tan α (Eq. 3) (p. 4 [236]). Pass layout follows from this model.
- **Scan.** Four views with an eye-in-hand Chishine3D Tracer P1 (binocular infrared structured light, ±0.1 mm repeatability) are joined by robot pose, then fine-registered view to view by trimmed ICP. No part model is registered (pp. 2 to 7 [234 to 239]).
- **Pose.** RANSAC fits two cylinders. Their axes define the user frame: z along the branch axis, y along the main axis, x by the right-hand rule (pp. 4, 7 to 9 [236, 239 to 241]).
- **Fit-up.** The cloud is cut into 180 slices of 2° about the branch axis. In each slice two RANSAC lines (branch outer generatrix and groove face) are intersected to give the groove's upper edge point; the lower edge follows from the model (p. 9 [241]).
- **Accuracy.** Maximum error within 1 mm, RMSE within 0.6 mm, against teach-playback at ten welding positions (Table 8; p. 10 [242]).

**Gating quotes.**
- "Based on the spatial structure where the welding workpieces intersect, we utilize the RANSAC algorithm to fit two cylinders, determining the actual placement pose of the workpiece." (p. 3 [235])
- "we establish a user coordinate system as shown in Fig. 4(a), where the z-axis is aligned with the axis of the branch pipe, the y-axis is aligned with the axis of the main pipe, and the right-hand rule determines the x-axis direction." (p. 4 [236])
- "there is the issue of processing errors in the workpiece itself, such as assembly clearance and blunt edge. The two issues require a specific analysis for each individual workpiece, as each workpiece is unique." (p. 6 [238])
- "Due to potential variations in assembly clearance and blunt edge's thickness at different angles on the actual workpiece, we can utilize point clouds to initialize the upper and lower edges of the groove at each angle θ, thereby compensating for these errors." (p. 9 [241])
- "The intersection point of these two lines can be taken as the upper edge point of the groove." (p. 9 [241])

**Answers.**
- Seam computation: analytic cylinder–cylinder intersection in a frame built from two fitted axes, then corrected per 2° slice by intersecting two fitted lines.
- Branch-pipe spin: neither needed nor estimated. The frame uses only the two axes. The angle θ is measured about the branch axis in that frame, so a spin of the branch pipe about its own axis does not enter.
- g2: the per-slice intersection of two fitted lines is a scene-side "continue both surfaces until they meet" construction, like Dahao Sun et al. 2026 and Geng et al. 2023.
- Part models: an analytic model from nominal dimensions ("theoretically analyzed based on the three-dimensional digital model of the header pipe seat", p. 1 [233]); no CAD or scan mesh is registered.
- Fit-up: assembly clearance and blunt edge are absorbed by the per-slice groove edge measurement. No gap value or gap profile is reported.
- Tacks: not stated.
- Data: no data-availability statement in the text.

## 5. Liu and Tang 2024, Measurement 237: intersecting pipes

**Citation.** Liu Y, Tang Q (2024). An approach to robot welding path autonomous planning of the intersection weldment based on 3D visual perception. Measurement 237:115227. doi:10.1016/j.measurement.2024.115227. Shandong Jianzhu University and Shandong University.

**Mechanism.**
- **Global stage.** Six eye-in-hand views from a V-Sensor PDN0800 3D camera are fused by pose-graph registration (pp. 3, 13). An improved K-means splits main pipe, branch pipe and the intersecting band (pp. 3 to 6). A constrained RANSAC fits each cylinder (pp. 6 to 8).
- **Model parameters.** The dual-pipe intersection structure (DPIS) is described by six parameters: the workpiece frame, a clamping rotation βy about the main axis, both radii, the axis offset lx and the inclination αx. The ideal intersection curve follows in closed form (Eq. 28, p. 9).
- **Local stage.** The ideal curve plans a scan path for a Keyence LJ-V7200 line profiler. In each profile, anomalies are removed, a quadratic is fitted on each side, and the two are intersected to give the actual weld point. A cubic NURBS joins the points, and the torch axis bisects the two fitted tangent planes (pp. 9 to 12).

**Gating quotes.**
- "In summary, the intersection model parameters Pdpis [ BW1 T, βy , Rm , Rb , lx , αx ] have been calculated separately." (p. 9). None of them is a spin of the branch pipe about its own axis.
- "take the main pipe axis vector as axis YW1 , take the projection intersecting point of branch pipe central axis on main pipe central axis as origin OW1 , take the outer product of axis YW1 and axis ZB in frame {B} as axis XW1" (p. 9)
- "rotation angle βy is caused by the clamping deviation" (p. 9)
- "In actual DPIS, there are complex conditions such as spot welding points and root gap interference." "The second type has spot welding points, the main and branch pipes are fixed together by spot welding during clamping." "The third type has gap interference, which is generated when processing the main pipe holes." (p. 11)
- "Then the data curves on both sides are fitted by quadratic polynomial respectively, and the intersection of two curves is the actual weld point." (p. 11)
- "Because of the deviation between actual workpiece and the ideal DPIS model identified by point-cloud, vector Ol Of cannot be used as the central axis vector of welding torch." (p. 11)
- "the first intersecting weldment has spot welds and is clamped by a positioner (weldment 1 in Fig. 14) ... The second intersecting weldment is placed arbitrarily in robot workspace" (p. 13)
- "Limited by the lack of higher precision measuring devices, the path planning error in this paper is estimated by the recognition error and fitting error of weld path points. The experiments show that the path planning error of the proposed method is less than 0.5 mm." (p. 16). The check with the profiler aimed at path points gives "about 0.3 mm" (p. 15). Both use the same profiler as the method, so the truth is not independent. Torch attitude is about 1° against an IMU (p. 16).
- "No data was used for the research described in the article." (p. 18)

**Answers.**
- Seam computation: closed-form intersection of fitted cylinders as a prior, then the actual seam from laser profiles.
- Spin: not needed and not estimated (no parameter for it).
- Part models: none; "without any parameter input" (p. 18).
- Fit-up: root gap, tack beads and hole-cutting gaps are handled locally in each laser profile. No gap profile is reported.
- g2: dropping the gap and tack data and intersecting the two side fits is a scene-side, gap-robust construction. Cite it beside Dahao Sun et al. 2026 and Geng et al. 2023.
- Tacks: they pre-exist (weldment 1). Who made them is not stated.
- Sensor: 3D camera for the global stage, line laser profiler for the seam.
- Data: "No data was used".

### What Rao 2024 and Liu & Tang 2024 do to the objection "the seam of a pipe on a pipe does not depend on the spin"

- **The objection is confirmed from full text.** Both papers, and Geng et al. 2024 (source 6), compute the cylinder–cylinder seam from fitted axes and radii. None has a spin parameter for the branch pipe. For a seam that is the intersection of two cylinders, spin is irrelevant. The thesis cannot argue that spin is needed to find such a seam.
- **One correction to the report.** The report says this literature "fits cylinders to a dense scan and takes the seam as their intersection". In both papers the primitive seam is only a prior. The final seam comes from local measurement: per-slice line fits (Rao) or laser profiles (Liu and Tang), because the ideal model deviates from the part (Liu and Tang, p. 11).
- **What the answer can rest on.**
  - Spin matters for the fit-up, not for a cylinder–cylinder seam. A mitre or saddle cut turned about its axis does not seat, and the rim gap shows it. Neither paper estimates how the cut sits on its seat. Both measure only local groove or weld-point positions on parts that are already tacked or assembled.
  - For parts that are not primitives, or cuts that are not cylinder–cylinder, the primitive route does not exist.
  - The primitive-intersection seam is the cell's twin. Liu and Tang's own finding that the primitive model deviates from the actual part supports calling the twin a consistency check, not accuracy.

## 6. Short entries

**Geng et al. 2024, RCIM 87:102702.** Geng Y, Zhang Y, Tian X, Zhou L. A novel 3D vision-based robotic welding path extraction method for complex intersection curves. doi:10.1016/j.rcim.2023.102702.
- Method: model-side analytic curve with parameters fitted to the scene. Two shots at positioner ±45° are joined by hand–eye calibration and ICP. RANSAC cylinders give the main and branch axes. The parameters (R, r, α, e, β, γ) enter the closed-form curve (pp. 2 to 6). There is no branch spin parameter.
- Sensor: Mech-Mind Nano structured light, eye-in-hand, ABB IRB2600 (p. 2).
- Accuracy: "the ME between the welding points acquired by the proposed method and manual teaching is less than 1.3 mm, and the RMSE is less than 0.7" (p. 10), against 20 taught points.
- Joint types: co-main intersecting pipes, plus an oblique co-main pipe (pp. 11 to 12). Robust to missing seam points: "even if part of the point cloud at the weld position is missing, we can still complete the extraction of the welding path very well" (p. 12).
- Tacks: not stated.
- Data statement: "Data will be made available on request." (p. 12)

**Li T. et al. 2025, Measurement 253:117587.** Li T, Meng S, Lu C, Wu Y, Liu J. A novel BIM and vision-based robotic welding trajectory planning method for complex intersection curves. doi:10.1016/j.measurement.2025.117587.
- Method: model-side. A Tekla Structures BIM model carries the welds "incorporated based on the processing drawings" (p. 4). The program extracts "all entities named IFCFASTENER (which represent weld points)" (p. 5). The whole workpiece model (STEP sampled to a point cloud) is registered as one rigid body: coarse by pipe-axis direction vectors, fine by point-to-plane ICP (pp. 4, 6). A laser vision sensor then tracks the seam in real time.
- Sensor: binocular structured light camera, ±0.1 mm repeatability, two shots (front and back), eye-in-hand, plus a laser vision sensor (pp. 3, 6).
- Accuracy: "the ME between the weld points obtained by the proposed method and the manually taught points is less than 1 mm, and the RMSE is less than 0.7" (p. 11).
- Joint types: intersecting pipes; the method is said to apply to "the straight and curved weld types" (p. 3).
- Tacks: "The first weld is primarily intended to fix the position and is usually performed through manual spot welding, which is not the focus of this article [7]." (p. 3)
- Data statement: "Data will be made available on request." (p. 13)

**He et al. 2025, Automation in Construction 175:106221.** He Y, Huang Z, Liu H, Ye J, Lu Y, Zhao X. Self-adaptive seam detection framework for unmanned structural steel welding robots in unstructured environments. doi:10.1016/j.autcon.2025.106221. Tongji University.
- Method: scene-side seam, guided by a model pose. One RGB image gives the workpiece pose (keypoints and EPnP-RANSAC, trained on Blender-rendered data). The robot then moves a structured light sensor to a scan pose predefined in the workpiece frame. "Weld seams were extracted as the intersection lines between the detected planes", and the target seam is the one closest to a seam "pre-labeled" in the 3D workpiece model (p. 7).
- Sensor: RGB camera and structured light sensor, both on the robot. The models are given only in Fig. 11 and were not transcribed.
- Accuracy: against teach-playback, maximum error 0.68 to 1.56 mm and RMSE 0.15 to 0.48 mm over six seams (p. 12). No welding was done in the tests: "actual welding operations were not performed during the experimental tests" (p. 13).
- Joint types: plane–plane seams, vertical and horizontal, on steel connection specimens. The limitation is stated: "the weld seam forms at the junction of two idealized planes" (p. 16).
- Tacks: not stated; "all the seams considered in this research were unwelded" (p. 7).
- Data statement: "Data will be made available on request." (p. 16)

**Liu Z. et al. 2025, Measurement 252:117365.** Liu Z, Li J, Shi C, Qin L, Yang S, Liu N, Shi P. A novel robot welding path planning system for medium-thick plate based on 3D visual perception. doi:10.1016/j.measurement.2025.117365.
- Method: scene-side and learned. An improved SA-SSD 3D detector finds seam endpoints as boxes in the point cloud, and an improved cubic spline joins them (p. 1). No models are used.
- Sensor: Revopoint Surface HD-100 binocular structured light, eye-in-hand (p. 3).
- Accuracy: against the taught torch tip, the error "does not exceed 1.16 mm. Moreover, the average distance error (also known as the average absolute error) is 1.04 mm, and the end coordinate error of each welding path is controlled within the 0.27 mm error band" (p. 17). The "0.27 mm" in the abstract is the spread, not the error.
- Joint types: "three-face butt, fillet, T-type, and arc weld seams" (p. 3).
- Tacks: "In the initial welding stage, the workpiece's position is secured through preliminary spot welding. In the subsequent welding stages, the workpiece is completed using robotic arc welding techniques." (p. 3)
- Dataset: the authors built and labelled 120 point clouds in KITTI format because "there are no publicly available point cloud dataset tailored to medium-thick plate workpieces" (p. 7).
- Data statement: "No data was used for the research described in the article." (p. 18). It contradicts the dataset described on p. 7, and the dataset is not released.

### Data statements of this batch

| Paper | Statement |
|---|---|
| Jiaqi Sun et al. 2026 | "Data will be made available on request." (p. 18) |
| Geng et al. 2024 | "Data will be made available on request." (p. 12) |
| Li T. et al. 2025 | "Data will be made available on request." (p. 13) |
| He et al. 2025 | "Data will be made available on request." (p. 16) |
| Liu and Tang 2024 | "No data was used for the research described in the article." (p. 18) |
| Liu Z. et al. 2025 | "No data was used for the research described in the article." (p. 18), despite a 120-scan labelled set (p. 7) |
| Rao et al. 2024 | no statement in the text |
| Kuss et al. 2017 (CIRP 62) | no statement |
| Kiani and Saeed 2019 | no statement |

This confirms the "on request" pattern for the dataset claim. No public data appears.

---

## Synthesis

- **g1 survives and is confirmed.** The closest work, Jiaqi Sun 2026, uses CAD meshes per component, and its authors name CAD fidelity as their main limitation. The seam-chain claim against Sun rests on g1.
- **g2 is unchanged.** It is undermined as a construction by Kuss CIRP 60. Sun's edge-based seam is a contrasting, gap-sensitive definition (by inference) and a good baseline. The varied-gap experiment must be framed as a test of seam position, because Kuss CIRP 62 already varied gaps for weld quality.
- **g3 survives.** No source cross-checks two seam constructions.
- **g4 survives, now without caveat.** Kiani reads designer-drawn spot welds. Li T. 2025 reads BIM fastener entities. Kuss CIRP 62, Liu and Tang, Li T. 2025 and Liu Z. 2025 all have tacks made by hand before robot welding.
- **g5 survives and gains four more sources** for the conventional split (Kuss CIRP 62, Liu and Tang, Li T. 2025, Liu Z. 2025).
- **g6 no longer survives on its own.** Per-part poses and seams between registered parts are Sun 2026. Gap from per-part registered CAD is Kuss CIRP 62. Only the combination with g1 survives: hand-placed, not yet tacked parts, each registered to a scan of itself. Add Sun's CAD virtual assembly to the ablation, beside single rigid pose, rigid plus deviation field and non-rigid registration.
- **The primitive-seam objection to contribution 1 holds as stated**, and the answer must be about fit-up, not about the seam (section 5).

## Changes to the verdicts of 18 Dec

1. **Contribution 3 is no longer conditional on Jiaqi Sun 2026.** The 18 Dec note listed Sun first among the unread papers that could move "g1, g6, the whole seam chain", and the report (line 13) rates the claim "Moderate, conditional on reading Sun et al. 2026". It survives through g1, g3, g4, g5 and the g2 adaptation. Deciding quote: "Each workpiece may contain multiple components, with their original CAD models stored in STereoLithography (STL) format." (Sun, p. 3)
2. **g1: "intact, stronger" becomes "intact, confirmed against the closest work, and the main differentiator".** Deciding quote: "it still demands a high degree of precision between the component models and the physical entities. Deviations in component manufacturing may introduce errors in the planned trajectory." (Sun, p. 17)
3. **g6: "narrowed" becomes "undermined except in combination with g1".** The 18 Dec survivor "seam between independently registered parts" is Sun's method, and the gap from registered per-part models is Kuss CIRP 62. Deciding quotes:
   - "During the vision-guided virtual assembly, each component is precisely positioned in the world coordinate system." (Sun, p. 3)
   - "The weld seam feature localization is formulated as a constrained geometric proximity problem between assembled components." (Sun, p. 8)
   - "An Iterative Closest Point (ICP) algorithm is used to compute rigid transformations between the different workpiece parts." (Kuss CIRP 62, p. 2 [613])
4. **g2 wording: "tested with deliberately varied gaps" must become "tested for seam-position invariance under deliberately varied gaps".** Deciding quote: "the parts are assembled with defined position deviations in z-direction and orientation deviations around the y-axis" (Kuss CIRP 62, p. 5 [616]), with results for gap heights of about 0, 2 and 3 mm (Figs. 5 and 6).
5. **g4: the Kiani caveat is closed; g4 is intact without condition.** Deciding quote: "Step#4 Check for the shell-based surface model. ... From this the total number of spot welds in design is found out." (Kiani, p. 2), on "an assembly drawing drawn in Creo 3.0 with three spot welds" (p. 3).
6. **Contribution 1, primitive-seam objection: from [snippet] to [read], confirmed.** The report's description must change from "takes the seam as their intersection" to "uses the intersection as a prior and measures the seam locally". The answer rests on fit-up, not on the seam. Deciding quotes:
   - "the intersection model parameters Pdpis [ BW1 T, βy , Rm , Rb , lx , αx ] have been calculated separately" (Liu and Tang, p. 9), with no spin parameter;
   - "Because of the deviation between actual workpiece and the ideal DPIS model identified by point-cloud, vector Ol Of cannot be used as the central axis vector of welding torch." (Liu and Tang, p. 11)

## Wording to defend now (contribution 3)

> Registering a model of each part separately and taking the seams from the relative placement of the registered parts is established. Kuss et al. (ISR 2016; Procedia CIRP 62, 2017) register each CAD part by ICP and read the gap from the reassembled model. Jiaqi Sun et al. (RCIM 2026) virtually assemble per-component CAD meshes by point pair features and ICP, and keep each component's feature edges that lie within 3 mm of the other placed components. In these works, and in whole-workpiece variants (Fang and Tian 2024; Xiao et al. 2026; Dahao Sun et al. 2026; Li T. et al. 2025), the models are CAD and the parts are assumed to match them; Jiaqi Sun et al. name this as their main limitation. We register each hand-placed, not yet tacked part to a 3D scan of that individual part, so that the seam follows the as-cut geometry. For the seam we transfer the extended-wall joint of Kuss et al. (Procedia CIRP 60, 2017) from nominal B-Rep to scan meshes. The wall is continued from a band above the irregular cut end, so that root gap and small interpenetration of the two registered scans do not move the seam. Unlike an edge-based seam (Jiaqi Sun et al. 2026), it does not rise with the gap. We test this by varying the root gap deliberately and measuring seam position; Kuss et al. (CIRP 62) varied the gap to study weld quality. A seam from primitives fitted to the same scans serves as a twin check of construction error, not as accuracy. On these seams the robot places tack points automatically. In the sources read, tacks are made by hand before robot welding (Kuss et al. 2017; Sarivan et al. 2024; Liu and Tang 2024; Li T. et al. 2025; Liu Z. et al. 2025), annotated in CAD or BIM (Path Robotics US 12,508,665 [0159]; Kiani and Saeed 2019; Li T. et al. 2025), or given and only sequenced (WO 2010/051381).
