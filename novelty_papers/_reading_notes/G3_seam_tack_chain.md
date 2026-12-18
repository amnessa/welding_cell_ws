# G3: seam and tack chain, full-text check (2026-12-18)

This note checks the six narrow gaps (g1 to g6) kept in the report section "Seams from registered scans: known architecture, new job, exact ground truth" (`reports/Tack welding cell novelty search.md`, lines 69 to 93) against nine full texts that were not read before.

**Citation conventions**
- "p. N" is the PDF page, counted by form feeds in the pdftotext output. For journal articles the printed journal page follows in brackets, for example p. 4 [125].
- In the Research Square preprint, PDF p. 1 is the cover sheet.
- Patents are cited by claim number or by [paragraph number] from the Google Patents HTML.
- Quotes are verbatim. A "[...]" marks a symbol that pdftotext lost.

## Verdict overview

| Source | g1 individual-part scans | g2 gap-invariant wall continuation | g3 twin check | g4 automatic tack placement | g5 human fits, robot tacks | g6 per-part poses + gap profile |
|---|---|---|---|---|---|---|
| 1 D. Sun et al. 2026 (preprint) | INTACT | NARROWED (scene-side analogue) | INTACT | INTACT (tacks made by hand) | INTACT (supports) | INTACT, adds a comparator |
| 2 Xiao et al. 2026 | INTACT | not touched | not touched | not touched | not touched | INTACT (single rigid pose) |
| 3 Kuss et al. 2017 (CIRP 60) | INTACT | **UNDERMINED as a construction** | not touched | not touched | not touched | gap profile **UNDERMINED as a concept** (on CAD) |
| 4 Fraunhofer IPA sheet | INTACT | not touched | not touched | INTACT (pre-tacked) | INTACT (supports) | not informative |
| 5 Tran et al. 2021 | INTACT | INTACT (supports the motivation) | not touched | lead to check (Kiani and Saeed 2019) | not touched | not touched |
| 6 Sarivan et al. 2024 | not touched | not touched | not touched | INTACT (tacks made by hand) | INTACT (supports) | not touched |
| 7 Fang and Tian 2024 | INTACT (the report misdescribes it) | not touched | not touched | not touched | not touched | INTACT, adds a comparator |
| 8 Path Robotics US 12,508,665 B2 | INTACT | not touched | not touched | INTACT (tacks annotated in CAD, not claimed) | INTACT (robots fit) | **NARROWED** (claims 20 and 21) |
| 9 WO 2010/051381 A1 | not touched | not touched | not touched | INTACT for placement; **tack ordering UNDERMINED** | not touched | not touched |

---

## 1. D. Sun et al. 2026: closest new neighbour

**Citation.** Sun D, Chen K, Liu H, Wang Z, Zhao R, Zhang W, Wang M (2026). CAD-prior-driven teaching-free robotic welding trajectory generation for complex structural components. Research Square preprint, posted 6 Oct 2026. doi:10.21203/rs.3.rs-10268457/v1. Hubei University of Arts and Science. It is not peer-reviewed. **This is not the RCIM paper by Jiaqi Sun et al. 2026, which is still unread.**

**Mechanism.**
- **Theoretical seams from CAD.** Seams are taken automatically from the multi-body B-Rep CAD assembly. A seam is kept where faces of different solids lie within an "assembly-tolerance threshold" ε, their normals fall in process windows ("[75°, 105°] or [170°, 180°]"), and "Boolean intersection or boundary-alignment operations" give contact edges. A multi-objective score then picks the weld line (p. 4).
- **Active imaging.** The CAD seams drive an active imaging trajectory for an eye-in-hand Kinect V2 ToF camera (512 × 424) on a Siasun SR10C robot. Candidate poses are scored on coverage, distance, incidence angle, occlusion and kinematic feasibility, then chained by dynamic programming (pp. 5, 6, 9).
- **Registration.** One coarse global scan is registered to the CAD with standard ICP to remove clamping error. This is a single rigid transform for the whole workpiece (p. 6).
- **Actual seam points.** At each theoretical sample, the local points are projected onto the plane normal to the seam and split into the two plates by normal consistency. Two lines are fitted robustly and intersected (p. 7). The deviation is split into lateral α, depth β and tangential γ components, smoothed by a regularised energy (p. 7), and added to the CAD seam (p. 8).
- **Ground truth and accuracy.**
  - Mean absolute feature-point error is 0.16 / 0.14 / 0.17 mm (maximum 0.28 mm) against points taught by TCP contact (Table 2, p. 11).
  - The length error against CAD is 0.19 mm (Table 1, pp. 10 to 11).
  - Point coverage rises from 72.4 % to 98.6 % (p. 10).

**Gating question: what is registered, how is the seam defined, how are gaps treated, who tacks?**
- The workpiece was already tacked by hand: "The experimental structural component is in an initial fixed state produced by manual spot welding. This state is used mainly to constrain the spatial degrees of freedom between the plates and maintain the basic configuration. However, random assembly gaps and local deformation are inevitably introduced during spot-welded pre-assembly" (p. 3).
- One rigid pose: "the standard iterative closest point (ICP) algorithm is called to register the mapped actual point cloud with the theoretical CAD point cloud [24]. The solved transformation matrix Δ[...] represents the workpiece pose deviation caused by clamping error" (p. 6).
- The seam is the intersection of two fitted lines in a cross-section on the scene side: "Solving the simultaneous equations gives their spatial intersection point. This point is regarded as the actual weld feature point" (p. 7).
- The gap is treated as moving the seam: "β is the depth-deviation component, which reflects the influence of the actual assembly gap on the wire stick-out" (p. 7).
- Sensor: "a Kinect V2 depth camera with a resolution of 512 × 424 pixels"; "eye-in-hand visual system, and the six-degree-of-freedom robot motion was used for active multi-view scanning" (p. 9).
- Ground truth: "obtain the three-dimensional coordinates of the actual physical weld feature points ... through end-effector contact precision teaching" (p. 11).

**Verdicts.**
- **g1: INTACT.** The model is the CAD design model.
- **g2: NARROWED.** Intersecting robustly fitted lines of the two plates per cross-section is a scene-side "continue both surfaces until they meet" construction, like Geng's plane intersection. In a perpendicular T-joint it is geometrically insensitive to a lifted member. The authors do not frame it that way: they assign gap to the depth component β. The thesis must cite it next to Geng 2023. See source 3 for the decisive prior art.
- **g3: INTACT.**
- **g4: INTACT, and it supports the gap.** The tacks are placed by hand before the robot works.
- **g5: INTACT, and it supports the gap.** The split is the conventional one: a person fits and tacks, the robot finishes the welds.
- **g6: INTACT for per-part poses.** It uses one rigid ICP pose for a workpiece that is already tacked. It does, however, add a comparator the thesis must discuss: a single rigid pose plus a per-seam deviation field from local scene measurement (α, β, γ along the seam). That field is a scene-side profile along the seam tied to the gap, but it does not measure the gap explicitly.

**Other consequences for the thesis.**
- **Sensor class is no longer a differentiator.** A consumer depth camera, eye-in-hand, with planned multi-view scanning is taken.
- **Any view-planning claim must cite this paper.** It plans poses from a CAD prior with field of view, occlusion and reachability.
- **Accuracy caveat.** The reported 0.16 mm mean error is smaller than the authors' own mean hand-eye translational error ("the mean translational error was 0.62 mm", p. 10). It is also far below typical ToF depth noise on metal. The comparison is made in the workpiece frame after registration. The thesis's 2.5 mm should not be ranked against this number without saying so.
- The data is "available on reasonable request" (p. 13).

## 2. Xiao et al. 2026, IJAMT

**Citation.** Xiao R, Xu Y, Lu L, Wang X, Ma X, Wang Q, Zhang H (2026). A novel autonomous guidance method for welding robot based on point cloud registration and 3D vision. Int J Adv Manuf Technol 143:6491–6507. doi:10.1007/s00170-026-17415-z.

**Mechanism.**
- **Camera.** A fixed, large-field-of-view structured-light camera at about 1.5 to 2 m views a KUKA KR5 ARC. Sect. 2.2 calls the set-up eye-in-hand, but it treats camera and base as fixed, and Sect. 5.4 says eye-to-hand.
- **Identification.** YOLOv5 on the RGB image identifies the workpiece type. There are three types: ribbed plate, tee pipe and cross brace, printed in resin or made in metal. Labels are orientation-specific to reduce misclassification (p. 6 [6496]).
- **Registration.** A point cloud sampled from the .obj model is registered to the filtered scene with Super 4PCS, then with Welsch-robust, Anderson-accelerated ICP. The seam then comes from the offline-programming model in the registered pose.
- **Accuracy.**
  - Fine-registration RMSE is 0.54 to 0.87 mm (Table 5, p. 14 [6504]).
  - Pose error against five TCP-touched surface points (Umeyama) averages 1.28° and 3.57 mm (p. 15 [6505]).
  - Hand-eye error is 2.81 mm (p. 12 [6502]).
  - In practice the result is refined by a laser sensor.

**Gating question.** Is this the same architecture at whole-workpiece level?
- Yes: "our approach determines the weld seam position implicitly by first estimating the pose of the workpiece via point cloud registration" (p. 15 [6505]).
- Mounting: "the camera in this work adopts an eye-to-hand (eye-out-of-hand) mounting configuration" (p. 15 [6505]).
- Accuracy: "an average positional deviation of approximately 3.57 mm" (p. 15 [6505]).
- Refinement: "the coarse weld path obtained from the proposed LFoV vision system is subsequently refined using an eye-in-hand laser sensor" (p. 16 [6506]).
- Models: "These models were fabricated using white resin 3D printing technology" (p. 5 [6495]). The source cloud is obtained "by random sampling from a model file (e.g.,.obj file)" (p. 9 [6499]).

**Verdicts.**
- **g1: INTACT.** The models are designed (.obj) models.
- **g6: INTACT.** It is another single-rigid-pose comparator.
- g2 to g5: not touched.
- It adds a citation for the conceded architecture "identify, register a model, take the seam from it".

## 3. Kuss et al. 2017, Procedia CIRP 60: decisive for g2

**Citation.** Kuss A, Dietz T, Ksensow K, Verl A (2017). Manufacturing task description for robotic welding and automatic feature recognition on product CAD models. Procedia CIRP 60:122–127. doi:10.1016/j.procir.2017.01.045.

**Mechanism.**
- **Task description.** An XML ontology describes fillet welds on T-joints. It holds the joint curve (joint_PosSegment), the gap curve (gap_PosSegment), the base and wall direction curves (base/wall_DirSegment) and the throat thickness, all as exact lines, arcs or B-splines (pp. 2 to 3 [123 to 124]).
- **Recognition rules.** Rule-based recognition runs on STEP B-Rep models with OCCT (Open CASCADE). Rules C1 to C8 build the feature (p. 4 [125]):
  - every face is extended tangentially by a length h_e;
  - where an extended face meets another face, the curve is the joint;
  - the extended curve on the wall is the gap curve;
  - the gap height h_g(t) along the joint must stay below h_g,max;
  - the joint angle must lie within limits.
- **Grouping.** Rules C9 to C13 group features into tasks by C0/C1 continuity. "A welding expert can e.g. select which of the detected candidate weld tasks should be active" (p. 3 [124]).
- **Validation.** No sensor and no accuracy figures: the paper validates only on CAD test geometries.

**Gating question: is the T-joint just a B-Rep intersection, or is gap handled?** Gap is handled, and by the same construction as g2.
- "C1: A face Fi is extended tangentially on its outer curve elements with an extension length of he; if the extended face Fi,e has an intersection with any other face Fj, the intersection curve is a joint PosSegment." (p. 4 [125])
- "C3: The curve segment on the extended curve of FWall is represented as a parametric curve in the gap PosSegment(t)." (p. 4 [125])
- "C6: The length hg(t) of any vector perpendicular to joint PosSegment and between a point on the joint PosSegment and the corresponding gap PosSegment should be below a maximum gap height hg,max" (p. 4 [125])
- "Also, there might be a gap at the joint geometry. Therefore, the contour gap PosSegment is derived from the wall RefShape. The gap height hg is consequently defined as the distance between joint PosSegment and gap PosSegment." (p. 2 [123])
- Motivation: "This is important in robotic welding of manually prepared parts, where gaps at the joint geometry have to be considered in the process planning [10,11]." (p. 1 [122])

**Verdicts.**
- **g2: UNDERMINED as a construction principle.** Kuss already defines the seam as the extended wall face meeting the base face, with the gap measured separately, so that the joint does not move with the gap. This is on nominal B-Rep models. What remains for the thesis is an adaptation:
  - the construction moves to registered scan meshes of hand-cut parts;
  - the wall is continued from a band above an irregular cut end, because a ragged edge cannot be extended tangentially;
  - interpenetration of two independently registered models is handled as well as gap;
  - invariance is shown in an experiment with a deliberately varied root gap.

  The report's sentence "Kuss's B-Rep intersection is on nominal CAD" understates the overlap.
- **g6 gap-profile part: UNDERMINED as a concept.** h_g(t) along the joint with a maximum check is defined here, on CAD. The registration-derived version is in CIRP 62 (2017), which is unread.
- **g1: INTACT** (B-Rep CAD).
- g3 to g5: not touched. There are no tacks.

## 4. Fraunhofer IPA product sheet

**Citation.** Fraunhofer IPA (2014/2016). Automated work piece localization and program generation for robotic welding. Product sheet 300/412 en, 05.2014 / 08.2016. Contacts: A. Kuss, W. Kraus.

**Mechanism.** A "welding robot assistant" from the SMErobotics initiative:
- It generates programs from models of the parts, the process and the robot.
- It localises the part "by comparing CAD and sensor data" from "optical 3D sensors".
- The welder selects workpiece edges and seam properties on a tablet, then checks and corrects the plans.
- No fixtures are needed.

The sheet gives no accuracy, tolerance or gap handling and does not name stereo, so the brief's expectation of "stereo scans, tolerances, gaps" is not met by this document.

**Gating quotes.**
- "One possible application for the welding robot assistant is the continuous welding of pre-tacked assemblies. The work piece can be positioned anywhere on the welding table. The position is automatically detected by optical 3D sensors and appropriate software" (p. 2)
- "By comparing CAD and sensor data, the welding robot assistant is able to automatically determine the precise position of the component and therefore of the welding paths." (p. 2)
- "The tablet allows selecting work piece edges, configuring weld-seam properties and checking and correcting planning results." (p. 2)

**Verdicts.**
- **g5: INTACT, and it supports the gap.** People tack; the robot welds continuously.
- **g4: INTACT.** The tacks already exist.
- **g1: INTACT** (CAD).
- g6: not informative (one component pose).
- This source is loosely related, but it is a useful industrial anchor for the conventional split.

## 5. Tran et al. 2021, IJAMT

**Citation.** Tran TA, Lobov A, Kaasa TH, Bjelland M, Midling OT (2021). CAD integrated automatic recognition of weld paths. Int J Adv Manuf Technol 115:2145–2159. doi:10.1007/s00170-021-07186-0.

**Mechanism.**
- **Candidate paths.** In Siemens NX (NXOpen Python), the intersection curves between every pair of solid bodies are candidate weld paths. They are cut into segments where they cross each other.
- **Accessibility test.** The assembly is exported to STL and sliced by the plane normal to the curve at the curve's midpoint. In that 2D section, rays in a full circle (from r_t = 5 mm to r_m = 300 mm, with a point-in-polygon check) give the largest open angle φ_o.
- **Filter.** Paths with φ_o below 40° or length below 40 mm are discarded (pp. 4, 7 to 10 [2148, 2151 to 2154]).
- **Validation.** Recall only, as counts against manually defined paths (Table 1, p. 11 [2155]). There is no sensor.

**Gating question: weld-path definition, accessibility test, gap.**
- Seams are body-body intersections, so gap is a weakness: "Intersection curves for bodies with intentional spatial gaps can be detected by modifying the CurveFitData.Tolerance attribute" (p. 6 [2150]); "Some of these contain deliberate spaced gaps, which can be hard to identify correctly by the intersection generation" (p. 11 [2155]).
- Accessibility test: "we compare φo to a selected minimal spatial angle value to filtrate out unqualified weld paths" (p. 9 [2153]).
- Limits: "In 2D, we are not able to determine whether a weld gun can reach certain areas from the side"; "cross-sections only are generated from single points on the intersection curves" (p. 13 [2157]).
- On Kuss: "The welding gaps could also be represented in the ontology. However, a persisting drawback is that the system only works by comparing two parts (plates) at the time." (p. 2 [2146])

**Verdicts.**
- **g2: INTACT against Tran.** Tran shows that plain intersection definitions are gap-sensitive, which supports the motivation for g2. Kuss (source 3) already solved this on CAD.
- **g1: INTACT.**
- **Weldability label: NARROWED.** The report says only the use of the torch-cone test "as a seam label" is new, but labelling candidate seams as weldable by a ray-cast accessibility test is Tran 2021 (2D, one section per path, on CAD). The thesis's 3D torch cone sampled along the seam is an extension. Only its use as an annotation in a released dataset or generator stays new.
- **g4: lead to check, unread.** Tran cites Kiani and Saeed 2019 for "automatic recognition of spot weld locations in CAD" (p. 12 [2156]). Elsewhere it describes that work as "a method to automatically recognize spot welding features ... integrated into CATIA, and relied on STEP files as input" (p. 3 [2147]). CAD-based placement of discrete weld points is the nearest analogue to tack placement and must be read before g4 is worded.

## 6. Sarivan, Madsen and Wæhrens 2024, IJAMT (PPR models)

**Citation.** Sarivan I-M, Madsen O, Wæhrens BV (2024). Automatic welding-robot programming based on product-process-resource models. Int J Adv Manuf Technol 132:1931–1950. doi:10.1007/s00170-024-13409-x.

**Mechanism.**
- **Seams from annotations.** Seams are not recognised; they are read from ISO 2553 weld annotations ("Weld Bead" in SolidWorks/DriveWorks). Each annotation is attached to the CAD edge "between the joining surface ... and the base surface" (Fig. 2, p. 8 [1938]).
- **Torch frames.** Tessellation points plus both surface normals give torch frames (Horn's method).
- **Process parameters.** Stickout, angles, speed, current and voltage come from a lookup table keyed by plate thickness (Table 3, p. 14 [1944]).
- **Paths.** RoboDK or Valk/Oqton DTPS plan collision-free paths.
- **No sensing.** Parts are placed on a table with "a measurement mesh engraved which allows for precise placement" (p. 14 [1944]).
- **Hardware and outcome.** A UR10 cobot in the lab and a Panasonic TL 1800 in industry. Welds meet ISO 5817 class D; human input fell by about 80 %.

**Gating question: any tack handling? How is the seam defined?** The seam is a nominal annotated edge with no gap. Tacks are made by shop workers:
- "the components of the item were fabricated, and tack welded together, being ready to be completely welded by the welding robots" (p. 13 [1943])
- "it is highly important to ensure that after the welding-robot program is generated, the physical tack-welded product is true to the CAD model. Therefore, the PPR model in combination with sensor-based programming is found to be highly interesting to investigate further in order to compensate for imperfections which might occur in the physical product." (p. 18 [1948])

**Verdicts.**
- **g4: INTACT.**
- **g5: INTACT, and it supports the gap.** Humans fit and tack, a cobot welds. The authors themselves name as open problem the mismatch between the tacked part and the CAD.
- g1, g2 and g6: not touched (no sensing).
- Thickness-keyed parameter lookup is standard practice, consistent with treating the thinnest-part spacing rule as engineering.

## 7. Fang and Tian 2024, RCIM 89: gates g1 (the report misdescribes it)

**Citation.** Fang W, Tian X (2024). A novel model-based welding trajectory planning method for identical structural workpieces. Robot Comput-Integr Manuf 89:102772. doi:10.1016/j.rcim.2024.102772.

**Mechanism.**
- **Basic model.** A "basic model" for a workpiece type is built from the 3D model of a simplified "basic workpiece" in OpenCascade (pp. 2 to 4, 7). It has three point sets, sampled at 1 mm:
  - the seam set P, with the seam "extracted from the 3D model ... using an offline programming approach";
  - an auxiliary set P′ that encodes torch direction;
  - the set W of the remaining edges.
- **Target cloud.** The target's edge point cloud comes from a CAD model offline, or online from one Mech-Eye NANO structured-light shot with edge detection.
- **Registration and transfer.** The target cloud is registered to P ∪ W by Bayesian coherent point drift (a similarity transform plus a smooth displacement field). The same mapping carries the seam to the target. B-spline fitting follows, and torch frames come from the dense local cloud (pp. 4 to 7).
- **Online experiments.** Single fillet, butt and lap joints; the fillet curvature was made "by artificially bending a flat plate manually"; the sensor pose was set by hand (p. 10).
- **Accuracy.** Online maximum error ≤ 1.5 mm and RMSE < 0.6 mm per axis; offline maximum error ≤ 0.6 mm (p. 11; Table 1, p. 13).

**Gating question: what is the model?** A CAD-derived template of the whole workpiece. The scanned object is the target, not the model.
- "the welding seam is extracted from the 3D model of the basic workpiece using an offline programming approach" (p. 2)
- "the 3D model of the basic workpiece is point clouded to generate the feature point set of the basic workpiece" (p. 2)
- "The point cloud of the target workpiece can be acquired using a vision sensor in the absence of the CAD file." (p. 2)
- "The basic model was built in our model generation software based on Visual Studio 2019 and Opencascade.7.6.0." (p. 7)
- The one ambiguous sentence is "the basic model of the welding workpiece in the online programming experiment was generated based on the shooting characteristics of the vision sensor" (p. 11). Read with Table 2 (the model point count drops from 6829 to 2611 for the fillet piece, p. 13), it means a sampling of the 3D model reduced to what the sensor sees. The paper never says the basic model is scanned.
- Ground truth is not independent: "we manually obtained the real welding seam trajectory from the target workpiece point cloud" (p. 11).

**Verdicts.**
- **g1: INTACT, and stronger than the report says.** The report's line 79 ("one scanned base model of the whole workpiece") must be corrected to: "a model derived from CAD (OpenCascade) of a simplified whole workpiece, carrying a seam extracted offline, registered non-rigidly to a structured-light scan of the target".
- **g6: INTACT.** It adds a third comparator: non-rigid registration of the whole workpiece as one body.
- **g3: not touched.** Its ground truth, picked from the same cloud, is an example of the non-independent truth the thesis should avoid.
- g2, g4, g5: not touched.

## 8. Path Robotics US 12,508,665 B2, "Autonomous assembly robots": claims read in full

**Citation.** Ott J, Candadai M, Bunker C, Natrajan S, Lonsberry A, Lonsberry A (Path Robotics Inc.). Autonomous assembly robots. US 12,508,665 B2. Filed 23 Aug 2022 (provisional 63/332,416, 19 Apr 2022); granted 30 Dec 2025.

**Mechanism.**
- **Locating and grasping.** Picking robots locate the objects. Each object is registered to the point cloud of its own CAD model, first coarsely (about 1 cm) and then finely (about 1 mm) ([0068], [0142]). Grasps are chosen by reachability and collision analysis, which includes the weld tool's collisions while welding (claim 1).
- **Fit-up.** The robots bring the objects into the relationship given by the CAD model. Fit-up uses visual servoing with repeated registration of composite rescans ([0154], [0155]).
- **Check and weld.** The robots check separation against a threshold ([0041]), then a welding robot welds while the part is still held (claims 1, 15, 19).
- **Seam and path.** Seams come from CAD annotations or from images matched to them ([0160]); weld paths are generated automatically ([0161]).
- **View planning.** Camera poses are chosen by simulated visibility ("hidden point removal, ray casting") and a visual score ([0157]).

**Gating question: is tack location or placement claimed? Who fits?** No tack appears in any of the 21 claims. The robots fit.
- Claim 1: "control the first robot device to bring the first object into a spatial relationship with a second object such that a seam is formed between the first object and the second object". Claims 15 and 19 are analogous.
- Claim 20: "performing, by the controller based on the model data and the first sensor data, a registration process to determine the first pose of the first object".
- Claim 21: after fit-up, "determining, by the controller based on the model data and the third sensor data, whether a separation between the first object and the second object is less than or equal to a threshold". [0041] gives "within a 1 mm distance" as an example. [0151] says a 0.1 mm to 1 cm gap may remain while welding.
- Tacks appear only in the description, and always as given or annotated positions:
  - "the annotations from the user may include seam annotations, annotation corresponding to the locations at which tack welds are to be performed" ([0064], [0136]);
  - "the weld plan (e.g., tack positions and their coordinates) can be determined using the annotation information in the CAD model" ([0159]);
  - "(e.g., tack welding positions may be annotated) perhaps in the given model itself" ([0184]);
  - "one of the welding robots may perform tack welds while the other welding robot may perform a different kind of weld (e.g., full seam welds)" ([0168]);
  - reachability and collision analysis "based on the position(s) of tack welds that are to be performed" ([0153]).

**Verdicts.**
- **g4: INTACT.** Tack positions are annotated in the CAD model by a user, never computed, and not claimed.
- **g5: INTACT.** Robots fit and robots weld; the human only annotates the CAD. [0033] notes that assembly "has historically been a manual undertaking".
- **g6: NARROWED.** Registering each object to its own model, and checking separation after fit-up, are claimed (claims 20 and 21). The thesis may not present "each part its own pose" as new. What remains:
  - the parts are placed by hand, not by robots;
  - each part is registered to a scan of that individual part;
  - the seam is computed between two independently registered parts;
  - the gap is a profile along the seam rather than one scalar threshold.
- **g1: INTACT** (CAD model point clouds).
- [0157] must be cited beside D. Sun for any view-planning claim.

## 9. WO 2010/051381 A1, multi-goal path planning with automatic sequencing

**Citation.** Bandyopadhyay S, Gupta A (GM Global Technology Operations LLC). Multi-goal path planning of welding robots with automatic sequencing. WO 2010/051381 A1. Filed 29 Oct 2009; published 6 May 2010.

**Mechanism.**
- **Input.** Body-in-white weld points with given positions and gun orientations, "marked on the part" ([0014]).
- **Paths.** All inverse-kinematics configurations are branched. Cyclic paths are built from PRM/RRT point-to-point segments, and singular configurations are excluded.
- **Scoring.** Each path gets a weighted cumulative score over cycle time, joint load or motion, and smoothness. The minimum gives the weld sequence. Via points may keep one configuration ([0013], [0023] to [0025]).

**Gating question: are tacks sequenced, and is sequencing coupled to configuration cost?**
- Tacks: not literally. The text never uses "tack", "spot" or "seam"; the goal points are "welding points" (claims 4, 16).
- Coupling with configuration cost: yes, explicitly.
  - "The algorithm would branch over all the possible configurations generated by inverse kinematics separately, and would therefore be free of singularities" ([0013]).
  - "For each of the allowed configurations obtained from the inverse kinematic calculations, cyclic paths covering all of the weld points 14-22 are constructed" ([0023]).
  - Claim 7 lists "a total cost value, a total cycle time, a total joint motion of the robot and a smoothness criterion".
  - Claim 8 identifies allowed cyclic paths "by using inverse kinematics".
- The points are inputs: "geometric inputs (co-ordinates of the goal points) and goal configurations (weld gun orientation at the weld points)" ([0025]).

**Verdicts.**
- **g4 (placement): INTACT.**
- **Tack ordering: UNDERMINED.** Automatic, configuration-aware sequencing of discrete weld points has been prior art since 2010. This confirms the report's advice not to claim ordering.
- Loosely related otherwise.

---

## Synthesis

### Which gaps survive

- **g1 survives intact, and is stronger than reported.** None of the nine sources computes seams from scans of individual parts. Every model is CAD or designed, including Fang and Tian's template. The condition is the unread Jiaqi Sun 2026 and Kuss ISR 2016.
- **g2 does not survive as a construction.** Kuss et al. 2017 define the joint as the tangentially extended wall face meeting the base face, with the gap height measured from the wall's edge to that joint, for "manually prepared parts". Scene-side analogues are Geng 2023 and D. Sun 2026. Only an implementation-level adaptation to scans survives.
- **g3 survives intact.** No source cross-checks two seam constructions on the same scans. It remains a consistency check, not accuracy.
- **g4 survives, and is strengthened.** Tacks are made by hand (D. Sun 2026; Sarivan 2024; IPA), annotated in CAD (Path [0064], [0159], [0184]), or given and only sequenced (WO 2010/051381). The caveat: Kiani and Saeed 2019 (CAD spot-weld location recognition) is unread. Ordering is not claimable.
- **g5 survives, and is strengthened.** The documented splits are "human fits and tacks, robot finishes" (Sarivan, D. Sun, IPA) and "robots fit and weld" (Path, claims 1, 15, 19). It is a system-level claim, not an algorithmic one.
- **g6 survives only narrowed.** Per-object registration to its own model, plus a fit-up separation threshold, is claimed by Path (claims 20 and 21). A gap height along the joint is defined on CAD by Kuss 2017. What survives is per-part registration of hand-placed parts to their own scans, with the seam computed between the independently registered parts, shown in an ablation against three alternatives:
  - one rigid pose (Xiao 2026; D. Sun 2026; Jeong and Ahn 2026);
  - one rigid pose plus a local deviation field (D. Sun 2026);
  - whole-workpiece non-rigid registration (Fang and Tian 2024).

  The gap profile is a coarse seating check with an uncertainty, not a contribution.

### Wording I would defend

> "Registering part models and taking seams from them is established (Kuss et al. 2017; Xiao et al. 2026; Sun D. et al. 2026; Fang and Tian 2024; Path Robotics US 12,508,665). To our knowledge, the seam models in those works are CAD or designed models: Fang and Tian, the closest template approach, transfer a seam defined on the CAD model of a simplified whole workpiece to a scan of the target by non-rigid registration. We instead register each hand-placed part to a 3D scan of that individual part and compute the seam between the independently registered parts. For the seam itself we adopt the extended-wall construction of Kuss et al. (2017), which they define on nominal B-Rep models, and transfer it to scan meshes of hand-cut parts: the wall is continued from a band above the irregular cut end, so that root gap, small interpenetration of the registered models and cut-end irregularity do not move the seam, and we test this with deliberately varied root gaps. A seam derived from primitives fitted to the same scans serves as a twin check that separates construction error from registration error; it is not accuracy against the physical seam. On these seams the robot places tack points automatically, with spacing tied to the thinnest part. In the sources found, tack positions are instead made by hand before robot welding (Sarivan et al. 2024; Sun D. et al. 2026), annotated in the CAD model (Path Robotics US 12,508,665, [0159]) or given and only sequenced (WO 2010/051381). The cell thus takes the division of labour in which the human fits and the robot perceives the as-fitted geometry and tacks, between cells where people fit and tack before robot welding and cells where robots both fit and weld (Path Robotics US 12,508,665, claims 1, 15, 19). Per-object registration with a fit-up separation check is known (Path, claims 20 and 21), so the contribution here is limited to hand-placed parts registered to individual scans, evaluated against single-rigid-pose, rigid-plus-deviation-field and non-rigid alternatives."

### Other corrections to the report

- **Line 79, Fang and Tian.** "one scanned base model" is wrong. The model is CAD-derived; the target is scanned. See source 7.
- **Line 79, Kuss.** "Kuss's B-Rep intersection is on nominal CAD" must become "Kuss's extended-wall joint with an explicit gap curve, on nominal CAD". g2 is then reworded as an adaptation.
- **Line 81 and the dataset section.** "Only its use as a seam label is new" must become "only its use as an annotation in a released dataset or generator is new". Tran 2021 already filters candidate seams by a ray-cast accessibility test.
- **Line 83, differentiators.** Drop "sensor class". D. Sun 2026 uses a Kinect V2 eye-in-hand with planned multi-view scanning. Any view-planning claim must cite D. Sun 2026 and Path [0157].
- **Accuracy framing.** Report the neighbours with their ground truth:
  - D. Sun: 0.16 mm against TCP touch, but below their own 0.62 mm hand-eye error;
  - Xiao: 3.57 mm against TCP touch, fixed camera at about 2 m;
  - Fang and Tian: < 0.6 mm RMSE against truth picked from the same cloud.

  The thesis's 2.5 mm lies between them and carries no claim.

### New citations the thesis must add

1. Kuss A, Dietz T, Ksensow K, Verl A (2017), Procedia CIRP 60:122–127, doi:10.1016/j.procir.2017.01.045. Cite rules C1, C3 and C6 for g2 and for the gap profile.
2. Sun D et al. (2026), Research Square, doi:10.21203/rs.3.rs-10268457/v1. Keep it distinct from Sun J et al., RCIM 2026.
3. Xiao R et al. (2026), IJAMT 143:6491–6507, doi:10.1007/s00170-026-17415-z.
4. Tran TA et al. (2021), IJAMT 115:2145–2159, doi:10.1007/s00170-021-07186-0.
5. Sarivan I-M, Madsen O, Wæhrens BV (2024), IJAMT 132:1931–1950, doi:10.1007/s00170-024-13409-x.
6. Fraunhofer IPA product sheet 300/412 en (2014/2016).
7. Path Robotics US 12,508,665 B2 (2025): claims 1, 20 and 21 and [0041], [0151], [0157], [0159], [0168].
8. WO 2010/051381 A1 (GM, 2010), against any tack-ordering claim.
9. Fang and Tian (2024): already cited, but the description must be corrected.
10. Kiani MA, Saeed HA (2019), "Automatic spot welding feature recognition from STEP data", RAEE. Unread; it must be obtained and read before g4 is worded.

### What to check in Jiaqi Sun et al., RCIM 100 (2026) 103243, when obtained

1. **Models (g1).** Are the part models CAD meshes, or scans of the individual parts?
2. **Candidate seams (g2, g6).** Are they feature edges of single parts selected by proximity, or intersections or contacts between part pairs? Are the "real seams" recomputed from the virtually assembled, as-placed parts?
3. **Poses (g6).** Is each part registered separately, or the assembly as one rigid or non-rigid body? Are contact or non-penetration constraints used in the "virtual assembly"? Such constraints would also be a neighbour for the report's resting-on-the-table cue for look-alike parts.
4. **Gap (g2, g6).** Is there a gap tolerance for accepting a seam, any measurement of gap or interpenetration, and does the seam move with the gap? Is Kuss 2017 cited?
5. **Accuracy.** Which sensor (consumer RGB-D or structured light), how many views and whether they are planned, what accuracy, and what ground truth (touch, CMM, manual picking from the same cloud)?
6. **Tacks (g4, g5).** Who fits the parts, are they already tacked, and are tack points generated?
7. **Twin check (g3).** Is there any cross-check of seams between two constructions?
8. **Weldability and data.** Any torch accessibility or weldability labelling of seams, and the data-availability statement (for the dataset claim).

**Still unread and now more decisive.**
- **Kuss et al., ISR 2016.** Does it register each CAD part separately with ICP? Does it recompute joints from the registered parts? This bears on g6.
- **Kuss et al., Procedia CIRP 62 (2017), adaptive gap model.** Is the gap curve of CIRP 60 evaluated on registered parts, so that the joint stays the extended-wall intersection while the gap is measured from real data? If yes, g2 shrinks to the scan and cut-end adaptation alone, and the gap profile in g6 is fully prior art.
- He et al. 2025 and Liu et al. 2025 remain unread; this check does not change their status.
