# G4 reading notes: gestures, tracking rate, joint excursions

Gates the claims still standing in "Gestures, tracking rate and joint excursions are engineering first" (`reports/Tack welding cell novelty search.md`, lines 95–115). All eight texts were read in full from the pdftotext output beside each PDF. Page numbers are PDF pages unless a printed page is given (TAROS uses LNAI pages 209–220; PDF page = LNAI page − 208). The patent has no pages and is cited by paragraph and claim.

Claim labels used below:
- **G-i** gesture direction in the robot base frame from forward kinematics (FK) + hand-eye calibration, independent of camera roll and operator position
- **G-ii** fingertip cursor on a frozen eye-in-hand image used as a SAM2 point prompt before part registration (application level only)
- **T-i** robot FK as motion prior / high-rate predictor for a hand-held part seen by a wrist camera
- **T-ii** speed/accuracy/failure study of FoundationPose refiner, ICG/M3T and in-house ICP on shiny texture-less parts
- **M-i** cable winding as job-level state and cost across views, tacks and return home
- **M-ii** view, roll and IK configuration chosen jointly for pose-refinement accuracy against joint travel
- **M-iii** camera roll not free (rectangular frustum; gesture interface cares which image side faces the operator)
- **M-iv** UR5e "sensible motion" study

---

## 1. Vu, Nguyen, Tran, Ngo, "Coupled Routing and Configuration Optimization for Multi-Viewpoint Robotic Inspection", arXiv:2606.20739v1, 2026

**Mechanism.** A 7-DoF iiwa on a 2-DoF linear stage must visit given 6-DoF viewpoints. Each viewpoint's 3-D self-motion manifold (stage x, y and arm swivel ψ) is parameterised in closed form. One CMA-ES search over random-key tour order plus per-viewpoint redundancy minimises a closed-form, admissible travel-time surrogate, and direct collocation then certifies only the M−1 chosen edges.

**Gate.**
- Roll is not a variable. "Each viewpoint v_i ∈ V specifies the end-effector pose" (p. 3), and the decision variables are only "the two linear-stage coordinates and the arm swivel (arm-angle) ψ_i" (p. 3).
- The objective is travel time only: ĉ(q_i, q_j) = max_n T_n(|q_j,n − q_i,n|) (p. 3), plus collision and feasibility penalties (Eq. 15, p. 4). The paper never mentions a camera, field of view or estimation accuracy.
- Nothing on cable, winding, multi-turn or 2π. The tour is open (it starts at v_1 and has M−1 edges, pp. 3–4), so there is no return-home leg. The scope is "offline, precomputed routing in a static scene" (p. 6).

**Verdicts.**
- **M-ii NARROWED.** This is the narrowing the report already makes: joint order + configuration search is occupied. It goes no further, because roll and an accuracy objective are absent.
- **M-i INTACT.**
- **M-iii INTACT.**
- **M-iv INTACT.**

## 2. Wang, Yin, Zhang, Schwertfeger, "Observation-Constrained Joint-Space Viewpoint Optimization for Robotic Inspection of Cylindrical Cavities", arXiv:2608.16442v1, 2026

**Mechanism.** An eye-in-hand D435i on a 6-DoF Piper (p. 4) must see the bottom of a cylindrical cavity. Perception returns only the opening centre and inward axis. The task becomes an observation region (axis-angle, lateral-offset and standoff bounds) evaluated through FK. A multistart coordinate search in joint space ranks configurations lexicographically (hard constraints first, then soft quality) and hands a ranked set to MoveIt.

**Gate.**
- Roll is treated as explicitly free. "Camera roll can vary without changing whether the cavity bottom is visible" (p. 1). "Rotation about the optical axis remains unconstrained by the inspection task and can therefore be selected according to robot motion and joint-limit preferences" (p. 4).
- The objective is J_quality = w_m E_motion + w_w E_wrist + w_j E_limit plus axis, lateral, standoff and gaze error terms (Eq. 17, p. 4). These are geometric view-quality terms, not estimation accuracy, and "uncertainty-aware constraints" are listed as future work (p. 6).
- Winding is invisible to the cost. Motion cost uses δ_i = wrap(q_i − q_0,i)/r_i (p. 4), so a full turn costs zero. Seeds lie "within 0.35 rad of q_0" (p. 5).
- There is one view and no sequence: "a single inspection action must see through a finite circular aperture" (p. 2).

**Verdicts.**
- **M-ii NARROWED, more than by Vu.** Choosing view (inside a region), roll and IK configuration jointly in joint space, and trading view quality against motion and joint-limit margin, is now published for a single eye-in-hand view. What remains is (a) pose-refinement accuracy as the objective and (b) a multi-view job.
- **M-iii INTACT.** Wang is the explicit counterpoint to cite.
- **M-i INTACT.**
- **M-iv INTACT.**

## 3. WO2010051381 A1, "Multi-goal path planning of welding robots with automatic sequencing" (text from the Google Patents HTML)

**Mechanism.** A spot-welding (body-in-white) robot leaves home, visits all weld points and returns home ([0015]). The planner branches over all IK configurations ([0013]) and builds PRM/RRT segments ([0023]). It scores each allowed cyclic path by a weighted sum of attributes and picks the minimum ([0017], [0022]).

**Gate.**
- Sequencing is coupled with configuration and joint cost. "automatically determines the optimal sequence of welds based on a certain cost function … cycle time, smoothness criterion of the path and total joint motion of the robot. The algorithm would branch over all the possible configurations generated by inverse kinematics separately" ([0013]). Attributes include "a total joint motion of the robot" (claim 7). Via points are used to keep the robot "in the same configuration" ([0024]).
- No winding, turn-number, cable or 2π handling appears anywhere. "Configurations" means IK branches only.

**Verdicts.**
- **M-i: winding INTACT, framing NARROWED.** A home → tacks → home tour priced by joint motion over IK branches is a 2010 disclosure. Only the carried winding state is new.
- **Tack sequencing coupled with configuration cost: UNDERMINED.** The thesis does not currently claim it (report line 93); this patent is the reason it should stay unclaimed.

## 4. Lai, Yuan, Nassar, Fan, Weber, Rätsch, "NVP-HRI: Zero Shot Natural Voice and Posture-based Human-Robot Interaction via Large Language Model", arXiv:2503.09335v1, 2025

**Mechanism.** Voice gives the action. A deictic posture (the right-forearm ray from OpenPose plus depth) picks the target among SAM-segmented clusters. The clusters are lifted to 3-D and moved to the UR base frame with a fixed extrinsic. GPT-4 then emits a collision-checked action sequence.

**Gate.**
- The camera is fixed in the room: "An Intel D435i RGBD camera is strategically placed to oversee the area" (p. 8).
- SAM is used unprompted, and pointing selects among the resulting masks. "In a random scene, we may have as many 2D clusters as possible" (p. 5). The target is "the object closest to the vector ℓ" (Eq. 3, p. 5). The checkpoint is SAM 1 vit_l (p. 5).
- Frame: the forearm ray is computed "in the camera frame" (p. 6), and object clouds go to the "robot base frame" through a Tsai–Lenz transform (p. 5). No kinematics are involved because the camera is static.

**Verdicts.**
- **G-i INTACT.**
- **G-ii NARROWED.** Pointing plus SAM to pick an unknown object is published. The thesis differs in using an eye-in-hand frozen frame, a 2-D fingertip used as the SAM2 prompt rather than selection among automatic masks, and registration as the consumer.

## 5. Großmann, Pedersen, Klonovs, Herzog, Nalpantidis, Krüger, "Communicating Unknown Objects to Robots through Pointing Gestures", TAROS 2014, LNAI 8717, pp. 209–220

**Mechanism.** NiTE skeleton tracking gives an elbow→wrist pointing ray. After a 1.5 s steady hold, the ray's depth hit point becomes a fixation point. That point seeds a log-polar GraphCut + GrabCut segmentation of the indicated object.

**Gate.**
- Pointing seeds segmentation: "This point is used to initialize a fixation-based, fast object segmentation algorithm" (p. 209).
- A live cursor already exists: the hit point "is marked in the object view … as a red dot, indicating where the user is currently pointing. This information helps the user adjust the pointing direction" (p. 213).
- Cameras are fixed on the mobile base. The Xtion is "mounted on top of a pole on the robot" (p. 212) and the Kinect "on the front part of the mobile robot platform" (p. 213). Both are "extrinsically calibrated … with respect to the robot's coordinate system" (p. 213). There are no arm kinematics and no roll.
- Useful for the design rationale: the pointing ray has "a systematic angular error of 14° or about 24cm at a 1m distance" (p. 215), and "the 'blind' pointing gesture is not accurate enough" (p. 216). This supports using an image-space fingertip cursor.

**Verdicts.**
- **G-ii NARROWED.** This confirms the report's "do not claim pointing as a segmentation prompt". A visual pointing cursor with feedback is not new either.
- **G-i INTACT.**

## 6. Piga, Onyshchuk, Pasquale, Pattacini, Natale, "ROFT: Real-time Optical Flow-aided 6D Object Pose and Velocity Tracking", IEEE RA-L 2022 (accepted 2021), DOI 10.1109/LRA.2021.3119379

**Mechanism.** Optical flow propagates delayed Mask R-CNN masks forward to the current frame. A linear KF tracks 6-D object velocity from flow. A UKF with a constant-velocity model fuses delayed DOPE poses by resetting to the state at k−N_p and replaying buffered velocities (pp. 3–4). The networks are deliberately run at 5 fps, a 200 ms delay (pp. 4–5).

**Gate.**
- The motion prior is constant velocity in the camera frame (Eq. 11, p. 3). Robot kinematics are never used.
- On ego-motion, the authors say the relative formulation "can also be used in the presence of a moving camera. Nevertheless, our experiments … have been acquired using a stationary camera and do not include camera ego-motion. We plan to further investigate the effect of ego-motion … in future research" (pp. 7–8).
- Speed: "ROFT achieves 96.2 fps" (p. 8) on an i9-10980HK + RTX 2080S laptop (p. 5). Objects are YCB (Fast-YCB synthetic, HO-3D); there are no metal parts.

**Verdicts.**
- **T-i INTACT.** ROFT should join Fourmy et al. as prior art for the slow-estimator / fast-filter latency bridging, which is not claimed.
- **T-ii INTACT.**

## 7. Stoiber, Sundermeyer, Boerdijk, Triebel, "A Multi-body Tracking Framework – From Rigid Objects to Kinematic Structures" (Mb-ICG), arXiv:2208.01502v2 (TPAMI version)

**Mechanism.** The framework extends Newton-type rigid trackers to articulated structures. Body Jacobians project per-body gradients and Hessians onto joint variations, and Lagrange-multiplier constraints close kinematic loops "in a single iteration" (p. 1). It is applied to ICG (region + depth) and evaluated on a synthetic robot dataset (RTB).

**Gate.**
- The kinematics are those of the tracked object, and its joint states are estimated from images. The root body is free 6-DoF relative to the camera (p. 3). Joint encoders appear only in related work on tracking the robot itself (p. 2).
- Nothing covers a camera carried by the robot, ego-motion or a hand-held object. A part in a human hand is not kinematically connected to the robot, so the constraint machinery cannot carry the robot's FK as a prior.
- Runtime: average 13.8 ms per frame (Table 3, p. 11). The tracker "runs on a single CPU core", and the GPU "is only required to validate contour and surface points" (pp. 10–11). Hardware is an i9-11900K (p. 7).
- Failure modes stated by the authors: ICG "needs reasonable depth measurements for the object's surface" and "might struggle … in the case of a rotationally symmetric cylinder" (p. 11). Those are exactly the shiny-pipe cases.

**Verdicts.**
- **T-i INTACT.**
- **T-ii INTACT, and motivated by the authors' own limitations.**

## 8. Stoiber, Pfanne, Strobl, Triebel, Albu-Schäffer, "SRT3D: A Sparse Region-Based 3D Object Tracking Approach for the Real World", IJCV (arXiv:2110.12715v1, 2021)

**Mechanism.** Monocular RGB region-based tracking with sparse correspondence lines along the contour of a pre-rendered sparse viewpoint model. A joint posterior is maximised by Newton steps with Tikhonov regularisation.

**Gate.**
- The pose is tracked "relative to the camera" (p. 1). The only prior is the regularisation, which "controls how much we believe in the previous pose" (p. 10) and "helps to constrain the estimate with respect to the previous pose" (p. 17). There is no ego-motion input. A moving wrist camera violates that prior by exactly its kinematic ego-motion, which is the concrete mechanism an FK predictor would fix.
- CPU runtime is 1.1 ms per frame without occlusion modelling and 5.1 ms with it (two objects, rendered masks). Both "SRT3D and our previous approach only utilize a single CPU core and do not require a GPU" (p. 15). Hardware is a Xeon E5-1630 v4 + Quadro P600.
- Limits: "the background has to be distinguishable from the object" (p. 18). The data are RBOT (semi-synthetic) and OPT (3D-printed objects); there is no metal.

**Verdicts.**
- **T-i INTACT.**
- **T-ii INTACT.**

---

## Not read (do not cite as read)

De Maeyer et al., ETFA 2017 (Descartes edge cost) and Kovacs, IJPR 2016 (tack sequencing with configuration cost) were not obtained. Kovacs could still narrow M-i's job-level framing, but the patent above already does that.

## Wording changes for the report

1. **Line 103, pointing.** Change TAROS from [snippet] to [read] and add NVP-HRI. Suggested text: "Pointing seeded a segmentation of unknown objects in 2014, with the hit point shown live as a red dot on the robot's screen (Großmann et al., TAROS 2014, pp. 209, 213) [read]. NVP-HRI picks an unknown object as the SAM mask nearest a forearm ray seen by a fixed D435i (Lai et al. 2025, pp. 5, 8) [read]." Keep the residual claim, sharpened: "a fingertip on a frozen eye-in-hand image used as a SAM2 point prompt, not as a selector among automatic masks, in front of part registration." TAROS's 14° pointing bias (p. 215) can justify the image-space cursor.
2. **Line 101.** Optionally add that both pointing systems read in full use cameras fixed in the room or on the mobile base, so neither interprets gestures through arm kinematics.
3. **Line 109, tracking.** Add ROFT to the "architecture is prior art" sentence: "ROFT bridges a 5 fps, 200 ms-delayed pose network with optical flow and a constant-velocity filter, but was tested only with a stationary camera and leaves ego-motion to future work (Piga et al. 2022, pp. 3–4, 7–8) [read]." Then add the mechanism for T-i: "ICG-family trackers regularise toward the previous camera-frame pose (SRT3D, pp. 10, 17) [read], which a wrist camera breaks by its own ego-motion." Add for T-ii: "the ICG authors name poor surface depth and rotational symmetry as failure modes (Mb-ICG, p. 11) [read]." The CPU figures that can now be cited are SRT3D at 1.1 ms on one core and Mb-ICG at 13.8 ms on one core.
4. **Line 115, solver side.** Change Vu from [abstract] to [read] and make it precise: "couples visiting order with per-viewpoint robot redundancy for travel time; viewpoints are fixed 6-DoF poses, so roll is not a variable, and no sensor or accuracy term appears." Add Wang: "an observation-constrained joint-space optimiser already chooses a single eye-in-hand view, leaving roll 'unconstrained … selected according to robot motion and joint-limit preferences' and trading view quality against motion and joint-limit margin (Wang et al. 2026, p. 4) [read]." The M-ii room is then pose-refinement accuracy as the objective over a multi-view job, not joint-space formulation.
5. **Line 115, winding.** Add: "A 2010 patent sequences weld points from home and back over all IK branches with total joint motion as a cost (WO2010051381, [0013], [0015], claim 7) [read]; only the winding state, not the job-level tour, is new." Note that Wang's motion cost wraps joint differences modulo 2π (p. 4), so it cannot see winding.
6. **Line 115, roll.** Replace "no inspection paper found treats that" with: "Wang et al. treat roll about the optical axis as explicitly free (p. 4)." Rest the claim on the operator-facing constraint. The frustum half is likely classical sensor planning: Wang cites Tarabanis et al. 1994 for field-of-view constraints (p. 2) [cited, not read].
7. **Line 93, tack ordering.** Add the patent as the reason tack ordering coupled with configuration cost should not be claimed.
