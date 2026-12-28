# Novel ideas: known gaps and possible gaps

*Started 25 December 2026. Topic: generative motion planning for the welding cell. Discovery only: nothing here is
implemented. Perception, seams and the dataset have their own file, `novelty_papers/Novelty check after full-text reading.md`.*

**The setting.** UR5e with a depth camera on the wrist. Register the parts, then visit several goals: camera views, seam
starts, tack starts. Avoid obstacles that appeared after registration. Respect acceleration limits without TOTG.

**Where it stands today**
- **No idea here is safe to claim yet.** The best one (idea 1) is a new combination of known pieces, not a new problem.
- **Best candidate:** a generative planner that prefers arm motions whose path the arm's own wrist camera has already seen.
  Idea 10 would turn that preference into a safety rule.
- **Speed is not a gap.** cuRoboV2-Fast plans in 4.4 ms without learning.

**Verdict labels**
- **intact**: nothing I found touches it.
- **narrowed**: it survives only in the form written here.
- **undermined**: already done; do not claim it.
- **barely searched**: one search or none, so the verdict means little.

---

## Part 1. Known gaps: what the authors say is still open

Page numbers are PDF pages. "Partly filled by" matters: an old "future work" line is often already done by someone else.

| # | Gap | Who says it | Partly filled by |
|---|---|---|---|
| K1 | **The planner ignores what the camera can see.** "Visibility should enter motion planning as a cost or constraint" | [Visibility-Aware Mobile Grasping 2026](2605.02487v5.pdf), p. 7 | PS-PRM, VA-TAMP, SCOPE (see idea 1) |
| K2 | **One camera, two jobs:** watching the target and watching the path compete for the same view | Same paper, p. 1 | Same papers |
| K3 | **Trajectory duration is fixed.** Optimising it while denoising "is not trivial"; minimum-time motion is future work | [MPD 2025](01_start_here/Carvalho2025_Motion_Planning_Diffusion_TRO.pdf), pp. 5, 17 | Pfrommer 2025, in a simple 2D simulation (see idea 3) |
| K4 | **Many generative arm planners assume a static scene** | [Flow Motion Policy 2026](01_start_here/Soleymanzadeh2026_Flow_Motion_Policy.pdf), p. 10; [NeurRAFT 2026](03_flow_and_one_step/Tian2026_NeurRAFT.pdf), p. 12: it "must replan from scratch" | NUDGE; Haffemayer 2026; SafeFlowMPC only in part (its reaching tests moved the goal, not the obstacles) |
| K5 | **No real-robot test with obstacles** | [Megalingam 2026](02_diffusion_planners/Megalingam2026.pdf), p. 22; [BridgeFlow 2026](https://arxiv.org/abs/2607.14725), p. 8 (no real robot at all) | NUDGE, ASAP, Haffemayer 2026 |
| K6 | **No formal safety guarantee** | [NUDGE 2026](2609.35231v2.pdf), p. 7 | ASAP, SafeFlowMPC, UniConFlow |
| K7 | **Welding planners assume a static scene;** online perception of obstacles is future work | [Zhang 2026](08_welding_motion_planning/Zhang2026_Redundancy_Obstacle_Avoidance_Welding_IJAMT.pdf), p. 23 | Nothing found |
| K8 | **Better paths between welds cost reliability:** their method succeeds in 52 % of single attempts against 97 % for its baseline (90.7 % after three retries), and needs hand tuning. They suggest learning from past paths | [Hong 2026](08_welding_motion_planning/Hong2026_Hierarchical_Collision_Free_Multi_Weld.pdf), pp. 17, 18, 22 | Nothing found in welding |

**K1, K2 and K7 fit this cell best**, because the camera is on the wrist and the scene changes after registration.

---

## Part 2. Possible gaps: our ideas

| # | Idea | Verdict | Strength | Role in a paper |
|---|---|---|---|---|
| 1 | Planner that prefers paths the wrist camera has already seen | narrowed | moderate | Main claim |
| 2 | Camera views that also clear the next move | narrowed | moderate | Extends idea 1 |
| 3 | Duration as an output, acceleration limit as an input | narrowed | modest | Supporting |
| 4 | Known parts as input, unknown obstacles by guidance | narrowed | modest | The mechanism behind 1 |
| 5 | Clearance that follows registration uncertainty | barely searched | unknown | Links to the perception half of the thesis |
| 6 | First generative planner in a real welding cell | intact | weak alone | Framing |
| 7 | Choose the torch rotation and the path together | narrowed | modest | Gives idea 1 more freedom |
| 8 | Follow a part that a person is holding, despite the tracker's delay | barely searched | unknown | Work Package 4 |
| 9 | WeldSet as the training source for the planner | barely searched | modest | Data contribution |
| 10 | Every plan stops inside space the camera has already seen | narrowed | modest alone, useful with 1 | Safety rule for idea 1 |

### Idea 1. A generative planner that looks where it is going

**In one line:** while generating a path, add a cost for any space the arm will enter before its own wrist camera has seen it.

**Closest work**

| Paper | What it already does | What it leaves |
|---|---|---|
| [Goretkin 2018, Look Before You Sweep](https://arxiv.org/abs/1901.06109) | **Defines the problem:** never move through unseen space, with known fixed obstacles plus unknown temporary ones (p. 1). Mentions cameras on arms (p. 2) | Classical search, not generative |
| [Yu 2000, PhD thesis](https://www2.ensc.sfu.ca/grad/theses/doctoral/yongyu_phd_2000.pdf) | A real arm with a range scanner on its wrist reaches its goal in unknown space, moving only where it has already sensed free space (abstract) | Scans, moves, then scans again. Not generative |
| [Meng 2025, PS-PRM](https://arxiv.org/abs/2509.19610) | **Closest.** Plans motion and perception together, with a wrist camera on a UR5 (p. 1), and replans in real time | The camera watches a *target object*, not the space the arm enters. Roadmap planner, not generative |
| [Visibility-Aware Mobile Grasping 2026](2605.02487v5.pdf) | Points the camera at the space the robot will sweep; real Fetch robot | A separate head camera. The motion planner itself ignores visibility (p. 7) |
| [VA-TAMP 2026](https://arxiv.org/abs/2611.16213) | Wrist camera on a Franka; the gripper's swept volume must be seen empty before a grasp (p. 6) | Inserts separate "look" actions by a fixed rule. Not generative |
| [EgoAVFlow 2026](https://arxiv.org/abs/2602.22461) | **Puts a visibility reward inside the denoising steps** (p. 4) | A second robot holds the camera (p. 5). It keeps task points in view, not the arm's path |
| [Cai 2025](https://arxiv.org/abs/2507.11211) | Eye-in-hand visibility score inside a B-spline MPC (p. 6) | Sees the target, not the path. Also uses a fixed camera |
| [SCOPE 2026](https://arxiv.org/abs/2608.04420) | Certifies that the needed space was seen free | Drones |

**What is left:** looking and moving share the same six joints, and the thing to be seen is the arm's own future path. I
found no generative planner that does this.

**Draft claim** (true only after it works on the robot):
> To our knowledge, the first generative motion planner that ranks and guides candidate arm motions by whether the arm's
> own wrist camera sees the space before the arm enters it, shown between registered goals in a welding cell with
> obstacles added after registration.

**What could kill it**
- **The same group owns both halves.** NUDGE and PS-PRM both come from Kavraki's lab. Combining them is an obvious next step.
- **Little freedom.** A UR5e has six joints and the goal poses are fixed, so only the middle of the path can change.
  Idea 7 would add some.
- **The elbow and forearm** can sweep space the wrist camera never sees.
- **The cost may have no gradient.** EgoAVFlow calls its ray-cast visibility non-differentiable (p. 4) and guides by sampling instead.
- **A simple rival:** stop, look, then move. If that costs only a second or two, a reviewer will ask why we need this.

**Cheapest test, no training needed:** on recorded sessions, measure how much of each move's swept space the wrist
camera sees before the arm enters it. Compare the current path with the best of many candidates. If choosing among
candidates barely improves it, drop the idea.

### Idea 2. Camera views that also clear the next move

**In one line:** choose the order and the poses of the registration views so that each view improves the part pose *and*
reveals the space needed for the next move.

- **Closest:** VA-TAMP inserts looks that justify the next action. [XDiffuser 2026](https://arxiv.org/abs/2605.16863)
  orders inspection points with a graph search and lets diffusion fill in the motion, but for simulated agents in mazes, not an arm.
- **What is left:** one view serving two purposes, across views, seam starts and tack starts.
- **What could kill it:** the current 4 to 5 views may already show most of the space. The test for idea 1 answers this too.

### Idea 3. Duration as an output, acceleration limit as an input

**In one line:** the network receives the acceleration limit and outputs B-spline control points plus the total duration;
every path is then checked exactly.

| Closest work | What it covers |
|---|---|
| [Pfrommer 2025](https://arxiv.org/abs/2507.15073) | Flow matching with variable duration, but for a simulated 2D vehicle |
| [FlowMP 2025](03_flow_and_one_step/Nguyen2025_FlowMP.pdf) | Learns velocity and acceleration as well as position; I found no limit as an input |
| [SafeFlowMPC 2026](01_start_here/Oelerich2026_SafeFlowMPC.pdf), [Haffemayer 2026](https://arxiv.org/abs/2601.02873) | Enforce limits with an optimiser after the network; both on real arms |
| [cuRoboV2-Fast 2026](06_planners_and_timing_baselines/Sundaralingam2026_cuRoboV2_Fast.pdf) | Optimises motion time under velocity, acceleration, jerk and torque limits, without learning |

- **What is left:** a generative arm planner with explicit acceleration limits as an input. I found none in three searches.
- **Why only modest:** cuRoboV2-Fast already solves the practical problem. A reviewer will ask what learning adds.
- **Remember:** an input does not guarantee the limit. From rest, doubling the duration cuts acceleration to a quarter on
  the same path. While already moving, that would change the starting speed, so the path must be rejected instead.

### Idea 4. Known parts as input, unknown obstacles by guidance

**In one line:** the network is told about the registered parts; anything the camera finds later pushes the path away
during sampling.

- **Why it fits here:** registration splits the scene cleanly into "known" and "new". In the pilot, a hidden 10 cm box cut
  the best-of-32 success to 83 %. That is the number to beat.
- **Closest:** MPD handles extra obstacles by guidance, with the known scene built into the weights. NUDGE does it for a
  pick-and-place policy on a real UR5 with a moving obstacle: 62 of 82 trials against 3 of 18 without it. BridgeFlow takes
  an obstacle map as input.
- **Why only modest:** each half exists. This is good engineering and a fair experiment, not a method claim.

### Idea 5. Clearance that follows registration uncertainty

**In one line:** give the planner the uncertainty of each registered part, so it keeps more distance where the pose is
less certain.

- **Why it fits here:** the cell already knows which pose direction the views constrain poorly (contribution 1 of the
  other novelty file). Today every part gets the same 20 mm.
- **Closest found:** [SE(3)-PoseFlow](09_generative_perception/Jin2025_SE3_PoseFlow.pdf) samples possible poses, for grasping.
- **Warning:** one search only. Classical planning under uncertainty is a large, old field and I have not checked it.

### Idea 6. First generative planner in a real welding cell

- **Found so far:** [Chu 2025](01_start_here/End-to-End_Seam_Tracking_with_Flow_Matching-Based_Diffusion_Policy.pdf) uses
  flow matching for seam tracking, in simulation, without collision avoidance. [Xiao 2027](Wei%20Xiao%202027.pdf) learns the
  order of spot welds with reinforcement learning. Neither generates collision-free moves.
- **Why weak alone:** "first in welding" is an application claim. It supports idea 1; it cannot replace it.

### Idea 7. Choose the torch rotation and the path together

**In one line:** the goal is a tack point and an allowed range of torch angles, not one fixed pose; the network picks the
rotation about the torch axis and the path in one go.

- **Why it fits here:** the pen or torch can turn about its own axis. Today `tack_reachability` fixes that rotation first, by
  clearance at the tack, and the path is planned afterwards. A different rotation could give a shorter or safer path. It also
  changes where the wrist camera looks, which is the freedom idea 1 lacks.

| Closest work | What it covers |
|---|---|
| [Gao 2020](https://doi.org/10.1016/j.rcim.2019.101862) | **Closest in welding.** RRT* that also samples the torch's free angle (search summary only). Classical, and along the weld |
| [Zhang 2026](08_welding_motion_planning/Zhang2026_Redundancy_Obstacle_Avoidance_Welding_IJAMT.pdf) | Learns the torch angle that avoids obstacles, along the weld. Not generative |
| [MPD 2025](01_start_here/Carvalho2025_Motion_Planning_Diffusion_TRO.pdf) | Takes a tool pose as the goal and generates several joint goals for it, but the pose itself is fixed |
| [NeurRAFT 2026](03_flow_and_one_step/Tian2026_NeurRAFT.pdf) | Plans to several joint goals for one fixed tool pose and picks the best |

- **What is left:** a generative planner for the free moves *between* welds, with the torch rotation as part of its output.
- **What could kill it:** a simple rival. Try 12 rotations, plan to each with RRT-Connect plus shortcuts, keep the best.
- **Cheapest test, no training needed:** run that rival on saved sessions. If the best rotation is hardly better than
  today's, drop the idea.

### Idea 8. Follow a part that a person is holding

**In one line:** the network sees the recent motion and contact force of the hand-held part and plans for where the part
*will be*, not where the tracker last saw it.

- **Why it fits here:** the tracker is 70 to 90 ms late. At 25 mm/s that is already about 2 mm, and at 50 mm/s about 4.5 mm.
  ADEP task 4.2.3 (parts held by the user) allows 5 mm in X-Y.
- **Closest:**
  - [SafeFlowMPC 2026](01_start_here/Oelerich2026_SafeFlowMPC.pdf) hands an object to a moving person on a real 7-joint arm, at 10 Hz. No contact path to follow.
  - [Real-time chunking 2025](04_method_foundations/Black2025_Real_Time_Chunking.pdf) copes with a slow *network* (over 300 ms), not with a late *camera*.
  - [M2-ResiPolicy 2026](07_WP4_contact_and_tracking/Li2026_M2ResiPolicy_Slow_Policy_Fast_Residual.pdf) and [PhaForce 2026](07_WP4_contact_and_tracking/Wang2026_PhaForce_Slow_Plan_Fast_Correction.pdf) combine a slow plan with a fast force correction.
- **What could kill it:** assuming constant speed, or a Kalman filter, may be good enough. Then no network is needed.
- **Cheapest test, no robot needed:** record the tracked pose of a hand-held part. Predict it 90 ms ahead with constant speed.
  If the error is well under 5 mm, stop there.
- **Scope:** Work Package 4, not the thesis. The wrist camera must also keep the part in view while the torch is on it.

### Idea 9. WeldSet as the training source for the planner

**In one line:** train the planner on endless generated welding joints, where the parts, seams and tacks are known exactly
and the goals come from welding rules instead of random poses.

- **Why it fits here:** scene variety was the strongest factor in the pilot. A quarter of the data cut success from 95 % to
  47 %. The generator already makes plates and pipes from 1 to 12 mm.
- **Closest:**
  - [MotionBenchMaker 2021](06_planners_and_timing_baselines/Chamzas2021_MotionBenchMaker.pdf) and [PerFACT 2025](05_other_neural_planners/Soleymanzadeh2025_PerFACT.pdf) generate general scenes for planners.
  - Patent [US 12466065 B2](https://patents.google.com/patent/US12466065B2/en) covers generating path datasets with a language model, simulation and RRT.
- **What is left:** scenes and goals built from welding rules. I found none in one search.
- **Why only modest:** it is a dataset contribution. It counts only if it beats training on random boxes.
- **Cheapest test:** train the same network on WeldSet scenes and on random boxes, then test both on unseen welding joints.

### Idea 10. Every plan stops inside space already seen

**In one line:** the arm replans while moving, but the motion it commits to, *including the stop at its end*, must lie
inside space the wrist camera has already seen empty.

**Why it needs idea 1.** The rule gives safety, but on its own it makes the arm slow: it must stop wherever it has not
looked. Idea 1 makes the arm look ahead, so it does not have to stop. That gives a clear experiment: **under the same
rule, does the planner that looks ahead arrive sooner?**

| Closest work | What it already does | What it leaves |
|---|---|---|
| [FASTER 2021](https://arxiv.org/abs/2001.04420) | Always keeps a safe backup path in known-free space. Calls a stop in known-free space the **standard approach**, and slow (p. 1) | Drones and a ground robot |
| [OA-MPC 2024](https://arxiv.org/abs/2211.09156) | Ends every plan in a stop, and allows for moving agents hidden in unseen areas (p. 1) | A small wheeled robot with LiDAR |
| [Yu 2000, PhD thesis](https://www2.ensc.sfu.ca/grad/theses/doctoral/yongyu_phd_2000.pdf) | **The same rule on a real arm with a wrist scanner** (PUMA 560): it moves only within known free space (abstract) | Scan, move, scan again. No replanning in motion |
| [ARMTD 2020](https://arxiv.org/abs/2002.01591) | Real-time arm planning; every plan ends by braking to a stop (p. 1) | Obstacles are given: "only concerned with planning, not perception" (p. 3) |
| [RAIL 2024](https://arxiv.org/abs/2409.19190) | A learned policy, such as Diffusion Policy, plus a safe backup plan for an arm | Assumes everything is observed (p. 2) |
| [SafeFlowMPC 2026](01_start_here/Oelerich2026_SafeFlowMPC.pdf) | Flow matching on a real arm; every plan ends at rest in free space (p. 4) | The map is given. Unseen space is not considered |

**What is left:** the combination. Learned planners for arms end in a safe stop but assume a full map; the work that
respects unseen space is on vehicles, or on an arm that stops to scan. I found nothing that joins the two.

**Draft claim for ideas 1 and 10 together** (true only after it works on the robot):
> To our knowledge, the first generative planner for an arm with a wrist camera in which every committed motion, including
> its stop, stays inside space the camera has already seen, and which moves so as to see that space in time.

**What could kill it**
- **It may look like a transfer** of a standard drone rule to an arm. The value then rests on the measured time saved.
- **The whole arm counts.** The elbow and forearm also need seen space, and the wrist camera rarely looks there.
- **Seen space can change.** The rule holds only for obstacles that stay still. For moving ones, "space verified as free was
  later invalidated" ([Visibility-Aware Mobile Grasping 2026](2605.02487v5.pdf), p. 7).
- **Patent [US 10232519 B2](https://patents.google.com/patent/US10232519B2/en)** claims a robot that slows down in
  unobserved space (claim 1). That is a different rule, but it should be checked before any product use.

**Cheapest test, no training needed:** use the same recordings as for idea 1. Mark where the arm would have had to stop
because the space ahead was unseen.
- Almost never: the rule costs nothing, and idea 1 is not needed.
- Often: idea 1 has something to win.
- Almost always: the arm needs extra looks first (idea 2).

---

## Part 3. Do not claim these

| Tempting claim | Already done by |
|---|---|
| Flow matching or diffusion for collision-free arm motion | MPD, Flow Motion Policy, NeurRAFT, BridgeFlow |
| Flow matching on a real UR5e | Flow Motion Policy; [FM-PCTG 2026](https://arxiv.org/abs/2612.33783) |
| One-step safe planning on a real arm | [ASAP 2026](https://arxiv.org/abs/2611.41794): real Franka, one static obstacle, 0.04 s per plan |
| Avoiding a moving obstacle on a real UR5 | NUDGE |
| Generative model plus MPC in real time | Haffemayer 2026 (under 72 ms in its benchmark; on a real Panda, an obstacle marked with tags was removed mid-task, p. 7); SafeFlowMPC (10 Hz, real KUKA) |
| Replanning smoothly while moving | SafeFlowMPC: each plan starts from the previous trajectory (p. 4) |
| A learned arm planner whose plans always end in a safe stop | RAIL 2024, SafeFlowMPC 2026 |
| An arm that moves only through space its wrist sensor has seen | Yu 2000 |
| Flow matching in robotic welding | Chu 2025 |
| Fast planning as such | cuRoboV2-Fast |
| Training a network on a planner's own paths | MPD, NICOL 2025, Megalingam 2026 |
| Telling the network how close each path point is to a collision | [Megalingam 2026](02_diffusion_planners/Megalingam2026.pdf): "waypoint-wise collision penalty profile" (p. 1) |
| Fixing the start and goal exactly | NeurRAFT. Good engineering, not a claim |

---

## Recommendation

**Lead with idea 1, use idea 4 as its mechanism and idea 6 as its setting.** Add idea 3 only if TOTG turns out to be a
real problem. Keep idea 5 as a separate lead.

**Add idea 10 as the safety rule for idea 1.** Together they make a stronger story than either alone: the rule keeps the arm
safe, and looking ahead keeps it fast. One set of recordings tests both.

**Test idea 7 together with idea 1:** both need only saved sessions and the current planner. If the free rotation clearly
improves what the camera sees, the two become one stronger claim. Keep idea 8 for Work Package 4 and idea 9 as support.

**Any version must be compared with** RRT-Connect plus shortcuts, cuRobo with the same map, and "stop, look, then move".

**A limit to state openly:** a wrist camera cannot reliably see a person coming from the side. Ideas 1 and 2 are for
obstacles that stay still. People need a fixed camera and a separate safety stop.

## To check before claiming anything

1. Read in full: PS-PRM, EgoAVFlow, VA-TAMP, Haffemayer 2026. These four can still move idea 1 or 4.
2. Go through the papers that cite Goretkin 2018, PS-PRM and EgoAVFlow.
3. Search classical motion planning under pose uncertainty (idea 5).
4. Search again just before submission. Several of the papers above are less than two months old.
5. For idea 7, read Gao 2020 in full, and search planning to goal *regions* (the classical term is "task space regions").
6. For idea 8, search moving-object grasping and robot handover. For idea 9, read the claims of the patent.
7. For idea 10, read RAIL and the later papers from the ARMTD group in full, and go through the papers that cite FASTER,
   looking for arms.

## How far I searched

- Ideas 1 to 5: 27 web searches on 25 December 2026, plus the papers in this folder. No citation tracing, patents or
  non-English sources.
- Idea 6, on 22 December: 68 keyword combinations in OpenAlex, about 2,600 papers that cite the main diffusion planners,
  arXiv, Crossref, one Chinese search and one patent search.
- Ideas 7 to 9: 6 web searches on 25 December, plus the papers in this folder.
- Idea 10: 11 more web searches on 25 December. SafeFlowMPC was read in full; the others in passages.
- **For the rest, I read passages, not whole papers.** The quotes and page numbers come from the text; "what it leaves" is my reading.
- "I found none" therefore means a lead, not proof.

## Log

| Date | Change |
|---|---|
| 25 Dec 2026 | File created. Idea 1 lowered from "not found" to "narrowed" after finding PS-PRM, EgoAVFlow and VA-TAMP |
| 25 Dec 2026 | Added ideas 7 to 9 and three "do not claim" rows from the 22 December discussion. Idea 7 was called the strongest then; lowered to "modest" after finding Gao 2020 |
| 25 Dec 2026 | Added idea 10 after reading SafeFlowMPC in full. The rule itself is old (Yu 2000 on an arm, FASTER on drones), so it starts as "narrowed". Added Yu 2000 to idea 1, and corrected K4: SafeFlowMPC did not move obstacles in its reaching tests |
