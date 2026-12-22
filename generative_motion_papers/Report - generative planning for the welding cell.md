# Generative models for the welding cell: which path to take

*22 December 2026. "Measured" means I ran it on your laptop (Ryzen 7 7840HS, RTX 4060 8 GB) with your own collision
model and planner. Everything else has its source next to it. No robot was moved.*

## 1. Short answer

1. **Fix the current planner first; it needs no learning.** RRT-Connect plus 50 fast shortcuts gives paths within 3 % of
   your 3-second APS in about 75 ms. Raising the joint speed limit saves even more time.
2. **Then train a small diffusion planner for the free moves.** In the pilot it planned in 27 ms, solved 98 % of unseen
   problems, and its paths were as short as APS. Keep your collision checker after it, and the classical planner as backup.
3. **The research value is in what comes next:** replanning around things that were not there when the parts were
   registered, on the real robot. I found no paper that does this in a welding cell.
4. **For seam following, do not let a network replace your computed seam.** Use the seam as the reference, an admittance
   loop for contact, and a learned correction only if the simple version misses the target.

## 2. Where the cell stands today

| Item | Today | Source |
|---|---|---|
| Planning one blocked move | 3 s (APS time budget), before the robot moves | `tack_marking_node.py` |
| Joint limits for free moves | 0.3 rad/s and 0.5 rad/s²; the UR5e's joints can do 3.14 rad/s | same file; UR description |
| One full tack step | 14 to 19 s, of which 9 to 12 s is descent, stroke and retract | `thesis_notes.md`, October |
| Part tracking | 25 to 29 Hz, 70 to 90 ms behind reality | `thesis_notes.md` |
| Force during a stroke | Depth corrected once per 10 mm chunk; some strokes still lose contact | `pen_marking_plan.md`, `todo.md` |
| Reaction to a new obstacle | None: the scene is fixed when the plan is made | |

**Planning is not what makes the cell slow; the motion is.** Over 143 test moves, the median motion time was 8.7 s at
today's limits and 3.3 s at 1.0 rad/s and 1.5 rad/s². Faster planning matters for a different reason: it lets the robot
change its plan while it is moving.

## 3. Pilot: your planner against trained models

**Setup.** 9,755 example paths from 1,304 random two-plate joints on your table, for moves between camera views, seams and
opposite sides of a joint. I kept only moves where the straight line is blocked. Each network has 5 million parameters and
trained for 6 minutes. The test scenes were never seen in training.

| Method | Planning time, median (95 % below) | Solved | Path length against 3 s APS |
|---|---|---|---|
| APS, 3 s (today) | 3,061 ms (3,165) | 100 % | 1.00 |
| RRT-Connect alone | 39 ms (91) | 100 % | about 5 times longer |
| **RRT-Connect + 50 shortcuts** | **75 ms (140)** | **100 %** | **1.03** |
| **Diffusion, 5 steps, best of 32** | **27 ms (70)** | **97.9 %** | **1.01** |
| Flow matching, 5 steps, best of 32 | 37 ms (127) | 95.3 % | 1.00 |
| Flow matching, 2 steps, best of 32 | 28 ms (120) | 90.2 % | 1.00 |
| Same network, not generative | 8 ms (9) | 26 % | 1.06 |

*Times include the network and the collision check, on 150 problems. "Solved" for diffusion and flow uses all 655 test
problems; the other rows use 150. Timing the path with TOTG adds about 3 to 6 ms.*

**What this shows**
- **Generating many candidates is essential.** A single flow-matching path was valid in 40 % of cases; the best of 32 in 95 %.
- **A plain network fails** (26 %), so the generative part earns its place.
- **Diffusion did slightly better than flow matching here.** This corrects my earlier advice to start with flow matching.
  It is one training run each, so train both; they share almost all the code.
- **More scenes matter most.** With a quarter of the data (371 scenes), success fell from 95 % to 47 %.
- **The model copies its teacher.** Trained on rough labels, it solved 99 % but its paths were 15 % longer. Shorter labels pass
  closer to obstacles, so fewer single candidates are valid.
- **An obstacle the network was not told about:** I put a 10 cm box on the original path and told only the collision checker.
  The best of 32 still got through in 83 % of cases, the best of 256 in 91 %, and APS in 100 %.

**Limits.** Simple two-plate scenes, 5 mm clearance, known geometry, no robot. Pipes, clamps and clutter will be harder.

## 4. The possible paths

| | Path | Speed | Main advantage | Main weakness | Based on |
|---|---|---|---|---|---|
| **0** | RRT-Connect + shortcuts | 75 ms | Works now, always finds a path | Slows down as scenes get crowded | Your code |
| **A** | Generate, check, run | about 30 ms | Fast, short, steady paths | Needs a backup planner | Motion Planning Diffusion; Flow Motion Policy |
| **B** | Generate, then optimise on the GPU | 80 to 230 ms on an RTX 4080 | Higher success in clutter | cuRobo to install; shares 8 GB with your tracker | Tian 2025; DiffusionSeeder |
| **C** | Replan while moving | 10 Hz | Reacts to change | Needs to see the change, and a safe stop | SafeFlowMPC; real-time chunking |
| **D** | Seam following: slow plan, fast force correction | 10 Hz plan, 60 Hz or faster force loop | Suits a part held by hand | Contact data is hard to simulate | Zhou 2024; M2-ResiPolicy; PhaForce |
| **E** | One network from camera to motion | fast | No geometry needed | Millions of examples (Deep Reactive Policy used 10 million) | not recommended |

**My recommendation: 0, then A, then C.** Start D as a separate, classical controller. Use B only if A fails in clutter.

## 5. Your setup: simulated data, UR5e, one D435 on the wrist

**This combination is not new by itself.** Flow Motion Policy already ran on a real UR5e with a RealSense D435i, trained on
generated data. Its camera was fixed beside the robot; yours is on the wrist. That difference is your opening and your
main difficulty: **the camera sees only where the tool points.**

**Input to the network.** Do not train on raw depth images of shiny metal; the simulated and real images will differ.
Use points sampled from the registered CAD parts, plus leftover depth points that belong to no known part. The network
then sees clean geometry in both worlds, and the same input works for plates, pipes and clutter.

**Your clutter experiment is the right one.** I would run it like this:
1. Register the parts, extract the seams and tacks, and save them.
2. Add the large obstacles.
3. **Look again** from 2 to 4 wrist views. Remove the known parts from the depth; what is left is the obstacle.
4. Give those points to the collision checker *and* the network.
5. Plan and move. Treat space the camera has not seen as occupied.

Without step 3 the robot will hit them: neither the network nor the checker can avoid what nobody measured. Also check that
adding the obstacles did not move the registered parts. This handles obstacles that stand still. For a moving person you
need a fixed camera, which your ADEP plan already has in task 1.5.

## 6. Training setup

| | Pilot (measured) | For the thesis (my suggestion) |
|---|---|---|
| Scenes | 1,304 two-plate joints | 10,000 or more from the WeldSet generator: plates, pipes, clamps, random boxes |
| Paths | 9,755 | 50,000 to 100,000 |
| Teacher | Short APS run + 150 shortcuts | RRT-Connect + 150 shortcuts; keep the shortest of several tries |
| Generation time | 9 min + 2 min for shortening, 8 processes | About 2 h per 100,000 at the same rate; longer in clutter |
| Input | Start, goal, 9 numbers for the parts | Start, goal, points on parts and obstacles |
| Output | 64 joint waypoints, as the difference from a straight line | Same, or 16 to 32 waypoints |
| Network | 1D U-Net, 5.0 M parameters | Same, plus a small point encoder |
| Training | AdamW, learning rate 0.001 with cosine decay, batch 512, 8,400 steps | Same recipe, trained until validation success stops rising |
| Hardware | Laptop GPU, 1 GB used | Laptop is enough to start |
| Split | By scene | By scene, plus part types never seen in training |

Leave time out of the data: TOTG adds it. A simulator is not needed to make the data, because planning uses only geometry.
Use Gazebo to replay paths through your ROS controllers before the real robot.

## 7. What makes it fast, and what makes it accurate

| Goal | Method | Status |
|---|---|---|
| Speed | 5 diffusion steps instead of 100 (DDIM) | In the pilot |
| Speed | Check candidates in parallel in C++, shortest first | Easy next step; checking causes most of the slow cases |
| Speed | One-step models (MeanFlow, consistency distillation) | Later: the network already takes only 19 ms |
| Accuracy | Start and goal fixed exactly | In the pilot |
| Accuracy | Best of N, then the classical planner if none pass | Half in the pilot |
| Accuracy | Prefer candidates with more clearance (NeurRAFT) | For clutter |
| Accuracy | Push paths away from obstacles while generating (EDMP, Motion Planning Diffusion) | If best of N is not enough |

**The planner does not change your tack accuracy.** The last centimetres stay with your present straight descent, so the
2 to 3 mm comes from registration and calibration, not from this model.

## 8. Real-time seam following (Work Package 4)

The application asks for contact tracking within **5 mm** in X-Y, including on parts a person holds (task 4.2.3). It also
asks for an emergency stop in under 250 ms (Work Package 1), which must stay separate from any learned model.

**The tracker's delay sets the error.** At 90 ms, a part moving at 25 mm/s is already 2.2 mm away, and at 50 mm/s, 4.5 mm.
Saving 20 ms of planning helps far less than predicting the hand's motion.

1. **Classical first:** computed seam + live part pose + continuous admittance. Your controller runs at 100 Hz, but the
   stroke does not use it yet.
2. **Measure** the error on a moving part against the 5 mm target.
3. **Only if it fails,** learn a small correction from recent poses and forces.

A warning from the closest setup to yours, a UR5 with a D435i and admittance control (Zhou 2024): its learned policy averaged
83 % over five tasks but only 45 % on **drawing**. Learning the whole stroke is risky.

The plan lists Work Package 4 for months 13 to 24, so from about November 2027, and names Eren Türkmen, Tolga Özaslan and
Ahmet Buğra Koku for it. Agree on who does what before you build on it.

## 9. Could generative models change other parts of the thesis?

| Part | Idea | Worth it? |
|---|---|---|
| **Depth on shiny metal** | D3RoMa repairs D435 depth with diffusion. Your Isaac Sim renders could train it | **Most promising.** Test against pen touches: a network can invent a surface that looks right |
| Hidden pipe rotation | SE(3)-PoseFlow samples all likely poses | Only as a comparison; your mating fit already solves it |
| Choosing camera views | Pick views by pose uncertainty | Low: 4 to 5 planned views are already enough |
| Seam extraction | Generate seams from points | No: with registered CAD you compute them exactly |

## 10. What is new, and what is not

| Paper | What it already covers | What it leaves open |
|---|---|---|
| Chu 2025 (Xiamen) | Flow matching for seam tracking | Simulation only, flat parts, no collision avoidance |
| Megalingam 2026 | Your recipe: planner data, diffusion, 6-joint arm, moving obstacles | Real arm only replayed paths without obstacles |
| Flow Motion Policy 2026 | Real UR5e + RealSense, flow matching | Fixed camera, not welding |
| Zhang 2026 | Learned torch angles that avoid obstacles in welding | Not generative |
| Xiao 2027 (title only) | Learned path planning for spot welding, in the journal you want | **Read it:** https://doi.org/10.1016/j.rcim.2026.103387 |

**Claim you could defend today:** "To our knowledge, the first generative planner for the collision-free moves of a real
welding cell with a wrist-mounted camera, including obstacles added after registration." It is only true once the robot
has done it.

**How far I searched:** 68 keyword combinations in OpenAlex; titles and abstracts of about 2,600 papers that cite the main
diffusion planners; arXiv; Crossref; one Chinese search; one patent search. Not covered: about 1,400 of the papers citing Diffusion Policy,
theses, and papers whose abstract does not mention welding. My first searches missed Chu 2025, so treat this as strong
evidence, not proof.

## 11. Steps, and when to stop

| Step | Do | Continue if |
|---|---|---|
| 1 | Fix the paths through the table. Add fast shortcuts. Raise the speed limit gradually | Same paths, no collisions |
| 2 | New repository: 10,000+ scenes with pipes, clamps and clutter | Teacher paths all pass the checker |
| 3 | Train diffusion and flow matching | 95 % solved on unseen part types, and faster than step 1 |
| 4 | Gazebo replay, then the robot: dry run, slow, normal speed | No contact in 50 moves |
| 5 | Clutter added after registration, on the robot | This is the paper |
| 6 | Replanning while moving | Work Package 4 |

**If step 3 does not beat RRT-Connect plus shortcuts in cluttered scenes, say so in the thesis and stop there.** That is a
useful result too.

*Pilot scripts and raw results: `pilot/`. The scripts expect a built `_transit_cpp` and a copy of your package in `lib/`.*
