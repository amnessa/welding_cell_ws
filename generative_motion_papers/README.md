# Papers for the generative motion planner

Collected 2026-12-22 for one goal: a small generative model that turns a start and a goal joint
configuration (UR5e, welding cell) into a smooth collision-free path in tens of milliseconds, for the
moves between camera views, to the seams and between seams. Later: ADEP Work Package 4.

63 PDFs. Each file was checked against its title. **Read** = I read its experiments or tables;
all the others are described from the abstract only.

## Read these five first, in this order

| # | Paper | Why |
|---|---|---|
| 1 | [Carvalho 2025, Motion Planning Diffusion (T-RO)](01_start_here/Carvalho2025_Motion_Planning_Diffusion_TRO.pdf) **Read** | The same recipe as the plan: RRT-Connect paths, B-spline control points, diffusion. Table II lists dataset sizes (10k to 1M). [Code, MIT](https://github.com/joaoamcarvalho/mpd-splines-public) |
| 2 | [Oelerich 2026, SafeFlowMPC](01_start_here/Oelerich2026_SafeFlowMPC.pdf) **Read** | 4,000 training trajectories, flow matching with a safety step, replans at 10 Hz. Plain flow matching 22 % success, with the safety step 86 %. Closest to WP4. [Code, MIT](https://github.com/TU-Wien-ACIN-CDS/SafeFlowMPC) |
| 3 | [Tian 2025, flow matching warm start](01_start_here/Tian2025_Flow_Matching_Warm_Start_UR5e.pdf) **Read** | The same robot (UR5e, in simulation), 3,024 training trajectories, 1 or 2 network passes. About 41 % success raw, over 90 % after optimisation |
| 4 | [Soleymanzadeh 2026, Flow Motion Policy](01_start_here/Soleymanzadeh2026_Flow_Motion_Policy.pdf) **Read** | "Generate many, run the first collision-free one", with tables against RRT-Connect and cuRobo |
| 5 | [Soleymanzadeh 2026, survey of neural motion planners](01_start_here/Soleymanzadeh2026_Survey_Neural_Motion_Planners.pdf) | The map of the field; use it for the related-work section |

**Closest prior work in welding:** [Chu 2025, End-to-End Seam Tracking with Flow Matching-Based Diffusion Policy](01_start_here/End-to-End_Seam_Tracking_with_Flow_Matching-Based_Diffusion_Policy.pdf) **Read**.
Flow matching for robotic seam tracking (Xiamen University, IEEE MIND 2025). Simulation only, flat parts with
straight-line seams, 200 demonstrations, 34 ms for one network pass, no collision avoidance. It must be cited: it rules
out any claim that generative models are new to welding robots.

## 02 Diffusion planners

| Paper | What it adds |
|---|---|
| [Carvalho 2023, Motion Planning Diffusion (IROS)](02_diffusion_planners/Carvalho2023_Motion_Planning_Diffusion_IROS.pdf) **Read** | First version of paper 1; compares diffusion with a CVAE |
| [Megalingam 2026](02_diffusion_planners/Megalingam2026.pdf) (parts read) | **The same recipe in a 2026 journal paper:** 10,800 RRT* paths from MuJoCo, 6-joint Kinova arm, moving obstacles, 93.5 % success, 244 ms. The real arm only replayed paths without obstacles; physical avoidance is left as future work |
| [Saha 2023, EDMP](02_diffusion_planners/Saha2023_EDMP.pdf) | Diffusion guided by several collision costs at run time |
| [Kaplan 2026, Sum of Costs](02_diffusion_planners/Kaplan2026_Sum_of_Costs_Diffusion.pdf) | Collision-cost guidance with a dynamic start step |
| [Seo 2024, PRESTO](02_diffusion_planners/Seo2024_PRESTO.pdf) | Describes the scene by which key configurations collide: an alternative to feeding part boxes |
| [Huang 2024, DiffusionSeeder](02_diffusion_planners/Huang2024_DiffusionSeeder.pdf) | Diffusion proposes, cuRobo refines |
| [Sharma 2025, Cascaded Diffusion](02_diffusion_planners/Sharma2025_Cascaded_Diffusion.pdf) | Coarse to fine, with online repair of colliding segments |
| [Clasmeier 2025, NICOL](02_diffusion_planners/Clasmeier2025_Keypoint_Diffusion_NICOL.pdf) | Planner-generated dataset; predicts a few key points instead of dense paths |
| [Mou 2024, RobotDiffuse](02_diffusion_planners/Mou2024_RobotDiffuse.pdf) | Transformer instead of U-Net, for redundant arms |
| [Parimi 2025, multi-arm](02_diffusion_planners/Parimi2025_Multi_Arm_Diffusion.pdf) | Single-arm and dual-arm diffusion models combined by search; related to the friend's eight robots |
| [Shaoul 2024, multi-robot](02_diffusion_planners/Shaoul2024_Multi_Robot_Diffusion.pdf) | Single-robot diffusion models combined by multi-agent search |

## 03 Flow matching and one-step methods

| Paper | What it adds |
|---|---|
| [Tian 2026, NeurRAFT](03_flow_and_one_step/Tian2026_NeurRAFT.pdf) | Predicts a few anchor waypoints in two steps, then a spline: a good fit for a short TOTG input |
| [Nguyen 2025, FlowMP](03_flow_and_one_step/Nguyen2025_FlowMP.pdf) | Flow matching that also models acceleration, for smoothness |
| [Dai 2025, SafeFlow](03_flow_and_one_step/Dai2025_SafeFlow.pdf) | Safety constraints added at run time, no retraining |
| [Yang 2026, UniConFlow](03_flow_and_one_step/Yang2026_UniConFlow.pdf) | Equality and inequality constraints in one flow framework |
| [Lim 2026, receding horizon (IJCAS)](03_flow_and_one_step/Lim2026_Receding_Horizon_Flow_Matching_IJCAS.pdf) | Refines step by step along the horizon, inside a time budget |
| [Sheng 2025, MP1](03_flow_and_one_step/Sheng2025_MP1_MeanFlow.pdf) | One-step MeanFlow policy, 6.8 ms reported |
| [Li 2026, primitive-parameter flow matching](03_flow_and_one_step/Li2026.pdf) | Flow matching over movement-primitive parameters, which makes retiming and replanning easier; 48 ms, simulation |
| [Shi 2026, FODMP](03_flow_and_one_step/Shi2026_FODMP_One_Step_Primitives.pdf) | One-step generation of movement primitives, 17.2 ms reported |
| [Chen 2024, guided decoding](03_flow_and_one_step/Chen2024_Guided_Decoding_CVAE_Transformer.pdf) | CVAE transformer: the main non-diffusion, non-flow alternative here |

## 04 The methods themselves

[Flow matching (Lipman 2022)](04_method_foundations/Lipman2022_Flow_Matching.pdf) ·
[MeanFlow (Geng 2025)](04_method_foundations/Geng2025_Mean_Flows.pdf) ·
[DDPM (Ho 2020)](04_method_foundations/Ho2020_DDPM.pdf) ·
[DDIM (Song 2020)](04_method_foundations/Song2020_DDIM.pdf) ·
[Diffuser (Janner 2022)](04_method_foundations/Janner2022_Diffuser.pdf) ·
[Diffusion Policy (Chi 2023)](04_method_foundations/Chi2023_Diffusion_Policy.pdf) ·
[Survey: diffusion in manipulation (Wolf 2025)](04_method_foundations/Wolf2025_Survey_Diffusion_Manipulation.pdf) ·
[Real-time chunking (Black 2025)](04_method_foundations/Black2025_Real_Time_Chunking.pdf): how to generate the next piece of motion while the robot is still moving

## 05 Learned planners that are not diffusion or flow

[MPNet (Qureshi 2018)](05_other_neural_planners/Qureshi2018_MPNet.pdf) ·
[Motion Policy Networks (Fishman 2022)](05_other_neural_planners/Fishman2022_Motion_Policy_Networks.pdf) ·
[Neural MP (Dalal 2024)](05_other_neural_planners/Dalal2024_Neural_MP.pdf) ·
[Deep Reactive Policy (Yang 2025)](05_other_neural_planners/Yang2025_Deep_Reactive_Policy.pdf) ·
[PerFACT (Soleymanzadeh 2025)](05_other_neural_planners/Soleymanzadeh2025_PerFACT.pdf)

## 06 Planners and timing to compare against

| Paper | Role |
|---|---|
| [Kuffner 2000, RRT-Connect](06_planners_and_timing_baselines/Kuffner2000_RRT_Connect.pdf) | The data generator and first baseline |
| [Luna 2013, anytime path shortening](06_planners_and_timing_baselines/Luna2013_Anytime_Path_Shortening.pdf) | The method behind the cell's APS planner |
| [Kunz 2012, TOTG](06_planners_and_timing_baselines/Kunz2012_TOTG.pdf) | The time parameterisation the cell uses |
| [Berscheid 2021, Ruckig](06_planners_and_timing_baselines/Berscheid2021_Ruckig.pdf) | Jerk limits, and starting from a moving state (needed in WP4) |
| [Sundaralingam 2023, cuRobo](06_planners_and_timing_baselines/Sundaralingam2023_cuRobo.pdf), [2026, cuRoboV2-Fast](06_planners_and_timing_baselines/Sundaralingam2026_cuRoboV2_Fast.pdf) | GPU planner a reviewer will ask about; 4.4 ms mean reported on an RTX 5090 |
| [Thomason 2023, VAMP](06_planners_and_timing_baselines/Thomason2023_VAMP.pdf) | CPU planning in microseconds |
| [Chamzas 2021, MotionBenchMaker](06_planners_and_timing_baselines/Chamzas2021_MotionBenchMaker.pdf) | How to generate a planning dataset and benchmark |

## 07 Work Package 4: contact, force, replanning

| Paper | What it adds |
|---|---|
| [Zhou 2024, Admittance Visuomotor Policy](07_WP4_contact_and_tracking/Zhou2024_Admittance_Visuomotor_Policy.pdf) | **Start here for WP4** (parts read): a UR5 with a D435i and an admittance controller. Diffusion predicts motion and force. Its drawing task succeeded in only 45 % of trials |
| [Li 2026, M2-ResiPolicy](07_WP4_contact_and_tracking/Li2026_M2ResiPolicy_Slow_Policy_Fast_Residual.pdf) | Slow diffusion policy (10 Hz), fast force correction (60 Hz), compliant controller (125 Hz) |
| [Wang 2026, PhaForce](07_WP4_contact_and_tracking/Wang2026_PhaForce_Slow_Plan_Fast_Correction.pdf) | The same slow-plan, fast-correction idea, switched by contact phase |
| [Li 2025, Flow with the Force Field](07_WP4_contact_and_tracking/Li2025_Flow_with_the_Force_Field.pdf) | Flow matching with compliance, from simulated force data |
| [Zhang 2026, ForceFlow](07_WP4_contact_and_tracking/Zhang2026_ForceFlow.pdf) | Flow matching that uses force history |
| [Yang 2026, TDC](07_WP4_contact_and_tracking/Yang2026_TDC_Directional_Compliance.pdf) | Learns the compliance direction, leaves the force magnitude tunable |
| [Geiger 2025, Diffusion-Based Impedance Learning](07_WP4_contact_and_tracking/Geiger2025_Diffusion_Impedance_Learning.pdf) | Diffusion adapts stiffness and damping online |
| [Yang 2026, passivity-aware diffusion policy](07_WP4_contact_and_tracking/Yang2026_Passivity_Aware_Diffusion_Policy.pdf) | Stability in contact |
| [Dirckx 2024, ASAP-MPC](07_WP4_contact_and_tracking/Dirckx2024_ASAP_MPC_Online_Replanning.pdf) | Joining a new plan to a motion already running |
| [Chen 2025, 3D-CovDiffusion](07_WP4_contact_and_tracking/Chen2025_3D_CovDiffusion.pdf) | Diffusion for painting and polishing paths: the nearest industrial process found |

## 08 Welding

| Paper | What it adds |
|---|---|
| [Zhang 2026 (IJAMT)](08_welding_motion_planning/Zhang2026_Redundancy_Obstacle_Avoidance_Welding_IJAMT.pdf) | Learned (gradient-boosted trees, not generative) torch orientation for obstacle avoidance. The closest welding paper to this idea |
| [Hong 2026](08_welding_motion_planning/Hong2026_Hierarchical_Collision_Free_Multi_Weld.pdf) | Separates short approach moves from long transitions between welds, as the cell does |
| [Cao 2026](08_welding_motion_planning/Cao2026_Generative_AI_Human_Robot_Welding.pdf) | Generative model in robot welding, but it predicts weld-pool images; it does not plan motion |

## 09 Generative perception (not motion)

| Paper | What it adds |
|---|---|
| [Wei 2024, D3RoMa](09_generative_perception/Wei2024_D3RoMa_Depth.pdf) | Diffusion repairs the depth of shiny and transparent objects; shown on D415 and D435 cameras |
| [Jin 2025, SE(3)-PoseFlow](09_generative_perception/Jin2025_SE3_PoseFlow.pdf) | Samples many possible part poses, so ambiguity becomes visible |
| [Hamza 2026, Flose](09_generative_perception/Hamza2026_Flose_6D_Pose_Flow_Matching.pdf) | Part pose by flow matching; 0.1 to 1.7 s per image, trained on 12 A100 GPUs |

## To fetch by hand (the publisher refuses scripts)

| Priority | Paper | Link | Save in |
|---|---|---|---|
| 1 | Zhou 2025, *Teaching robots to weld by leveraging human expertise* | https://doi.org/10.1016/j.rcim.2025.103027 | `08_welding_motion_planning` |
| 2 | Filip 2026, *Data-Driven Offline Compensation of Robotic Welding Trajectories ...* | https://doi.org/10.3390/app16052510 | `08_welding_motion_planning` |
