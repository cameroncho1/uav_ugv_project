# Final report: table of contents and plan

Draft: [paper_draft.tex](paper_draft.tex). Template: [CSCI_513_Final_Report_Template.pdf](CSCI_513_Final_Report_Template.pdf). Rubric: [CSCI_513_Final_Report_Rubric.pdf](CSCI_513_Final_Report_Rubric.pdf).

Rubric weights: technical rigor 35, results 35, context/related work/novelty 20, writing 10.

Title (from draft): *Efficient and Fault Tolerant UGV Pathfinding with UAV Assistance*

- **Draft**: heading exists in `paper_draft.tex`.
- **Add**: proposed heading, not yet in the draft.
- Owners marked **(proposed)** are not in the team's work division and need confirmation.

Page budget assumes 10 pages. The template and rubric state no limit; the 10-page figure comes from the [Fall 2025 course introduction](../docs/verification/supervisor_course_alignment.md).

## Table of contents

| Section | Status | Owner | Pages |
| --- | --- | --- | ---: |
| Abstract (written last) | Draft | Cameron **(proposed)** | 0.2 |
| **1. Introduction** (motivation text opens the section, no header) | Draft | Cameron | 1.0 |
| 1.1 Problem Statement | Draft | Cameron | |
| 1.2 Contributions | Draft | Cameron | |
| **2. Background and Related Work** | Draft | Sophie, Jeremy | 1.4 |
| 2.1 Simulation Environments | Draft | Sophie | |
| 2.2 Perception and Mapping | Draft | Sophie | |
| 2.3 Path Planning | Draft | Sophie | |
| 2.4 Fault Detection | Draft | Jeremy | |
| 2.4.1 Fault Types | Draft | Jeremy | |
| 2.4.2 Time vs Frequency Domain Analysis | Draft | Jeremy | |
| 2.5 Cooperative Localization | Draft | Sophie | |
| 2.6 Temporal Logic and Model Checking | Draft | Sophie | |
| **3. Solution Overview** | Draft | | 1.2 |
| Section opening: system architecture and assumptions (no header) | Add | Rylan **(proposed)** | |
| 3.1 Cooperative Localization and Supervision | Draft | Rylan | |
| 3.2 Path Planning | Draft | Ethan | |
| 3.3 Fault Detection | Draft | Jeremy | |
| 3.3.1 Experimental Setup | Draft | Jeremy | |
| **4. Methods and Algorithms** | Draft | | 2.6 |
| 4.1 Path Planning | Draft | Ethan | |
| 4.2 Fault Detection Machine Learning Models Explored | Draft | Jeremy | |
| 4.2.1 Autoencoder (AE) | Draft | Jeremy | |
| 4.2.2 Recurrent Neural Network (RNN) | Draft | Jeremy | |
| 4.2.3 Gated Recurrent Unit (GRU) | Draft | Jeremy | |
| 4.2.4 Bidirectional Long Short-Term Memory (BiLSTM) | Draft | Jeremy | |
| 4.2.5 Ensembling vs Specialists vs Multivariate | Draft | Jeremy | |
| 4.2.6 Live Detection and Flag Persistence | Draft | Jeremy | |
| 4.3 Cooperative Localization | Draft | Rylan **(proposed)** | |
| 4.4 Navigation Supervisor and Formal Verification | Draft | Rylan **(proposed)** | |
| **5. Implementation** | Draft | Cameron | 0.9 |
| 5.1 Software Framework | Draft | Cameron | |
| 5.2 System Integration | Draft | Cameron | |
| 5.3 Integration Challenges | Draft | Cameron | |
| **6. Experimental Results** | Draft | Rylan | 2.3 |
| 6.1 Experimental Setup and Metrics | Draft | Rylan | |
| 6.2 Cooperative Localization Results | Draft | Rylan | |
| 6.3 Path Planning and Navigation Results | Draft | Rylan, data from Ethan | |
| 6.4 Fault Detection Numerical Results | Draft | Rylan, data from Jeremy | |
| 6.5 Live Fault Detection Results | Draft | Rylan, data from Jeremy and Sophie | |
| 6.6 Formal Verification Results | Draft | Rylan | |
| 6.7 Analysis and Discussion | Draft | Rylan | |
| **7. Conclusion and Future Work** | Draft | Sophie | 0.4 |
| References | Add | All; Sophie merges **(proposed)** | |
| Appendix A: full model comparison table | Add (table is in section 6 now) | Jeremy **(proposed)** | |
| Appendix B: supervisor properties and mutation witnesses | Add | Rylan **(proposed)** | |

## Section notes

### 1. Introduction

- Keep the problem statement free of solution details (template requirement).
- Define requirements once, from [requirements.md](../docs/verification/requirements.md). Later sections cite R1-R8.
- State scope: one UAV, one UGV, flat simulated ground.
- "Efficient" in the title needs a measured meaning, such as arrival time or path length. Energy-aware planning is not built.
- Do not claim multi-UAV scouting or semantic terrain classes. See [completion plan 1.2](../docs/project/completion_plan.md).

### 2. Background and related work

- Introduce notation and frames (ENU/FLU, NED/FRD) where first needed.
- End each subsection with how this project differs.
- Localization sources: [references.md](../docs/cooperative_localization/references.md).
- Sources still needed: simulators, mapping, A* and grid planning, LSTM/GRU/autoencoder fault detection, STL/runtime monitoring, model checking.

### 3. Solution overview

- One architecture figure: sensors, UAV anchor and camera, EKF, mapper, planner, controller, supervisor, detector, watchdog.
- Envelope table: [completion plan 3](../docs/project/completion_plan.md). Check each value against current config.
- The template places experimental setup in section 6. Consider moving the 3.3.1 table and metrics to 6.4, and keeping a detector overview in 3.3.

### 4. Methods

- 4.3: `p_ugv = p_uav + R_uav r`; `C = J C_uav J' + R C_r R'`, `J = [I, -skew(R r)]`; acquisition-time interpolation; five-sigma gates. [Design](../docs/cooperative_localization/uav_measurement_design.md).
- 4.1: log-odds map memory; round obstacle inflation; eight-neighbor A* with unknown-cell cost; observed-prefix partial routes; shortcutting; lookahead follower. [Navigation](../docs/navigation.md).
- 4.2: [MODELS.md](../uav_ugv_project_fault_detection/MODELS.md). Cover both input layouts: paired channel and multivariate.
- 4.2.6: deployed model, 0.5 threshold, three-window persistence, class mapping. [Detector README](../uav_ugv_project_fault_detection/README.md#live-detection-in-the-simulation).
- 4.4: mode precedence, fault latch, ten clear decisions plus 5 s recovery, goal memory, bounded G/F requirements, reachable-state exploration, C++ conformance. [Supervisor](../docs/verification/supervisor.md).
- End with a short list separating team contributions from existing tools (`robot_localization`, PX4, AprilTag, A*, recurrent networks).

### 5. Implementation

- Stack: ROS 2 Humble, PX4 SITL (pinned), Gazebo Harmonic, Micro XRCE-DDS, `robot_localization`, OpenCV, PyTorch training with numpy inference.
- Challenges with measured effect:
  - PX4 magnetometer frame/unit mismatch: 17.94 deg mean heading error.
  - Wheel-odometry frame lost when the roof marker became the canonical link.
  - Camera transport: about 0.3 Hz over UDP in an ARM64 VM; shared memory restores usable maps.
  - Detector latency: about 1 s per evaluation with multithreaded BLAS, 0.1 s single-threaded.

### 6. Experimental results

| Subsection | Headline evidence | Source |
| --- | --- | --- |
| 6.2 | Drift route: assisted RMSE 0.204-0.219 m, baseline 0.378-1.734 m (nine trials) | [evaluation](../docs/cooperative_localization/evaluation_results.md) |
| 6.2 | Camera anchors: assisted RMSE 0.096-0.157 m | same |
| 6.2 | Shared GPS/UAV bias, seed 513: NEES 41.22 and 0% coverage; 4.85 and 96.9% with 0.8 m prior | same |
| 6.2 | Rerun 2026-12-03, drift seed 513: assisted RMSE 0.207-0.222 m, baseline 0.375-1.596 m | [t2c](tables/t2c_reruns.tex) |
| 6.2 | Rerun with outliers and 20 s UAV outage, seeds 513-515: assisted RMSE 0.396-0.467 m (max 0.999 m), baseline 0.843-1.662 m | same |
| 6.3 | Complex course: arrival in 59.1 s simulation time, 0.379 m from goal (one run) | [demo validation](../docs/demo_validation.md) |
| 6.3 | Appearing box: R5 response 0.14 s against 2 s (one example) | [dynamic obstacle](../docs/project/results/dynamic_obstacles/README.md) |
| 6.4 | Balanced multivariate GRU, time: event recall 0.970, clean time flagged 0.16% | draft table |
| 6.4 | Three-model vote, time: event recall 0.939, clean time flagged 0.03%, window precision 0.985 | draft table |
| 6.5 | Deployed paired time BiLSTM: event recall 0.509, clean time flagged 1.00% on the 165-fault set | draft table |
| 6.5 | +60% wheel-speed error: hold 3.5 s after injection; motion resumes 5.8 s after removal (one run) | [demo validation](../docs/demo_validation.md) |
| 6.5 | Live campaign: +60% wheel fault detected in 5 of 5 runs, median 2.4 s | [t5](tables/t5_campaign.tex) |
| 6.5 | Live campaign: +30% wheel fault 0 of 5; +15% with yaw drift 0 of 2 | same |
| 6.5 | Live campaign: no persistent false alarm in 15 clean runs (95% upper bound 18% per run) | same |
| 6.6 | 92 states, 7,120 transitions, 11 properties, 9 mutations rejected, 29 ROS cases | [supervisor](../docs/project/results/supervisor/README.md) |
| 6.6 | 45-case matrix: 34 pass, 6 requirement failures, 3 incomplete, 2 startup aborts | [M3](../docs/project/results/verification/m3/README.md) |

- Keep the scatter plot and a short best-per-round table in 6.4. Move the 46-row table to Appendix A.
- Generated by [make_figures.py](make_figures.py), previewed in [results_preview.pdf](results_preview.pdf):

| Subsection | Figures | Tables |
| --- | --- | --- |
| 6.1 | | `t1_setup` (does not list the 2026-12-03 runs yet) |
| 6.2 | `f1_localization`, `f6_error_time` | `t2_localization`, `t2b_shared_bias`, `t2c_reruns` |
| 6.3 | `f2_trajectory` | |
| 6.4 | `f3_detectors` | `t3_detectors` |
| 6.5 | `f4_live_detector`, `f7_campaign` | `t5_campaign` |
| 6.6 | `f5_requirements` (excludes the 2026-12-03 runs) | `t4_requirements`, `t4b_supervisor` |

- The preview is 7 pages against a 2.3-page results budget. Select before inserting.

### 7. Conclusion and future work

- Contributions, main integration challenge, limits, future work (deploy the stronger multivariate detector, held-out online evaluation, multi-UAV scouting, terrain classes).

## Open issues before drafting results

1. The live system runs the paired time-domain BiLSTM (event recall 0.509), not the best model in the draft table (GRU, 0.970). State this, or deploy and re-test the multivariate model.
2. Partly resolved. Drift (seed 513) and outage trials (seeds 513-515) are rerun on `5c33fa6`. Camera, nominal, shared-bias, and three-seed drift tables are still from 2026-10-11; label them. The new outage errors are worse than the October ones (then under 0.389 m RMSE and 0.806 m maximum); the cause is not investigated.
3. Detector training faults are `short`, `noise`, and `constant`. Supervisor classes are named `odometry_scale` and `imu_drift`. Scale and drift faults are not in training. State this directly.
4. Balanced training and test faults share one generator. Results cover the simulated fault types only.
5. Partly resolved. A 27-run live campaign covers R7 and R8 in one short scenario ([details](formal_reasoning.md#live-campaign-2026-12-03)). R7 fails for the +30% and drift faults. It is scored outside the frozen verification profiles.
6. The detector README says no faulted trial uses `flag_persistence` 3; the 2026-11-24 ML demo and the 12 faulted campaign runs do. Update the README.
7. The 45-case matrix predates the supervisor proof and live detector. Do not present it as evaluation of the final stack.
8. Dense-layout goal-B arrival failures (all six matrix cases) have no resolved root cause. Report as a failure case.
9. The surrogate model, optimization-based falsification, and residual-threshold baseline in the completion plan have no implementation. Do not claim them. The recorded search is four trials.
10. Confirm page limit, due date, and the policy on disclosing generative-tool use.

## Draft fixes

- Rename "Reural" to "Neural".
- The "Channel layout" setup row says no other sensors; paired models take a reference from another sensor or the drive command.
- Add `references.bib`; `\addbibresource` and `\printbibliography` are commented out.
- Student numbers stay out of the repository: they load from the untracked `student_ids.tex`. Create that file (or edit the Overleaf copy) before submission.

## Formal reasoning thread (template requirement)

| Technique | Where | Establishes | Does not establish |
| --- | --- | --- | --- |
| Covariance propagation | 4.3, 6.2 | Uncertainty under independent Gaussian small-angle errors | Unknown shared bias |
| Bounded temporal requirements R1-R8 | 1.1, 4.4, 6.6 | Pass/fail on recorded sampled traces | Continuous-time safety |
| Finite-state model checking and conformance | 4.4, 6.6 | Motion-permission logic under input and timer abstraction | Timing, braking, detector accuracy |
| Falsification search | 6.6 | No R1 counterexample in four trials | Absence of counterexamples |
