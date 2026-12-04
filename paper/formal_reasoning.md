# Formal reasoning plan

The [template](CSCI_513_Final_Report_Template.pdf) asks how, where, and why formal reasoning is used, with its assumptions, what it establishes, and a clear split between formal guarantees and empirical evidence. Technical rigor is worth 35 points in the [rubric](CSCI_513_Final_Report_Rubric.pdf).

Central statement: **the stop/go decision logic is proved over a finite model; safe navigation is tested, not proved.**

## Summary

| Piece | Claim | Not covered | Status | Owner, section |
| --- | --- | --- | --- | --- |
| Supervisor model check | 11 safety and next-step properties on the finite model | Timing, braking, collisions, detector accuracy | Done | Rylan, 4.4 and 6.6 |
| Temporal requirements R1-R8 | Pass/fail on sampled recorded traces | Behavior between samples or outside tested runs | Partly measured; small live R7/R8 campaign added | Rylan, 1.1 and 6.6 |
| A* optimality | Minimum-cost path on the planning grid | The shortened or truncated route; the real world | To write | Ethan, 4.1 |
| Footprint inflation | A disk centered in a free inflated cell stays off non-free cells | Map errors, pose errors, motion between poses | To write | Ethan, 4.1 |
| Covariance propagation | First-order uncertainty of the UAV-assisted position | Unknown shared bias, large attitude errors | Derived, to write up | Rylan, 4.3 |
| Detector statistics | Confidence bound on false alarms | Any formal guarantee | 15 clean runs: 95% upper bound 18% per run | Jeremy and Rylan, 6.5 |

## 1. Supervisor model check

Sources: [specification](../docs/verification/supervisor.md), [results](../docs/project/results/supervisor/README.md), [property table](../docs/project/results/supervisor/paper/properties.csv), [mutation table](../docs/project/results/supervisor/paper/mutations.csv).

- Model: five modes (`INIT`, `NAVIGATE`, `HOLD_GUARD`, `HOLD_FAULT`, `GOAL`), fault latch, clear-decision count, recovery age, completed-goal memory. Only `NAVIGATE` permits motion.
- Method: breadth-first reachable-state exploration composed with an independent completion monitor. This is the project's own explicit-state checker.
- Example property: `G(permit -> goal_valid & pose_valid & route_valid & !fault_latched & !goal_completed)`.
- Property groups: navigation authorization, alarm response, recovery threshold, distinct-window counting, completed-goal hold, completion memory, ready response, reset hold, memory bounds, completion integrity, recovery memory integrity.
- Result: 92 controller states, 92 product states, 7,120 transitions, all 11 properties hold.
- Checker sensitivity: all nine unsafe mutations are rejected with shortest counterexamples.
- Model-to-code link: the compiled C++ transition agrees on all 7,120 contexts in the recorded run. 29 controlled ROS cases pass.
- Assumptions: validated inputs, Boolean abstraction of pose/route/goal validity, recovery time abstracted to unstarted, young, or mature.

Rerun on 2026-12-03 (offline, on Windows):

- Status `PASS`; 92 controller states, 92 product states, 7,120 transitions.
- C++ conformance `NOT_RUN` (needs the compiled probe).
- No diff since commit `243eda3` in `verification/supervisor`, `ugv_control/include`, `goal_controller.cpp`, or `uav_ugv_verification/supervisor.py`.

```bash
# Needs the verification package dependencies. Use a fresh output path.
python scripts/check_navigation_supervisor.py --output verification/outputs/supervisor/model.json

# Linux, after building the workspace: include C++ conformance.
python scripts/check_navigation_supervisor.py \
  --probe ros2_ws/install/ugv_control/lib/ugv_control/supervisor_transition_probe \
  --output verification/outputs/supervisor/model_and_conformance.json
```

## 2. Temporal requirements

Definitions: [requirements.md](../docs/verification/requirements.md). `G` is always; `F[0,t]` is within `t`.

| ID | Requirement | Short form | Evidence |
| --- | --- | --- | --- |
| R1 | Footprint clearance | `G(clearance >= 0)` | Matrix and demo runs |
| R2 | Goal arrival with dwell | `F[0,T](arrived & quiet dwell)` | Matrix and demo runs |
| R3 | Guard response | `G(invalid_guard -> F[0,0.5s] quiet)`, held until recovery | Controlled fixtures; few matrix triggers |
| R4 | Command expiry and physical stop | Bounded response after command loss | Watchdog runs |
| R5 | Hazard response | `G(hazard_observed -> F[0,2s](clear_route or stopped))` | One box example |
| R6 | Localization accuracy | `G((fresh_uav & valid_pose) -> error <= 0.5 m)` | Matrix and demo runs |
| R7 | Fault detection delay | `G(fault_start -> F[0,5s] matching_alarm)` | Live campaign: 5 of 12 faulted runs meet it (section 5) |
| R8 | No nominal false alarms | `G(nominal -> !alarm)` | Live campaign: no counterexample in 15 clean runs |

### Robustness margins from saved data

| Requirement | Margin | Range | Recordings |
| --- | --- | --- | --- |
| R1 | minimum sampled clearance | 0.121 to 0.480 m | 33 with a finite value |
| R6 | 0.5 m minus maximum eligible error | 0.341 to 0.433 m | 39 |

- Source: [verification report](../docs/project/results/verification/m4/paper/paper.md).
- These are margins of the atomic predicate over eligible samples. The saved evaluator does not compute a general STL robustness score.
- The recordings predate the supervisor proof and the live detector. State this next to the numbers.
- New outage trials (2026-12-03, seeds 513-515): UAV-assisted maximum error reaches 0.83-1.00 m. They are not scored against R6, which applies only while UAV data is fresh and the pose is valid.

## 3. Planner arguments

Source: [planner](../ros2_ws/src/route_planning/src/local_astar_planner.cpp), [grid geometry](../ros2_ws/src/uav_ugv_msgs/include/uav_ugv_msgs/grid_geometry.hpp). Both proofs below are drafts for review.

### A* optimality

- Step cost: `c(n, n') = d(n, n') * m(n')`, with `d` equal to 1 or √2 and `m >= 1` (the planner rejects `unknown_cell_cost < 1`).
- Heuristic: octile distance `h` to the goal, with `h(goal) = 0`.
- Consistency: `h(n) <= d(n, n') + h(n') <= c(n, n') + h(n')`.
- Result: A* with a closed set returns a minimum-cost path on the finite planning grid, and returns none only when no traversable path exists.
- Limit: the claim covers the cell path. Shortcutting and truncation to observed ground change the published route.

### Footprint inflation

Claim: if a cell `c` is free in the inflated grid, a disk of radius `ρ = 0.55 m` centered anywhere in `c` touches no non-free cell and stays inside the grid.

- Boundary: every cell within `ρ` of the grid edge is blocked.
- Obstacles: only non-free cells bordering free space stamp the disk.
- Lemma: take an originally free `c` and any non-free cell `n`. Step from `n` toward `c` one neighbor at a time. The gap to `c` never increases. The last non-free cell before the first free one borders free space and is no farther from `c` than `n`.
- Therefore a non-free cell within `ρ` of `c` implies a stamping cell within `ρ` of `c`, so `c` is blocked.
- Limit: the guarantee is relative to the grid and the estimated pose. The pose guard allows 0.5 m position standard deviation, far above the 0.05 m clearance margin.

## 4. Covariance propagation

Source: [measurement design](../docs/cooperative_localization/uav_measurement_design.md).

- Model: `p_ugv = p_uav + R_uav r`.
- Covariance: `C = J C_uav J' + R C_r R'`, with `J = [I, -skew(R r)]`.
- Assumptions: independent anchor and relative errors, small fixed-axis attitude errors.
- Check: a 10,000-sample Monte Carlo test agrees within 5% ([evaluation](../docs/cooperative_localization/evaluation_results.md)).
- Failure case to report: with an unmodeled 0.8 m shared bias, seed 513 gives NEES 41.22 and 0% coverage; with the 0.8 m prior, 4.85 and 96.9%.

## 5. Detector statistics

- With zero false alarms in `N` independent clean runs, the one-sided 95% upper bound on the per-run false-alarm probability is `1 - 0.05^(1/N)`.

| Clean runs with no alarm | Upper bound |
| ---: | ---: |
| 3 (earlier, [detector README](../uav_ugv_project_fault_detection/README.md#live-detection-in-the-simulation)) | 63% |
| 15 (campaign of 2026-12-03) | 18.1% |
| 29 (target for under 10%) | 9.8% |

### Live campaign, 2026-12-03

Conditions: commit `5c33fa6` (plus the executable bit on `demo_dashboard.py`), `simple_goal_demo` world, straight goal `(4.0, 0.0)`, paired time-domain BiLSTM, threshold 0.5, persistence 3, server-only Gazebo in WSL. [Runner](sim/live_campaign.sh), [cases](sim/live_cases.txt), [raw records](data/live/), [table](tables/t5_campaign.tex), [figure](figures/f7_campaign.pdf).

| Injected fault | Seeds | Runs | Persistent matching flag within 5 s | Delay |
| --- | --- | ---: | ---: | --- |
| None | 701-715 | 15 | no flag in any run | - |
| Wheel speed +60% | 731-735 | 5 | 5 | median 2.4 s, range 2.1-3.4 s |
| Wheel speed +30% | 741-745 | 5 | 0 | not detected in about 13.5 s, until the goal |
| Wheel speed +15%, yaw bias 0.002 rad/s | 751-752 | 2 | 0 | not detected in about 13.5 s, until the goal |

- R7 does not hold across the tested fault sizes: 7 of 12 faulted runs are counterexamples.
- Clean runs: 5 of 2084 single windows cross the threshold, in five different runs; none reaches three in a row.
- No persistent flag appears before injection in the 12 faulted runs.
- Scoring uses the published persistent flags in [make_figures.py](make_figures.py), not the frozen verification profiles. Say so in the paper.
- The bound is per run of this one short scenario. It does not transfer to other routes, worlds, or durations.
- Do not multiply window probabilities to justify three-window persistence. The windows overlap and are not independent.

## Order of work

1. Write sections 4.4 and 6.6 from the existing supervisor evidence, and R1-R8 in 1.1.
2. Add the robustness margins and the two planner proofs. Ethan checks the proofs against the code.
3. If time allows: C++ conformance on the final build, then 14 more clean closed-loop runs (29 total) with the same detector. A detector change restarts the count.

## Wording

| Write | Avoid |
| --- | --- |
| "The finite supervisor model satisfies 11 properties" | "The robot is formally verified" |
| "No R1 counterexample in four search trials" | "Falsification shows the system is safe" |
| "Passes on the recorded traces" | "Guarantees R1" |
| "Our explicit-state checker" | Naming a model-checking tool that was not used |
| "No false alarm in 15 clean runs" | "The detector has no false alarms" |
| "All five +60% faults are detected within 5 s" | "The detector satisfies R7" |

Do not claim the surrogate model, optimization-based falsification, or residual-threshold baseline from the [completion plan](../docs/project/completion_plan.md). No implementation was found.
