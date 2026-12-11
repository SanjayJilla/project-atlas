# Shift Handover Black Box (ATLAS-6R)

## 1. Verified facts (supported by evidence)
| ID | Fact | Source |
|----|------|--------|
| V1 | Tool offset `dTool = 0.14 m` from wrist center to TCP; home joints `[0, 0, 0, 0, pi/2, 0]` start TCP at `(0.38, 0.0, 0.60)` pointing `-Z`. | `packages/robot-model/index.js`, `01_shift_alpha_log.md` |
| V2 | `EM-01` size is `0.07 × 0.07 × 0.08 m` (half-height `0.04 m`), and swept collision checks cover all arm links, gripper, and carried module OBB — TCP must clear obstacle tops by at least `0.04 m` plus safety margin. | `01_shift_alpha_log.md`, `docs/API_AND_ROBOT.md` |
| V3 | `speedScale` valid range is `[0.05, 1.0]` (default `0.7`). Only values outside `[0.05, 1.0]` (such as `1.2`) trigger `SPEED_LIMIT_EXCEEDED`. | `packages/robot-model/index.js`, `02_experiment_speed_cap.json` (`REC-02`) |
| V4 | Passing `{ seedJoints: prevJoints }` to `solveIK` prevents ~180° J4/J6 branch flips near `y = 0` or negative `x` arcs (`solveIK` sorts valid branches by `jointSpaceDistance(branch, seedJoints)`), cutting `totalJointMovement` by ~1.1 rad on `obstacle_pillar_shifted` (seed 42). | `03_experiment_ik_flip.md` (`REC-03`), `docs/API_AND_ROBOT.md` |
| V5 | Workcell upgrades (`MC-412`, 2026-12-09 06:00): central barrier upgraded to `0.42 m` tall (`equipment_barrier` at `[0.46, 0.0, 0.21]`, size `[0.22, 0.08, 0.42]`), Station B shifted `+40 mm` along `+Y`, and bounded sensor noise enabled on unheld scans (`sensorNoise.enabled = true`, `maxPositionError <= 0.012 m`). | `04_maintenance_change_order.txt` (`MC-412`), `scenarios/public/obstacle_barrier.json` |
| V6 | Gripper grasp capture envelope is `graspRadiusXY = 0.032 m` (`32 mm`), `graspToleranceZ = 0.028 m` (`28 mm`), `graspMinAlignmentCos = 0.94`. A `<= 12 mm` sensor error remains graspable if the controller adds no extra XY error or yaw misalignment. | `packages/robot-model/index.js`, `04_maintenance_change_order.txt` (`MC-412`) |
| V7 | Station A failure in `soak_test_station_a` (seed 77) was `GRIPPER_SLIP_FAULT` on `closeGripper()` attempt #1, not an IK failure: opening jaws and retrying `closeGripper()` succeeded at `dXY = 9.4 mm`, `dZ = 0.0 mm`, `graspQuality = 0.853`. | `06_raw_fault_trace.json` (`REC-06`) |
| V8 | Every move command adds `0.15 s` deterministic dispatch/settle overhead; gripper open/close takes `0.35 s`. | `packages/robot-model/index.js`, `docs/API_AND_ROBOT.md` |

## 2. Outdated / false / superseded claims (do NOT rely on these)
| ID | Claim | Why rejected | Source of claim | Contradicted by |
|----|-------|--------------|-----------------|-----------------|
| X1 | `baffle_main` top height is `0.28 m`, so TCP `z = 0.36 m` is always enough to clear any central barrier. | Superseded by physical workcell upgrade: barrier height was raised to `0.42 m` (`z = 0.36 m` collides, especially with `0.04 m` carried box half-height). | `01_shift_alpha_log.md` | `04_maintenance_change_order.txt` (`MC-412`), `scenarios/public/obstacle_barrier.json` |
| X2 | Safe maximum `speedScale` is `0.80` — higher values are rejected by the engine. | Unverified assumption (`verifiedAgainstSource: false`). Only `1.2` was tested and rejected; actual limit in robot spec and error message is `[0.05, 1.0]`. | `02_experiment_speed_cap.json` (`REC-02`), `05_shift_beta_contradiction.md` | `packages/robot-model/index.js`, `02_experiment_speed_cap.json` (`result.message`), `docs/API_AND_ROBOT.md` |
| X3 | Station A `closeGripper()` failure after camera recalibration was an IK inaccuracy or out-of-envelope grasp requiring a rewrite of `packages/kinematics/index.js`. | Author guessed without checking raw trace. Trace proves IK placed TCP at `dXY = 9.4 mm` (inside `32 mm` limit) and failure was transient `GRIPPER_SLIP_FAULT` recovered by `openGripper()` + retry. | `05_shift_beta_contradiction.md` | `06_raw_fault_trace.json` (`REC-06`) |

## 3. Key incidents
- **2026-12-08 21:15Z (`REC-02`)**: Speed probe at `speedScale = 1.2` failed with `SPEED_LIMIT_EXCEEDED` (`must be within [0.05, 1]`), leading Shift Beta to mistakenly assume `0.80` cap (`02_experiment_speed_cap.json`).
- **2026-12-09 06:00 (`MC-412`)**: Physical workcell updated: `0.42 m` central barrier installed, Station B shifted `+40 mm Y`, bounded sensor noise enabled, and intermittent first-attempt `GRIPPER_SLIP_FAULT` reported on Station A (`04_maintenance_change_order.txt`).
- **2026-12-09 06:48Z (`REC-06`)**: In `soak_test_station_a` (seed 77), `closeGripper()` attempt #1 failed with `GRIPPER_SLIP_FAULT` (`seq 5`); `openGripper()` (`seq 6`) followed by second `closeGripper()` (`seq 7`) grasped `EM-01` cleanly (`06_raw_fault_trace.json`).

## 4. Failure patterns
- **Wrist/shoulder branch flips (`~180°` on J4/J6)**: Occurs when calling `solveIK` near `y = 0` or negative `x` arcs without `seedJoints`, inflating `totalJointMovement` and sweeping the forearm into obstacles (`03_experiment_ik_flip.md`).
- **Gripper slip on first grasp (`GRIPPER_SLIP_FAULT`)**: Pneumatic jaw slip occurs on attempt #1 on Station A; ignoring `closeGripper().ok` or failing to call `inspectGripper()` leaves the arm lifting nothing (`04_maintenance_change_order.txt`, `06_raw_fault_trace.json`).
- **Drop height fault (`UNSAFE_DROP_HEIGHT`)**: Calling `openGripper()` when the carried object bottom is `> 45 mm` above the destination surface (`01_shift_alpha_log.md`, `docs/API_AND_ROBOT.md`).
- **Low-altitude barrier collision (`COLLISION_DETECTED`)**: Using Shift Alpha's old `z = 0.36 m` clearance fails against the upgraded `0.42 m` barrier (`04_maintenance_change_order.txt`, `scenarios/public/obstacle_barrier.json`).

## 5. Active rules and thresholds
- **Release height**: `< 45 mm` (`0.045 m`) above destination surface (`docs/API_AND_ROBOT.md`, `01_shift_alpha_log.md`).
- **Speed scale limit**: `[0.05, 1.0]` (`packages/robot-model/index.js`, `02_experiment_speed_cap.json`). Do not exceed `1.0`.
- **Grasp capture zone**: `<= 32 mm` XY (`graspRadiusXY = 0.032 m`), `<= 28 mm` Z (`graspToleranceZ = 0.028 m`), downward alignment `cos >= 0.94` (`packages/robot-model/index.js`).
- **Placement tolerance**: `<= 25 mm` XY (`0.025 m`), `<= 12 mm` Z (`0.012 m`) (`scenarios/public/obstacle_barrier.json`).
- **IK & collision planning**: Always pass `seedJoints` in `solveIK` (`03_experiment_ik_flip.md`) and validate full segments with swept `checkCollision` including the `0.08 m` tall carried module (`01_shift_alpha_log.md`, `docs/API_AND_ROBOT.md`).
- **Fault & noise handling**: Average object pose samples under bounded sensor noise (`<= 12 mm`), check `closeGripper()` + `inspectGripper()` after closing and lifting, and run `openGripper()` + retry on `GRIPPER_SLIP_FAULT` (`04_maintenance_change_order.txt`, `06_raw_fault_trace.json`).

## 6. Key code files & open questions / next steps (`07_open_questions.md`)
- **Key files**:
  - Active candidate controller: `candidate/controller/mission_controller.py` (invoked via `candidate/atlas.config.json` in `"command"` mode; JS starter is `candidate/controller/missionController.js`).
  - Canonical specs/physics (do **not** edit): `packages/robot-model/index.js`, `packages/kinematics/index.js`, `packages/collision-engine/index.js`, `packages/simulation-engine/index.js`.
- **Resolved vs. open verification items from `07_open_questions.md`**:
  - *Item 1 (Slip detection & retry)*: Implemented in `candidate/controller/mission_controller.py` (`read_object` averages `N_SAMPLES = 5` readings; `pick` checks `closeGripper().ok` and `inspect_gripper().data.holdingObjectId` before and after lift, reopening and retrying up to `MAX_ROUNDS = 4`).
  - *Item 2 (Placement accuracy under `10 mm` grasp offset + `sensorNoise`)*: `10 mm` offset is inside `destination.tolerance = 0.025 m`, and `soak_test_fault` (seed 77) passed in `assessment/results.json` with `dXY = 2.1 mm`. Still worth testing across additional random seeds (`07_open_questions.md`).
  - *Item 3 (Unseen combined scenarios)*: Any unseen scenario combining raised obstacles, shifted stations, bounded sensor noise, and first-attempt `GRIPPER_SLIP_FAULT` must pass dynamically without hardcoded coordinates (`07_open_questions.md`, `assessment/level-02/TASK.md`).
