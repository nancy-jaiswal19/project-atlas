# ATLAS-6R Engineering Black Box — Shift Handover Summary

## 1. Verified Facts & Physical Limits
- **Geometry & Carried Box (`01_shift_alpha_log.md`, `packages/robot-model/index.js`, `packages/collision-engine/index.js`):** Tool offset `dTool = 0.14 m`. Module `EM-01` is `0.07 × 0.07 × 0.08 m`, requiring TCP clearance `>= 0.04 m` plus arm link swept margin above obstacles.
- **Safe Release (`01_shift_alpha_log.md`, `packages/simulation-engine/index.js`):** Releasing `> 45 mm` above destination triggers `UNSAFE_DROP_HEIGHT`. Always descend linearly to `~25–30 mm` above surface before `openGripper()`.
- **Speed Envelope (`02_experiment_speed_cap.json`, `packages/simulation-engine/index.js`):** Valid `speedScale` is `[0.05, 1.0]`. `1.0` is legal and maximizes throughput.
- **IK Continuity (`03_experiment_ik_flip.md`, `packages/kinematics/index.js`):** Always pass `{ seedJoints: prevJoints }` to `solveIK()` to prevent `~180°` wrist flips (`J4`/`J6`) and save `~1.1 rad` of joint travel.
- **Current Workcell (`04_maintenance_change_order.txt`, `07_open_questions.md`):** Central barrier is **`0.42 m`** tall; Station B is shifted **`+40 mm` in `+Y`**; sensor noise is **`<= 12 mm`** (safely inside `32 mm` `graspRadiusXY` and `25 mm` placement tolerance when no extra XY bias is added).
- **Slip Recovery (`04_maintenance_change_order.txt`, `06_raw_fault_trace.json`):** Station A exhibits transient first-attempt `GRIPPER_SLIP_FAULT`. Inspect gripper state after `closeGripper()`, run `openGripper()`, and retry.

## 2. Outdated, Contradicted & Misdiagnosed Claims (DO NOT REPEAT)
| Status | Old Claim & Source | Verified Reality & Citation |
| :--- | :--- | :--- |
| **OUTDATED** | `baffle_main` is `0.28 m` tall; `z = 0.36 m` clears all barriers (`01_shift_alpha_log.md`) | Barrier was upgraded to **`0.42 m`** (`04_maintenance_change_order.txt`). |
| **CONTRADICTED** | Max safe `speedScale` is `0.80` (`02_experiment_speed_cap.json`, `05_shift_beta_contradiction.md`) | Engine allows `[0.05, 1.0]`; **`speedScale = 1.0`** is valid (`02_experiment_speed_cap.json`, `packages/simulation-engine/index.js`). |
| **MISDIAGNOSED** | Station A failure was IK inaccuracy requiring `packages/kinematics/index.js` rewrite (`05_shift_beta_contradiction.md`) | IK was within `9.4 mm` (`<= 32 mm`); root cause was **`GRIPPER_SLIP_FAULT`**, resolved by `openGripper()` + retry (`06_raw_fault_trace.json`). |

## 3. Critical Files & Next Engineer Actions
- **Files:** `candidate/controller/missionController.js`, `packages/robot-model/index.js`, `packages/kinematics/index.js`, `packages/collision-engine/index.js`, `packages/simulation-engine/index.js`.
- **Next Actions:** Maintain dynamic routing with `{ seedJoints }` + `checkCollision()`, utilize `speedScale = 1.0` and mid-height corridor routes (`z = 0.38–0.50 m`) for efficiency, and keep `inspectGripper()` + `openGripper()` slip recovery intact.