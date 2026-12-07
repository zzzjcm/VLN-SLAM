# Build Specification: `v16` Modular Indoor VLN Core Package

Build a brand-new, clean-room Python package named **`v16`** for a modular, sim-to-real indoor Vision-Language Navigation (VLN) robot.

This is a **greenfield rewrite of the upper-level navigation core** (not a patch to any legacy repository). The goal is a compact, textbook-clean, strictly modular package (**10 core Python files** plus a clean offline test suite) that bakes in every physical, safety, SLAM, and VLM lesson from prior live trials while leaving all simulator/ROS 2/hardware driver glue behind clean adapter interfaces.

---

## 1. System Context & Fixed Physical Constraints

- **Robot**: `0.50 x 0.45 m` 4-wheel differential-drive platform (`allow_reversing: false` in normal path tracking; forward cruise `0.10 m/s`, controlled trail retreat `-0.04 m/s`, in-place yaw rate `<= 0.22 rad/s`).
- **Sensors (fixed for sim-to-real transfer)**:
  - Single front-facing `110 deg` RGB-D camera (`640x480`) + `100 Hz` raw IMU.
  - **No LiDAR, no rear camera, no rear proximity sensors.**
- **Environment & Tasks**:
  - Multi-room indoor residential environments with narrow doorways (~`0.80 m`), hallways, textureless walls, and furniture clusters.
  - Natural-language navigation covering both single-object open search and multi-step spatial/relational instructions.
- **External Low-Level Stack (Already Built on Host — Do NOT Re-implement)**:
  - The host already runs the simulator/robot bridge, differential-drive wheel controller, IMU filter, high-compute Frame-to-Map RTAB-Map (`Odom/Strategy=0`, `Vis/CorType=0`, `Odom/GuessMotion=true`, `OdomF2M/MaxSize=3000`, `Vis/MaxFeatures=2000`, `Rtabmap/DetectionRate=2.0`, strict anti-false-loop gates `Rtabmap/LoopThr=0.20`, `Vis/MinInliers=40`, `RGBD/OptimizeMaxError=1.0`), ROS 2 Nav2 (`RegulatedPurePursuit`), and local perception workers (YOLO + SAM2.1 + optional air-gapped local Mini-VLM).
  - `v16` MUST remain **pure Python + NumPy** (no hard `rclpy`, `carla`, `cv2`, or `torch` imports in core modules) so it tests fast anywhere and integrates into either simulation or a real robot by implementing a single thin host adapter.

---

## 2. Target Package Layout (Strictly Compact, Zero Bloat)

Keep the production core strictly to **10 Python files** under `v16/`:

```text
v16/
  __init__.py
  config.py            # Centralized V16Config, frozen safety limits, ablation switches, SLAM param spec
  contracts.py         # Pure dataclasses + RobotAdapter / PerceptionAdapter / VLMAdapter protocols
  safety_gate.py       # MotionGate lease/hold, dual-tier 0.75s/2.0s stop proofs, persistent VO/IMU conflict, Soft Pause
  map_state.py         # Immutable paired grid+graph snapshots, SO(3) debounce, NodeAnchor resolution, 2-tier loop guard
  motion_arbiter.py    # 5-level priority arbiter, Nav2 execution, swept-arc clearance, trail-only retreat
  explorer.py          # Pose-Conditioned Feasibility Exploration (4 ablation modules + topo memory + relay/backtrack)
  semantic_memory.py   # Node-anchored candidate/confirmed object store, dual-view confirmation, arrival receipt
  vlm_planner.py       # Unified typed action-masking protocol + decoupled Cloud/Local VLM adapters
  agent.py             # NavigationAgent orchestrator (scripted | frontier | cloud_vlm | local_vlm) + JSONL telemetry
  adapters.py          # Deterministic MockSimAdapter (for offline tests) + Ros2HostAdapterSkeleton (for host wiring)
tests/
  test_safety_gate.py
  test_map_state.py
  test_motion_arbiter.py
  test_explorer.py
  test_semantic_memory.py
  test_vlm_planner.py
  test_end_to_end.py
README.md              # Architecture overview, dataflow diagram, and exact host-adapter wiring guide
pyproject.toml         # Standard package metadata (Python >= 3.10, numpy only for runtime)
```

---

## 3. Detailed Module Requirements & Baked-In Live Lessons

### 3.1 `config.py`
- Single immutable/validated `V16Config` dataclass holding:
  - Robot geometry & kinematic caps (`length_m=0.50`, `width_m=0.45`, `cruise_mps=0.10`, `retreat_mps=-0.04`, `max_yaw_rad_s=0.22`).
  - Dual-tier stop constants (`light_stop_s=0.75`, `full_stop_s=2.0`, `imu_gyro_limit_rad_s=0.005`, `imu_yaw_integral_limit_rad=0.005`, `visual_yaw_slope_limit_rad_s=0.025`, `visual_speed_limit_m_s=0.02`, `pose_extent_limit_m=0.02`).
  - Conflict & recovery bounds (`vo_imu_conflict_persist_s=0.50`, `vo_imu_conflict_persist_frames=5`, `vo_imu_reagree_frames=5`, `soft_pause_max_s=12.0`, `retreat_per_action_m=0.35`, `retreat_cumulative_cap_m=0.70`, `local_recovery_radius_m=0.50`, `local_recovery_cap=2`, `global_recovery_cap=12`).
  - Semantic & observation thresholds (`candidate_conf_threshold=0.65`, `object_assoc_radius_m=0.50`, `dual_view_min_trans_m=0.05`, `dual_view_min_yaw_rad=0.04`, `scene_max_age_s=30.0`, `fresh_sim_age_s=0.20`).
  - Action protocol limits (`max_reason_words=25`, `max_reason_chars=200`, `max_action_tokens=384`, `turn_wall_s=45.0`, `turn_sim_s=15.0`).
  - Exploration ablation flags (all default `True`): `decouple_feasibility`, `attribution_cooldown`, `topo_progress`, `relay_waypoint`.
  - Run mode: `mode: Literal["scripted", "frontier", "cloud_vlm", "local_vlm"]`.
  - Reference `RECOMMENDED_SLAM_PARAMS` dict documenting the validated high-compute F2M + strict-gate RTAB-Map settings for host preflight verification.

### 3.2 `contracts.py`
- Clean dataclasses with explicit units in field names (`_m`, `_rad`, `_s`, `_ns`).
- `NodeAnchor(node_id: int, dx_m: float, dy_m: float, dyaw_rad: float)` representing poses relative to a SLAM graph node.
- Abstract Protocols:
  - `RobotAdapter`: `now_sim_s()`, `latest_imu()`, `latest_visual_odom()`, `latest_grid_and_graph()`, `send_twist(v, w, lease_gen)`, `send_nav2_goal(pose, lease_gen)`, `cancel_nav2()`, `wheel_rpm()`, `capture_rgb_depth()`.
  - `PerceptionAdapter`: `detect_candidates(rgb, depth, target_hint, pose)`, `verify_object_close_range(rgb, depth, candidate)`.
  - `VLMAdapter`: `generate(prompt: str, images: tuple, deadline_wall_s: float) -> dict` returning `{"text": str, "finish_reason": str, "completion_tokens": int, "model_id": str}`.

### 3.3 `safety_gate.py`
Must enforce all safety invariants while fixing two major failure modes observed in prior live runs:
1. **`MotionGate` (Monotonic Lease & Hold)**:
   - Single-point `lease_gen` monotonic counter; `hold=True` immediately clamps output twist to `(0.0, 0.0)` and rejects any non-zero command.
   - `arm()` requires `not fault`, `not soft_paused`, `not map_quarantined`, `not persistent_conflict` (unless P2 recovery override is active), and returns the new `lease_gen`.
   - `SoftPause` auto-heals transient sensor dropouts for up to `12.0 s` with clean differential reset; exceeding `12.0 s` latches `fault`.
2. **Dual-Tier Stop Evidence (`light` = `0.75 s`, `full` = `2.0 s`) with Split Epochs**:
   - Maintain two monotonic counters: `stop_epoch` (full `2.0 s` tier) and `light_epoch` (`0.75 s` tier).
   - **Hard revocations** (`hold` toggle, non-zero drive command or RPM, `lease_gen` change, instantaneous `|gyro_z| > 0.005 rad/s`, `soft_pause`, pose jump `> 0.10 m` or `> 0.15 rad`, persistent conflict, map quarantine) MUST increment **both** `stop_epoch` and `light_epoch` (preserving full ABA protection).
   - **`2.0 s`-only historical window breaches** (residual braking history from `1.0–2.0 s` ago after the robot has already been stationary for `>= 0.75 s`) MUST increment **only `stop_epoch`**, NEVER `light_epoch`.
   - Yaw stationarity is **IMU-dominant**: gyro `|wz| <= 0.005 rad/s` and integrated yaw `<= 0.005 rad` over the tier window; visual yaw uses **linear-regression slope** `|slope| <= 0.025 rad/s` (never noisy frame-to-frame peak difference).
   - Record concrete `last_bump_reasons` so any continuity loss is directly attributable in telemetry.
3. **Persistent VO-vs-IMU Conflict Detection (No Single-Frame Latch!)**:
   - During post-braking settling, IMU often settles `1–3` frames before visual odometry's velocity fit clears.
   - A single tick of `imu_confirmed and not visual_consistent` MUST NOT latch a mission-killing conflict.
   - Only latch `conflict=True` when disagreement persists for at least `vo_imu_conflict_persist_frames` consecutive samples spanning `>= vo_imu_conflict_persist_s` while held at zero drive.
   - Automatically clear `conflict=False` once both visual and IMU agree (`confirmed=True`) for `vo_imu_reagree_frames` consecutive samples.

### 3.4 `map_state.py`
1. **Immutable Paired Snapshots**: Every map update pairs `(grid, map_graph, map_batch)` atomically; consumers never mix an old grid with a new graph.
2. **Quaternion-Safe `SO(3)` Debounce**: Compare node rotations by shortest geodesic angle (immune to `q / -q` sign flips) and compare against `batch_baseline_nodes` cumulative thresholds (`0.10 m / 5 deg`) so tiny optimizer jitter never causes false map revisions (`graph_revision=0` during steady driving).
3. **Node-Anchored Pose Resolution (`NodeAnchor`)**:
   - `anchor_world_pose(world_pose, graph) -> NodeAnchor`: binds any goal, frontier, or object to the nearest valid graph node.
   - `resolve_anchor(anchor, graph) -> Pose2D`: recomputes current world coordinates from the latest optimized graph node pose.
   - If a re-resolved goal lands inside an occupied cell after a map update, snap to the nearest verified free cell within `0.30 m` (checking robot footprint clearance); only report invalid if no safe cell exists.
4. **Two-Tier Loop-Closure Sanity Guard**:
   - Small/normal revisions (`<= 0.10 m / 5 deg`) pass silently.
   - Large revisions enter brief quarantine (`map_health = "QUARANTINE"`):
     - Tier-1: check new depth consistency against pre-correction grid.
     - Tier-2 (when Tier-1 rejects due to pre-correction drift): rebuild a bounded local reference grid around the older anchor node and verify structural overlap + absolute jump sanity (`<= 1.2 m` unless backed by strong geometric overlap). Reject true false loops (e.g., `2.4 m` perceptual-aliasing jumps) safely before committing.

### 3.5 `motion_arbiter.py`
- Enforces strict 5-level sovereignty: `P0 SafetyGate > P1 MapHealth > P2 MotionArbiter > P3 Explorer > P4 VLM Planner (advisory only)`.
- Before dispatching any VLM/Explorer proposal:
  - Validates paired `map_batch`, active `hold`, zero drive, tier-appropriate `stop_epoch`/`light_epoch`, original observation age `<= 30.0 s`, current sensor freshness `<= 0.20 s` sim age, and odom drift since capture (`<= 0.05 m`, `<= 0.04 rad`).
  - Never blocks or mutates `hold` inside read-only pre-dispatch checks.
- **Swept-arc rotation clearance**: Before `look_around` or in-place turn, verify the robot's `0.50 x 0.45 m` swept footprint over the requested yaw arc against the current grid.
- **Trail-only bounded `clearance_retreat`**: Because there are no rear sensors, retreating is ONLY permitted strictly along recently traversed verified free waypoints (max `0.35 m` per action, `0.70 m` cumulative cap per conflict/stuck episode, `-0.04 m/s`).
- **Doorway deadlock prevention**: When `frontiers == []` and `spin_limited == True`, preserve `back_1` (topological ancestor) or P2 `clearance_retreat` instead of starving the action menu.
- Bounded recovery budget (`2` failures within `0.50 m` neighborhood, `12` global).

### 3.6 `explorer.py`
Implements **Pose-Conditioned Feasibility Exploration** cleanly with all 4 paper ablation switches:
1. **Topological Memory & Coverage-Delta False-Progress Detection (`topo_progress`)**:
   - Lightweight parent-child tree over visited keyframe nodes; tracks newly uncovered free-grid area per turn to detect oscillation/false progress; exposes safe ancestor backtrack waypoint `back_1`.
2. **Feasibility-Decoupled Frontier Ranking (`decouple_feasibility`)**:
   - Separates semantic/information utility $U(f)$ from pose-conditioned reachability/clearance feasibility $F(f \mid x)$ (accounting for doorway width, robot heading/turn cost, and obstacle clearance); grays out infeasible distant frontiers rather than letting the planner repeatedly pick unreachable targets.
3. **Local Safe Relay Waypoint (`relay_waypoint`)**:
   - When the highest-utility frontier is occluded or beyond safe single-hop reach, synthesizes a local feasible intermediate waypoint `relay_1` along the reachable free corridor.
4. **Pose-Attributed Failure Cooldown (`attribution_cooldown`)**:
   - Records failed attempts keyed by `(target_region, approach_pose_bin)` so a failed oblique approach cools down that bad pose without permanently blacklisting a doorway reachable from a better angle.

### 3.7 `semantic_memory.py`
- Stores all detected objects anchored via `NodeAnchor` (automatically moves cleanly across loop closures).
- Associates detections within `0.50 m` (in current resolved coordinates).
- Far-view detections above `candidate_conf_threshold` (`0.65`) create `status="candidate"`.
- Promoting `candidate -> confirmed` requires `inspect_object` from a fresh viewpoint (`>= 0.05 m` translation OR `>= 0.04 rad` yaw difference) captured under a verified **`2.0 s` full stop proof**.
- `dismiss_object` marks contradicted candidates as `dismissed` so the planner stops re-inspecting them.
- `can_finish` is `True` ONLY when an arrival receipt confirms the robot is within standoff distance of a `confirmed` target matching the instruction AND holds a verified `2.0 s` full stop proof.

### 3.8 `vlm_planner.py`
1. **Shared Unified Typed Action-Masking Protocol** (identical prompt for Cloud and Local backends):
   - Builds legal `typed_mask` from current state (`explore_frontier`, `inspect_object`, `go_to_object`, `dismiss_object`, `look_around`, `move_relative`, `finish_mission`, `abort`), respecting `avoid_actions_here`, `spin_limited`, and `can_finish`.
   - **Prompt rules explicitly specify argument syntax**:
     - `look_around` takes ONLY `{"yaw_deg": <single scalar number inside one listed [lo, hi] interval>}` OR `{}` (when `refresh` is allowed) — NEVER pass the interval list `[[lo, hi], ...]` and NEVER pass a `"refresh"` boolean key.
     - `move_relative` takes scalar `"forward_m"` and optional scalar `"yaw_deg"`.
     - `reason` MUST be `<= 25` words AND `<= 200` characters.
   - **Strict deterministic classifier (`classify`)**:
     - Strips optional Markdown JSON fences (` ```json ... ``` `), rejects duplicate JSON keys, accepts any key order as long as `set(keys) == {"skill", "args", "reason"}`.
     - Preserves strict error precedence: `truncated` > `empty` > `json` > `masked_skill_selected` > `wrong_namespace` > `invalid_id` > `schema`.
     - Returns `(error_class, parsed_row, diagnostic_hint)` so a single retry appends the **exact concrete reason** (e.g., `reason exceeds 200 chars` or `look_around expects {} or {"yaw_deg": scalar}, not range list or refresh`) without altering the `error_class` telemetry taxonomy.
   - Logs per-turn protocol telemetry: `prompt_sha256`, `first_attempt_valid`, `first_attempt_error_class`, `retry_attempted`, `retry_recovered`, `verification_chain`, `deadline_missed`.
2. **Strictly Decoupled Backends**:
   - `CloudVLMAdapter`: reads API key exclusively from environment variable (never hardcoded); supports OpenAI-compatible HTTP endpoint via lazy stdlib `urllib.request` import.
   - `LocalMiniVLMAdapter`: zero network imports, zero cloud/API-key references; communicates via an injected local callable/IPC client. Importing `vlm_planner` or `LocalMiniVLMAdapter` MUST succeed cleanly with no API key env vars set.

### 3.9 `agent.py`
- `NavigationAgent(config, robot, perception, vlm=None, telemetry_path=None)` supporting all 4 modes:
  - `scripted`: executes a supplied list of waypoints/hubs (zero VLM, for pure SLAM stress testing);
  - `frontier`: chooses top feasible frontier/relay/backtrack autonomously (zero VLM);
  - `cloud_vlm`: runs unified VLM planner with `CloudVLMAdapter` + YOLO/SAM perception;
  - `local_vlm`: runs unified VLM planner with `LocalMiniVLMAdapter` + local perception.
- Clean state machine: observe (light `0.75 s` stop for exploration, full `2.0 s` stop for confirm/arrival/recovery/exit) -> plan -> P2 adjudicate -> execute -> update memory/telemetry -> clean `2.0 s` stop on exit.
- Non-blocking structured JSONL telemetry (never writes raw base64 images into trace logs).

### 3.10 `adapters.py`
- **`MockSimAdapter`**: Realistic deterministic 2D indoor multi-room gridworld (2 rooms + doorway + corridor + target object) with:
  - `100 Hz` IMU + `20 Hz` visual odometry with realistic post-braking settling lag;
  - Injectable loop-closure jumps (both valid `0.48 m` and false `2.4 m`), VO-IMU transient vs persistent faults, and mock perception/VLM responses.
- **`Ros2HostAdapterSkeleton`**: Clean, well-documented skeleton class showing the exact methods, ROS 2 topics (`/odom`, `/imu/data`, `/rtab_grid`, `/mapData`, `/cmd_vel`, Nav2 `NavigateToPose`), and GPU-headroom settle rule (after local model warmup/plan inference, allow up to `6 s` cooldown when `free >= 14 GiB` and only owned worker PIDs are on GPU before enforcing 3 consecutive `util <= 30%` samples) so the host integration engineer can connect it to the live stack cleanly.

---

## 4. Mandatory Automated Verification

Write a fast, deterministic test suite under `tests/` (`python -m pytest` or `python -m unittest discover -s tests`) covering every critical contract:
1. **Stop-tier separation**: Post-braking timeline (`0.2 s` braking -> `0.80 s` stationary while `2.0 s` window still has braking history): `0.75 s` light observation commits and passes pre-dispatch check with `light_epoch` unchanged; hard revocations (`hold` ABA toggle, nonzero command/RPM, gyro spike, `0.75 s` breach) revoke both tiers; `2.0 s` full observation rejects until full `2.0 s` window clears.
2. **VO-IMU conflict persistence**: `1–3` transient post-braking disagreement ticks do NOT latch conflict or abort; sustained disagreement (`>= 5` ticks / `>= 0.5 s`) latches conflict, triggers bounded recovery, and clears automatically after `vo_imu_reagree_frames` agreeing frames.
3. **Node-anchored resilience**: Moving a SLAM graph node by `0.48 m / 5 deg` transparently updates active Nav2 goals and semantic objects with zero `GOAL_INVALID_AFTER_MAP_UPDATE`; two-tier loop guard accepts a valid `0.48 m` closure and rejects a `2.4 m` false loop.
4. **Protocol & fairness**: Arbitrary key ordering accepted; duplicate keys rejected; `105`-char reason accepted; `205`-char reason rejected with specific retry hint; `look_around` with range list or `"refresh": true` rejected with specific retry hint and recovered on retry; strict precedence `masked_skill_selected > wrong_namespace > invalid_id`; identical `prompt_sha256` across Cloud and Local paths; cold-import test confirming `LocalMiniVLMAdapter` has zero cloud/API-key dependency.
5. **Exploration ablations & deadlock**: All 4 ablation switches toggle behavior deterministically; doorway `frontiers == []` + `spin_limited == True` falls back cleanly to `back_1` or trail-only `clearance_retreat`.
6. **End-to-end closed-loop mock missions**: Run complete missions in all 4 modes (`scripted`, `frontier`, `cloud_vlm`, `local_vlm`), verifying `cloud_vlm` and `local_vlm` complete full `candidate -> dual-view inspect -> confirmed -> approach -> 2.0 s full stop -> finish_mission` (`SUCCESS`) with clean shutdown stop proof.

---

## 5. Deliverables

1. **`v16.zip`**: Clean archive containing `v16/` (strictly the 10 core `.py` modules + `__init__.py`), `tests/`, `README.md`, and `pyproject.toml` (exclude `__pycache__`, `.pyc`, logs, and temporary files).
2. **Verification summary**: Exact file list, file count, SHA-256 of `v16.zip`, and actual test execution results run from a clean extract of `v16.zip`.
