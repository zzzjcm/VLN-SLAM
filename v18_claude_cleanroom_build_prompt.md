# Clean-Room Build Brief: `v18` Three-Level Decoupled Continuous Indoor VLN Stack (Drop-In & Plug-and-Play)

Attached is `v18_host_interface_pack_sanitized.zip`, which exports our verified host runtime interface contract (`HOST_INTERFACE_CONTRACT.md`), pure-Python data & protocol definitions (`contracts_reference.py`), sanitized host-bridge reference modules (`sanitized_host_bridge/`), and real anonymized payload schemas (`sample_payloads.json`).

Your task is to design and build a **clean-room, production-ready replacement package named `v18`** that drops directly onto this host runtime with **zero manual rewiring** and replaces our old synchronous stop–prove–think–move loop with a **fast, non-deadlocking, 3-level decoupled continuous navigation architecture**.

Do not port over legacy complexity blindly. Every mechanism in `v18` must earn its keep under two strict engineering goals:
1. **End-to-end completion speed and reliability** on a real-time UE4 + PhysX physics simulator and ROS 2 Humble + RTAB-Map + Nav2 stack (without changing the underlying hardware/sensor constraints);
2. **Sim-to-real hardware safety and publication rigor** for a front-only RGB-D non-reversing mobile robot.

---

## 0. Hardware, Simulator, & Deliverable Constraints (Non-Negotiable)

- **Robot & Sensors**:
  - `0.50 m x 0.45 m` rectangular differential-drive 4-wheel rover (`5.5 cm` wheel radius).
  - **Single forward-facing `110°` RGB-D camera (`640 x 480 @ 20 Hz`) + `100 Hz` IMU**.
  - **NO 360° LiDAR, NO rear depth/bumper sensors, NO ground-truth pose or floorplan** given to navigation, mapping, or planning.
- **SLAM Already Solved (Preserve Contract)**:
  - High-compute Frame-to-Map RTAB-Map (`0.48–1.65 cm` ATE RMSE, `70 ms` median pose age, `0` false loops with strict `0.20 / 40 / 1.0` loop gates). Preserve the SLAM parameter preflight contract verbatim.
- **Preserved Host Low-Level Assets**:
  - Preserve compatibility with the host's DDS metadata-preserving twist receiver (publisher GID, source timestamp, `FollowPath` goal handle, `lease_gen`), the non-negative mean wheel-RPM converter, the perception (`YOLO + SAM`-style) worker client, and both Cloud VLM and Air-gapped Local Mini-VLM worker clients.
- **Deliverable**:
  - Complete self-contained `v18` codebase (`v18/` pure-Python+NumPy core + minimal updated `host_bridge/` matching `HOST_INTERFACE_CONTRACT.md` verbatim + `run_v18_frontier.py`, `run_v18_cloud.py`, `run_v18_local.py` + `pyproject.toml` + `host_config.template.json` + deterministic multi-room offline test suite) packaged cleanly as `v18_ready.zip` so the deployment engineer fills `host_config.json` and runs immediately.

---

## 1. Core Architectural Shift: From Stop–Prove–Think–Move to 3-Level Decoupled Continuous Execution

Adopt the proven three-level decoupling pattern (high-level event-driven VLM -> mid-level continuous frontier/subgoal planner + fast detector -> low-level single-authority base controller), strictly adapted to our **front-only `110°` RGB-D + non-reversing differential-drive** kinematics:

### Level 3 — High-Level "Slow Brain" (Event-Driven, Zero-Shot Asynchronous VLM)
- **Never sit inside the control loop; never stop the robot every `2 m` to think.**
- **Unified Support for BOTH Object-Goal Tasks AND Multi-Step Natural-Language Route Instructions** (e.g., *"exit the door, turn right, go straight to the dining table, then keep going"*):
  1. **Mission-Start Subgoal Decomposer**: At mission start (1 VLM call), parse the user instruction into an ordered `SubgoalQueue` with typed primitives (`exit_door`, `turn_direction(left|right|around)`, `go_straight_to(landmark_or_junction)`, `enter_room(label)`, `find_object(label)`), an active pointer, and explicit completion predicates. For simple single-object queries, emit `[find_object(label)]`.
  2. **Strategic-Event-Only Invocation (Asynchronous While Moving)**:
     - Call the VLM **only** on discrete high-value events: (a) initial decomposition; (b) strategic frontier/branch/room selection when entering a new room, reaching a multi-way junction, or finishing a `3–5 m` frontier horizon (run asynchronously while the robot keeps driving, preempting the active Nav2 goal smoothly if a higher-priority branch is chosen); and (c) close-range semantic verification once the robot has driven up to a detected candidate.
     - Maintain **bit-identical prompt construction (`prompt_sha256`)** across Cloud VLM and Air-gapped Local Mini-VLM backends, with typed schema repair/retry bounded cleanly so a transient parse error falls back gracefully to geometric frontier exploration rather than halting.

### Level 2 — Mid-Level Continuous Planner + "Fast Eye"
- **Fast Eye (Continuous In-Motion Perception, Zero Inter-Turn Settle)**:
  - Run lightweight open-vocabulary object detection (`PerceptionAdapter`) at `2–5 Hz` on **pose-synchronized RGB-D frames captured while driving** (using latest timestamp-matched VO pose, NO inter-turn `light settle`).
  - Project detections into node-anchored 3D `SemanticMemory` (`0.50 m` association radius, `>= 0.65` far-view confidence).
  - As soon as a target or active subgoal landmark candidate appears (`CANDIDATE_FOUND`), immediately preempt exploration and dispatch an approach/inspection goal—never drive past a visible target without reacting.
  - On arrival in front of a candidate (`1.0–1.5 m`, facing target), perform a single `2.0 s` `full` standstill proof and close-range VLM/detector dual-view confirmation: if confirmed, satisfy the current subgoal (`finish_mission` if final subgoal, or advance pointer cleanly without stalling); if rejected, `dismiss_object` and immediately resume exploration.
- **Subgoal-Guided Long-Horizon Frontier Explorer**:
  - Extract reachable frontiers from RTAB-Map occupancy grid with `3.0–5.0 m` hop targets (instead of short `1–2 m` micro-hops).
  - Filter/score frontiers according to the active `SubgoalQueue` item:
    - `exit_door`: doorway/corridor frontiers leading outside the current room cluster (marked done via geometric clearance `0.6–0.8 m` past the threshold);
    - `turn_direction` (`left`/`right`): do **NOT** execute blind open-loop 90° turns; first rotate in place only if the target lateral sector is still unmapped in the `110°` FOV, then select reachable corridors/frontiers inside the `+90° ± 45°` (left) or `-90° ± 45°` (right) sector and commit once aligned;
    - `go_straight_to`: bias frontier selection to the forward `±30°` cone while topology monitors corridor dead-ends/junctions and Fast Eye watches for the landmark;
    - `find_object`: combine semantic VLM room/frontier preference with geometric unexplored coverage.
  - **On-Demand Scan Only**: trigger a targeted `look_around` scan only when entering a newly uncovered room with large lateral blind unknown area or when a required turn sector is unmapped—never pause to spin unnecessarily down straight hallways.
  - **Same-Lease Continuous Goal Preemption**: update/preempt `FollowPath` goals seamlessly within the same `lease_gen` as frontiers evolve or the async VLM returns a better goal. Require terminal `FollowPath` confirmation only when `lease_gen` changes, after a hold, or when switching between Nav2 and direct-twist recovery.

### Level 1 — Low-Level Single-Authority Base Autonomy + 3-Step Non-Deadlocking Escape
- **Single Geometric Authority**:
  - Eliminate competing inflated occupancy/footprint clearance models during normal navigation. **Nav2 `local_costmap` + `RegulatedPurePursuitController`** is the sole owner of forward path tracking and obstacle avoidance:
    - `allow_reversing: false`
    - `use_rotate_to_heading: true` (turn to face path direction before accelerating so the front `110°` camera clears blind spots naturally)
    - Unified local inflation radius + `footprint_clearing_enabled: true` + `costmap_update_timeout: 0.60 s`
    - Configurable speed profile defaulting to **`0.22 m/s` cruise linear velocity and `0.50 rad/s` angular velocity** (cleanly sweepable via config across `0.10–0.30 m/s` and `0.35–0.60 rad/s` for ablation/ATE testing).
- **3-Step Non-Deadlocking Close-Obstacle Escape (Replaces the Old P3 Infinite Loop)**:
  When Nav2 aborts (`collision ahead` / stuck near furniture) or fails to make progress:
  1. **Step 1 — In-Place Open-Sector Rotation + Timed Frontier Blacklist (Zero Reversing)**:
     - Inspect the local map/depth around the robot for the widest front-visible free sector that passes `swept_arc_clear`; rotate toward that open sector (`0` negative linear velocity) and **blacklist only the failed frontier ID/region with a `60 s` TTL** (never ban an entire skill at a 0.5 m grid cell). Immediately yield back to the mid/high-level planner to pick a reachable frontier (e.g., an adjacent open doorway).
  2. **Step 2 — Direction-Aware Trail-Only `clearance_retreat` (Only When Rotation Is Blocked)**:
     - If in-place rotation is blocked on all sides, execute a bounded node-anchored `clearance_retreat` strictly along the verified approach trail (`0.15–0.25 m` per escape; hard caps **`0.35 m` per episode / `0.70 m` mission total**), after a brief zero-velocity settle (`<= 0.25 s` command-zero + IMU settle, NOT a `2.0 s` full proof).
     - **Direction-Aware `host_motion_guard`**: For `v < 0`, NEVER apply the forward-padded (`5.5 cm`) `in_footprint` veto that previously killed retreats at `4 mm` whenever the robot started inside an obstacle's inflation zone. Instead, verify: (a) depth scan freshness (`<= 0.50–0.60 s` aligned with Nav2), (b) node-anchored trail corridor validity (`<= 3` lateral drift steps), (c) **unpadded** physical body clearance (`0.50 x 0.45 m`), and (d) strictly non-decreasing minimum distance to the front obstacle points (`d_next >= d_now - eps`) so moving backward away from a front chair is always permitted.
  3. **Step 3 — Mandatory Progress Accounting & No Consecutive Fallback Loops**:
     - Track `net_displacement_m` per recovery attempt.
     - **Hard Invariant**: Level 1/fallback MUST NEVER execute two consecutive recovery steps without returning control to Level 2/Level 3 to re-evaluate frontiers or ask the VLM. After `N` (configurable, e.g., `3`) consecutive zero-progress (`< 0.05 m`) recoveries at the same location, blacklist the local neighborhood and abort cleanly with an explicit reason (`local_stuck_exhausted`) instead of looping until `max_turns` expires.

---

## 2. Explicit Keep vs. Delete Mandate (No Legacy Bloat)

| Component | Decision in `v18` | Exact Rule |
|---|---|---|
| Zero collisions & `0` commanded reverse (`mean wheel RPM >= 0` in drive/turn) | **KEEP** | Preserve `allow_reversing: false`, DDS receiver checks, and wheel-RPM converter invariant. |
| `2.0 s` `full` stop proof (`StopProof`) | **KEEP (Scoped)** | Require **ONLY** for close-range target verification and mission shutdown (verified by commanded zero-RPM + 100 Hz IMU + 20 Hz VO). |
| Raw wheel tachometer in stop proofs | **DELETE** | Log tachometer as telemetry only; never let frozen physics contact residuals veto stillness. |
| Inter-turn `light settle` (`0.5–0.75 s`) | **DELETE** | Capture RGB-D continuously in motion using pose-synchronized timestamps. |
| Synchronous per-turn VLM wait | **DELETE** | VLM runs async on strategic events; robot keeps driving during inference. |
| Rigid `map_batch` / `graph_revision` pre-dispatch rejection & tight drift gates | **DELETE** | Let Nav2 replan on live TF; only re-anchor an active goal on loop-closure jumps `>= 0.10 m`. |
| Per-cell `_avoid` skill bans | **DELETE** | Replace with `60 s` timed frontier blacklisting so `back_1` / `relay` / doors never vanish. |
| `0.30 s` hardcoded direct-twist depth cap (`host_config`) | **DELETE / FIX** | Align to `0.50–0.60 s` matching `costmap_update_timeout`. |
| Cumulative `0.10 mm` physics tire-recoil stop-line | **DELETE** | Log physical recoil metrics for diagnostics only; never halt batches or fail runs on sub-cm tire elasticity. |
| Per-inference `<= 30%` GPU utilization gate | **DELETE** | Check GPU VRAM floor (`>= 14 GiB` free, owned PID check) at startup/settle only. |
| High-compute SLAM + `0.20 / 40 / 1.0` loop gates + SHA-256 build/evidence manifests | **KEEP** | Preserve verbatim. |

---

## 3. Exact Host Wiring & Compatibility Checklist

Inside `v18_host_interface_pack_sanitized.zip`, inspect `HOST_INTERFACE_CONTRACT.md`, `contracts_reference.py`, `sanitized_host_bridge/`, and `sample_payloads.json`, and guarantee:
1. All ROS 2 topic names, message schemas, TF frame conventions, Perception worker calls, VLM worker calls, and `host_config.template.json` keys match the attached contract verbatim so existing host scripts and infrastructure work out of the box.
2. Any host-bridge changes required by `v18` (same-lease `FollowPath` preemption, pose-synchronized non-blocking `latest_rgbd_with_pose()`, direction-aware `direct_twist`, relaxed `0.50–0.60 s` depth cap, and speed-configurable Nav2 overrides) are cleanly implemented inside the delivered `host_bridge/` modules with full unit tests—never left as TODOs for the deployment engineer.
3. Preserve compatible CLI entrypoints (`run_v18_frontier.py`, `run_v18_cloud.py`, `run_v18_local.py`) and clean exit (`navigation_result.json` + `v18_trace.jsonl` including `success`, `spl`-ready path length, `sim_time_s`, `wall_s`, `turns`, `collisions`, `commanded_reverse_count`, `model_calls`, `raw_ate_rmse_m`, `stop_confirmed`, and `termination_reason`).

---

## 4. Mandatory Offline Verification Suite (Pure-Python + `MockSimAdapter`)

Deliver a fast, deterministic `pytest`/`unittest` suite (extending `MockSimAdapter` in `v18/mock_sim.py` to support continuous async stepping, same-lease goal preemption, pose-synced in-motion frame capture, and simulated close-furniture contact traps) proving all 5 verification groups:
1. **Continuous Multi-Room ObjectNav (`>= 20 m`)**: Completes without inter-turn `light settle`, overlaps async VLM calls with active Nav2 motion, preempts goals within the same `lease_gen`, and interrupts exploration mid-drive when Fast Eye spots the target.
2. **Decoy Rejection & True Target Confirmation**: Rejects a visually similar decoy after `2.0 s` close inspection (`dismiss_object`), resumes exploration cleanly, and confirms the true object under `2.0 s` full stop + clean shutdown proof.
3. **Multi-Step Route Instruction Execution**: Parses `"exit the door, turn right, go straight to the dining table, then find the target box"` into `SubgoalQueue`, executes each stage via sector-filtered frontiers + topology/Fast-Eye completion predicates without stopping between steps.
4. **Close-Furniture Deadlock Regression (Exact Reproduction of Prior 150x Failure)**:
   - Scenario A (Open sector available): Robot starts grazing a chair's inflated costmap with an open doorway to the right -> Step 1 rotates toward the open sector, blacklists the blocked frontier, and exits smoothly with **`0` reverse commands**.
   - Scenario B (Rotation blocked on all sides): Robot requires `clearance_retreat` while front depth points sit inside the `5.5 cm` padded inflation margin -> direction-aware guard allows retreat along the verified trail (`>= 0.15 m`, NOT killed at `4 mm`), then yields back to frontier/VLM selection.
   - Scenario C (Hopeless box-in): Guarantees at most `N` zero-progress recoveries with zero infinite loops and zero VLM starvation.
5. **Invariants & Regression Guardrails**:
   - `0` negative mean wheel-RPM commands across all normal forward/turn motions;
   - Strict `0.35 m / 0.70 m` retreat caps enforced;
   - Loop-closure jump `>= 0.10 m` re-anchors active goal cleanly;
   - Bit-identical `prompt_sha256` across Cloud and Local VLM paths;
   - `host_config` validation passes on both POSIX and Windows paths.

---

## 5. Strict Architecture Discipline, Minimal File Budget, & Output Structure

### Hard File-Count & Size Budget (Eliminate Fragmentation)
Keep the codebase small, flat, and trivially inspectable. Do NOT recreate a sprawling multi-layer file hierarchy:
- **`v18/` core**: **strictly 6 Python modules (+ `__init__.py`), target `<= 2,000` total non-test lines**:
  1. `v18/types.py` — `V18Config`, pure dataclasses, and host `Protocol`s;
  2. `v18/world.py` — occupancy grid, directional/sector-filtered long-horizon frontier extractor with timed blacklist, and node-anchored 3D `SemanticMemory`;
  3. `v18/planner.py` — mission-start `SubgoalQueue` decomposer + async event-driven VLM planner + bit-identical prompt/schema handling;
  4. `v18/controller.py` — same-lease Nav2 goal preemption, 3-step non-deadlocking escape (open-sector rotation -> direction-aware trail retreat -> progress-tracked escalation), `2.0 s` confirm/shutdown stop proof, zero-reverse & lease invariants;
  5. `v18/agent.py` — clean top-level 3-level orchestrator combining Fast-Eye continuous perception, Mid-Level subgoal/frontier progression, and Async Slow-Brain events;
  6. `v18/mock_sim.py` — deterministic multi-room simulator adapter for offline regression tests.
- **`host_bridge/`**: **strictly `<= 8` Python files total** (aggressively consolidate thin glue instead of scattering 15+ tiny files; e.g., `config.py`, `ros_host.py`, `workers.py`, `launch.py`, unified `run_v18.py --mode frontier|cloud|local`, plus only the minimal thin CLI entry shims explicitly marked as externally required in `HOST_INTERFACE_CONTRACT.md`).
- **`tests/`**: **3–4 focused test files max**, running the entire suite in `< 5 s`.

### Architectural Cleanliness Rules (Non-Negotiable)
- **Strict 3-layer separation**: Event-driven VLM (`planner.py`) -> Continuous Planner & Fast Eye (`world.py`, `agent.py`) -> Single-Authority Nav2 + Minimal Escape (`controller.py`).
- **Single source of truth**: one geometry owner (Nav2 `local_costmap`), one spatial/semantic world owner (`v18/world.py`), and one motion-lease owner (`lease_gen`).
- **Flat, readable control flow**: every live behavior must be directly traceable from `v18/agent.py` in `<= 2` hops.
- **Zero bloat**: zero wrapper-on-wrapper indirection, zero hidden background state machines, zero speculative abstractions or unused config flags.

### Deliverable Package
Deliver `v18_ready.zip` containing `v18/`, `host_bridge/`, `tests/`, `pyproject.toml`, `host_config.template.json`, and `DEPLOY_AND_CONTRACT_REPORT.md` (explicitly reporting total Python file count and non-test LOC per directory, every `host_bridge/` diff vs. the attached sanitized pack, the exact test command + observed pass counts, and how to run a speed sweep `0.15 -> 0.22 -> 0.30 m/s`).
