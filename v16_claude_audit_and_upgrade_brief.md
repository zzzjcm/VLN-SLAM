# Full-Stack Audit & Plug-and-Play Upgrade Brief (`v16` + `host_bridge`)

Attached is the sanitized archive (`v16_full_sanitized_en.zip`) containing both the `v16/` core package (10 modules + `__init__.py`) and the newly written `host_bridge/` integration layer (14 files) that connects `v16` to our live simulator, ROS 2 Humble, RTAB-Map, Nav2, and perception/VLM workers, along with all offline tests (`91` core tests + `13` host-bridge contract tests).

This archive has already executed its first live closed-loop smoke trial on the target simulator host. Your task is to:
1. **Audit the entire vertical stack (`v16/` + `host_bridge/`)** end-to-end to find every wiring mismatch, timing/sensor edge case, and robustness gap;
2. **Fix the confirmed live blocker and all cross-layer vulnerabilities** listed below without weakening any safety invariant;
3. **Make `host_bridge/` genuinely plug-and-play ("fill-in-the-blank config")**, extracting all host-specific paths, endpoints, topic names, disk roots, and task definitions into one clean, schema-validated config template so the deployment engineer only fills in host configuration values and runs.

---

## 1. Live Trial Results & Confirmed Current Blocker

In our first live smoke trial of `v16` + `host_bridge` (Cloud VLM mode, single-object open search, `600 s` sim budget):
- **What worked cleanly**:
  - `2/2` VLM decisions valid on first attempt (`0` schema errors, `0` retries).
  - `2/2` Nav2 exploration goals reached cleanly.
  - Planar localization ATE RMSE: `0.48 cm` (`0` dropped frames, `RTF = 0.460`).
  - `1` brief VO/IMU transient was properly ignored without latching (`conflict_transients = 1`, `conflict_latches = 0`, `soft_pause_episodes = 0`, `fault = null`).
  - Process cleanup verified `0` leaked processes.
- **Confirmed Blocker (`STOP_UNPROVEN` after Turn 2)**:
  - After Turn 2 completed at `t = 50.17 s`, the drive command remained `(0.0, 0.0)` for the remaining **`577.9 s`** of simulation time (`11,553` consecutive samples), and the robot was physically motionless.
  - However, `host_bridge/robot.py:wheel_rpm()` reads the simulator's raw physical wheel tachometer (`ActualRpm`), which **freezes on a small physics contact residual `[-0.94, -0.12, -0.27, +1.18] RPM`** identically across all `11,553` samples whenever zero torque / hold is applied.
  - Because `v16/safety_gate.py:ingest_rpm()` checks `abs(r) > rpm_zero_eps` (`0.5 RPM`), the frozen `1.18 RPM` reading triggered **`11,571` consecutive `nonzero_rpm` revocations** across `578 s`, preventing both the `0.75 s` light stop proof and the `2.0 s` shutdown stop proof until the `600 s` budget expired.
- **Required Fix (Zero Safety Weakening)**:
  - Cleanly distinguish **commanded actuator zero-drive verification** (motor/actuator commanded RPM must be `0.0` for zero-drive hold; any nonzero command immediately revokes both stop tiers) from **raw wheel tachometer telemetry** (keep logging raw tachometer readings for diagnostics, and do not let a simulator-frozen sub-2-RPM contact residual veto a standstill already proven by `100 Hz` IMU + `20 Hz` visual odometry).
  - Verify whether real-robot wheel encoders could have small zero-offset noise as well, and ensure the contract between `RobotAdapter.wheel_rpm()` and `SafetyGate` is unambiguous, documented, and unit-tested.

---

## 2. Historical & Cross-Layer Live Failure Modes to Audit & Harden

In prior 6-run live trials on the exact same simulator, SLAM, Nav2, and perception stack (using the validated high-compute Frame-to-Map RTAB-Map + strict anti-false-loop gates, which achieved **`159/159` ground-truth-verified loop closures with `0` false loops**, `0.97–3.48 cm` odom RMSE, `1.58 cm` max map jump over `21 m`, and `22.81 cm -> 0.76 cm` error recovery over `30.3 m`), we observed the following concrete failure modes. Audit BOTH `v16/` and `host_bridge/` against every single one of them:

1. **Brief VO Tracking Loss Emitting Invalid Quaternions (`INVALID_ODOM_QUATERNION`)**:
   - During a `30.31 m` run, bundle adjustment temporarily dropped visual inliers to `6–12` (below `20`) for up to `8` consecutive frames, causing `/odom` to emit non-finite or zero-norm quaternions.
   - Audit `host_bridge/collector.py` and `host_bridge/robot.py`: ensure invalid/NaN/zero-norm quaternions or poses are cleanly filtered into a bounded odometry dropout so `v16`'s `SoftPause` (`<= 12 s`) bridges short VO losses instead of crashing or aborting with `STOP_UNPROVEN`.
2. **RGB-D Frontend Frame Skips / Depth-Layer Staleness (`depth layer source stale`)**:
   - In a prior `11.50 m` run, `25` RGB-D frames were skipped by the frontend and triggered `STOP_UNPROVEN` via stale depth-layer source checks.
   - Audit `host_bridge/collector.py`, `host_bridge/robot.py`, and `host_bridge/live_support.py`: verify how RGB/depth timestamps, Nav2 depth observation layers, and synchronized observation frames handle brief frontend latency spikes (`P95 ~ 70–85 ms`) without falsely aborting healthy runs.
3. **Approach / Retreat Trail Errors (`OFF_APPROACH_TRAIL`)**:
   - In a prior `5.82 m / 16-turn` run, local recovery aborted with `OFF_APPROACH_TRAIL`.
   - Audit how `host_bridge` populates and updates the robot's traversed free trail for `v16/motion_arbiter.py`'s trail-only `clearance_retreat` (especially across turns, small odom jitter, and node-anchored map updates) so the robot never falsely declares itself off-trail when retreating safely along its own recent path.
4. **Local Mini-VLM Repeated `schema` Retries**:
   - In prior trials, the air-gapped Local Mini-VLM mode occasionally hit `4` consecutive `schema` retry failures (`NO_PROGRESS: schema`) on certain turns.
   - Audit `host_bridge/vlm.py` and `v16/vlm_planner.py`: verify exact prompt formatting, image passing, token limits (`max_new_tokens`), JSON fence stripping, and retry diagnostic hints across both Cloud VLM and Local Mini-VLM paths so neither backend suffers formatting/truncation bugs while preserving **bit-identical `prompt_sha256`** across both backends.
5. **Post-Warmup GPU Utilization Spike on Local Mode (`37–38% > 30%` with `35+ GiB` Free)**:
   - Immediately after Local Mini-VLM runs initial plan inference on a dedicated GPU (`35+ GiB` free, only owned worker PIDs on that GPU), NVIDIA's ~1 s rolling GPU utilization window briefly reads `37–38%` and fails a naive `util <= 30%` check.
   - Verify `host_bridge/launch.py` / `acceptance.py` properly enforces `GpuHeadroomSettle` (up to `6 s` cooldown when `free >= 14 GiB` and ONLY owned worker PIDs are present; strict immediate fail if `< 14 GiB` or any external PID is present).
6. **Perception Wiring (`YOLO + SAM2.1` Candidate Creation & Close-Range Confirmation)**:
   - Audit `host_bridge/perception.py` end-to-end against `v16/semantic_memory.py`: verify coordinate frames (`camera -> base_link -> map -> NodeAnchor`), `0.65` far-view confidence threshold, `0.50 m` spatial association, and `0.05 m / 0.04 rad` dual-view close-range inspection under `2.0 s` full stop proof — ensuring candidates are reliably created, inspected, confirmed, and turned into `can_finish = True` arrival receipts (no silent schema mismatch between perception worker payloads and `v16` dataclasses!).
7. **Paired Map/Graph Delivery & Runtime High-Compute SLAM Preflight**:
   - Audit `host_bridge/collector.py` and `robot.py` for how `/rtab_grid` and `/mapData` are paired into `OccupancyGrid` + `MapGraph` (including node poses, local scans if available, and `map_batch` increments), and verify `preflight_slam_params()` cleanly enforces the validated high-compute F2M + strict-gate parameters:
     - Frontend `rgbd_odometry`: `Odom/Strategy=0`, `Vis/CorType=0`, `Odom/GuessMotion=true`, `OdomF2M/MaxSize=3000`, `Vis/MaxFeatures=2000`, `Vis/MinInliers=20`.
     - Backend `rtabmap`: `Rtabmap/DetectionRate=2.0`, `Vis/MaxFeatures=2000`, `Mem/BinDataKept=true`, `RGBD/LoopClosureReextractFeatures=true`, `Optimizer/Iterations=50`, strict gates `Rtabmap/LoopThr=0.20`, `Vis/MinInliers=40`, `RGBD/OptimizeMaxError=1.0`.
8. **Stop-Tier Separation & `100 Hz` IMU / `20 Hz` VO Batch Draining**:
   - Audit `host_bridge/robot.py` and `collector.py` to confirm `latest_imu()` and `latest_visual_odom()` truly drain full batches without dropping ticks, timestamps are monotonic and aligned in simulation seconds, and `light_epoch` (`0.75 s`) vs `stop_epoch` (`2.0 s`) separation holds under live polling cadence.

---

## 3. Plug-and-Play Refactoring Requirement ("Fill-in-the-Blank Config")

Right now, environment-specific details (paths, mount roots, ROS environment scripts, model/worker paths, endpoint settings, task instruction strings, output directories) tend to leak across multiple `host_bridge/` files, making deployment error-prone.

Refactor `host_bridge/` so that deploying to any simulator host or real robot requires **editing ONLY ONE configuration file** (plus standard env vars for secrets):
1. Add **`host_bridge/host_config.py`** (typed dataclass loader + strict validator) and **`host_config.template.json`** at the repository root containing clearly documented placeholder fields for:
   - Runtime paths (`output_root`, `ros_setup_script`, `runtime_code_root`, `model_cache_root`, optional read-only mount list);
   - ROS 2 topics & frames (`rgb_topic`, `depth_topic`, `imu_topic`, `odom_topic`, `grid_topic`, `map_data_topic`, `cmd_vel_topic`, `nav2_action`, `base_frame`, `odom_frame`, `map_frame`);
   - GPU & resource policy (`min_free_mib: 14336`, `max_util_pct: 30`, `settle_cooldown_s: 6.0`, `shared_idle_max_used_mib: 2048`, `shared_idle_min_free_mib: 32768`);
   - Backend settings (Cloud VLM API base URL & model name — **API key read strictly from env var only, NEVER in JSON**; Local Mini-VLM bus/socket path & air-gapped network namespace flag);
   - Task presets (task ID, natural-language instruction, target hint, start pose ID, `mission_budget_s: 600.0`).
2. Add **`host_bridge/preflight.py`** (`python -m host_bridge.preflight --config host_config.json`) that validates the filled config, verifies no unresolved `<PLACEHOLDER>` values remain, checks secret isolation for local mode, and prints a concise ready/blocked checklist before any live launch.
3. Keep all 3 entrypoints (`run_v16_frontier.py`, `run_v16_cloud.py`, `run_v16_local.py`) accepting `--config <path>` and `--task <task_id>` cleanly.

---

## 4. Strict Guardrails

1. **Zero Safety Weakening**: Keep `0.50 x 0.45 m` footprint & swept-arc checks, `allow_reversing: false`, `2.0 s` full dual-evidence stop proof for confirmation/arrival/recovery/shutdown, trail-only `clearance_retreat` (max `0.70 m` cumulative cap), strict loop-closure gates (`0.20 / 40 / 1.0`), `14 GiB / 30%` GPU headroom floor, and strict air-gapped isolation for `local_vlm` (zero network imports, zero API key env var access).
2. **Keep `v16/` Clean & Compact**: Preserve the clean 10-module structure of `v16/` (pure Python + NumPy, zero `rclpy`/`cv2`/`torch`/network imports on `import v16`). Only modify `v16/` where your audit finds a genuine defect or contract improvement, and document every `v16/` change clearly.
3. **Zero Privacy / Zero Non-ASCII Leaks**: Keep the entire delivered package 100% English with generic placeholders in `host_config.template.json` (no real IPs, hostnames, absolute user paths, or secrets).

---

## 5. Mandatory Verification & Deliverables

1. **Offline Test Suite**:
   - Keep all `91` existing `v16` tests passing, AND expand `host_bridge` contract tests to deterministically reproduce and verify:
     - Frozen `ActualRpm` (`1.18 RPM` across `100+` ticks with zero drive command) does NOT block `0.75 s` light or `2.0 s` full stop proofs, while nonzero commanded RPM or real IMU/VO motion still revokes both tiers;
     - NaN / zero-norm `/odom` quaternions over `8` frames trigger clean `SoftPause` recovery instead of crashing;
     - Brief depth/RGB frame skips recover cleanly without premature `STOP_UNPROVEN`;
     - Trail-only `clearance_retreat` handles normal pose jitter and map updates without false `OFF_APPROACH_TRAIL`;
     - `PerceptionAdapter` candidate -> dual-view inspect -> confirmed -> `can_finish` payload round-trip;
     - `GpuHeadroomSettle` passes after `38% -> 0%` owned-worker cooldown and fails immediately on external PID or `< 14 GiB`;
     - `host_config.py` + `preflight.py` catch missing/placeholder fields and accept a valid filled config;
     - Cold-import isolation check confirming `local_vlm` loads zero network/cloud modules and needs no API key.
   - Run the complete suite from a clean extract of the final ZIP (verify compatibility with Python `3.10+` and NumPy `1.x / 2.x`).
2. **Deliverables**:
   - **`v16_ready.zip`**: Complete clean archive (`v16/`, `host_bridge/`, `tests/`, `host_config.template.json`, `README.md`, `pyproject.toml`, zero caches/logs), with exact SHA-256 and file count.
   - **`v16_audit_and_upgrade_report.md`**: Concise full-stack audit findings (distinguishing confirmed bugs fixed vs. non-blocking observations), exact list of changed/added files, actual test output from clean extract, and a 5-step quickstart showing exactly what the deployment engineer fills into `host_config.json` to launch.
