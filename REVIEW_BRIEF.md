# v14 code review brief

Please propose two targeted fixes against the full v14 checkout and provide a regression test for each. The exported code preserves both issues for inspection. The archive contains the 34 Python files changed or added in v14; the complete application, imported legacy modules, test fixtures, and evidence remain in the source checkout.

## Requested fixes

1. **Scene revalidation can reject a confirmed stop.** In `scene_context.py`, `SceneContext.check_scene()` starts at line 736. Line 750 passes `stationary_wall_s` to `validate_interval()` even when the v14 observer is active. A scene with a valid dual stop proof can therefore fail the legacy 0.5 s wall-time check. Bind the capture-time authority information to the scene and revalidate it against a consistent current bundle through the rolling observer path. Taking both readings at dispatch would miss an intervening revocation. Preserve the existing map pairing, scene expiry, and flag-off behavior. Test an unchanged epoch with a confirmed proof and zero legacy stationary time, then a changed epoch or lost proof before dispatch.
2. **Valid JSON objects can be rejected solely because of member order.** In `action_protocol.py`, `classify()` starts at line 76. Line 92 compares `list(row)` to an ordered list. Validate exact membership using `set(row) == {'skill', 'args', 'reason'}`, keeping the prompt's instruction to put `skill` first. Test a legal action serialized in a different order, and retain cases for missing, extra, and duplicate keys. Preserve typed-ID checks, reason limits, and the existing error precedence.

## Review-copy translations

Only two Python files contain translated text. In `instruction_planner.py`, the example instruction and its two checkpoint strings appear in English. In `semantic_slam_navigation.py`, the example default mission reads "Find the cardboard box and stop beside it." These substitutions are confined to this export. When applying patches to production, retain the original wording of the prompt example, checkpoint strings, and default mission. The two review fixes are independent of these translations.

## Feature flags

| Flag | Default | Scope |
|---|---:|---|
| `VLN_V14_OBSERVER` | 1 | Hold lease, stop epoch, rolling capture and commit, and conflict recovery |
| `VLN_V14_PROTOCOL` | 1 | Shared per-turn action prompt, typed mask, validation, retry, and deadline |
| `VLN_V14_ROTATION_MARGIN` | 1 | Covariance-derived margin for the commanded rotation arc |

Each flag accepts 0 or 1. Matrix vectors use the table's row order.

## Recorded offline regression

| Source checkout | Unit tests passed | Scripts passed | Failed | Skipped |
|---|---:|---:|---:|---:|
| v13 baseline | 269 | 45 | 0 | 7 |
| v14, each of eight flag combinations | 294 | 51 | 0 | 7 |

The eight combinations passed in the full Windows checkout. All 52 original test and check scripts retained their baseline outcomes. These results predate the two proposed fixes. Packaging verification checks the exported text, Python syntax, and archive contents.

## Files in scope

### Modified (19)

- `decision_gateway.py`
- `deepseek_client.py`
- `deepseek_semantic_observer.py`
- `exploration_navigation.py`
- `inertial_stop_evidence.py`
- `instruction_planner.py`
- `local_mini_client.py`
- `mission_executor.py`
- `motion_gate.py`
- `nav_modules.py`
- `nav_skills.py`
- `recovery_sweep.py`
- `scene_context.py`
- `semantic_memory.py`
- `semantic_observation_v3.py`
- `semantic_slam_navigation.py`
- `semantic_worker_v3.py`
- `visual_navigation.py`
- `visual_stop_evidence.py`

### Added (15)

- `action_protocol.py`
- `conflict_recovery.py`
- `observer_authority.py`
- `rolling_observation.py`
- `rotation_policy.py`
- `strict_response.py`
- `test_v14_authority.py`
- `test_v14_conflict_rotation.py`
- `test_v14_flags.py`
- `test_v14_observer_integration.py`
- `test_v14_protocol.py`
- `test_v14_rolling.py`
- `v14_constants.py`
- `tools/v14_history_hash.py`
- `tools/v14_matrix.py`

## Constants relevant to review

| Contract | Constants and units |
|---|---|
| Single-step odometry reset | `POSE_JUMP_TRANS_M=0.10`, `POSE_JUMP_YAW_RAD=0.15` |
| Hold lease, wall seconds | `HEARTBEAT_WALL_S=0.5`, `HOLD_DEADMAN_WALL_S=5.0`, `HOLD_ABSOLUTE_CAP_WALL_S=120.0` |
| Capture prerequisites, wall seconds | `PROOF_WAIT_WALL_S=15.0`, `MAP_STABLE_WAIT_WALL_S=15.0` |
| Freshness | `FRESH_SIM_AGE_S=0.20`, `FRAME_PERIOD_SIM_S=0.05` initially, `MIN_RTF=0.2`, `FRESH_PERIODS=3`, `FRESH_WALL_RANGE=(0.30,0.80)` s |
| Frame wait | `FRESH_FRAME_WAIT_FRAMES=8`, `CAPTURE_WALL_RANGE=(1.2,4.0)` s |
| Commit wait | `COMMIT_WAIT_FRAMES=4`, `COMMIT_WALL_RANGE=(0.6,2.0)` s |
| Retry and agreement | `REOBSERVE_MAX_CONSECUTIVE=3`, `VO_IMU_REAGREE_FRAMES=10`, `CONFLICT_REAGREE_TIMEOUT_SIM_S=10.0` |
| Recovery | `RECOVERY_MAX_PER_CONFLICT_EPISODE=1`, `RECOVERY_MAX_PER_MISSION=3`, `RETREAT_PER_ACTION_M=0.35`, `RETREAT_CUMULATIVE_CAP_M=0.70` |
| Rotation | `ROT_MARGIN_BASE_M=0.04`, `ROT_K_NOMINAL=1`, `ROT_K_RECOVERY=2`, `ROT_MARGIN_RECOVERY_MIN_M=0.08`, `SIGMA_POS_CAP_M=0.05`, `ROT_MARGIN_FALLBACK_M=0.08` |
| Action protocol | `SIDE_AHEAD_DEG=15`, `ACTION_TOKENS=384`, `TURN_SIM_S=15`, `TURN_WALL_S=45`. One model-error retry. Reason limited to 25 words and 100 characters. |
| Graph delivery | `GRAPH_QUEUE_LIMIT=32` messages |
| Existing stop thresholds | 0.75 s light and 2.0 s full proof. Planar speed below 0.01 m/s, position extent at most 0.03 m, fitted visual yaw rate at most 0.025 rad/s and yaw extent at most 0.05 rad with IMU confirmation. Gyro norm at most 0.005 rad/s, integrated yaw at most 0.005 rad, gyro bias drift at most 0.003 rad/s, acceleration extent at most 0.1 m/s^2. |
| Existing object thresholds | Cloud box confidence 0.65, association radius 0.5 m, independent views separated by more than 0.05 m or 0.04 rad. |

The capture and commit formulas, motion authority boundaries, and telemetry definitions are in [the English specification](V14_SPEC_EN.md).
