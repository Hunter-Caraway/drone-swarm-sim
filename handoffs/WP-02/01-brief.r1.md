# H1 Task Brief — WP-02 `swarm_interfaces` — **r1 (supersedes r0)**

- **From:** Opus → **To:** Claude Sonnet 5.5, effort medium · **Branch:** `wp/02-interfaces` / existing `t3/implement-wp-02` worktree
- **Why r1:** doc 01 v0.2 §10 replaces the v0.1 interface table. Implement against **v0.2 §10**, not v0.1. Read r0 for scope/process; apply these deltas.

## Deltas
1. **`Meta.msg`** (embedded where doc 01 §10 says "Meta"): `schema_version`, `vehicle_id`, `mission_id`, `frame_id`, `measurement_time`, `publication_time`, `sequence`, `valid_until`, `provenance` (string[] source ids), `quality` (float + reason codes), `authority_term`. Measurement, publication, and validity times are separate fields.
2. **New interfaces:**
   - `ContingencyPlan`, `EvidenceUpdate`, `LeaderAdmissibleSpace` (replaces `LeaderSafeEnvelope`), `LocalizationState` (replaces `GpsConfidence`)
   - `OperatorRequest` / `OperatorAck` (replace `OperatorCommand`; add `APPOINT_LEADER`)
   - `VoteRequest`, `VoteReply`, `LeaseRenew`
3. **Enums:**
   - Localization `NOMINAL/DEGRADED/UNRELIABLE/RECOVERING`, with reason codes `GNSS_ABSENT, GNSS_NOISY, GNSS_INCONSISTENT, ODOM_STALE, ESTIMATOR_RESET, COVARIANCE_HIGH`.
   - Link-loss SM `EXPLORE, LINK_SUSPECT, L1_LOCAL_MAP_RECONNECT, L2_RENDEZVOUS, L3_RETURN_TO_VERIFIED_SAFE_AREA, RECOVERED_ESCORT, CONTINGENCY_FAILED`.
   - Phases `TAKEOFF, MISSION, ROLE_TRANSITION, RECOVERY, LANDING`.
   - Evidence categories `LIDAR_SCOUT, THERMAL_SCOUT, LEADER_DISTANT`.
   - Task types per §10.
   - Safety actions incl. `HOLD_FAILED`.
   - Control modes `AUTO, MANUAL_LEADER`. Document in the README that `MANUAL_LEADER` is an application mode, not PX4 Manual.
4. **`NavigateTo`** result includes `INFEASIBLE`. The action is owned by `swarm_planner`, not the adapter; note this in the README.
5. **`SwarmState`** adds `lease_expiry` and `membership[]`.

## Acceptance criteria (r1)
AC1 build/test · AC2 Py/C++ import/compile · AC3 vocabulary check (allow-list unchanged from r0) · AC4 enums and message set match doc 01 v0.2 §10 (a test lists the expected interface names and fails on a mismatch).
