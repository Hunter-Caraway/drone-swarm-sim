# H2 Implementation Report — WP-10 Manual Leader takeover (operator gateway)

- **From:** Claude Sonnet 5.5 (implementation) → coordinator / tester
- **Branch:** `t3/wp-10-manual-leader-takeover` · **Base:** `e55e849` (the brief names `wp/10-manual-leader` / `4a15b02`; `e55e849` is the brief commit on top of it)
- **Status:** AC1–AC3 PASS in 2 of 2 full runs; AC4 **SKIPPED** (no `/dev/input/js*` on this host). Not merged.
- Simulation results only; not real-world flight validation.

## 0. Needs a coordinator decision before merge
1. **Velocity setpoints cannot fly through the merged chain.** `safety_gate` rejects any non-position setpoint
   (`gate_node.py::_tick`, REQ-SAF-9) and the adapter ignores them (`adapter_node.py::_on_setpoint`). Both are read-only here.
   The gateway emits the briefed `Setpoint(TYPE_VELOCITY)`, but on `cmd/manual_velocity`; a new leader-side `velocity_shaper`
   turns it into a short-lead `TYPE_POSITION` on `cmd/manual_leader`, upstream of arbiter → gate. It clamps nothing and keeps
   `measurement_time` / `valid_until` unchanged. Gateway parameter `velocity_topic:=cmd/manual_leader` restores the literal wiring
   once the gate supports velocity. SITL evidence of the rejection: `probe.log` `gate_rejects_velocity_type`.
2. **REQ-SAF-7 is disabled for the leader in the P0 flight** (`enforce_leader_admissible:=false`, an existing gate parameter) [ENG].
   Nothing publishes a leader-admissible volume, so the enforcing gate rejects all horizontal leader motion
   (`probe.log` `default_chain_rejects_leader_horizontal_motion`). The new launch file defaults to **true**; the test and README
   pass `false` explicitly and the launch logs a PROTOTYPE line. P0 plan D-P0-4 does not mention this relaxation.

## 1. What was built (`src/swarm_operator/`)
| File | Content |
|---|---|
| `core.py` | Request validation, mode toggle, HOLD, deadman, leader-only rule (pure Python) |
| `gateway_node.py` | `/operator/request` → `/uav_1/cmd/{mode,supervisor_hold,manual_velocity}`; `/operator/ack` |
| `shaping.py`, `shaper_node.py` | velocity → position, heading-relative, from the leader's own `status`; zero axes held |
| `mapping.py`, `mapper_node.py` | joy → OperatorRequest: 3 s chord (consumed), LB deadman, HOLD on release / stale |
| `launch/p0_manual.launch.py` | gateway, shaper, leader arbiter + gate; gamepad nodes only if `/dev/input/js*` |
| `test/` | `test_core/shaping/mapping/node.py` (39 tests), `sitl_wp10.py` |

Also `scripts/tests/wp-10.sh`. `swarm_interfaces`, `swarm_safety`, adapter and bringup are unchanged (`logs/lint.log`).

### Behaviour and tags
- **Deadman:** `OperatorRequest` has no deadman field, so the `MANUAL_VELOCITY` stream is the deadman. One request → one command,
  `valid_until` = +0.5 s [ENG]. Silence → arbiter timeout → HOLD.
- **Fresh press (REQ-PAD-3):** after TOGGLE_MODE or HOLD, a stream that was already running is refused until it pauses > 0.25 s [ENG].
- **HOLD:** latches `supervisor_hold`; lifted (`false`) only by a fresh press in MANUAL_LEADER or a TOGGLE_MODE, and only if this
  gateway latched it.
- **Limits [ENG]:** 3 m/s, 1.5 m/s, 1 rad/s; over-limit or non-finite → rejected with reason. RELEASE_DRONE / SET_INTENT /
  APPOINT_LEADER → rejected `unsupported`. `drone_id` other than the leader → rejected (REQ-PAD-7).
- **Ack:** reports requested mode, "forwarded", and the arbiter's `active_source` at request time. See open item 2.
- **Shaper leads [ENG]:** 1.05 s horizontal, 1.0 s vertical, 0.4 s yaw. Basis for the first two: PX4 `MPC_XY_P` 0.95 and `MPC_Z_P` 1.0
  defaults, read in the image's PX4 source (`54f0455ffcd7`, `mc_pos_control/multicopter_position_control_gain_params.c`).
- **Mapper:** LB alone must be held 0.3 s [ENG] before it moves, so a near-simultaneous chord never moves. Uses
  `game_controller_node` (same `joy` package, 3.3.0) instead of `joy_node`, because it has a documented fixed layout (LB 9, RB 10,
  axes 0–3) with left/up positive: [README](https://github.com/ros-drivers/joystick_drivers/blob/ros2/joy/README.md),
  `joy/src/game_controller.cpp` (negative scale), branch `ros2` at `50bcf0f`. On disconnect it stops publishing (`controller_ != nullptr`
  guard). Read from source; not observed on hardware. Axis assignment stays [OPEN] (O13). Observation buttons are not mapped.

## 2. Commands
```bash
scripts/sim build                 # only if the image is missing (it existed; not rebuilt)
scripts/test_wp.sh WP-10          # run twice; both runs: no FAIL result (run 2 dispatcher exit 0)
```
The script runs: unit + node tests in the image; lint; `scripts/sim up --swarm` (plus `--input` if a pad exists);
`colcon build --packages-select swarm_safety swarm_operator`; `ros2 launch swarm_operator p0_manual.launch.py …` (default, probe),
restart with `enforce_leader_admissible:=false`; `swarm_safety safety_chain.launch.py vehicle_ns:=uav_2`; `sitl_wp10.py probe|flight`.

The hand-typed `ros2 topic pub` commands in `src/swarm_operator/README.md` (toggle, `-r 10` velocity, HOLD) were checked once against
gateway + arbiter + gate with no simulator: all acked `accepted: true`. Without a vehicle the shaper dropped the velocity, as designed.

## 3. Results
| ID | Run 1 | Run 2 | Evidence (`logs/`) |
|---|---|---|---|
| AC1 | PASS | PASS | `ac1_unit_node.log` (39 tests) |
| AC2 | PASS | PASS | `flight.log`, `wp10_trace_flight.csv` |
| AC3 | PASS | PASS | `flight.log`, `wp10_safety_events_flight.csv` |
| AC4 | SKIPPED | SKIPPED | `ac4_gamepad.log` (no controller; no gamepad nodes started) |
| MAPPER_SYNTHETIC, LINT, GATE_PROBE, LAND, DDS_SHM, BATTERY_CLEAN | PASS | PASS | `runner.log` |

Run 1 copies are prefixed `run1_`; unprefixed files are run 2.

### AC1
Mode strings, velocity payload, Meta (`vehicle_id=operator`, `frame_id=map`, `valid_until − measurement_time` = 0.5 s), HOLD → Bool,
rejections with reasons, deadman expiry / fresh press, nothing published to `/uav_2`, chord and LB logic, synthetic `Joy` end to end.

### AC2 — leader moved under manual control (run 2; start heading 0° = +x)
`manual_forward`, command 2.0 m/s forward for 8 s. Positions are adapter `status` (PX4 estimator), ENU metres.

| sim t (s) | leader x | leader y | leader z | arbiter source | scout uav_2 x, y, z |
|---|---|---|---|---|---|
| 100.8 | 14.01 | -22.00 | 33.93 | HOLD | 17.02, -21.94, 14.08 |
| 101.8 | 14.67 | -22.08 | 33.94 | MANUAL_LEADER | 17.00, -21.95, 14.08 |
| 102.8 | 16.23 | -22.11 | 33.93 | MANUAL_LEADER | 16.99, -21.96, 14.08 |
| 104.8 | 19.40 | -22.07 | 33.92 | MANUAL_LEADER | 16.99, -21.94, 14.07 |
| 106.8 | 22.67 | -22.02 | 33.93 | MANUAL_LEADER | 17.00, -21.93, 14.08 |
| 108.8 | 25.89 | -21.97 | 33.92 | MANUAL_LEADER | 17.01, -21.93, 14.08 |
| 109.8 | 27.23 | -21.97 | 33.94 | HOLD (released) | 17.01, -21.95, 14.09 |
| 112.8 | 26.50 | -22.00 | 33.92 | HOLD | 16.98, -21.93, 14.07 |

| Step (run 2) | Result |
|---|---|
| velocity while in AUTONOMY | 0/39 accepted, moved 0.018 m |
| toggle, no deadman | acked `requested=MANUAL_LEADER`, moved 0.006 m |
| forward | +11.56 m along heading, 0.04 m cross; 154/154 accepted; 140/140 gated setpoints with provenance `MANUAL_LEADER … velocity_shaper … safety_gate` |
| yaw left | 88.4° |
| forward after turn | 8.45 m along the new heading, 0.09 m cross |
| strafe right | 6.92 m, 0.20 m cross |
| toggle back | acked `requested=AUTONOMY`; velocity then rejected; stand-in autonomy source flew 7.92 m, source `AUTONOMY` only |
| scout (airborne at 14 m) | max drift 0.055 m over 907 samples; 0 operator messages; no `cmd/manual_leader` publisher; source `HOLD` only |

### AC3 — manual cannot bypass the envelope; release stops the leader (run 2)
| Check | Result |
|---|---|
| ceiling: climb 1.5 m/s from 33.9 m for 22 s | manual setpoint z up to 51.51; **gated z max 50.00**; estimator max 50.01 m; 10 `REQ-SAF-3` CLAMP events (`z 50.19 m clamped to ceiling 50.0 m AGL`) |
| geofence: push east (fence x=80, gate limit 78) | manual setpoint x up to 79.50; **gated x max 77.73**; vehicle max x 76.35, stationary while still pushed; 22 `REQ-SAF-5` REJECT events |
| bypass: position (200, y, z) published straight onto `cmd/manual_leader` | `REQ-SAF-5` REJECT, moved 0.031 m |
| over-limit 25 m/s request | gateway ack rejected |
| deadman release at 2.5 m/s | arbiter HOLD 0.508 s after the last request; no manual setpoints after; max travel from release point 2.15 m; final span 0.05 m |
| operator HOLD while the sender keeps streaming | 0/135 accepted, stationary; after release + new press it moved 5.15 m |
| adapter | no `fallback_active` |

Run 1 matched closely (forward 11.78 m, ceiling max 50.01, fence max x 76.41, HOLD after 0.508 s, travel 2.14 m).

## 4. Limitations and open items
1. **Frozen `OperatorRequest` has no timestamp, sender or deadman field.** Freshness is judged at gateway receipt, so delayed or
   queued requests (e.g. over rosbridge) look fresh; several senders share one deadman and can collide on `seq` (the mapper starts at
   2^32). No authentication. Amendment candidate [OPEN].
2. **Ack means forwarded, not applied.** The arbiter publishes no mode. If the arbiter or gateway restarts, their mode can differ
   (a velocity then does not move a vehicle whose arbiter is in AUTONOMY). If the gateway restarts while its HOLD is latched, send
   HOLD then TOGGLE_MODE to lift it.
3. `cmd/supervisor_hold` is a single Bool. Once `swarm_agent` also publishes it, a gateway `false` could lift a supervisor hold it
   overlapped with [OPEN].
4. **Speed is below command:** steady ≈1.6 m/s for 2.0, ≈2.4 m/s for 3.0, climb ≈1.2 m/s for 1.5 (traces). Not tuned.
5. **Release overshoot:** the vehicle passes the HOLD point and returns (≈2.1 m max from the release point at 2.5 m/s; table above
   shows the same on forward). With a silent sender HOLD takes ≈0.5 s, above REQ-PAD-4's 100 ms command-response default. The mapper
   sends HOLD on the next `joy` message after release (unit-tested; end-to-end latency not measured).
6. The geofence rejects the whole setpoint: the leader stops ≈1.7 m short of the 78 m limit and does not slide along the fence.
7. **Not exercised:** physical controller / button layout; live browser→rosbridge input (HUD transport is still a mock); altitude
   bands (adapter always reports phase TAKEOFF, known F2); separation (no peer feed); map clearance (`require_map:=false`);
   leader succession (leader id is a static parameter). WP-04/05 suites were not re-run; their packages are unchanged.
