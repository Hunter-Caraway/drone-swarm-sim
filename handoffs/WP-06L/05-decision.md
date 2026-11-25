# H5 Decision — WP-06-live HUD

- **Decider:** Opus (coordinator, owner away) · **Date:** 2026-11-25
- **Decision:** MERGE (coordinator review — focused on the publish guard, the only safety surface of a ground-station UI)
- **Rationale:** HUD renders the live 3-vehicle patrol over rosbridge (positions match ROS within 0.0005 m), stale/unknown badges, AUTONOMY↔MANUAL mode flip with a REQ-SAF-1 CLAMP in the event feed; 13/13 ×2. The runtime publish guard validates the serialized frame (only publish/advertise to /operator/request with OperatorRequest type; all else throws), with the bridge allowlist (hud.launch.py) as a second layer; 81 unit + 21 live guard probes. No sim-truth subscribed; scope clean (dashboard + a bringup hud launch).
- **Merge SHA:** b8052af.
- **[OPEN] follow-ups folded into the P0 demo step:** (1) **bind web+rosbridge ports to 127.0.0.1** — scripts/sim currently exposes them on all host interfaces (bridge allowlist limits *what* can be commanded, but the port is still network-reachable); (2) **browser keyboard flying controls** (D-P0-3) — the HUD only has a HOLD button, so manual flying still needs the gamepad or ros2 topic pub; add WASD/virtual-stick → OperatorRequest MANUAL_VELOCITY so the owner can fly without a controller; (3) HUD HOLD-release control. Missing telemetry (energy/loc/links/task) shows "not reported" until those publishers exist.
- **Unblocks:** the P0 demo + recording (final step).
