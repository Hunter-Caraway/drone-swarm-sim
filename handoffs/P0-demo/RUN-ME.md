# RUN-ME: P0 drone-swarm demo (simulation only, prototype)

Three simulated drones take off and patrol on their own. You watch in a browser and can take over the leader with the keyboard.
Nothing here is real-world flight validation.

## 0. Just watch the recording
| File (in `handoffs/P0-demo/`) | What it is |
|---|---|
| `p0_demo.mp4` / `p0_demo.gif` | live HUD, 3x speed: patrol, scripted keyboard takeover, back to autonomy. The black bottom bar is added by the demo script |
| `stills/1..4_*.png` | patrol, MANUAL LEADER hold, gate clamp, autonomy resumed |
| `p0_trace.png` | top-down paths and altitude over time |
| `p0_trace.csv`, `p0_events.json`, `p0_summary.json` | positions, requests/acks/mode/safety events, pass/fail summary |

## 1. Once
On the host, from the repo root: docker, node >= 22, npm (needs network), curl; Chromium and ffmpeg only for recording.
```bash
scripts/sim build          # builds the image drone-swarm-sim:dev (slow the first time)
```

## 2. Fly it yourself
```bash
scripts/demo/p0_demo.sh interactive     # about 1-2 minutes; prints the HUD URL
```
Open the printed URL, normally <http://localhost:8080/> (the next free port if 8080 is busy). Then:

1. Wait until all three cards say **MISSION** (takeoffs are staggered, about 1-3 minutes). The leader orbits at 35 m,
   the scouts patrol at 15 m.
2. **Click the page** so it has keyboard focus.
3. Press **M**. The mode box turns to **MANUAL LEADER**, active source **HOLD**. The scouts carry on.
4. **Hold** a key to move; let go to stop.
5. Press **M** again: **AUTONOMY**, the leader climbs/descends to 35 m and rejoins its orbit.

| Key | Action |
|---|---|
| W / S or Up / Down | forward / back (about 2 m/s requested; flies somewhat slower) |
| A / D or Left / Right | left / right |
| Q / E | turn left / right |
| R / F | up / down |
| M, or "Toggle mode" | AUTONOMY <-> MANUAL LEADER |
| H or Space, or "HOLD leader" | HOLD, latched |
| G, or "Release HOLD" | lift the HOLD (stays in the current mode; in AUTONOMY it toggles to manual and straight back) |

Movement is relative to the leader's heading (the arrow on the map), not the screen. At start it faces east (right).
After M, H or G, release the movement key and press it again. Losing window focus or hiding the tab stops the movement.

Stop everything:
```bash
scripts/demo/p0_demo.sh down
```
Re-record: `scripts/demo/p0_demo.sh` (about 5 minutes, overwrites the files in section 0).

### Gamepad (not tested on a physical controller)
If `/dev/input/js*` exists when you run `interactive`, the controller nodes are requested (`scripts/sim up --swarm --input`
and WP-10's mapper). Layout [OPEN]: hold **LB + RB 3 s** to toggle the mode; **hold LB** to move (left stick: horizontal,
right stick X: turn, right stick Y: up/down); release = HOLD.
**[OPEN]** No controller was attached during this work. `scripts/sim --input` passes only the `js*` nodes into the container, while
the SDL-based `joy` node may need `event*` nodes, so the pad may not be seen. The keyboard path does not depend on this. Check
`docker exec drone-swarm-sim-p0demo grep -i gamepad /work/logs/p0_demo_launch.log` if nothing moves.

## 3. What the HUD shows
| Element | Meaning |
|---|---|
| Toolbar | the three command buttons; "LIVE (sim) · rosbridge connected" is the data link |
| Line under it | key help; yellow "MOVING requested: ..." while a key is held (with the gateway's answer); answer to the last M / H / G |
| Compass strip | leader heading |
| Map | north up, 25 m grid. Yellow chevron = leader (1), blue rings = scouts (2, 3), lines = last 45 s of track. `?` = stale data. The geofence is not drawn |
| Mode box | **requested** mode of the leader, and the **active source** really driving it: AUTONOMY, MANUAL LEADER or HOLD |
| Vehicle cards | phase, altitude above ground, position (east, north), source, health; badge = data age, STALE / UNKNOWN when a feed stops. "not reported" = nothing publishes it yet |
| Safety events | gate decisions, newest first. `REQ-SAF-1 CLAMP` = altitude held inside the band. `REQ-SAF-10 HOLD` = no fresh command, vehicle holds: normal before a patrol starts and each time you release the keys |
| Dashed panels | features not built yet |

## 4. P0 caveats
- **Simulation only.** Prototype; no claim about real-world flight.
- **No runtime obstacle check** (`require_map` off in `p0_demo.launch`): nothing senses or avoids structures. The demo relies on
  flying open space. The tallest structure in this world is 24 m (evaluation tool), below the leader band; this is a property of
  this world, not a protection.
- **Leader band clamp:** in MISSION phase the gate keeps the leader at **30-40 m** AGL (scouts 10-20 m); hard ceiling 50 m.
  Holding R or F stops at the band edge.
- Leader-admissible check REQ-SAF-7 is **off** for the demo (D-P0-6).
- Manual velocity goes through a position "shaper" (D-P0-5), so actual speed is lower than requested.
- Deadman uses arrival time (requests carry no timestamp): release to HOLD took about 0.5 s here, slower than REQ-PAD-4's
  100 ms response budget.
- Deeper safety items stay **open** and block any production use: stopping distance / speed cap (45 m), degraded-localization
  fallback, ADR-7 correction (D-P0-4, `docs/05-prototype-plan.md`, `handoffs/P0-progress.md`).
- **No authentication** on the HUD or rosbridge. Both ports listen on 127.0.0.1 only. `SIM_BIND_ADDR=0.0.0.0` exposes them to
  your network: anyone who reaches the port can send operator requests. Docker releases before 28.0.0 could let same-LAN hosts
  reach localhost-published ports (<https://docs.docker.com/engine/network/port-publishing/>; this host runs 29.9.2). Other
  containers on the same Docker network can still reach the sim container directly.
- `down` removes the container; it does not land the drones first.
