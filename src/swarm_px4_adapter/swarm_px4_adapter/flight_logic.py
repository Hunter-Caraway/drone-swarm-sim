"""Adapter command state machine (no ROS imports, so it is unit-testable off-SITL; `adapter_node.py` is its only runtime user).

Contract:
  arm      ARM ONLY. PX4 is put in Hold (auto loiter) first and armed once Hold is confirmed. No Offboard, no setpoint stream, no
           liftoff. PX4's preflight auto-disarm (COM_DISARM_PRFLT, left at its default) still applies to an armed, grounded vehicle.
  takeoff  The ONLY command that starts the Offboard stream: stream, switch to Offboard (arming if needed), climb to altitude.
  disarm   Sent to PX4 only while a fresh land-detector sample says landed; completes when PX4 reports disarmed. Otherwise REJECTED
           (`airborne_use_land` / `land_state_unknown`) with no state change. Disarm never works by stopping the stream.
  land     NAV_LAND. The stream keeps running until PX4 reports it has left Offboard.
  hold     Setpoint := current pose.
The stream stops only after PX4 has left Offboard on a commanded land, after the vehicle is disarmed, or when a takeoff fails to get
the vehicle armed in Offboard.

`io` supplies the outputs: set_mode_hold(), set_mode_offboard(), arm(), disarm(), nav_land(), ack(cmd_dict, stage, detail).
"""
STREAM_HZ = 20.0              # [ENG] Offboard proof-of-life rate (PX4 requires >2 Hz)
HARD_CEILING_M = 50.0         # [ENG] sanity reject only; the real enforcement is safety_gate (WP-05)
REACH_TOL_M = 1.0             # [ENG] takeoff "reached" tolerance
PRE_STREAM_S = 0.5            # [ENG] stream duration before requesting Offboard
ARM_TIMEOUT_S = 12.0          # [ENG]
CLIMB_EXTRA_S = 60.0          # [ENG]
LAND_TIMEOUT_S = 90.0         # [ENG]
DISARM_TIMEOUT_S = 5.0        # [ENG]
RESEND_S = 2.0                # [ENG] PX4 command retry interval
LAND_STATE_MAX_AGE_S = 3.0    # [ENG] land-detector sample freshness (PX4 1.16.2 publishes it at >=1 Hz)


class FlightLogic:
    def __init__(self, io, clock):
        self.io = io
        self.clock = clock              # () -> seconds
        self.armed = None               # None = no PX4 status yet
        self.offboard = False
        self.hold_mode = False
        self.pose = None                # (x, y, z, yaw) map ENU, estimator
        self._landed = None
        self._landed_t = 0.0
        self.streaming = False          # Offboard proof-of-life on?
        self.goal = None                # (x, y, z, yaw) in map ENU
        self.pending = None             # in-flight directed command {cmd,id,t0,...}
        self._stream_cycles = 0

    # ---- telemetry ----------------------------------------------------------------------------------------------------------
    def on_status(self, armed, offboard, hold_mode):
        self.armed, self.offboard, self.hold_mode = bool(armed), bool(offboard), bool(hold_mode)

    def on_land_detected(self, landed):
        self._landed, self._landed_t = bool(landed), self.clock()

    def on_pose(self, pose):
        self.pose = pose

    def landed_state(self):
        """True / False from a fresh land-detector sample, None if never received or stale."""
        if self._landed is None or self.clock() - self._landed_t > LAND_STATE_MAX_AGE_S:
            return None
        return self._landed

    # ---- commands -----------------------------------------------------------------------------------------------------------
    def command(self, c):
        cmd = c.get("cmd")
        if self.pending and cmd != "land":
            return self.io.ack(c, "rejected", f"busy_with={self.pending['cmd']}")
        handler = {"arm": self._arm, "disarm": self._disarm, "takeoff": self._takeoff, "land": self._land, "hold": self._hold}.get(cmd)
        if handler is None:
            return self.io.ack(c, "rejected", f"unknown_cmd({cmd})")
        self.io.ack(c, "received")
        handler(c)

    def _start(self, c):
        c["t0"] = self.clock(); c["last_send"] = None
        self.pending = c

    def _finish(self, stage, detail):
        c, self.pending = self.pending, None
        self.io.ack(c, stage, detail)

    def _stop_stream(self):
        self.streaming = False; self.goal = None

    def _arm(self, c):
        if self.armed is None:
            return self.io.ack(c, "rejected", "no_px4_status")
        landed = self.landed_state()
        if landed is None:
            return self.io.ack(c, "rejected", "land_state_unknown")
        if not landed:
            return self.io.ack(c, "rejected", "airborne")
        if self.armed:
            return self.io.ack(c, "completed", "already_armed")
        self._stop_stream()
        self._start(c)
        self._drive_arm()

    def _takeoff(self, c):
        alt = c["alt_m"]
        if not (1.0 <= alt <= HARD_CEILING_M):
            return self.io.ack(c, "rejected", f"alt_out_of_range({alt})")
        if self.pose is None:
            return self.io.ack(c, "rejected", "no_position_estimate")
        self._start(c)
        self.goal = self.pose                  # hold current position until armed in Offboard
        self.streaming = True; self._stream_cycles = 0

    def _hold(self, c):
        if self.pose is None or not self.streaming:
            return self.io.ack(c, "rejected", "not_in_offboard")
        self.goal = p = self.pose
        self.io.ack(c, "completed", f"holding at {p[0]:.2f},{p[1]:.2f},{p[2]:.2f}")

    def _land(self, c):
        if self.pending:
            self._finish("failed", "preempted_by_land")
        if self.streaming and self.pose is not None:
            self.goal = self.pose              # stop translating while PX4 switches to its land mode
        self._start(c)
        self.io.nav_land(); c["last_send"] = c["t0"]

    def _disarm(self, c):
        if self.armed is None:
            return self.io.ack(c, "rejected", "no_px4_status")
        if not self.armed:
            self._stop_stream()
            return self.io.ack(c, "completed", "already_disarmed")
        landed = self.landed_state()
        if landed is None:
            return self.io.ack(c, "rejected", "land_state_unknown")
        if not landed:
            return self.io.ack(c, "rejected", "airborne_use_land")
        self._start(c)
        self.io.disarm(); c["last_send"] = c["t0"]

    # ---- progress (call periodically) ---------------------------------------------------------------------------------------
    def tick(self):
        c = self.pending
        # A disarmed vehicle needs no proof-of-life (a pending takeoff is the exception: it streams before arming).
        if self.streaming and self.armed is False and not (c and c["cmd"] == "takeoff"):
            self._stop_stream()
        if c:
            getattr(self, f"_drive_{c['cmd']}")()

    def _due(self, c):
        return c["last_send"] is None or self.clock() - c["last_send"] >= RESEND_S

    def _drive_arm(self):
        c = self.pending
        if self.armed:
            return self._finish("completed", "armed_on_ground")
        if self.clock() - c["t0"] > ARM_TIMEOUT_S:
            return self._finish("failed", "timeout")
        if not self.hold_mode:
            if self._due(c):
                self.io.set_mode_hold(); c["last_send"] = self.clock()
        elif not c.get("arm_sent") or self._due(c):
            self.io.arm(); c["arm_sent"] = True; c["last_send"] = self.clock()

    def _drive_takeoff(self):
        c = self.pending
        ready = bool(self.armed) and self.offboard
        if not ready and self._stream_cycles >= int(PRE_STREAM_S * STREAM_HZ) and self._due(c):
            self.io.set_mode_offboard(); self.io.arm(); c["last_send"] = self.clock()
        if ready and self.pose is not None:
            if not c.get("climbing"):
                c["climbing"] = True
                self.goal = (self.pose[0], self.pose[1], c["alt_m"], self.pose[3])
            if abs(self.pose[2] - c["alt_m"]) <= REACH_TOL_M:
                return self._finish("completed", f"alt={self.pose[2]:.2f}")
        if self.clock() - c["t0"] > ARM_TIMEOUT_S + (CLIMB_EXTRA_S if c.get("climbing") else 0.0):
            if not ready:
                self._stop_stream()
            self._finish("failed", "timeout")

    def _drive_land(self):
        c = self.pending
        if self.armed is not None and not self.offboard:
            self._stop_stream()
        if self.armed is False:
            return self._finish("completed", "disarmed_after_land")
        if self.clock() - c["t0"] > LAND_TIMEOUT_S:
            return self._finish("failed", "timeout")
        if self.offboard and self._due(c):
            self.io.nav_land(); c["last_send"] = self.clock()

    def _drive_disarm(self):
        c = self.pending
        if self.armed is False:
            self._stop_stream()
            return self._finish("completed", "disarmed")
        if self.clock() - c["t0"] > DISARM_TIMEOUT_S:
            return self._finish("failed", "timeout")
        if self.landed_state() and self._due(c):
            self.io.disarm(); c["last_send"] = self.clock()

    # ---- setpoint + stream --------------------------------------------------------------------------------------------------
    def accepts_setpoint(self):
        busy = self.pending is not None and self.pending["cmd"] in ("land", "disarm")
        return self.streaming and bool(self.armed) and self.offboard and not busy

    def stream_goal(self):
        """Called at STREAM_HZ: the goal to publish, or None when no proof-of-life should be sent."""
        if not self.streaming or self.goal is None:
            return None
        self._stream_cycles += 1
        return self.goal
