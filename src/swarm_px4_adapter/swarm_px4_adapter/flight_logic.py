"""Adapter command state machine (no ROS imports, so it is unit-testable off-SITL; `adapter_node.py` is its only runtime user).

Contract:
  arm      ARM ONLY. PX4 is put in Hold (auto loiter) first and armed once Hold is confirmed. No Offboard, no setpoint stream, no
           liftoff. PX4's preflight auto-disarm (COM_DISARM_PRFLT, left at its default) still applies to an armed, grounded vehicle.
  takeoff  The ONLY command that starts the Offboard stream: stream, switch to Offboard (arming if needed), climb to altitude.
  disarm   Sent to PX4 only while a fresh land-detector sample says landed; completes when PX4 reports disarmed. Otherwise REJECTED
           (`airborne_use_land` / `land_state_unknown`) with no state change. Disarm never works by stopping the stream.
  land     NAV_LAND. The stream keeps running until PX4 reports it has left Offboard.
  hold     Setpoint := current pose.
The stream stops only after PX4 has left Offboard on a commanded land, after the vehicle is disarmed, when a takeoff fails to get
the vehicle armed in Offboard, or on one of the make-safe paths below.

Safety closure (REQ-SAF-10/12, ADR-7 Option A). The adapter never re-implements a failsafe: it STOPS streaming and leaves the reaction
to PX4's native Offboard-loss / position-loss failsafes (REQ-SAF-11). Bringup configures Offboard loss as Hold (ADR-7,
COM_OBL_RC_ACT=5). Hold needs a usable position estimate; PX4's behaviour without one is [OPEN] (not exercised in SITL).
  gated-follow   Entered by the first fresh gated setpoint accepted while no directed command is pending; left when takeoff, land or
                 hold replaces the goal with an adapter-owned one, or the stream stops. Only this state is watched.
  watchdog       Setpoint data older than GATED_TIMEOUT_S (or past its valid_until): the goal is dropped and nothing is streamed. A
                 fresh setpoint within RESUME_GRACE_S resumes following. Otherwise, or if PX4 leaves Offboard first, latch.
  fallback       fallback_request true while streaming with no takeoff/land/disarm pending: latch at once.
  latched        `fault` holds the reason; no stream, gated setpoints ignored. Only an accepted `takeoff` clears it.

`io` supplies the outputs: set_mode_hold(), set_mode_offboard(), arm(), disarm(), nav_land(), ack(cmd_dict, stage, detail),
fallback_latched(reason).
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
# Gated-input watchdog, both on the sim clock. PX4 can only declare Offboard loss COM_OF_LOSS_T (1.0 s, WP-01 default) after the last
# streamed message, i.e. no earlier than GATED_TIMEOUT_S + 1.0 s of setpoint age. The latch at GATED_TIMEOUT_S + RESUME_GRACE_S must
# come before that, so the adapter can never restart a stream under an already-active PX4 failsafe.
GATED_TIMEOUT_S = 0.5         # [ENG] max age of the gated setpoint being streamed; must be < COM_OF_LOSS_T
RESUME_GRACE_S = 0.5          # [ENG] silent period in which a fresh setpoint still resumes; must be < COM_OF_LOSS_T


class FlightLogic:
    def __init__(self, io, clock, data_clock=None):
        self.io = io
        self.clock = clock              # () -> seconds, command timeouts
        self.data_clock = data_clock or clock     # () -> seconds, gated-setpoint freshness (sim clock in the node)
        self.following = False          # gated-follow: the goal comes from cmd/setpoint_gated and is watched
        self.fresh_until = 0.0          # data_clock time after which that goal is stale
        self.fault = None               # latched fallback reason, None = healthy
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
        self._watchdog()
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
        if self.following:              # setpoints were ignored while it ran: the gate gets RESUME_GRACE_S to supply a fresh one
            self.fresh_until = self.data_clock()
        self.io.ack(c, stage, detail)

    def _stop_stream(self):
        self.streaming = False; self.goal = None; self.following = False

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
        self.fault = None; self.following = False          # explicit operator restart; takeoff owns the goal
        self.goal = self.pose                  # hold current position until armed in Offboard
        self.streaming = True; self._stream_cycles = 0

    def _hold(self, c):
        if self.fault:
            return self.io.ack(c, "rejected", f"fallback_active({self.fault})")    # never report a hold we cannot give
        if self.pose is None or not self.streaming:
            return self.io.ack(c, "rejected", "not_in_offboard")
        if self.goal is None:
            return self.io.ack(c, "rejected", "gated_setpoint_stale")
        self.following = False
        self.goal = p = self.pose
        self.io.ack(c, "completed", f"holding at {p[0]:.2f},{p[1]:.2f},{p[2]:.2f}")

    def _land(self, c):
        if self.pending:
            self._finish("failed", "preempted_by_land")
        if self.streaming and self.pose is not None:
            self.following = False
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
        self._watchdog()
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

    # ---- gated input, watchdog, fallback (REQ-SAF-10/12) -------------------------------------------------------------------
    def accepts_setpoint(self):
        return self.streaming and bool(self.armed) and self.offboard and self.pending is None

    def on_gated_setpoint(self, goal, age_s, valid_for_s=float("inf")):
        """Offer a validated gated setpoint: `age_s` since its measurement time, `valid_for_s` left until its valid_until.
        Returns None when it becomes the goal, else why it was ignored."""
        self._watchdog()                       # a late setpoint must not revive a stream that should already be latched
        if self.fault:
            return "fallback_active"
        if not self.accepts_setpoint():
            return "not armed in Offboard, or a directed command is pending"
        ttl = min(GATED_TIMEOUT_S - max(age_s, 0.0), valid_for_s)
        if not ttl > 0.0:
            return "stale"
        self.goal = goal; self.following = True
        self.fresh_until = self.data_clock() + ttl
        return None

    def on_fallback_request(self, active):
        # takeoff / land / disarm own their stream; the gate repeats the request, so it applies as soon as the command ends
        if active and self.streaming and self.pending is None:
            self._latch_fallback("fallback_request")

    def _watchdog(self):
        if not self.following or self.pending is not None:
            return
        overdue = self.data_clock() - self.fresh_until
        if overdue <= 0.0:
            return
        self.goal = None                       # the last goal is dropped, never re-streamed
        if overdue >= RESUME_GRACE_S or not self.offboard:
            self._latch_fallback("gated_setpoint_stale")

    def _latch_fallback(self, reason):
        self._stop_stream()                    # silence on the Offboard stream is the make-safe action: PX4's failsafe takes over
        self.fault = reason
        self.io.fallback_latched(reason)

    # ---- Offboard stream ----------------------------------------------------------------------------------------------------
    def stream_goal(self):
        """Called at STREAM_HZ: the goal to publish, or None when no proof-of-life should be sent."""
        self._watchdog()
        if not self.streaming or self.goal is None:
            return None
        self._stream_cycles += 1
        return self.goal
