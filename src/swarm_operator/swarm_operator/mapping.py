"""Gamepad state -> operator requests (REQ-PAD-1..5). No ROS.

Indices are those of the `joy` package's game_controller_node (SDL GameController layout, joy/README.md): buttons 9 LEFTSHOULDER,
10 RIGHTSHOULDER; axes 0 LEFTX, 1 LEFTY, 2 RIGHTX, 3 RIGHTY. Its scale is negative, so left / up read positive, which matches body FLU
and counter-clockwise yaw. Axis assignment is [OPEN] (REQ-PAD-5, O13); not exercised on a physical controller yet.

  LB + RB held 3 s   one TOGGLE_MODE; consumed: no movement, and both bumpers must be released before anything can arm again.
  LB alone           MANUAL_VELOCITY while held, after MOVE_ARM_S (so a near-simultaneous chord press never moves the vehicle).
  release / stale    HOLD request, only if the gateway had accepted velocity from this press (otherwise nothing was moving, and a
                     HOLD would needlessly stop autonomy).
  D-pad, A/B/X/Y     observation actions (REQ-PAD-6): not mapped in this WP.
"""
import math

from .core import HOLD, MANUAL_VELOCITY, MAX_CLIMB_MPS, MAX_HORIZONTAL_MPS, MAX_YAW_RATE_RPS, TOGGLE_MODE, Request

LB, RB = 9, 10
AXIS_LEFT_X, AXIS_LEFT_Y, AXIS_RIGHT_X, AXIS_RIGHT_Y = 0, 1, 2, 3
CHORD_HOLD_S = 3.0        # REQ-PAD-1
MOVE_ARM_S = 0.3          # [ENG] LB alone this long before movement; also > the gateway's rearm gap
STALE_S = 0.5             # [ENG] REQ-PAD-4
SEQ_BASE = 1 << 32        # [ENG] keeps gamepad sequence numbers apart from other senders sharing /operator/request


class Mapper:
    def __init__(self, max_horizontal=MAX_HORIZONTAL_MPS, max_climb=MAX_CLIMB_MPS, max_yaw_rate=MAX_YAW_RATE_RPS):
        self.max_horizontal, self.max_climb, self.max_yaw_rate = max_horizontal, max_climb, max_yaw_rate
        self.seq = SEQ_BASE
        self.need_release = True      # a bumper already held at start-up / after a gap is not a fresh press
        self.chord_since = None
        self.lb_since = None
        self.moving = set()           # sequence numbers of velocity requests of the current press
        self.accepted = False         # the gateway accepted at least one of them
        self.last_joy = None

    def _req(self, kind, **kw):
        self.seq += 1
        return Request(self.seq, kind, **kw)

    def on_ack(self, seq, accepted):
        if accepted and seq in self.moving:
            self.accepted = True

    def _stop(self):
        """End the current press: HOLD if it was moving the vehicle."""
        out = [self._req(HOLD)] if self.accepted else []
        self.lb_since, self.accepted = None, False
        self.moving.clear()
        return out

    def on_joy(self, axes, buttons, now):
        gap = self.last_joy is not None and now - self.last_joy > STALE_S
        out = self.on_timer(now) if gap else []
        self.last_joy = now
        if len(buttons) <= RB or len(axes) <= AXIS_RIGHT_Y:       # unexpected layout: treat as released
            return out + self._stop()
        lb, rb = bool(buttons[LB]), bool(buttons[RB])
        if not lb and not rb:
            self.need_release, self.chord_since = False, None
            return out + self._stop()
        if self.need_release:
            return out
        if lb and rb:
            out += self._stop()
            self.chord_since = now if self.chord_since is None else self.chord_since
            if now - self.chord_since >= CHORD_HOLD_S:
                self.chord_since, self.need_release = None, True
                out.append(self._req(TOGGLE_MODE))
            return out
        if self.chord_since is not None or rb:     # chord released early, or RB alone: cancel; nothing moves until both are up
            if self.chord_since is not None:
                self.chord_since, self.need_release = None, True
            return out + self._stop()
        self.lb_since = now if self.lb_since is None else self.lb_since
        if now - self.lb_since < MOVE_ARM_S:
            return out
        fwd, left = _unit(axes[AXIS_LEFT_Y]), _unit(axes[AXIS_LEFT_X])
        norm = max(1.0, math.hypot(fwd, left))
        r = self._req(MANUAL_VELOCITY, vx=fwd / norm * self.max_horizontal, vy=left / norm * self.max_horizontal,
                      yaw_rate=_unit(axes[AXIS_RIGHT_X]) * self.max_yaw_rate,
                      climb_rate=_unit(axes[AXIS_RIGHT_Y]) * self.max_climb)
        self.moving.add(r.seq)
        return out + [r]

    def on_timer(self, now):
        """Call periodically: a stale or vanished controller ends the press (REQ-PAD-4) and needs a fresh one."""
        if self.last_joy is None or now - self.last_joy <= STALE_S:
            return []
        self.need_release, self.chord_since = True, None
        return self._stop()


def _unit(v):
    return max(-1.0, min(1.0, v)) if math.isfinite(v) else 0.0
