"""Manual velocity -> short-lead position setpoint. No ROS.

Why: the merged safety_gate can only envelope-check TYPE_POSITION (it rejects TYPE_VELOCITY under REQ-SAF-9) and the adapter only follows
positions. This step runs UPSTREAM of command_arbiter, so its output still passes arbiter -> safety_gate -> adapter; it enforces no
envelope itself and deliberately does not clamp to the ceiling or fence (that is the gate's job).

Setpoint = own estimated position + heading-relative velocity * lead. With a position-only setpoint PX4's position loop commands roughly
gain * error, so lead ~ 1/gain gives roughly the commanded speed (PX4 v1.16.2 defaults MPC_XY_P 0.95, MPC_Z_P 1.0); the speed is
approximate [ENG]. An axis commanded zero holds the value latched when it became zero, so it does not creep with the estimate.
"""
import math

LEAD_XY_S = 1.05      # [ENG] ~1/MPC_XY_P
LEAD_Z_S = 1.0        # [ENG] ~1/MPC_Z_P
LEAD_YAW_S = 0.4      # [ENG]
LATCH_RESET_GAP_S = 0.5   # [ENG] a longer pause between commands is a new press: forget latched axes
ZERO = 1e-3


class Shaper:
    def __init__(self, lead_xy_s=LEAD_XY_S, lead_z_s=LEAD_Z_S, lead_yaw_s=LEAD_YAW_S):
        self.lead_xy_s, self.lead_z_s, self.lead_yaw_s = lead_xy_s, lead_z_s, lead_yaw_s
        self.reset()

    def reset(self):
        self.xy = self.z = self.yaw = None
        self.last_t = None

    def shape(self, vel, pose, now):
        """vel = (forward, left, climb, yaw_rate); pose = (x, y, z, yaw) map ENU. Returns (x, y, z, yaw)."""
        if self.last_t is None or now - self.last_t > LATCH_RESET_GAP_S:
            self.reset()
        self.last_t = now
        fwd, left, climb, rate = vel
        x, y, z, yaw = pose
        if math.hypot(fwd, left) > ZERO:
            self.xy = None
            c, s = math.cos(yaw), math.sin(yaw)
            # heading used for translation: the held heading while not turning, so a straight command flies a straight line
            if abs(rate) <= ZERO and self.yaw is not None:
                c, s = math.cos(self.yaw), math.sin(self.yaw)
            out_xy = (x + (fwd * c - left * s) * self.lead_xy_s, y + (fwd * s + left * c) * self.lead_xy_s)
        else:
            self.xy = self.xy or (x, y)
            out_xy = self.xy
        if abs(climb) > ZERO:
            self.z = None
            out_z = z + climb * self.lead_z_s
        else:
            self.z = z if self.z is None else self.z
            out_z = self.z
        if abs(rate) > ZERO:
            self.yaw = None
            out_yaw = math.remainder(yaw + rate * self.lead_yaw_s, 2.0 * math.pi)
        else:
            self.yaw = yaw if self.yaw is None else self.yaw
            out_yaw = self.yaw
        return out_xy[0], out_xy[1], out_z, out_yaw


def yaw_from_quat(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
