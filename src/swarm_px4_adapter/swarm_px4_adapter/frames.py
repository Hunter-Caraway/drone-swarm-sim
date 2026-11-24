"""NED<->ENU / FRD<->FLU conversions (AGENTS rule: NED<->ENU only in the adapter). Pure Python, no ROS imports.

Conventions: ROS `map` = ENU (x east, y north, z up), body FLU. PX4 = NED (x north, y east, z down), body FRD.
Quaternions are (w, x, y, z) here (PX4 order); ROS geometry_msgs order (x, y, z, w) is handled by the node.
"""
import math

# R_enu_ned maps a NED vector to ENU: (n, e, d) -> (e, n, -d). It is its own inverse (a symmetric involution).
_R_ENU_NED = ((0.0, 1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, -1.0))
# FRD<->FLU: (f, r, d) -> (f, -r, -d); also an involution.
_R_FLU_FRD = ((1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, -1.0))


def ned_to_enu(n, e, d):
    return (e, n, -d)


def enu_to_ned(x, y, z):
    return (y, x, -z)


def wrap_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def yaw_ned_to_enu(yaw_ned):
    """PX4 heading (rad from north, clockwise) -> ROS yaw (rad from east, counter-clockwise)."""
    return wrap_pi(math.pi / 2.0 - yaw_ned)


def yaw_enu_to_ned(yaw_enu):
    return wrap_pi(math.pi / 2.0 - yaw_enu)


def _mm(a, b):
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)) for i in range(3))


def _tr(a):
    return tuple(tuple(a[j][i] for j in range(3)) for i in range(3))


def quat_to_matrix(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    w, x, y, z = w / n, x / n, y / n, z / n
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
            (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
            (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))


def matrix_to_quat(m):
    t = m[0][0] + m[1][1] + m[2][2]
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q = (0.25 * s, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s)
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        q = ((m[2][1] - m[1][2]) / s, 0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s)
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        q = ((m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s)
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
        q = ((m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s)
    if q[0] < 0:
        q = tuple(-c for c in q)
    return q


def quat_ned_frd_to_enu_flu(q):
    """Attitude of body FRD in NED  ->  attitude of body FLU in ENU."""
    return matrix_to_quat(_mm(_mm(_R_ENU_NED, quat_to_matrix(q)), _R_FLU_FRD))


def quat_enu_flu_to_ned_frd(q):
    return matrix_to_quat(_mm(_mm(_tr(_R_ENU_NED), quat_to_matrix(q)), _tr(_R_FLU_FRD)))


def quat_yaw_enu(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def local_ned_to_map_enu(n, e, d, origin_enu):
    """Vehicle-local NED (origin = vehicle EKF origin) -> `map` ENU, given that origin's ENU position (from the manifest)."""
    x, y, z = ned_to_enu(n, e, d)
    return (origin_enu[0] + x, origin_enu[1] + y, origin_enu[2] + z)


def map_enu_to_local_ned(x, y, z, origin_enu):
    return enu_to_ned(x - origin_enu[0], y - origin_enu[1], z - origin_enu[2])
