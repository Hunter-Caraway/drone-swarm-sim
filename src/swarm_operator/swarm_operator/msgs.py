"""Small ROS message helpers shared by the nodes."""
from builtin_interfaces.msg import Time
from swarm_interfaces.msg import OperatorRequest

from .core import Request

SCHEMA_VERSION = 1


def time_msg(ns: int) -> Time:
    return Time(sec=ns // 10**9, nanosec=ns % 10**9)


def seconds(t) -> float:
    return t.sec + t.nanosec * 1e-9


def to_request(m: OperatorRequest) -> Request:
    return Request(int(m.seq), int(m.type), m.velocity.x, m.velocity.y, m.velocity.z, m.yaw_rate, m.climb_rate, m.drone_id)


def to_msg(r: Request) -> OperatorRequest:
    m = OperatorRequest()
    m.seq, m.type, m.drone_id = r.seq, r.type, r.drone_id
    m.velocity.x, m.velocity.y, m.velocity.z = float(r.vx), float(r.vy), float(r.vz)
    m.yaw_rate, m.climb_rate = float(r.yaw_rate), float(r.climb_rate)
    return m
