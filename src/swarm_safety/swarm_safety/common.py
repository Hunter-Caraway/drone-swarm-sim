import math

from builtin_interfaces.msg import Time as TimeMsg
from swarm_interfaces.msg import Meta

SCHEMA_VERSION = 1


def meta(node, vehicle_id: str, seq: int, valid_s: float = 1.0) -> Meta:
    m = Meta()
    now = node.get_clock().now()
    m.schema_version = SCHEMA_VERSION
    m.vehicle_id = vehicle_id
    m.frame_id = 'map'
    m.measurement_time = now.to_msg()
    m.publication_time = now.to_msg()
    m.sequence = seq
    end = now.nanoseconds + int(valid_s * 1e9)
    m.valid_until = TimeMsg(sec=end // 10**9, nanosec=end % 10**9)
    m.quality = 1.0
    return m


def stamp_s(t) -> float:
    return t.sec + t.nanosec * 1e-9
