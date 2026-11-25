"""Meta helpers."""
from builtin_interfaces.msg import Time as TimeMsg

SCHEMA_VERSION = 1


def seconds(t) -> float:
    return t.sec + t.nanosec * 1e-9


def stamp(meta, node, vehicle_id: str, seq: int, valid_s: float = 0.0):
    now = node.get_clock().now()
    meta.schema_version, meta.vehicle_id, meta.frame_id, meta.sequence = SCHEMA_VERSION, vehicle_id, 'map', seq
    meta.measurement_time = meta.publication_time = now.to_msg()
    meta.quality = 1.0
    if valid_s:
        end = now.nanoseconds + int(valid_s * 1e9)
        meta.valid_until = TimeMsg(sec=end // 10**9, nanosec=end % 10**9)
