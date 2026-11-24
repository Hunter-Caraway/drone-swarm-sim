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


def effective_time(m: Meta, rx: float) -> float:
    """Time used for REQ-SAF-10 age checks: the OLDER of receipt time and meta.measurement_time, so a relayed or re-published
    message never looks younger than its data (REQ-ENV-4), and a future stamp never extends freshness past receipt.
    An unstamped message (measurement_time 0) is stale: fail safe [ENG]."""
    t = stamp_s(m.measurement_time)
    return min(rx, t) if t > 0.0 else -math.inf


def expiry_time(m: Meta) -> float:
    """meta.valid_until in seconds; +inf when unset (the age timeout still applies)."""
    t = stamp_s(m.valid_until)
    return t if t > 0.0 else math.inf


def time_msg(seconds: float) -> TimeMsg:
    ns = int(round(seconds * 1e9))
    return TimeMsg(sec=ns // 10**9, nanosec=ns % 10**9)
