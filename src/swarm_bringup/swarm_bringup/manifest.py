"""vehicles.yaml manifest loader + validator (REQ-ID-1..3).

Required per vehicle (REQ-ID-1): id, px4_instance, mav_system_id, dds_client_key, namespace, gz_model_name, frames{odom,base_link,sensors},
spawn_pose_enu{x,y,z,yaw}, comms_endpoints, plus initial_role (REQ-ID-3: role is independent of identity).
Rules: namespace == "/" + id and matches ^/uav_[1-9][0-9]*$ for EVERY vehicle incl. px4_instance 0 (REQ-ID-2); ids/instances/sysids/keys/namespaces unique;
mav_system_id == dds_client_key == px4_instance + 1 (PX4 v1.16.2 rcS sets both from the instance) [ENG].
"""
import os
import re
from dataclasses import dataclass, field

import yaml

ROLES = ("leader", "scout")
_NS = re.compile(r"^/uav_[1-9][0-9]*$")
_REQ = ("id", "px4_instance", "mav_system_id", "dds_client_key", "namespace", "gz_model_name", "frames", "spawn_pose_enu",
        "comms_endpoints", "initial_role")


class ManifestError(ValueError):
    pass


@dataclass
class Vehicle:
    id: str
    px4_instance: int
    mav_system_id: int
    dds_client_key: int
    namespace: str
    gz_model_name: str
    initial_role: str
    frames: dict
    spawn_pose_enu: dict
    comms_endpoints: dict

    @property
    def spawn_xyz(self):
        p = self.spawn_pose_enu
        return (float(p["x"]), float(p["y"]), float(p["z"]))


@dataclass
class Manifest:
    world_name: str
    world_sdf: str
    px4_model: str
    px4_autostart: int
    bands_m_agl: dict
    vehicles: list = field(default_factory=list)

    def by_id(self, vid):
        return next(v for v in self.vehicles if v.id == vid)


def parse(doc):
    if not isinstance(doc, dict) or doc.get("schema_version") != 1:
        raise ManifestError("schema_version must be 1")
    try:
        w, px = doc["world"], doc["px4"]
        m = Manifest(w["name"], w["sdf"], px["model"], int(px["autostart"]), doc["bands_m_agl"])
        raw = doc["vehicles"]
    except KeyError as e:
        raise ManifestError(f"missing top-level key {e}")
    if not raw:
        raise ManifestError("no vehicles")
    for r in raw:
        miss = [k for k in _REQ if k not in r]
        if miss:
            raise ManifestError(f"vehicle {r.get('id')} missing {miss}")
        if not set(("x", "y", "z", "yaw")) <= set(r["spawn_pose_enu"]):
            raise ManifestError(f"{r['id']}: spawn_pose_enu needs x,y,z,yaw")
        if not set(("odom", "base_link", "sensors")) <= set(r["frames"]):
            raise ManifestError(f"{r['id']}: frames needs odom, base_link, sensors")
        if r["initial_role"] not in ROLES:
            raise ManifestError(f"{r['id']}: initial_role must be one of {ROLES}")
        v = Vehicle(**{k: r[k] for k in _REQ})
        if not _NS.match(v.namespace) or v.namespace != "/" + v.id:
            raise ManifestError(f"{v.id}: namespace must be '/{v.id}' (explicit /uav_N for every vehicle, REQ-ID-2); got {v.namespace}")
        if v.mav_system_id != v.px4_instance + 1 or v.dds_client_key != v.px4_instance + 1:
            raise ManifestError(f"{v.id}: mav_system_id and dds_client_key must equal px4_instance+1 (PX4 SITL rcS)")
        m.vehicles.append(v)
    for attr in ("id", "px4_instance", "mav_system_id", "dds_client_key", "namespace", "gz_model_name"):
        vals = [getattr(v, attr) for v in m.vehicles]
        if len(set(vals)) != len(vals):
            raise ManifestError(f"duplicate {attr}: {vals}")
    return m


def load(path):
    with open(path) as f:
        return parse(yaml.safe_load(f))


def resolve_world(m, repo_root):
    return os.path.join(repo_root, m.world_sdf)


def main(argv=None):
    import sys
    path = (argv or sys.argv[1:] or ["config/vehicles.yaml"])[0]
    m = load(path)
    print(f"manifest OK: {len(m.vehicles)} vehicles " + ",".join(f"{v.id}(inst{v.px4_instance},sys{v.mav_system_id},{v.initial_role})" for v in m.vehicles))


if __name__ == "__main__":
    main()
