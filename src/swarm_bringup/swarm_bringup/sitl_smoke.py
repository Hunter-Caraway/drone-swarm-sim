#!/usr/bin/env python3
"""WP-23 multi-vehicle SITL smoke flight: arm -> takeoff -> land on the listed vehicles. Run inside the sim container:
`python3 -m swarm_bringup.sitl_smoke [--vehicles uav_1,uav_2]`.

Test driver only (stand-in command source, as wp04_acceptance). Observes adapter status and PX4 `fmu/out/*`; no simulator truth.
There is deliberately no command retry: a refused arm or a lost command fails the run. Prints `SMOKE_OK` / `SMOKE_FAIL <step>` plus an
`EVIDENCE {json}` line. Altitude and timeouts are [ENG].
"""
import argparse
import json
import sys
import time

import rclpy

from swarm_bringup import manifest as mf
from swarm_bringup.wp04_acceptance import MANIFEST, Driver

ALT_M = 8.0


def flight(d, ids):
    ev = {"vehicles": ids, "alt_m": ALT_M}
    t0 = time.time()
    def armable(i):
        # PX4's preflight flag refers to the CURRENT mode. After a flight the disarmed vehicle rests in Offboard with no stream, so the flag is
        # false there by design (the adapter's arm path starts the stream itself, as WP-04 `land` exercises); before a first flight require it.
        return d.vstat[i].pre_flight_checks_pass or d.offboard(i)

    ready = d.wait(lambda: all(
        i in d.status and i in d.vstat and i in d.landd and "no_position_estimate" not in d.status[i].health_flags
        and armable(i) and d.landd[i].landed and not d.armed(i)
        and d.cmd_pub[i].get_subscription_count() > 0 for i in ids), 180)
    ev["ready_after_s"] = round(time.time() - t0, 1)
    if not ready:
        ev["not_ready"] = {i: {"status": i in d.status, "vehicle_status": i in d.vstat,
                               "preflight_pass": bool(d.vstat[i].pre_flight_checks_pass) if i in d.vstat else None,
                               "health": list(d.status[i].health_flags) if i in d.status else None,
                               "command_subs": d.cmd_pub[i].get_subscription_count()} for i in ids}
        return "ready", ev
    failsafe = set()

    def step(name, timeout, **kw):
        """Send `name` to every vehicle at once and wait for all completed acks."""
        cids = {i: f"smoke-{name}-{i}-{int(t0 * 1000)}" for i in ids}
        for i in ids:
            d.send(i, i, name, cids[i], **kw)

        def done():
            failsafe.update(i for i in ids if d.vstat[i].failsafe)
            return all(d.ack_stage(i, cids[i], "completed") for i in ids)
        start = time.time()
        ok = d.wait(done, timeout)
        ev[name] = {"ok": ok, "s": round(time.time() - start, 1),
                    "detail": {i: [(a.stage, a.detail) for a in d.acks[i] if a.command_id == cids[i]][-1:] for i in ids}}
        return ok

    if not step("arm", 30):
        return "arm", ev
    if not step("takeoff", 90, alt_m=ALT_M):
        return "takeoff", ev
    d.spin(3.0)
    ev["alt_agl_m"] = {i: round(d.status[i].alt_agl_m, 2) for i in ids}
    if not all(d.armed(i) and abs(d.status[i].alt_agl_m - ALT_M) <= 1.5 for i in ids):
        return "airborne", ev
    if not step("land", 120):
        return "land", ev
    if not d.wait(lambda: all(not d.armed(i) and d.landd[i].landed for i in ids), 20):
        return "disarmed", ev
    ev["failsafe_seen"] = sorted(failsafe)
    return ("failsafe" if failsafe else None), ev


def main():
    m = mf.load(MANIFEST)
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--vehicles", default=",".join(v.id for v in m.vehicles))
    a = ap.parse_args()
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true"])
    d = Driver(m)
    try:
        failed, ev = flight(d, a.vehicles.split(","))
    finally:
        d.destroy_node(); rclpy.try_shutdown()
    print(f"EVIDENCE {json.dumps(ev, default=str)}")
    print(f"SMOKE_FAIL {failed}" if failed else "SMOKE_OK")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
