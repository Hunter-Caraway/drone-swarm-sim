#!/usr/bin/env python3
"""WP-23: logged detector for a stalled PX4 SITL `battery_simulator` (sim infrastructure only, stdlib only, no ROS).

Observed fault: PX4's simulated battery sometimes stops publishing `battery_status` while the module still reports "running"; PX4 then
refuses to arm or trips a failsafe. This process polls every PX4 instance through the PX4 console client binaries (the uORB topic itself, so
DDS discovery cannot hide or fake the fault; no simulator truth is read). A stale topic is logged loudly, recorded as a JSON event, and
recovered: (1) `battery_simulator stop` + `start`; (2) if that does not bring fresh samples back, restart that vehicle's PX4 process (attached
to its existing Gazebo model). A vehicle restart loses in-flight state, so a test run that needed one must not count as clean.

Nothing is ever recovered silently: every detection and outcome is printed and appended to <log-dir>/battery_stall_events.jsonl.
All thresholds are [ENG] (engineering choices, not research-established).

  battery_stall_detector.py --instances 0,1,2 [--log-dir /work/logs]     # run forever
  battery_stall_detector.py --restart-vehicle 2                          # one-shot vehicle restart (forced test of fallback step 2)
"""
import argparse
import json
import os
import re
import signal
import subprocess
import sys
import time

PX4_BIN = os.path.join(os.environ.get("PX4_DIR", "/opt/PX4-Autopilot"), "build/px4_sitl_default/bin")
POLL_S = 1.0              # [ENG] poll period per sweep over all instances
STALE_S = 2.0             # [ENG] battery_status age (PX4 time) treated as stale; the module publishes at 100 Hz
STRIKES = 2               # [ENG] consecutive stale polls before declaring a stall
BOOT_GRACE_S = 60.0       # [ENG] wall seconds after an instance answers before "never published" counts as a stall
RECOVER_WAIT_S = 10.0     # [ENG] wall seconds to see a fresh sample after a module restart
VEHICLE_WAIT_S = 90.0     # [ENG] wall seconds to see a fresh sample after a vehicle restart
MODULE_ATTEMPTS = 2       # [ENG] module restarts tried before the vehicle restart
MAX_VEHICLE_RESTARTS = 1  # [ENG] per instance per detector lifetime
CLIENT_TIMEOUT_S = 15.0   # [ENG] PX4 client call timeout (`stop` itself waits up to 5 s PX4 time)
REMIND_S = 30.0           # [ENG] re-log period while a stall stays unrecovered
SUMMARY_S = 60.0          # [ENG] "alive" summary period


class Px4:
    """The PX4 console, one instance at a time. Replaced by a fake in unit tests."""

    def __init__(self, bin_dir=PX4_BIN):
        self.bin = bin_dir

    def _run(self, instance, module, *args):
        try:
            r = subprocess.run([f"{self.bin}/px4-{module}", "--instance", str(instance), *args], capture_output=True, text=True,
                               timeout=CLIENT_TIMEOUT_S)
        except (subprocess.TimeoutExpired, OSError) as e:
            return None, f"{type(e).__name__}: {e}"
        return r.returncode, r.stdout + r.stderr

    def sample(self, instance):
        """-> (state, age_s): state 'down' (no PX4 server) | 'error' | 'never' (nothing published) | 'ok' (age_s valid)."""
        rc, out = self._run(instance, "listener", "battery_status", "-n", "1")
        if rc is None:
            return "error", None
        if "PX4 server not running" in out:
            return "down", None
        m = re.search(r"timestamp:\s*\d+\s*\(([0-9.]+) seconds ago\)", out)
        if m:
            return "ok", float(m.group(1))
        if "never published" in out:
            return "never", None
        return "error", None

    def module_status(self, instance):
        rc, out = self._run(instance, "battery_simulator", "status")
        if rc is None:
            return "unresponsive"
        if "not running" in out:
            return "not_running"
        return "running" if "running" in out else "unknown"

    def restart_module(self, instance):
        s_rc, s_out = self._run(instance, "battery_simulator", "stop")
        rc, out = self._run(instance, "battery_simulator", "start")
        return {"stop_rc": s_rc, "start_rc": rc, "output": (s_out + out).strip()[-400:]}

    def armed(self, instance):
        rc, out = self._run(instance, "listener", "vehicle_status", "-n", "1")
        m = re.search(r"arming_state:\s*(\d+)", out or "")
        return None if not m else m.group(1) == "2"          # vehicle_status_s::ARMING_STATE_ARMED

    def pid(self, instance):
        found = find_px4(instance)
        return found[0] if found else None

    def restart_vehicle(self, instance):
        """Kill the instance's PX4 process and start it again with the same argv/env/cwd/log, attached to its existing Gazebo model."""
        found = find_px4(instance)
        if not found:
            return {"ok": False, "error": "px4 process not found"}
        pid, argv = found
        proc = f"/proc/{pid}"
        env = dict(kv.split("=", 1) for kv in open(f"{proc}/environ", errors="replace").read().split("\0") if "=" in kv)
        cwd = os.readlink(f"{proc}/cwd")
        out = os.readlink(f"{proc}/fd/1")
        model = env.get("PX4_SIM_MODEL", "")
        if model.startswith("gz_"):
            env["PX4_GZ_MODEL_NAME"] = f"{model[3:]}_{instance}"   # px4-rc.gzsim: attach instead of spawning a second model
        os.kill(pid, signal.SIGKILL)
        end = time.time() + 10
        while time.time() < end and _alive(pid):
            time.sleep(0.2)
        if _alive(pid):
            return {"ok": False, "error": f"pid {pid} did not exit"}
        log = open(out, "a") if os.path.isfile(out) else None
        new = subprocess.Popen(argv, cwd=cwd, env=env, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        return {"ok": True, "old_pid": pid, "new_pid": new.pid, "log": out}


def _alive(pid):
    try:
        return open(f"/proc/{pid}/stat").read().rsplit(")", 1)[1].split()[0] != "Z"
    except OSError:
        return False


def find_px4(instance):
    for d in os.listdir("/proc"):
        if not d.isdigit():
            continue
        try:
            argv = open(f"/proc/{d}/cmdline", errors="replace").read().split("\0")[:-1]
        except OSError:
            continue
        if argv and os.path.basename(argv[0]) == "px4" and "-i" in argv[:-1] and argv[argv.index("-i") + 1] == str(instance):
            return int(d), argv
    return None


class Detector:
    def __init__(self, px4, instances, log_dir, clock=time.monotonic, sleep=time.sleep):
        self.px4, self.clock, self.sleep = px4, clock, sleep
        os.makedirs(log_dir, exist_ok=True)
        self.events_path = os.path.join(log_dir, "battery_stall_events.jsonl")
        self.log_path = os.path.join(log_dir, "battery_detector.log")
        open(self.events_path, "w").close()       # /work persists across containers: every bringup starts with an empty record
        open(self.log_path, "w").close()
        self.s = {i: {"first_up": None, "seen": False, "strikes": 0, "errors": 0, "vehicle_restarts": 0, "failed_at": None, "pid": None}
                  for i in instances}
        self.stalls = self.recovered = self.failed = 0

    def log(self, text):
        line = f"[battery_detector {time.strftime('%H:%M:%S')}] {text}"
        print(line, flush=True)
        with open(self.log_path, "a") as f:
            f.write(line + "\n")

    def event(self, name, instance, **kw):
        rec = {"event": name, "instance": instance, "wall_time": round(time.time(), 3), **kw}
        with open(self.events_path, "a") as f:
            f.write(json.dumps(rec) + "\n")
        self.log(f"BATTERY_STALL_EVENT {name} instance={instance} " + " ".join(f"{k}={v!r}" for k, v in kw.items()))

    def poll(self, i):
        st = self.s[i]
        pid = self.px4.pid(i)
        if pid and st["pid"] and pid != st["pid"]:      # a new PX4 process is booting: boot grace applies again
            self.event("instance_restarted", i, old_pid=st["pid"], new_pid=pid)
            st.update(first_up=None, seen=False, strikes=0, failed_at=None)
        st["pid"] = pid or st["pid"]
        state, age = self.px4.sample(i)
        if state == "down":
            if st["first_up"] is not None:
                self.event("instance_down", i, note="PX4 server no longer answers; not restarted by this detector")
                st.update(first_up=None, seen=False, strikes=0, failed_at=None)
            return
        if st["first_up"] is None:
            st["first_up"] = self.clock()
        if state == "error":
            st["errors"] += 1
            if st["errors"] == 3:
                self.event("poll_error", i, note="PX4 console did not give a readable battery_status 3 polls in a row")
            return
        st["errors"] = 0
        if state == "ok" and age <= STALE_S:
            if st["failed_at"] is not None:
                self.event("fresh_again", i, age_s=age, note="battery_status resumed after a failed recovery")
                st["failed_at"] = None
            elif not st["seen"]:
                self.log(f"instance {i}: battery_status fresh; monitoring")
            st.update(seen=True, strikes=0)
            return
        if not st["seen"] and self.clock() - st["first_up"] < BOOT_GRACE_S:
            return
        st["strikes"] += 1
        if st["strikes"] < STRIKES:
            return
        if st["failed_at"] is not None:
            if self.clock() - st["failed_at"] >= REMIND_S:
                self.log(f"!!! instance {i}: battery_status STILL stale; recovery already failed")
                st["failed_at"] = self.clock()
            return
        self.recover(i, age)

    def fresh_within(self, i, timeout):
        end = self.clock() + timeout
        while self.clock() < end:
            state, age = self.px4.sample(i)
            if state == "ok" and age <= STALE_S:
                return True
            self.sleep(0.5)
        return False

    def recover(self, i, age):
        st, t0 = self.s[i], self.clock()
        self.stalls += 1
        self.log(f"!!! BATTERY SIMULATOR STALL on PX4 instance {i} !!!")
        self.event("stall_detected", i, age_s=age, stale_threshold_s=STALE_S, module_status=self.px4.module_status(i), armed=self.px4.armed(i))
        for attempt in range(1, MODULE_ATTEMPTS + 1):
            self.event("module_restart", i, attempt=attempt, **self.px4.restart_module(i))
            if self.fresh_within(i, RECOVER_WAIT_S):
                return self._ok(i, "module_restart", t0)
        if st["vehicle_restarts"] < MAX_VEHICLE_RESTARTS:
            st["vehicle_restarts"] += 1
            self.event("vehicle_restart", i, armed=self.px4.armed(i), note="in-flight state is lost; do not count this run as clean",
                       **self.px4.restart_vehicle(i))
            if self.fresh_within(i, VEHICLE_WAIT_S):
                return self._ok(i, "vehicle_restart", t0)
        self.failed += 1
        st.update(strikes=0, failed_at=self.clock())
        self.event("recovery_failed", i, after_s=round(self.clock() - t0, 1))

    def _ok(self, i, method, t0):
        self.recovered += 1
        self.s[i].update(seen=True, strikes=0, failed_at=None)
        self.event("recovered", i, method=method, after_s=round(self.clock() - t0, 1))

    def run(self):
        self.log(f"started: instances={list(self.s)} stale>{STALE_S}s x{STRIKES} polls [ENG]; events -> {self.events_path}")
        last = self.clock()
        while True:
            for i in self.s:
                self.poll(i)
            if self.clock() - last >= SUMMARY_S:
                last = self.clock()
                up = [i for i, s in self.s.items() if s["seen"]]
                self.log(f"alive: monitoring={up} stalls={self.stalls} recovered={self.recovered} failed={self.failed}")
            self.sleep(POLL_S)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--instances", help="comma-separated PX4 instance ids")
    ap.add_argument("--log-dir", default="/work/logs")
    ap.add_argument("--restart-vehicle", type=int, metavar="INSTANCE")
    a = ap.parse_args(argv)
    if a.restart_vehicle is not None:
        r = Px4().restart_vehicle(a.restart_vehicle)
        print(f"BATTERY_STALL_MANUAL vehicle_restart instance={a.restart_vehicle} {json.dumps(r)}", flush=True)
        return 0 if r["ok"] else 1
    if not a.instances:
        ap.error("--instances is required")
    try:
        Detector(Px4(), [int(x) for x in a.instances.split(",")], a.log_dir).run()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
