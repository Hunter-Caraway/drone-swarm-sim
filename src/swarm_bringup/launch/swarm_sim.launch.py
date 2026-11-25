"""Multi-vehicle SITL launch generated from vehicles.yaml (WP-04). In-container only (needs /opt/PX4-Autopilot, gz, MicroXRCEAgent)."""
import os
import re
import shutil

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from swarm_bringup import manifest as mf

PX4_DIR = os.environ.get("PX4_DIR", "/opt/PX4-Autopilot")
# The WP-03 world declares its own <plugin>s, so Gazebo ignores PX4's server.config and the x500 barometer/magnetometer never publish
# ("barometer 0 missing / Found 0 compass" -> no EKF position). src/swarm_world is read-only here, so bringup writes a DERIVED copy of the
# SDF with the missing non-render sensor systems appended (same set PX4's server.config loads, minus rendering Sensors system: no cameras
# until the sensor WPs). Systems already present in the world are not duplicated.
EXTRA_PLUGINS = [("gz-sim-contact-system", "gz::sim::systems::Contact"),
                 ("gz-sim-air-pressure-system", "gz::sim::systems::AirPressure"),
                 ("gz-sim-air-speed-system", "gz::sim::systems::AirSpeed"),
                 ("gz-sim-apply-link-wrench-system", "gz::sim::systems::ApplyLinkWrench"),
                 ("gz-sim-magnetometer-system", "gz::sim::systems::Magnetometer")]
# Simulated-battery fidelity (NOT a flight-safety param; this block leaves every failsafe param alone). PX4 v1.16.2 battery_simulator drains 1/SIM_BAT_DRAIN per second while armed (default 60 s) down
# to a floor of SIM_BAT_MIN_PCT (default 50 %), which in multi-arm/disarm test runs ended in "battery warning" -> "Preflight Fail: Battery unhealthy"
# -> "Arming denied". Pin the simulated battery at 100 % and slow the drain to the param max (86400 s). Applied to every vehicle via PX4's
# documented PX4_PARAM_<name> env override in rcS. [ENG]
SIM_BATTERY_PARAMS = {"PX4_PARAM_SIM_BAT_MIN_PCT": "100", "PX4_PARAM_SIM_BAT_DRAIN": "86400"}
# REQ-SAF-11 configured failsafe (ADR-7, doc 01 §6): on Offboard loss PX4 goes to Hold (loiter). The default 0 (Position) cannot run without
# stick input and falls to PX4's Descend task, which does not hold horizontal position. v1.16.2 commander_params.c: 5 = Hold mode. [ENG]
# This is the ONLY failsafe param changed from the WP-01 baseline; COM_OF_LOSS_T stays 1.0 s (> adapter watchdog 0.5 s).
FAILSAFE_PARAMS = {"PX4_PARAM_COM_OBL_RC_ACT": "5"}
STAGGER_S = 8.0   # [ENG] seconds between PX4 instance starts (WP-01 sim_up.sh value)


def _setup(context):
    repo = LaunchConfiguration("repo_root").perform(context)
    m = mf.load(LaunchConfiguration("manifest").perform(context))
    logd = LaunchConfiguration("log_dir").perform(context); os.makedirs(logd, exist_ok=True)
    world_sdf = mf.resolve_world(m, repo)
    wname = re.search(r'<world name=[\'"]([^\'"]+)', open(world_sdf).read()).group(1)
    if wname != m.world_name:
        raise RuntimeError(f"manifest world.name={m.world_name} but SDF declares {wname}")
    sdf = open(world_sdf).read()
    add = "".join(f"    <plugin filename='{f}' name='{n}'/>\n" for f, n in EXTRA_PLUGINS if f not in sdf)
    world_sdf = "/work/world_derived.sdf"
    open(world_sdf, "w").write(sdf.replace("</world>", add + "  </world>", 1))
    rootfs = "/work/px4_rootfs"
    shutil.rmtree(rootfs, ignore_errors=True)       # fresh PX4 params => airframe defaults plus the overrides above (REQ-SAF-11)
    px4 = os.path.join(PX4_DIR, "build/px4_sitl_default")
    acts = []

    def proc(name, cmd, env=None, cwd=None):
        return ExecuteProcess(cmd=["bash", "-c", f"exec {cmd} > {logd}/{name}.log 2>&1"], cwd=cwd, additional_env=env or {}, output="log", name=name)

    acts.append(proc("gz", f"gz sim -s -r --headless-rendering {world_sdf}",
                     env={"GZ_SIM_SERVER_CONFIG_PATH": f"{PX4_DIR}/src/modules/simulation/gz_bridge/server.config"}))
    # Sim clock: Gazebo server owns time; ROS side gets /clock via ros_gz_bridge; our ROS nodes run use_sim_time:=true.
    acts.append(TimerAction(period=5.0, actions=[proc("clock_bridge", "ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'"),
                                                 proc("xrce_agent", "MicroXRCEAgent udp4 -p 8888")]))
    t = 6.0
    for v in m.vehicles:
        rw = f"{rootfs}/instance_{v.px4_instance}"; os.makedirs(rw, exist_ok=True)
        x, y, z = v.spawn_xyz
        env = {"PX4_UXRCE_DDS_NS": v.namespace.lstrip("/"), "PX4_GZ_STANDALONE": "1", "PX4_GZ_WORLD": m.world_name,
               "PX4_SYS_AUTOSTART": str(m.px4_autostart), "PX4_SIM_MODEL": m.px4_model, "PX4_GZ_MODEL_POSE": f"{x},{y},{z},0,0,0", **SIM_BATTERY_PARAMS, **FAILSAFE_PARAMS}
        acts.append(TimerAction(period=t, actions=[proc(f"px4_{v.px4_instance}", f"{px4}/bin/px4 -i {v.px4_instance} -d {px4}/etc", env=env, cwd=rw)]))
        t += STAGGER_S
    acts.append(TimerAction(period=t, actions=[proc("gcs_heartbeat", f"python3 /opt/swarm_scripts/gcs_heartbeat.py {len(m.vehicles)}")]))
    # WP-23: logged battery_simulator stall detector (one per container, reads each PX4 console; screen output so it shows in `sim logs`).
    instances = ",".join(str(v.px4_instance) for v in m.vehicles)
    acts.append(TimerAction(period=t, actions=[ExecuteProcess(
        cmd=["python3", "-u", "-m", "swarm_bringup.battery_stall_detector", "--instances", instances, "--log-dir", logd],
        output="screen", name="battery_detector")]))
    for v in m.vehicles:
        role = 0 if v.initial_role == "leader" else 1
        acts.append(TimerAction(period=t, actions=[Node(
            package="swarm_px4_adapter", executable="adapter_node", name="px4_adapter", namespace=v.namespace, output="log",
            parameters=[{"use_sim_time": True, "vehicle_id": v.id, "mav_system_id": v.mav_system_id,
                         "spawn_enu": list(v.spawn_xyz), "role": role}])]))
    acts.append(TimerAction(period=t, actions=[ExecuteProcess(cmd=["bash", "-c", f"echo READY swarm vehicles={len(m.vehicles)} | tee {logd}/ready.log"], output="screen")]))
    return acts


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("manifest", default_value="/opt/swarm_repo/config/vehicles.yaml"),
        DeclareLaunchArgument("repo_root", default_value="/opt/swarm_repo"),
        DeclareLaunchArgument("log_dir", default_value="/work/logs"),
        OpaqueFunction(function=_setup),
    ])
