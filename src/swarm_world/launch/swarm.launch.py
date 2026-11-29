"""Bring up the whole swarm-search proof demo.

  Gazebo (arena world) + N kinematic lidar drones + ros_gz bridges + clock
  + occupancy-grid mapping + frontier exploration + RViz.

Args:
  num_drones (int, default 3)   viewer (bool, default true)   port (int, default 8088)
  headless (bool, default true) -> Gazebo server only (no GUI); gui/headless kept for completeness.
The 2-D map is served by the web_viewer at http://localhost:<port>/ (this host is Wayland-only, so
RViz/Gazebo GUIs cannot open; the browser page renders natively).
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            TimerAction)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

COLORS = ["1 0.85 0.1", "0.1 0.6 1.0", "0.3 1.0 0.4", "1.0 0.4 0.8",
          "0.9 0.5 0.2", "0.6 0.6 1.0", "1.0 0.3 0.3", "0.2 0.95 0.9"]
# Spawn points (x, y): along the corridor just inside the single (west) entrance, so the swarm
# enters as a real building search would and fans out east. (apartment corridor is y in [-2, 2].)
STARTS = [(-21.0, 0.8), (-19.0, -0.8), (-17.0, 0.8), (-15.0, -0.8),
          (-13.0, 0.8), (-11.0, -0.8), (-9.0, 0.8), (-7.0, -0.8)]
# Per-world map footprint bound [xmin, xmax, ymin, ymax] and grid half-extent.
WORLD_FOOTPRINT = {"apartment": ([-23.0, 23.0, -17.0, 17.0], 24.0)}


def _setup(context, *args, **kwargs):
    pkg = get_package_share_directory("swarm_world")
    world_name = LaunchConfiguration("world").perform(context)
    world = os.path.join(pkg, "worlds", f"{world_name}.sdf")
    template = open(os.path.join(pkg, "models", "search_drone", "model.sdf.in")).read()

    n = int(LaunchConfiguration("num_drones").perform(context))
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"
    headless = LaunchConfiguration("headless").perform(context).lower() == "true"
    want_viewer = LaunchConfiguration("viewer").perform(context).lower() == "true"
    want_slam = LaunchConfiguration("slam").perform(context).lower() == "true"
    port = int(LaunchConfiguration("port").perform(context))
    drones = [f"uav_{i+1}" for i in range(n)]

    tmpdir = tempfile.mkdtemp(prefix="swarm_models_")
    actions = []

    # Gazebo. -s = server only (headless); -g not used, GUI follows the server by default.
    gz_args = "-r -v1"
    if headless or not gui:
        gz_args += " -s"
    actions.append(ExecuteProcess(
        cmd=["gz", "sim", world] + gz_args.split(),
        output="screen"))

    # ros_gz bridge config (clock + per-drone cmd_vel / pose / scan).
    bridge = [{
        "ros_topic_name": "/clock", "gz_topic_name": "/clock",
        "ros_type_name": "rosgraph_msgs/msg/Clock", "gz_type_name": "gz.msgs.Clock",
        "direction": "GZ_TO_ROS",
    }]
    spawns = []
    for i, d in enumerate(drones):
        x, y = STARTS[i % len(STARTS)]
        sdf = template.replace("{NAME}", d).replace("{COLOR}", COLORS[i % len(COLORS)])
        path = os.path.join(tmpdir, f"{d}.sdf")
        with open(path, "w") as fh:
            fh.write(sdf)
        spawns.append(Node(
            package="ros_gz_sim", executable="create", output="screen",
            arguments=["-world", world_name, "-file", path, "-name", d,
                       "-x", str(x), "-y", str(y), "-z", "1.0"]))
        bridge += [
            {"ros_topic_name": f"/{d}/cmd_vel", "gz_topic_name": f"/model/{d}/cmd_vel",
             "ros_type_name": "geometry_msgs/msg/Twist", "gz_type_name": "gz.msgs.Twist",
             "direction": "ROS_TO_GZ"},
            # In SLAM mode the ground-truth pose goes to /<d>/pose_true (odom_sim reads it, slam_node
            # does not); slam_node then publishes the ESTIMATED /<d>/pose that mapping/explore use.
            {"ros_topic_name": f"/{d}/pose_true" if want_slam else f"/{d}/pose",
             "gz_topic_name": f"/model/{d}/pose",
             "ros_type_name": "geometry_msgs/msg/PoseStamped", "gz_type_name": "gz.msgs.Pose",
             "direction": "GZ_TO_ROS"},
            {"ros_topic_name": f"/{d}/scan", "gz_topic_name": f"/{d}/scan",
             "ros_type_name": "sensor_msgs/msg/LaserScan", "gz_type_name": "gz.msgs.LaserScan",
             "direction": "GZ_TO_ROS"},
        ]

    import yaml
    bridge_cfg = os.path.join(tmpdir, "bridge.yaml")
    with open(bridge_cfg, "w") as fh:
        yaml.safe_dump(bridge, fh)

    bridge_node = Node(
        package="ros_gz_bridge", executable="parameter_bridge", output="screen",
        parameters=[{"config_file": bridge_cfg, "use_sim_time": True}])

    footprint, half_extent = WORLD_FOOTPRINT.get(world_name, ([0.0, 0.0, 0.0, 0.0], 29.0))
    explore = Node(package="swarm_search", executable="explore_node", output="screen",
                   parameters=[{"drones": drones, "max_speed": 1.6, "obstacle_dist": 2.5,
                                "separation_dist": 1.8, "use_sim_time": True}])
    viewer = Node(package="swarm_search", executable="web_viewer", output="screen",
                  parameters=[{"port": port, "use_sim_time": True}])

    if want_slam:
        # SLAM: odometry drifts from truth; slam_node localizes by scan matching and builds the map.
        map_nodes = [
            Node(package="swarm_search", executable="odom_sim_node", output="screen",
                 parameters=[{"drones": drones, "use_sim_time": True}]),
            Node(package="swarm_search", executable="slam_node", output="screen",
                 parameters=[{"drones": drones, "half_extent": half_extent,
                              "footprint": footprint, "use_sim_time": True}]),
            Node(package="swarm_search", executable="slam_eval_node", output="screen",
                 parameters=[{"drones": drones, "use_sim_time": True}]),
        ]
    else:
        # Ground-truth baseline: mapping reads true pose directly.
        map_nodes = [Node(package="swarm_search", executable="mapping_node", output="screen",
                          parameters=[{"drones": drones, "half_extent": half_extent,
                                       "footprint": footprint, "use_sim_time": True}])]

    # Give Gazebo a few seconds, then spawn drones; then bring up bridge + algorithm + viewer.
    actions.append(TimerAction(period=4.0, actions=spawns))
    post = [bridge_node] + map_nodes + [explore] + ([viewer] if want_viewer else [])
    actions.append(TimerAction(period=7.0, actions=post))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("num_drones", default_value="8"),
        DeclareLaunchArgument("world", default_value="apartment"),
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("headless", default_value="true"),
        DeclareLaunchArgument("viewer", default_value="true"),
        DeclareLaunchArgument("slam", default_value="false"),
        DeclareLaunchArgument("port", default_value="8088"),
        OpaqueFunction(function=_setup),
    ])
