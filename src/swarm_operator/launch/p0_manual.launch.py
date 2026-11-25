"""Manual Leader path for the P0 sim prototype: operator gateway + the leader's velocity_shaper (+ optionally its arbiter and gate),
and the gamepad nodes only when a controller device exists.

`enforce_leader_admissible` defaults to true (REQ-SAF-7 in force). No component publishes a leader-admissible volume yet, so with the
default the gate rejects every horizontal leader motion. Passing false is an explicit, sim-only P0 relaxation [ENG] pending swarm_envelope.
"""
import glob

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node


def _setup(context):
    arg = lambda n: LC(n).perform(context)
    flag = lambda n: arg(n).lower() == 'true'
    leader, sim = arg('leader_id'), flag('use_sim_time')
    base = {'use_sim_time': sim}
    nodes = [Node(package='swarm_operator', executable='operator_gateway', parameters=[{**base, 'leader_id': leader}]),
             Node(package='swarm_operator', executable='velocity_shaper', namespace=leader, parameters=[base])]
    if flag('with_safety_chain'):
        if not flag('enforce_leader_admissible'):
            nodes.append(LogInfo(msg='PROTOTYPE (sim only): leader-admissible check REQ-SAF-7 is DISABLED for the leader'))
        nodes += [
            Node(package='swarm_safety', executable='command_arbiter', namespace=leader,
                 parameters=[{**base, 'role': 'leader', 'vehicle_id': leader}]),
            Node(package='swarm_safety', executable='safety_gate', namespace=leader, parameters=[{
                **base, 'vehicle_id': leader, 'require_map': flag('require_map'), 'boundary_yaml': arg('boundary_yaml'),
                'enforce_leader_admissible': flag('enforce_leader_admissible')}])]
    pads = sorted(glob.glob('/dev/input/js*'))
    if arg('gamepad') == 'auto' and pads:
        nodes += [Node(package='joy', executable='game_controller_node'),
                  Node(package='swarm_operator', executable='gamepad_mapper')]
    else:
        nodes.append(LogInfo(msg=f'gamepad nodes not started (gamepad={arg("gamepad")}, devices={pads}); use /operator/request'))
    return nodes


def generate_launch_description():
    defaults = {'leader_id': 'uav_1', 'use_sim_time': 'false', 'with_safety_chain': 'true', 'require_map': 'true',
                'boundary_yaml': '', 'enforce_leader_admissible': 'true', 'gamepad': 'auto'}
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
                             + [OpaqueFunction(function=_setup)])
