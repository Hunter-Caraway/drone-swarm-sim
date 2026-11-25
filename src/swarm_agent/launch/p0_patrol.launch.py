"""P0 PROTOTYPE patrol stack (sim only) on top of a running `scripts/sim up --swarm`: per vehicle command_arbiter, safety_gate,
phase_relay and swarm_agent; plus the operator gateway and the leader's velocity_shaper (manual takeover).

Safe defaults: `require_map` and `enforce_leader_admissible` are TRUE here. No component publishes an occupancy map or a leader-admissible
volume yet, so with these defaults the gate rejects the patrol setpoints (vehicles take off, then hold). Use p0_demo.launch.py to fly.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from swarm_bringup import manifest as mf

REPO = '/opt/swarm_repo'


def _setup(context):
    arg = lambda n: LC(n).perform(context)
    flag = lambda n: arg(n).lower() == 'true'
    sim, boundary = flag('use_sim_time'), arg('boundary_yaml')
    manifest = mf.load(arg('manifest'))
    leaders = [v.id for v in manifest.vehicles if v.initial_role == 'leader']
    if len(leaders) != 1:
        raise RuntimeError(f'the manifest must name exactly one leader, got {leaders}')
    nodes = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(FindPackageShare('swarm_operator').perform(context), 'launch', 'p0_manual.launch.py')),
        launch_arguments={'leader_id': leaders[0], 'use_sim_time': str(sim).lower(), 'with_safety_chain': 'false',
                          'gamepad': arg('gamepad')}.items())]
    for v in manifest.vehicles:
        base = {'use_sim_time': sim, 'vehicle_id': v.id}
        nodes += [
            Node(package='swarm_safety', executable='command_arbiter', namespace=v.id,
                 parameters=[{**base, 'role': v.initial_role}]),
            Node(package='swarm_safety', executable='safety_gate', namespace=v.id,
                 parameters=[{**base, 'boundary_yaml': boundary, 'require_map': flag('require_map'),
                              'enforce_leader_admissible': flag('enforce_leader_admissible')}],
                 remappings=[('status', 'agent/status')]),          # mission phase from phase_relay; same pose and meta times
            Node(package='swarm_agent', executable='phase_relay', namespace=v.id,
                 parameters=[{'use_sim_time': sim, 'role': v.initial_role}]),
            Node(package='swarm_agent', executable='agent', namespace=v.id,
                 parameters=[{**base, 'boundary_yaml': boundary, 'patrol_yaml': arg('patrol_yaml')}])]
    return nodes


def generate_launch_description():
    defaults = {'manifest': f'{REPO}/config/vehicles.yaml', 'boundary_yaml': f'{REPO}/src/swarm_world/config/boundary.yaml',
                'patrol_yaml': '', 'use_sim_time': 'true', 'require_map': 'true', 'enforce_leader_admissible': 'true',
                'gamepad': 'auto'}
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
                             + [OpaqueFunction(function=_setup)])
