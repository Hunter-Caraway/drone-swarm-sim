from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    ns, role = LC('vehicle_ns'), LC('role')
    return LaunchDescription([
        DeclareLaunchArgument('vehicle_ns', default_value='uav_1'),
        DeclareLaunchArgument('role', default_value='scout'),
        DeclareLaunchArgument('require_map', default_value='true'),
        DeclareLaunchArgument('boundary_yaml', default_value=''),
        DeclareLaunchArgument('clearance_provider', default_value=''),
        Node(package='swarm_safety', executable='command_arbiter', namespace=ns, parameters=[{'role': role}]),
        Node(package='swarm_safety', executable='safety_gate', namespace=ns, parameters=[{
            'vehicle_id': ns, 'require_map': ParameterValue(LC('require_map'), value_type=bool), 'boundary_yaml': LC('boundary_yaml'),
            'clearance_provider': LC('clearance_provider')}]),
    ])
