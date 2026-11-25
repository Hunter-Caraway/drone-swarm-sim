"""Operator HUD for a running swarm (sim only): rosbridge websocket + static HTTP server for the built swarm_dashboard.

  ros2 launch swarm_bringup hud.launch.py            (normally via src/swarm_dashboard/scripts/hud_up.sh on the host)

The bridge is restricted (rosbridge topics_pub_glob / topics_sub_glob): websocket clients may publish only /operator/request and
subscribe only the HUD's topics; services, actions and parameters are closed and no rosapi node is started. This complements the
runtime guard inside the HUD (REQ-HUD-10); it does not authenticate clients.
The vehicle list comes from the manifest and is served to the page as config.json.
"""
import json
import os
import shutil

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from swarm_bringup import manifest as mf

REQUEST_TOPIC = '/operator/request'
ACK_TOPIC = '/operator/ack'
VEHICLE_TOPICS = ('agent/status', 'safety/events', 'cmd/active_source')


def glob_list(items):
    """rosbridge glob parameter syntax: "['a', 'b']" (an empty list matches nothing)."""
    return ParameterValue('[' + ', '.join(f"'{i}'" for i in items) + ']', value_type=str)


def _setup(context):
    arg = lambda n: LC(n).perform(context)
    manifest = mf.load(arg('manifest'))
    static, out = arg('static_dir'), arg('serve_dir')
    ws_port, http_port = int(arg('ws_port')), int(arg('http_port'))
    for f in ('index.html', 'app.js'):
        if not os.path.isfile(os.path.join(static, f)):
            raise RuntimeError(f'{static}/{f} missing: build the HUD first (src/swarm_dashboard: npm ci && node build.mjs)')
    os.makedirs(out, exist_ok=True)
    for f in ('index.html', 'app.js'):
        shutil.copyfile(os.path.join(static, f), os.path.join(out, f))
    vehicles = [{'id': v.id, 'namespace': v.namespace, 'initial_role': v.initial_role} for v in manifest.vehicles]
    config = {'vehicles': vehicles, 'ws_port': int(arg('ws_public_port') or ws_port)}
    with open(os.path.join(out, 'config.json'), 'w') as f:
        json.dump(config, f)
    subscribe = [ACK_TOPIC] + [f'{v.namespace}/{t}' for v in manifest.vehicles for t in VEHICLE_TOPICS]
    return [
        LogInfo(msg=f'HUD (sim only): http :{http_port}, rosbridge :{ws_port}, publish allow-list [{REQUEST_TOPIC}]'),
        Node(package='rosbridge_server', executable='rosbridge_websocket', name='rosbridge_websocket', output='screen', parameters=[{
            'port': ws_port, 'topics_pub_glob': glob_list([REQUEST_TOPIC]), 'topics_sub_glob': glob_list(subscribe),
            'services_glob': glob_list([]), 'actions_glob': glob_list([]), 'params_glob': glob_list([])}]),
        ExecuteProcess(cmd=['python3', '-m', 'http.server', str(http_port), '--directory', out], output='log', name='hud_http'),
    ]


def generate_launch_description():
    repo = '/opt/swarm_repo'
    defaults = {'manifest': f'{repo}/config/vehicles.yaml', 'static_dir': f'{repo}/src/swarm_dashboard/dist',
                'serve_dir': '/work/hud', 'ws_port': '9090', 'http_port': '8080', 'ws_public_port': ''}
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
                             + [OpaqueFunction(function=_setup)])
