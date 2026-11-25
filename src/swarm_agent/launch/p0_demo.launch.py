"""P0 DEMO (sim only, PROTOTYPE): p0_patrol with two gate inputs that do not exist yet switched off. Nothing else is relaxed: the 50 m
ceiling, preferred altitude bands (mission phase), geofence, terrain clearance, command timeouts and PX4 failsafes stay in force.

  require_map:=false                 D-P0-7 [ENG]: no live occupancy map in P0 (swarm_mapping is out of scope). Without a map the gate
                                     treats all space as unknown and rejects every setpoint. With it off NOTHING checks obstacle
                                     clearance at run time: it rests only on the declared patrol being in open space, and manual flight
                                     is not protected from structures at all.
  enforce_leader_admissible:=false   D-P0-6 [ENG]: nothing publishes the leader-admissible volume (swarm_envelope is out of P0), so
                                     REQ-SAF-7 would reject all leader horizontal motion.
"""
import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource

DEMO_ARGS = {'require_map': 'false', 'enforce_leader_admissible': 'false'}


def generate_launch_description():
    here = os.path.dirname(os.path.abspath(__file__))
    return LaunchDescription([
        LogInfo(msg='PROTOTYPE DEMO, sim only: no map clearance check (D-P0-7) and no leader-admissible check REQ-SAF-7 (D-P0-6)'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(here, 'p0_patrol.launch.py')),
                                 launch_arguments=DEMO_ARGS.items()),
    ])
