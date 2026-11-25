"""AC1: the non-demo launch keeps the gate's safe defaults; only the demo launch switches the two inputs off, via launch arguments."""
import importlib.util
import os
import unittest

import _paths

try:
    from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
except ImportError:                                   # host without ROS
    DeclareLaunchArgument = None


def load(name):
    spec = importlib.util.spec_from_file_location(name, os.path.join(_paths.PKG, 'launch', f'{name}.launch.py'))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


@unittest.skipIf(DeclareLaunchArgument is None, 'needs ROS launch')
class LaunchDefaults(unittest.TestCase):
    def test_safe_defaults(self):
        ld = load('p0_patrol').generate_launch_description()
        d = {a.name: a.default_value[0].text for a in ld.entities if isinstance(a, DeclareLaunchArgument)}
        self.assertEqual((d['require_map'], d['enforce_leader_admissible']), ('true', 'true'))

    def test_demo_only_changes_the_two_documented_inputs(self):
        demo = load('p0_demo')
        self.assertEqual(demo.DEMO_ARGS, {'require_map': 'false', 'enforce_leader_admissible': 'false'})
        inc = [a for a in demo.generate_launch_description().entities if isinstance(a, IncludeLaunchDescription)]
        self.assertEqual(len(inc), 1)
        self.assertEqual(dict(inc[0].launch_arguments), demo.DEMO_ARGS)


if __name__ == '__main__':
    unittest.main()
