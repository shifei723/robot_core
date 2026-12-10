#!/usr/bin/env python3
"""Regression checks for selecting a real ROS/Python ABI and rejecting mixed caches."""
import json
import os
from pathlib import Path
import shlex
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
HELPER = ROOT/'scripts/lib/ros_environment.sh'


class EnvironmentTest(unittest.TestCase):
    def shell(self, body, extra=None):
        env = dict(os.environ)
        for key in ['ROS_DISTRO', 'ROBOT_ROS_DISTRO', 'ROS_PYTHON_EXECUTABLE']:
            env.pop(key, None)
        env.update(extra or {})
        return subprocess.run(['bash', '--noprofile', '--norc', '-c',
                               f'source {shlex.quote(str(HELPER))}; '+body],
                              env=env, capture_output=True, text=True)

    def test_real_ros_python_import(self):
        result = self.shell('robot_core_load_ros && "$ROS_PYTHON_EXECUTABLE" -c '
                            "'import os,sys,rclpy,json; print(json.dumps(dict(ros=os.environ[\"ROS_DISTRO\"], "
                            'python=f"{sys.version_info.major}.{sys.version_info.minor}", '
                            'expected=os.environ["ROS_PYTHON_VERSION"],module=rclpy.__file__)))' + "'")
        self.assertEqual(result.returncode, 0, result.stderr)
        data = json.loads(result.stdout)
        self.assertEqual(data['python'], data['expected'])
        self.assertIn('/'+data['ros']+'/', data['module'])

    def test_missing_explicit_ros_does_not_fall_back(self):
        result = self.shell('robot_core_load_ros', {'ROBOT_ROS_DISTRO': 'not_installed'})
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('not installed', result.stderr)

    def test_wrong_python_abi_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            fake = Path(directory)/'python'
            fake.write_text('#!/bin/sh\necho 3.99\n')
            fake.chmod(0o755)
            result = self.shell('robot_core_load_ros', {'ROS_PYTHON_EXECUTABLE': str(fake)})
            self.assertNotEqual(result.returncode, 0)
            self.assertIn('requires Python', result.stderr)

    def test_foreign_system_ros_paths_removed(self):
        result = self.shell('robot_core_load_ros && printf "%s" "$PYTHONPATH|$AMENT_PREFIX_PATH|$LD_LIBRARY_PATH"',
                            {'PYTHONPATH': '/opt/ros/foreign/lib/python3.99/site-packages',
                             'AMENT_PREFIX_PATH': '/opt/ros/foreign',
                             'LD_LIBRARY_PATH': '/opt/ros/foreign/lib'})
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertNotIn('/opt/ros/foreign', result.stdout)

    def test_foreign_workspace_uses_separate_directory(self):
        with tempfile.TemporaryDirectory() as directory:
            marker = Path(directory)/'install/ws_perception/.robot_core_environment'
            marker.parent.mkdir(parents=True)
            marker.write_text('ROS_DISTRO=foreign\n')
            result = self.shell('robot_core_load_ros && export ROBOT_CORE='+shlex.quote(directory)+
                                ' && robot_core_select_workspace ws_perception')
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertTrue(result.stdout.strip().startswith('ws_perception_'))

    def test_failed_colcon_is_not_reported_as_success(self):
        with tempfile.TemporaryDirectory() as directory:
            colcon = Path(directory)/'colcon'
            colcon.write_text('#!/usr/bin/env python3\nraise SystemExit(42)\n')
            colcon.chmod(0o755)
            env = dict(os.environ, PATH=directory+':'+os.environ['PATH'])
            result = subprocess.run(['bash', str(ROOT/'build.sh'), 'ws_nav'], env=env,
                                    capture_output=True, text=True)
            self.assertEqual(result.returncode, 42, result.stdout+result.stderr)


if __name__ == '__main__':
    unittest.main()
