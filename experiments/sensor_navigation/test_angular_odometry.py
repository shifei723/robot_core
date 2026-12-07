"""Regression for the VINS optical-body -> REP-103 angular feedback contract.

Run after sourcing ROS: python3 -m unittest discover -s experiments/sensor_navigation
-p test_angular_odometry.py. No camera, estimator, or actuator is started.
"""
import importlib.util
from pathlib import Path
import unittest

from geometry_msgs.msg import TwistWithCovariance

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('angular_odom_bridge', ROOT / 'tools/odom_to_tf.py')
bridge = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bridge)


class AngularFrameContract(unittest.TestCase):
    def test_optical_pitch_axis_is_base_yaw_and_input_is_not_mutated(self):
        source = TwistWithCovariance()
        source.twist.linear.x = .4  # world velocity is intentionally legacy-compatible
        source.twist.angular.x = .1
        source.twist.angular.y = -.3
        source.twist.angular.z = .2
        converted = bridge.body_twist_to_base(source)
        self.assertEqual(converted.twist.linear, source.twist.linear)
        self.assertEqual((converted.twist.angular.x, converted.twist.angular.y,
                          converted.twist.angular.z), (.2, -.1, .3))
        self.assertEqual(source.twist.angular.y, -.3)

    def test_full_covariance_including_cross_terms_has_consistent_axes(self):
        source = TwistWithCovariance()
        # Symmetric positive semidefinite input with nonzero linear/angular coupling.
        a = [1., 2., 3., 4., 5., 6.]
        source.covariance = [x*y for x in a for y in a]
        converted = bridge.body_twist_to_base(source)
        b = [1., 2., 3., 6., -4., -5.]
        self.assertEqual(list(converted.covariance), [x*y for x in b for y in b])
        self.assertEqual(list(source.covariance), [x*y for x in a for y in a])

    def test_unspecified_covariance_is_not_fabricated(self):
        self.assertEqual(list(bridge.body_twist_to_base(TwistWithCovariance()).covariance), [0.]*36)


if __name__ == '__main__':
    unittest.main()
