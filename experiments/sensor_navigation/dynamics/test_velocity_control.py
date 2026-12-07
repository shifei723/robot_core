"""The separated integral acts on steady error, without storing acceleration transients."""
import unittest
from vmc import SpeedController


class VelocityIntegralSeparation(unittest.TestCase):
    def test_forward_and_reverse_transients_still_get_proportional_control_without_integral_storage(self):
        for sign in [-1.,1.]:
            c=SpeedController();c.kp=3.5;c.ki=1.5;c.integral_separation=.05
            outputs=[c.compute(sign*.3,.25,.01) for _ in range(100)]
            self.assertEqual(c.dbg_i,0.)
            self.assertGreater(abs(outputs[-1]),.001)
            self.assertLess(outputs[-1]*sign,0.)

    def test_small_persistent_error_retains_load_compensation(self):
        c=SpeedController();c.kp=3.5;c.ki=1.5;c.integral_separation=.05
        for _ in range(100):c.compute(.02,.25,.01)
        learned=c.dbg_i;self.assertLess(learned,0.)
        for _ in range(100):c.compute(.3,.25,.01)
        self.assertAlmostEqual(c.dbg_i,learned)

    def test_default_preserves_legacy_integral_behavior(self):
        c=SpeedController();c.ki=1.5
        for _ in range(100):c.compute(.3,.25,.01)
        self.assertLess(c.dbg_i,-.4)


if __name__=='__main__':unittest.main()
