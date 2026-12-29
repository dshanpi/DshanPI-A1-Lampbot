"""Model an alternative register value without opening a bus or teaching a pose."""
import runpy
import unittest
from unittest.mock import patch

import exit4
from lamp_arm import plan


class ElbowLimitsTest(unittest.TestCase):
    def test_device_limit_and_inward_limit_are_independent(self):
        for upper, ceiling in ((3154, 3154), (3160, 3154), (3153, 3153)):
            with self.subTest(upper=upper), patch.dict(plan['elbow_flex'], range_max=upper):
                model = runpy.run_path(exit4.__file__)
                self.assertEqual(model['ELBOW_COMMAND_MAX'], ceiling)
                for ref in (exit4.REST, exit4.REBOOT_REST):
                    for offset in range(3):
                        p = list(ref)
                        p[2] -= offset
                        self.assertTrue(model['identified'](p))
                        q = p.copy()
                        q[2] = model['first_target'](p)
                        self.assertEqual(q[2], min(p[2]-1, ceiling))
                        self.assertEqual(model['check_target'](p, p, q, p), q[2])
                p = list(exit4.REBOOT_REST)
                for requested in (3155, 3160):
                    q = p.copy()
                    q[2] = requested
                    with self.assertRaises(RuntimeError):
                        model['check_target'](p, p, q, p)

    def test_measured_rest_rejected_for_other_axes(self):
        p = [2012, 1026, 3155, 2867, 2586]
        self.assertEqual(exit4.pose_mismatches(p), {'A':[1,2,3,4,5], 'B':[2,4,5]})
        self.assertFalse(exit4.identified(p))
        for ref in (exit4.REST, exit4.REBOOT_REST):
            for axis in range(5):
                for delta in range(-12, 13):
                    q = list(ref)
                    q[axis] += delta
                    self.assertEqual([] in exit4.pose_mismatches(q).values(), exit4.identified(q))
