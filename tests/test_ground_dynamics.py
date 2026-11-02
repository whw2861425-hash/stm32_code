"""Bounds of the new long-route and short-pulse sequences, no hardware."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from autodebug_ground_dynamics_test import make_plan,validate_dynamics


class GroundDynamicsChecks(unittest.TestCase):
    def test_long_sequence_uses_confirmed_route_and_20s_endpoints(self):
        plan=make_plan('steady')
        self.assertEqual(len(plan),2)
        for _,vx,vy,yaw,seconds in plan:
            self.assertEqual(seconds,20)
            validate_dynamics('steady',5,vx,vy,yaw,seconds)
        for values in ((4,150,0,0,20),(5,150,0,0,21),(5,151,0,0,20),
                       (5,150,1,0,20),(5,150,0,1,20),(float('nan'),150,0,0,20)):
            with self.subTest(values=values),self.assertRaises(ValueError):
                validate_dynamics('steady',*values)

    def test_pulses_have_five_repeats_per_duration_and_direction(self):
        plan=make_plan('rapid')
        self.assertEqual(len(plan),30)
        for seconds in (.5,1,2):
            for sign in (-1,1):
                self.assertEqual(sum(p[4]==seconds and p[1]*sign>0 for p in plan),5)
        for _,vx,vy,yaw,seconds in plan:
            validate_dynamics('rapid',5,vx,vy,yaw,seconds)
        with self.assertRaises(ValueError):
            validate_dynamics('rapid',5,150,0,0,3)


if __name__=='__main__':unittest.main()
