"""Checks for quaternions.py and for the fixed rotations used in the
final scripts. Run with:

    python3 -m unittest test_quaternions.py -v
"""

import math
import random
import unittest

import quaternions as Q

S = math.sqrt(0.5)


class TestBasics(unittest.TestCase):
    def test_identity(self):
        q = Q.normalize([0.3, -0.2, 0.9, 0.1])
        self.assertTrue(Q.same_rotation(Q.multiply([1, 0, 0, 0], q), q))
        self.assertTrue(Q.same_rotation(Q.multiply(q, [1, 0, 0, 0]), q))

    def test_inverse(self):
        q = Q.normalize([0.3, -0.2, 0.9, 0.1])
        self.assertTrue(Q.same_rotation(Q.multiply(q, Q.conjugate(q)), [1, 0, 0, 0]))

    def test_order_matters(self):
        a = Q.from_axis_angle([1, 0, 0], math.pi / 2)
        b = Q.from_axis_angle([0, 0, 1], math.pi / 2)
        self.assertFalse(Q.same_rotation(Q.multiply(a, b), Q.multiply(b, a)))

    def test_q_and_minus_q_are_same_rotation(self):
        q = Q.normalize([0.3, -0.2, 0.9, 0.1])
        self.assertTrue(Q.same_rotation(q, [-v for v in q]))

    def test_rotate_vector_90_about_z(self):
        q = Q.from_axis_angle([0, 0, 1], math.pi / 2)
        v = Q.rotate_vector(q, [1, 0, 0])
        for got, want in zip(v, [0, 1, 0]):
            self.assertAlmostEqual(got, want, places=6)


class TestRotvec(unittest.TestCase):
    def test_round_trip_random(self):
        rng = random.Random(7)
        for _ in range(500):
            q = Q.normalize([rng.uniform(-1, 1) for _ in range(4)])
            back = Q.from_rotvec(Q.to_rotvec(q))
            self.assertTrue(Q.same_rotation(q, back), (q, back))

    def test_tool_pointing_down(self):
        # A UR tool pointing straight down is usually rotvec [0, pi, 0].
        q = Q.from_rotvec([0, math.pi, 0])
        down = Q.rotate_vector(q, [0, 0, 1])
        self.assertAlmostEqual(down[2], -1.0, places=6)

    def test_rotvec_angle_never_exceeds_pi(self):
        q = Q.from_axis_angle([0, 1, 0], 1.9 * math.pi)
        self.assertLessEqual(math.sqrt(sum(v * v for v in Q.to_rotvec(q))), math.pi + 1e-9)


class TestProjectConstants(unittest.TestCase):
    """The fixed quaternions hard-coded in final_product/, checked against
    what their names say they do."""

    def check(self, q, axis, deg):
        want = Q.from_axis_angle(axis, math.radians(deg))
        self.assertTrue(Q.same_rotation(Q.normalize(q), want), (q, axis, deg))

    def test_q_90_roll(self):
        self.check([0.7071, 0.7071, 0.0, 0.0], [1, 0, 0], 90)

    def test_q_180_roll_flip(self):
        self.check([0.0, 1.0, 0.0, 0.0], [1, 0, 0], 180)

    def test_q_downward_fix_is_90_about_y(self):
        self.check([0.7071, 0.0, 0.7071, 0.0], [0, 1, 0], 90)

    def test_q_usd_downward_base_is_180_about_y(self):
        self.check([0.0, 0.0, 1.0, 0.0], [0, 1, 0], 180)

    def test_q_z_180(self):
        self.check([0.0, 0.0, 0.0, 1.0], [0, 0, 1], 180)

    def test_sim_vertical_to_horizontal_is_minus_90_roll(self):
        # In the simulation, q_90_roll * q_180_roll_flip collapses to a
        # single -90 deg rotation about X.
        q = Q.multiply([0.7071, 0.7071, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0])
        self.check(q, [1, 0, 0], -90)


if __name__ == "__main__":
    unittest.main()
