import math
import unittest

from reach_guardrail import MAX_REACH, MIN_REACH, clamp_to_reach

BASE = (0.0, 0.0, 0.375)


def dist(p, q=BASE):
    return math.dist(p, q)


class TestGuardrail(unittest.TestCase):
    def test_inside_is_untouched(self):
        p = (0.5, 0.2, 0.6)
        self.assertEqual(clamp_to_reach(p, BASE), p)

    def test_far_target_lands_on_outer_sphere(self):
        p = clamp_to_reach((3.0, 1.0, 0.5), BASE)
        self.assertAlmostEqual(dist(p), MAX_REACH, places=9)

    def test_near_target_lands_on_inner_sphere(self):
        p = clamp_to_reach((0.05, 0.0, 0.4), BASE)
        self.assertAlmostEqual(dist(p), MIN_REACH, places=9)

    def test_direction_is_kept(self):
        raw = (3.0, 1.0, 0.5)
        p = clamp_to_reach(raw, BASE)
        a = [r - b for r, b in zip(raw, BASE)]
        c = [q - b for q, b in zip(p, BASE)]
        cos = sum(x * y for x, y in zip(a, c)) / (math.hypot(*a) * math.hypot(*c))
        self.assertAlmostEqual(cos, 1.0, places=9)

    def test_target_at_base_does_not_crash(self):
        p = clamp_to_reach(BASE, BASE)
        self.assertAlmostEqual(dist(p), MIN_REACH, places=9)


if __name__ == "__main__":
    unittest.main()
