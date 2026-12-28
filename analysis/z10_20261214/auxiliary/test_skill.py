"""Offline tests with synthetic scalar samples motivated by the public records."""

import sys
import unittest

sys.dont_write_bytecode = True
from skill import assess_endpoint


class EndpointTests(unittest.TestCase):
    def assess(self, samples, start=4.0, delta=1.5, **overrides):
        limits = dict(
            checked_at_s=2.0,
            min_duration_s=1.0,
            max_gap_s=0.5,
            position_tolerance=0.125,
            max_excursion=0.0625,
            max_sample_speed=0.125,
        )
        limits.update(overrides)
        return assess_endpoint(start, delta, iter(samples), **limits)

    def test_legged_approach_near_target_and_settled(self):
        result = self.assess([(0.5, 5.375), (1.0, 5.40625), (1.5, 5.4375)])
        self.assertEqual(result.status, "pass")
        self.assertEqual(result.reasons, ())
        self.assertEqual(result.final_error, -0.0625)
        self.assertEqual(result.worst_abs_error, 0.125)
        self.assertEqual(result.excursion, 0.0625)
        self.assertEqual(result.peak_sample_speed, 0.0625)

    def test_legged_settled_but_never_reached_endpoint(self):
        result = self.assess([(1.0, 4.0), (1.5, 4.0), (2.0, 4.0)])
        self.assertEqual(result.status, "fail")
        self.assertEqual(result.reasons, ("outside_tolerance",))
        self.assertEqual(result.peak_sample_speed, 0.0)

    def test_wheeled_reverse_uses_reverse_start_and_signed_delta(self):
        samples = [(1.0, 6.0), (1.5, 6.0), (2.0, 6.0)]
        result = self.assess(samples, start=8.0, delta=-2.0)
        self.assertEqual(result.status, "pass")
        self.assertEqual(result.final_error, 0.0)
        for start, delta in [(0.0, -2.0), (8.0, 2.0)]:
            with self.subTest(start=start, delta=delta):
                wrong = self.assess(samples, start=start, delta=delta)
                self.assertEqual(wrong.reasons, ("outside_tolerance",))

    def test_wheeled_event_and_single_stop_reading_are_insufficient(self):
        self.assertEqual(self.assess([]).reasons, ("too_few_samples",))
        result = self.assess([(2.0, 6.0)], start=8.0, delta=-2.0)
        self.assertEqual(result.status, "insufficient")
        self.assertEqual(result.reasons, ("too_few_samples",))
        self.assertIsNone(result.final_error)

    def test_rotation_uses_unwrapped_angle(self):
        continuous = [(1.0, 372.0), (1.5, 372.0), (2.0, 372.0)]
        wrapped = [(1.0, 12.0), (1.5, 12.0), (2.0, 12.0)]
        self.assertEqual(self.assess(continuous, start=350, delta=22).status, "pass")
        self.assertEqual(self.assess(wrapped, start=350, delta=22).status, "fail")

    def test_final_target_hit_does_not_erase_earlier_excursion(self):
        result = self.assess([(1.0, 5.5), (1.5, 5.75), (2.0, 5.5)])
        self.assertEqual(result.status, "fail")
        self.assertEqual(result.final_error, 0.0)
        self.assertEqual(result.reasons, (
            "outside_tolerance", "excess_excursion", "excess_sample_speed",
        ))

    def test_small_but_fast_change(self):
        result = self.assess([(1.0, 5.5), (1.125, 5.53125),
                              (1.5, 5.53125), (2.0, 5.53125)])
        self.assertEqual(result.reasons, ("excess_sample_speed",))

    def test_slow_drift_inside_position_tolerance(self):
        result = self.assess([(1.0, 5.4375), (1.5, 5.5), (2.0, 5.5625)])
        self.assertEqual(result.reasons, ("excess_excursion",))

    def test_sample_coverage(self):
        for times, reason in [
            ((1.5, 2.0), "window_too_short"),
            ((0.5, 1.5, 2.0), "sample_gap"),
            ((0.0, 0.5, 1.0), "stale"),
        ]:
            with self.subTest(reason=reason):
                result = self.assess((t, 5.5) for t in times)
                self.assertEqual(result.status, "insufficient")
                self.assertIn(reason, result.reasons)

    def test_invalid_measurements_and_limits(self):
        for samples in [
            [(1.0, 5.5), (1.0, 5.5)],
            [(2.0, 5.5), (1.0, 5.5)],
            [(2.5, 5.5)],
            [(float("nan"), 5.5)],
            [(1.0, float("inf"))],
            [(1.0, True)],
        ]:
            with self.subTest(samples=samples), self.assertRaises(ValueError):
                self.assess(samples)
        for overrides in [
            {"min_duration_s": 0.0},
            {"max_gap_s": -1.0},
            {"position_tolerance": -0.01},
            {"max_excursion": float("nan")},
            {"max_sample_speed": "0.1"},
        ]:
            with self.subTest(overrides=overrides), self.assertRaises(ValueError):
                self.assess([], **overrides)


if __name__ == "__main__":
    unittest.main()
