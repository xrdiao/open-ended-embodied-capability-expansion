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



class TerminalPositionEvidenceTests(unittest.TestCase):
    def assess(self, samples=(), *, final_position=None, checked_at_s=None):
        return assess_endpoint(
            phase_start=2.0,
            target_delta=-1.25,
            samples=iter(samples),
            checked_at_s=checked_at_s,
            min_duration_s=1.0,
            max_gap_s=1.0,
            position_tolerance=0.125,
            max_excursion=0.0625,
            max_sample_speed=0.0625,
            final_position=final_position,
        )

    def assert_no_window_metrics(self, result):
        self.assertIsNone(result.worst_abs_error)
        self.assertIsNone(result.excursion)
        self.assertIsNone(result.peak_sample_speed)

    def test_mobile_flat_approach_and_terminal_position_outside_band(self):
        # Repeated unchanged approach observations and an untimed endpoint.
        drive = self.assess([(6.0, 2.0), (7.0, 2.0)], checked_at_s=7.0)
        self.assertEqual(drive.reasons, ("outside_tolerance",))
        self.assertEqual(drive.peak_sample_speed, 0.0)
        terminal = self.assess(final_position=2.0)
        self.assertEqual(terminal.status, "fail")
        self.assertEqual(terminal.reasons, (
            "outside_tolerance", "too_few_samples", "missing_check_time",
        ))
        self.assertEqual(terminal.final_error, 1.25)
        self.assert_no_window_metrics(terminal)

    def test_mobile_near_target_approach_and_untimed_endpoint(self):
        # These samples can pass at their own check time, before the terminal phase.
        drive = self.assess([(6.0, 0.84375), (7.0, 0.8125)], checked_at_s=7.0)
        self.assertEqual(drive.status, "pass")
        # An in-band terminal reading, even exactly at the boundary, cannot pass.
        terminal = self.assess(final_position=0.875)
        self.assertEqual(terminal.status, "insufficient")
        self.assertEqual(terminal.reasons, ("too_few_samples", "missing_check_time"))
        self.assertEqual(terminal.final_error, 0.125)
        self.assert_no_window_metrics(terminal)

    def test_snapshot_does_not_fill_coverage_or_make_samples_fresh(self):
        samples = [(1.0, 0.75), (3.0, 0.75)]
        result = self.assess(samples, final_position=0.75, checked_at_s=5.0)
        self.assertEqual(result.status, "insufficient")
        self.assertEqual(result.reasons, ("sample_gap", "stale"))
        self.assertEqual(result.final_error, 0.0)
        self.assert_no_window_metrics(result)
        unknown = self.assess([(2.0, 0.75), (3.0, 0.75)], final_position=0.75)
        self.assertEqual(unknown.status, "insufficient")
        self.assertEqual(unknown.reasons, ("missing_check_time",))

    def test_independent_final_observation_can_veto_a_passing_window(self):
        samples = [(2.0, 0.75), (3.0, 0.75)]
        matching = self.assess(samples, final_position=0.75, checked_at_s=3.0)
        self.assertEqual(matching.status, "pass")
        result = self.assess(samples, final_position=0.5, checked_at_s=3.0)
        self.assertEqual(result.status, "fail")
        self.assertEqual(result.reasons, ("outside_tolerance",))
        self.assertEqual(result.final_error, -0.25)
        self.assertEqual(result.worst_abs_error, 0.0)
        self.assertEqual(result.excursion, 0.0)

    def test_final_observation_does_not_erase_window_failure(self):
        samples = [(2.0, 0.5), (3.0, 0.75)]
        result = self.assess(samples, final_position=0.75, checked_at_s=3.0)
        self.assertEqual(result.status, "fail")
        self.assertEqual(result.final_error, 0.0)
        self.assertEqual(result.reasons, (
            "outside_tolerance", "excess_excursion", "excess_sample_speed",
        ))

    def test_invalid_snapshot_and_times_are_still_errors(self):
        for position in (True, "0.75", float("nan"), float("inf")):
            with self.subTest(position=position), self.assertRaises(ValueError):
                self.assess(final_position=position)
        with self.assertRaises(ValueError):
            self.assess()
        with self.assertRaises(ValueError):
            self.assess([(3.0, 0.75), (3.0, 0.75)], final_position=0.75)
        with self.assertRaises(ValueError):
            self.assess([(4.0, 0.75)], final_position=0.75, checked_at_s=3.0)


if __name__ == "__main__":
    unittest.main()
