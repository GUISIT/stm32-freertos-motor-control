"""正常启停 demo 的独立验收：验证调度，并故意破坏数据检查判据是否有效。"""

from copy import deepcopy
from unittest import TestCase, main
from unittest.mock import patch

from motion_app_demo import (
    MODEL_STEP_S, START_S, STOP_S, STOPPED, RUNNING,
    assess, load_app, simulate,
)


class MotionAppDemoTests(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.library = load_app()
        cls.rows, cls.events, cls.config = simulate(cls.library)

    def test_full_start_stop_restart_scenario(self):
        metrics = assess(self.rows, self.events, self.config)
        self.assertEqual(metrics["sample_count"], 15001)
        self.assertEqual(metrics["control_updates"], 1501)
        self.assertGreater(abs(metrics["speed_at_stop_rad_s"]), 0.01)
        self.assertGreater(abs(metrics["stopped_displacement_rad"]), 1e-6)

    def test_native_binding_and_first_control_tick(self):
        row = self.rows[round(START_S / MODEL_STEP_S)]
        self.assertEqual(row["state"], RUNNING)
        self.assertAlmostEqual(row["integral_v"], 0.04, places=6)
        self.assertAlmostEqual(row["voltage_applied_v"], 1.04, places=6)
        stop_event = self.events[2]
        self.assertEqual(stop_event["app_after"]["state"], STOPPED)
        self.assertEqual(stop_event["model_before"], stop_event["model_after"])

    def test_one_control_call_per_tick_and_sample_hold(self):
        original = self.library.motion_app_step
        with patch.object(self.library, "motion_app_step", wraps=original) as update:
            rows, _, _ = simulate(self.library)
        self.assertEqual(update.call_count, 1501)
        self.assertEqual(rows[501]["integral_v"], rows[500]["integral_v"])
        self.assertNotEqual(rows[501]["current_a"], rows[500]["current_a"])

    def test_checker_rejects_voltage_during_stop(self):
        rows = deepcopy(self.rows)
        rows[round(STOP_S / MODEL_STEP_S)]["voltage_applied_v"] = 1.0
        with self.assertRaisesRegex(AssertionError, "stopped output"):
            assess(rows, self.events, self.config)

    def test_checker_rejects_update_between_control_ticks(self):
        rows = deepcopy(self.rows)
        rows[501]["integral_v"] += 0.1
        with self.assertRaisesRegex(AssertionError, "between control ticks"):
            assess(rows, self.events, self.config)

    def test_checker_rejects_model_reset_by_stop_command(self):
        events = deepcopy(self.events)
        events[2]["model_after"]["position_rad"] = 0.0
        with self.assertRaisesRegex(AssertionError, "directly changed motor state"):
            assess(self.rows, events, self.config)

    def test_rejected_start_is_not_reported_as_success(self):
        with patch.object(self.library, "motion_app_start", return_value=False):
            with self.assertRaisesRegex(RuntimeError, "Command rejected"):
                simulate(self.library)

    def test_fresh_runs_repeat_without_old_integral(self):
        rows, events, _ = simulate(self.library)
        self.assertEqual(rows, self.rows)
        self.assertEqual(events, self.events)


if __name__ == "__main__":
    main(verbosity=2)

