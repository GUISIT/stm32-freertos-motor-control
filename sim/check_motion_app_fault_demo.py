"""故障场景自检：检查 C 调用次数和拒绝/故障判据是否能抓到损坏的数据。"""

from copy import deepcopy
from unittest import TestCase, main
from unittest.mock import patch

from motion_app_fault_demo import FAULT, MODEL_STEP_S, assess, load_fault_app, simulate


class FaultDemoTests(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.library = load_fault_app()
        cls.rows, cls.events, cls.config = simulate(cls.library)

    def test_full_recovery_scene_and_repeatability(self):
        metrics = assess(self.rows, self.events, self.config)
        self.assertEqual(metrics["sample_count"], 17001)
        self.assertEqual(metrics["control_updates"], 1701)
        self.assertEqual(metrics["max_abs_disabled_voltage_v"], 0)
        rows, events, _ = simulate(self.library)
        self.assertEqual(rows, self.rows)
        self.assertEqual(events, self.events)

    def test_one_step_per_tick_including_latched_fault(self):
        original = self.library.motion_app_step
        with patch.object(self.library, "motion_app_step", wraps=original) as step:
            rows, events, config = simulate(self.library)
        self.assertEqual(step.call_count, 1701)
        assess(rows, events, config)

    def test_checker_rejects_automatic_recovery(self):
        rows = deepcopy(self.rows)
        row = rows[round(2.0 / MODEL_STEP_S)]
        self.assertEqual(row["state"], FAULT)
        row["state"] = 1
        with self.assertRaisesRegex(AssertionError, "state/latch"):
            assess(rows, self.events, self.config)

    def test_checker_rejects_fault_tick_old_output(self):
        rows = deepcopy(self.rows)
        rows[round(1.0 / MODEL_STEP_S)]["voltage_applied_v"] = 1
        with self.assertRaisesRegex(AssertionError, "disabled output"):
            assess(rows, self.events, self.config)

    def test_checker_rejects_fault_step_reported_as_success(self):
        rows = deepcopy(self.rows)
        rows[round(1.0 / MODEL_STEP_S)]["step_ok"] = 1
        with self.assertRaisesRegex(AssertionError, "step return"):
            assess(rows, self.events, self.config)

    def test_checker_rejects_unexpected_command_success(self):
        events = deepcopy(self.events)
        events[3]["accepted"] = True
        with self.assertRaisesRegex(AssertionError, "event result"):
            assess(self.rows, events, self.config)

    def test_checker_rejects_model_reset_or_rejected_command_write(self):
        events = deepcopy(self.events)
        events[2]["model_after"]["speed_rad_s"] = 0
        with self.assertRaisesRegex(AssertionError, "physical model"):
            assess(self.rows, events, self.config)
        events = deepcopy(self.events)
        events[3]["app_unchanged"] = False
        with self.assertRaisesRegex(AssertionError, "rejected command changed"):
            assess(self.rows, events, self.config)


if __name__ == "__main__":
    main(verbosity=2)
