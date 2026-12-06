"""单拍 NaN 反馈：直接检查送入 C 的实参，以及模型状态和故障原因。"""

import math
from copy import deepcopy
from unittest import TestCase, main
from unittest.mock import patch

from motion_app_fault_demo import FEEDBACK_INVALID, MODEL_STEP_S, assess, load_fault_app, simulate


class FeedbackDemoTests(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.library = load_fault_app()
        cls.rows, cls.events, cls.config = simulate(cls.library, "feedback")

    def test_full_scene_and_repeatability(self):
        metrics = assess(self.rows, self.events, self.config, "feedback")
        self.assertEqual(metrics["sample_count"], 16001)
        self.assertEqual(metrics["control_updates"], 1601)
        self.assertEqual(metrics["invalid_feedback_control_samples"], 1)
        rows, events, _ = simulate(self.library, "feedback")
        self.assertEqual(rows, self.rows)
        self.assertEqual(events, self.events)

    def test_exactly_one_actual_nan_reaches_c_and_communication_is_healthy(self):
        original = self.library.motion_app_step
        with patch.object(self.library, "motion_app_step", wraps=original) as step:
            rows, events, config = simulate(self.library, "feedback")
        self.assertEqual(step.call_count, 1601)
        invalid = [index for index, call in enumerate(step.call_args_list) if math.isnan(call.args[1])]
        self.assertEqual(invalid, [100])  # t=0 起调用，第 100 个周期为 1.00 s。
        self.assertTrue(all(math.isfinite(call.args[2]) and call.args[3] for call in step.call_args_list))
        assess(rows, events, config, "feedback")

    def test_true_model_remains_finite_and_fault_reason_is_feedback(self):
        self.assertTrue(all(math.isfinite(row[key]) for row in self.rows
                            for key in ("position_rad", "speed_rad_s", "current_a")))
        at_fault = self.rows[round(1.0 / MODEL_STEP_S)]
        self.assertEqual(at_fault["fault"], FEEDBACK_INVALID)
        self.assertGreater(at_fault["position_rad"], 0)
        self.assertGreater(at_fault["speed_rad_s"], 0)
        self.assertTrue(all(event["model_before"] == event["model_after"] for event in self.events))

    def test_checker_rejects_communication_fault_reason(self):
        rows = deepcopy(self.rows)
        rows[1000]["fault"] = 1
        with self.assertRaisesRegex(AssertionError, "fault reason"):
            assess(rows, self.events, self.config, "feedback")

    def test_checker_rejects_nan_logged_as_zero_position(self):
        rows = deepcopy(self.rows)
        rows[1000]["feedback_position_rad"] = 0.0
        with self.assertRaisesRegex(AssertionError, "NaN encoding"):
            assess(rows, self.events, self.config, "feedback")

    def test_checker_rejects_automatic_restart_on_valid_feedback(self):
        rows = deepcopy(self.rows)
        rows[1010]["state"] = 1
        with self.assertRaisesRegex(AssertionError, "state/latch"):
            assess(rows, self.events, self.config, "feedback")

    def test_checker_rejects_an_extra_invalid_control_sample(self):
        rows = deepcopy(self.rows)
        rows[1010].update(feedback_valid=0, feedback_position_rad=None)
        with self.assertRaisesRegex(AssertionError, "feedback validity"):
            assess(rows, self.events, self.config, "feedback")

    def test_checker_rejects_nan_in_true_model_state(self):
        rows = deepcopy(self.rows)
        rows[1000]["position_rad"] = math.nan
        with self.assertRaisesRegex(AssertionError, "non-finite data"):
            assess(rows, self.events, self.config, "feedback")


if __name__ == "__main__":
    main(verbosity=2)
