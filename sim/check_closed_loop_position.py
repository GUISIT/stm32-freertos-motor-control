"""Check the position simulation harness, native ABI, and agreed dynamic cases."""

import copy
import ctypes
from dataclasses import replace
import math
import unittest
from unittest.mock import patch

from closed_loop_position import (
    MODEL_STEP_S, SCENARIOS, PositionController, PositionOutput, Scenario,
    assess_position, load_position_controller, make_config, segment_metrics, simulate_position,
)


class PositionChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.library = load_position_controller()

    def _initialized_native_state(self, config=None):
        config = make_config() if config is None else config
        controller, output = PositionController(), PositionOutput()
        self.assertTrue(self.library.position_controller_init(ctypes.byref(controller), ctypes.byref(config)))
        self.assertTrue(self.library.position_controller_update(ctypes.byref(controller), 2.3, 0.3, 0.1, ctypes.byref(output)))
        return controller, output

    def test_native_update_accepts_zero_and_negative_inputs(self):
        inputs = ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.5, 0.0), (-1.0, 0.0, 0.0),
                  (0.0, 0.0, -0.1), (-1.0, -0.5, -0.1), (0.3, 0.3, 0.1), (-0.0, -0.0, -0.0))
        for values in inputs:
            with self.subTest(inputs=values):
                controller, output = self._initialized_native_state()
                config_before = bytes(controller.config)
                self.assertTrue(self.library.position_controller_update(ctypes.byref(controller), *values, ctypes.byref(output)))
                self.assertEqual(bytes(controller.config), config_before)
                self.assertEqual(output.i_voltage_v, controller.speed_integrator.integral_v)
                self.assertLessEqual(abs(output.voltage_applied_v), controller.config.voltage_limit_v)
                for name, kind in PositionOutput._fields_:
                    if kind is ctypes.c_float:
                        self.assertTrue(math.isfinite(getattr(output, name)), name)

    def test_native_update_rejects_null_pointers_without_mutation(self):
        controller, output = self._initialized_native_state()
        before, output_before = bytes(controller), bytes(output)
        for controller_pointer, output_pointer in ((None, ctypes.byref(output)),
                                                   (ctypes.byref(controller), None), (None, None)):
            with self.subTest(controller=controller_pointer, output=output_pointer):
                self.assertFalse(self.library.position_controller_update(controller_pointer, 2.3, 0.3, 0.1, output_pointer))
                self.assertEqual(bytes(controller), before)
                self.assertEqual(bytes(output), output_before)

    def test_native_update_rejects_nonfinite_inputs_and_integral_without_mutation(self):
        for input_index in range(3):
            for bad in (math.nan, math.inf, -math.inf):
                with self.subTest(input_index=input_index, value=bad):
                    controller, output = self._initialized_native_state()
                    values = [2.3, 0.3, 0.1]
                    values[input_index] = bad
                    before, output_before = bytes(controller), bytes(output)
                    self.assertFalse(self.library.position_controller_update(ctypes.byref(controller), *values, ctypes.byref(output)))
                    self.assertEqual(bytes(controller), before)
                    self.assertEqual(bytes(output), output_before)
        for bad in (math.nan, math.inf, -math.inf):
            with self.subTest(integral=bad):
                controller, output = self._initialized_native_state()
                controller.speed_integrator.integral_v = bad
                before, output_before = bytes(controller), bytes(output)
                self.assertFalse(self.library.position_controller_update(ctypes.byref(controller), 2.3, 0.3, 0.1, ctypes.byref(output)))
                self.assertEqual(bytes(controller), before)
                self.assertEqual(bytes(output), output_before)

    def test_native_update_rejects_overflow_from_finite_values_without_mutation(self):
        maximum = float.fromhex("0x1.fffffep+127")
        cases = (
            ("position_subtraction", {}, (maximum, -maximum, 0.1), None),
            ("raw_speed", {"kp_position_per_s": 2.0}, (maximum, 1.0, 0.1), None),
            ("speed_error", {"kp_position_per_s": 1.0, "speeed_limit_rad_s": maximum}, (maximum, 1.0, -maximum), None),
            ("p_voltage", {"kp_position_per_s": 1.0, "speeed_limit_rad_s": maximum, "kp_speed": 4.0}, (maximum / 2, 1.0, 0.1), None),
            ("voltage_request", {"kp_position_per_s": 1.0, "speeed_limit_rad_s": maximum, "kp_speed": 1.0,
                                 "ki_speed": 0.0, "voltage_limit_v": maximum}, (maximum / 2, 1.0, 0.1), maximum * 0.75),
        )
        for label, overrides, values, integral in cases:
            with self.subTest(stage=label):
                config = make_config()
                for name, value in overrides.items():
                    setattr(config, name, value)
                controller, output = self._initialized_native_state(config)
                if integral is not None:
                    controller.speed_integrator.integral_v = integral
                self.assertTrue(all(math.isfinite(ctypes.c_float(value).value) for value in values))
                before, output_before = bytes(controller), bytes(output)
                self.assertFalse(self.library.position_controller_update(ctypes.byref(controller), *values, ctypes.byref(output)))
                self.assertEqual(bytes(controller), before)
                self.assertEqual(bytes(output), output_before)

    def test_native_update_recovers_after_rejected_tick_without_losing_integral(self):
        config, controller, output = make_config(), PositionController(), PositionOutput()
        self.assertTrue(self.library.position_controller_init(ctypes.byref(controller), ctypes.byref(config)))
        self.assertTrue(self.library.position_controller_update(ctypes.byref(controller), 1.0, 0.0, 0.0, ctypes.byref(output)))
        self.assertAlmostEqual(output.i_voltage_v, 0.04, places=6)
        self.assertAlmostEqual(output.voltage_applied_v, 1.04, places=6)
        before, output_before = bytes(controller), bytes(output)
        self.assertFalse(self.library.position_controller_update(ctypes.byref(controller), 1.0, 0.0, math.nan, ctypes.byref(output)))
        self.assertEqual(bytes(controller), before)
        self.assertEqual(bytes(output), output_before)
        self.assertTrue(self.library.position_controller_update(ctypes.byref(controller), 1.0, 0.0, 0.0, ctypes.byref(output)))
        self.assertAlmostEqual(controller.speed_integrator.integral_v, 0.08, places=6)
        self.assertAlmostEqual(output.i_voltage_v, 0.08, places=6)
        self.assertAlmostEqual(output.voltage_applied_v, 1.08, places=6)

    def test_native_init_rejects_nonfinite_and_bad_ranges_preserving_state(self):
        fields = [name for name, _ in type(make_config())._fields_]
        bad_cases = [(name, value) for name in fields for value in (math.nan, math.inf, -math.inf)]
        bad_cases += [(name, -1.0) for name in fields] + [("dt_s", 0.0)]
        # Call C directly: Python simulation validation must not hide a broken C guard.
        for name, value in bad_cases:
            with self.subTest(field=name, value=value):
                config = make_config()
                setattr(config, name, value)
                controller = PositionController()
                controller.config = make_config(3.0)
                controller.speed_integrator.integral_v = 12.5
                before, config_before = bytes(controller), bytes(config)
                self.assertFalse(self.library.position_controller_init(ctypes.byref(controller), ctypes.byref(config)))
                self.assertEqual(bytes(controller), before)
                self.assertEqual(bytes(config), config_before)

    def test_native_init_rejects_null_pointers_preserving_state(self):
        config, controller = make_config(), PositionController()
        controller.config = make_config(3.0)
        controller.speed_integrator.integral_v = 12.5
        before, config_before = bytes(controller), bytes(config)
        for controller_pointer, config_pointer in ((None, ctypes.byref(config)),
                                                   (ctypes.byref(controller), None), (None, None)):
            with self.subTest(controller=controller_pointer, config=config_pointer):
                self.assertFalse(self.library.position_controller_init(controller_pointer, config_pointer))
                self.assertEqual(bytes(controller), before)
                self.assertEqual(bytes(config), config_before)

    def test_native_init_accepts_valid_boundaries_copies_config_and_clears_integral(self):
        non_time_fields = [name for name, _ in type(make_config())._fields_ if name != "dt_s"]
        valid_cases = [("default", make_config())]
        for name in non_time_fields:
            config = make_config()
            setattr(config, name, 0.0)
            valid_cases.append((name + "_zero", config))
        zero_config = make_config()
        for name in non_time_fields:
            setattr(zero_config, name, 0.0)
        valid_cases.append(("all_non_time_fields_zero", zero_config))
        off_grid_config = make_config()
        off_grid_config.dt_s = 0.0105
        valid_cases.append(("positive_period_not_on_python_model_grid", off_grid_config))
        for label, config in valid_cases:
            with self.subTest(case=label):
                controller = PositionController()
                controller.config = make_config(3.0)
                controller.speed_integrator.integral_v = 12.5
                config_before = bytes(config)
                self.assertTrue(self.library.position_controller_init(ctypes.byref(controller), ctypes.byref(config)))
                self.assertEqual(bytes(controller.config), config_before)
                self.assertEqual(controller.speed_integrator.integral_v, 0.0)
                self.assertEqual(bytes(config), config_before)

    def test_native_abi_two_ticks_reset_snapshot_and_instances(self):
        config = make_config()
        first, other = PositionController(), PositionController()
        output = PositionOutput()
        for instance in (first, other):
            self.assertTrue(self.library.position_controller_init(ctypes.byref(instance), ctypes.byref(config)))
        self.assertTrue(self.library.position_controller_update(ctypes.byref(first), 2.3, 0.3, 0.0, ctypes.byref(output)))
        self.assertAlmostEqual(output.i_voltage_v, 0.064, places=6)
        self.assertAlmostEqual(output.voltage_applied_v, 1.664, places=6)
        saved = PositionOutput.from_buffer_copy(output)
        self.assertTrue(self.library.position_controller_update(ctypes.byref(first), 2.3, 0.3, 0.0, ctypes.byref(output)))
        self.assertAlmostEqual(output.i_voltage_v, 0.128, places=6)
        self.assertAlmostEqual(first.speed_integrator.integral_v, 0.128, places=6)
        self.assertEqual(other.speed_integrator.integral_v, 0.0)
        self.assertAlmostEqual(saved.i_voltage_v, 0.064, places=6)
        config_before = bytes(first.config)
        self.library.position_controller_reset(ctypes.byref(first))
        self.assertEqual(first.speed_integrator.integral_v, 0.0)
        self.assertEqual(bytes(first.config), config_before)
        self.assertAlmostEqual(saved.voltage_applied_v, 1.664, places=6)

    def test_control_call_count_time_grid_and_sample_hold(self):
        scenario = replace(SCENARIOS["positive_step"], duration_s=0.52)
        original = self.library.position_controller_update
        with patch.object(self.library, "position_controller_update", wraps=original) as update:
            rows = simulate_position(self.library, scenario)
            self.assertEqual(update.call_count, 53)
        metrics = assess_position(rows, scenario, make_config(), require_settled=False)
        self.assertEqual(metrics["sample_count"], 521)
        self.assertEqual(metrics["control_updates"], 53)
        self.assertEqual(rows[499]["target_position_rad"], 0.0)
        self.assertEqual(rows[500]["target_position_rad"], 1.0)
        self.assertAlmostEqual(rows[500]["i_voltage_v"], 0.04, places=6)
        self.assertEqual(rows[501]["i_voltage_v"], rows[500]["i_voltage_v"])
        self.assertNotEqual(rows[501]["position_rad"], rows[500]["position_rad"])

    def test_six_dynamic_scenarios(self):
        for scenario in SCENARIOS.values():
            with self.subTest(scenario=scenario.name):
                rows = simulate_position(self.library, scenario)
                metrics = assess_position(rows, scenario, make_config(scenario.voltage_limit_v))
                self.assertTrue(all(event["settling_delay_s"] is not None for event in metrics["segments"]))

    def test_fresh_state_makes_repeated_runs_identical(self):
        scenario = replace(SCENARIOS["positive_step"], duration_s=0.55)
        self.assertEqual(simulate_position(self.library, scenario), simulate_position(self.library, scenario))

    def test_invalid_profiles_and_configuration_rejected_before_c_call(self):
        valid = SCENARIOS["positive_step"]
        bad_cases = (
            replace(valid, duration_s=0.0),
            replace(valid, duration_s=math.nan),
            replace(valid, duration_s=1.0005),
            replace(valid, targets=((0.0, 0.0), (0.505, 1.0))),
            replace(valid, targets=((0.5, 1.0),)),
            replace(valid, targets=((0.0, 0.0), (0.5, math.inf))),
            replace(valid, loads=((0.0, 0.0), (2.0, 0.1), (1.0, 0.0))),
        )
        with patch.object(self.library, "position_controller_update") as update:
            for scenario in bad_cases:
                with self.subTest(scenario=scenario), self.assertRaises(ValueError):
                    simulate_position(self.library, scenario)
            for name, bad in (("dt_s", 0.0), ("dt_s", 0.0105), ("kp_speed", math.nan),
                              ("voltage_limit_v", -1.0), ("ki_speed", math.inf)):
                config = make_config()
                setattr(config, name, bad)
                with self.subTest(field=name, value=bad), self.assertRaises(ValueError):
                    simulate_position(self.library, valid, config)
            update.assert_not_called()

    def test_checker_detects_corrupt_voltage_and_snapshot(self):
        scenario = replace(SCENARIOS["positive_step"], duration_s=0.52)
        rows = simulate_position(self.library, scenario)
        for field, index, value in (("voltage_applied_v", 500, 7.0),
                                    ("i_voltage_v", 501, 99.0),
                                    ("speed_rad_s", 510, math.nan),
                                    ("target_position_rad", 500, -1.0),
                                    ("load_torque_nm", 500, 0.1)):
            altered = copy.deepcopy(rows)
            altered[index][field] = value
            with self.subTest(field=field), self.assertRaises(AssertionError):
                assess_position(altered, scenario, make_config(), require_settled=False)

    def test_settling_requires_both_bands_and_final_one_second(self):
        def row(time_s, error=0.0, speed=0.0):
            return {"time_s": time_s, "tracking_error_rad": error, "speed_rad_s": speed}
        self.assertIsNone(segment_metrics([row(0.0), row(0.5, speed=0.02), row(1.0)], 0.0)["settling_delay_s"])
        self.assertIsNone(segment_metrics([row(0.0), row(0.5, error=0.02), row(1.0)], 0.0)["settling_delay_s"])
        self.assertIsNone(segment_metrics([row(0.0), row(0.5), row(0.9)], 0.0)["settling_delay_s"])
        self.assertEqual(segment_metrics([row(0.0), row(0.5), row(1.0)], 0.0)["settling_delay_s"], 0.0)

    def test_zero_capability_stays_at_rest_without_claiming_target_reached(self):
        scenario = Scenario("zero_capability", 1.6, ((0.0, 0.0), (0.5, 1.0)), 0.0)
        rows = simulate_position(self.library, scenario)
        metrics = assess_position(rows, scenario, make_config(0.0), require_settled=False)
        self.assertTrue(all(row["position_rad"] == row["voltage_applied_v"] == row["i_voltage_v"] == 0.0 for row in rows))
        self.assertIsNone(metrics["segments"][0]["settling_delay_s"])
        with self.assertRaises(AssertionError):
            assess_position(rows, scenario, make_config(0.0))

    def test_false_c_return_is_not_reported_as_success(self):
        scenario = Scenario("false_return", 0.01, ((0.0, 0.0),))
        with patch.object(self.library, "position_controller_init", return_value=False):
            with self.assertRaisesRegex(RuntimeError, "initialization failed"):
                simulate_position(self.library, scenario)
        with patch.object(self.library, "position_controller_update", return_value=False):
            with self.assertRaisesRegex(RuntimeError, "update failed"):
                simulate_position(self.library, scenario)


if __name__ == "__main__":
    unittest.main(verbosity=2)
