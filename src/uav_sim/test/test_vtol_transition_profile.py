#!/usr/bin/env python3
"""ROS-free checks for Excel transition speeds and PX4 parameter readback."""

import ast
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest


ROOT = Path(__file__).resolve().parents[1]
sys.dont_write_bytecode = True
sys.path.insert(0, str(ROOT / "src"))

from uav_sim.vtol_transition_profile import (  # noqa: E402
    px4_param_matches,
    resolve_transition_speed_profile,
)


class TransitionSpeedProfileTest(unittest.TestCase):
    def test_workbook_initial_speeds_determine_reachable_profiles(self):
        for speed, request, cruise, limit in (
                (14.0, 11.0, 12.0, 18.0),
                (17.4, 14.4, 15.4, 18.0),
                (18.0, 15.0, 16.0, 18.0),
                (20.0, 17.0, 18.0, 18.0)):
            with self.subTest(initial_speed=speed):
                result = resolve_transition_speed_profile([speed] * 4)
                self.assertEqual(result["mode"], "excel")
                self.assertEqual(result["handoff_speeds"], (speed,) * 4)
                for actual in result["request_speeds"]:
                    self.assertAlmostEqual(actual, request)
                self.assertAlmostEqual(result["cruise_speed"], cruise)
                self.assertAlmostEqual(result["velocity_limit"], limit)

    def test_mixed_aircraft_speeds_preserve_requests_and_cover_fastest(self):
        result = resolve_transition_speed_profile([14.0, 18.0, 17.4, 20.0])
        for actual, expected in zip(result["request_speeds"], (11.0, 15.0, 14.4, 17.0)):
            self.assertAlmostEqual(actual, expected)
        self.assertEqual(result["handoff_speeds"], (14.0, 18.0, 17.4, 20.0))
        self.assertEqual(result["cruise_speed"], 18.0)
        self.assertEqual(result["velocity_limit"], 18.0)

    def test_automatic_profiles_respect_twenty_mps_mc_cap(self):
        boundary = resolve_transition_speed_profile([22.0])
        self.assertEqual(boundary["request_speeds"], (19.0,))
        self.assertEqual(boundary["cruise_speed"], 20.0)
        self.assertEqual(boundary["velocity_limit"], 20.0)
        for speeds, settings in (
                ([23.0], {}), ([27.0], {}), ([14.0, 23.0], {}),
                ([14.0], {"cruise_floor": 21.0}),
                ([14.0], {"velocity_floor": 21.0})):
            with self.subTest(speeds=speeds, settings=settings):
                with self.assertRaisesRegex(ValueError, "20 m/s"):
                    resolve_transition_speed_profile(speeds, **settings)

    def test_empty_or_nonfinite_speeds_are_rejected(self):
        for speeds in ([], [math.nan], [math.inf], [-math.inf], [14.0, math.nan]):
            with self.subTest(speeds=speeds):
                with self.assertRaisesRegex(ValueError, "finite and nonempty"):
                    resolve_transition_speed_profile(speeds)

    def test_nonfinite_settings_are_rejected(self):
        for setting in ("speed_lead", "cruise_floor", "velocity_floor",
                        "speed_margin", "maximum_handoff"):
            for value in (math.nan, math.inf, -math.inf):
                with self.subTest(setting=setting, value=value):
                    with self.assertRaisesRegex(ValueError, "finite and nonempty"):
                        resolve_transition_speed_profile([14.0], **{setting: value})

    def test_lead_must_leave_request_strictly_above_ten(self):
        for speed, lead in ((14.0, 4.0), (14.0, 5.0), (13.0, 3.0)):
            with self.subTest(speed=speed, lead=lead):
                with self.assertRaisesRegex(ValueError, "remain above 10"):
                    resolve_transition_speed_profile([speed], speed_lead=lead)
        result = resolve_transition_speed_profile([14.0], speed_lead=0.0)
        self.assertEqual(result["request_speeds"], (14.0,))
        self.assertEqual(result["cruise_speed"], 15.0)

    def test_invalid_envelopes_and_modes_are_rejected(self):
        for settings in ({"mode": "unknown"}, {"speed_lead": -1.0},
                         {"speed_margin": 0.0}, {"speed_margin": -1.0},
                         {"cruise_floor": 0.0}, {"velocity_floor": -1.0},
                         {"maximum_handoff": 13.0}):
            with self.subTest(settings=settings):
                with self.assertRaises(ValueError):
                    resolve_transition_speed_profile([14.0], **settings)
        for speed in (0.0, 10.0, 28.0):
            with self.subTest(speed=speed):
                with self.assertRaises(ValueError):
                    resolve_transition_speed_profile([speed])

    def test_manual_mode_keeps_supplied_values(self):
        result = resolve_transition_speed_profile(
            [20.0], mode="manual", cruise_floor=17.0, velocity_floor=18.0)
        self.assertEqual(result["mode"], "manual")
        self.assertEqual(result["request_speeds"], (17.0,))
        self.assertEqual(result["cruise_speed"], 17.0)
        self.assertEqual(result["velocity_limit"], 18.0)
        result = resolve_transition_speed_profile([14.0], mode="manual")
        self.assertEqual(result["cruise_speed"], 12.0)
        self.assertEqual(result["velocity_limit"], 18.0)

    def test_manual_mode_rejects_unreachable_values_without_raising_them(self):
        for settings in ({}, {"cruise_floor": 17.0, "velocity_floor": 16.0}):
            with self.subTest(settings=settings):
                with self.assertRaisesRegex(ValueError, "Unreachable"):
                    resolve_transition_speed_profile([20.0], mode="manual", **settings)


class Px4ParamMatchesTest(unittest.TestCase):
    def test_integer_zero_compares_integer_field(self):
        requested = SimpleNamespace(integer=0, real=0.0)
        self.assertTrue(px4_param_matches(
            requested, SimpleNamespace(integer=0, real=99.0), integer=True))
        self.assertFalse(px4_param_matches(
            requested, SimpleNamespace(integer=1, real=0.0), integer=True))

    def test_nonzero_integer_must_match_exactly(self):
        requested = SimpleNamespace(integer=162128, real=0.0)
        self.assertTrue(px4_param_matches(
            requested, SimpleNamespace(integer=162128, real=0.0), integer=True))
        self.assertFalse(px4_param_matches(
            requested, SimpleNamespace(integer=162129, real=0.0), integer=True))

    def test_float_readback_accepts_serialization_error_but_rejects_changes(self):
        for expected, actual, matches in (
                (0.0, 0.00009, True), (0.0, 0.00011, False),
                (18.0, 18.00017, True), (18.0, 18.00020, False),
                (18.0, 12.0, False)):
            with self.subTest(expected=expected, actual=actual):
                self.assertEqual(px4_param_matches(
                    SimpleNamespace(integer=0, real=expected),
                    SimpleNamespace(integer=99, real=actual)), matches)

    def test_nonfinite_float_readback_or_request_is_rejected(self):
        for invalid in (math.nan, math.inf, -math.inf):
            for requested, observed in ((invalid, 18.0), (18.0, invalid), (invalid, invalid)):
                with self.subTest(requested=requested, observed=observed):
                    self.assertFalse(px4_param_matches(
                        SimpleNamespace(integer=0, real=requested),
                        SimpleNamespace(integer=0, real=observed)))


class FakePx4Parameters:
    def __init__(self, fail_set=None, fail_get=None, overrides=None):
        self.fail_set = fail_set
        self.fail_get = fail_get
        self.overrides = overrides or {}
        self.read_defaults = {
            "FW_AIRSPD_MIN": SimpleNamespace(integer=0, real=10.0),
            "FW_AIRSPD_MAX": SimpleNamespace(integer=0, real=20.0),
        }
        self.values = {}
        self.events = []

    def set(self, param_id, value):
        self.events.append(("set", param_id))
        success = param_id != self.fail_set
        if success:
            self.values[param_id] = SimpleNamespace(integer=value.integer, real=value.real)
        return SimpleNamespace(success=success)

    def get(self, param_id):
        self.events.append(("get", param_id))
        return SimpleNamespace(success=param_id != self.fail_get,
                               value=self.overrides.get(
                                   param_id, self.values.get(param_id, self.read_defaults.get(param_id))))


class ControllerParameterReadbackTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Compile the actual method alone, avoiding imports or construction of
        # the ROS controller and preventing any connection to a real vehicle.
        path = ROOT / "scripts/vtol_takeoff_controller.py"
        tree = ast.parse(path.read_text(), filename=str(path))
        controller = next(node for node in tree.body
                          if isinstance(node, ast.ClassDef) and node.name == "VtolTakeoffController")
        method = next(node for node in controller.body
                      if isinstance(node, ast.FunctionDef) and node.name == "_configure_parameters")
        namespace = {
            "ParamValue": SimpleNamespace,
            "math": math,
            "px4_param_matches": px4_param_matches,
            "rospy": SimpleNamespace(logerr=lambda *args: None, loginfo=lambda *args: None),
        }
        module = ast.Module(body=[method], type_ignores=[])
        exec(compile(module, str(path), "exec"), namespace)
        cls.configure = staticmethod(namespace["_configure_parameters"])

    @staticmethod
    def controller(service, speed=14.0, airspeedless=True):
        profile = resolve_transition_speed_profile([speed])
        return SimpleNamespace(
            airspeedless_transition=airspeedless,
            open_loop_transition_time=3.0,
            pretransition_velocity_limit=profile["velocity_limit"],
            pretransition_cruise_speed=profile["cruise_speed"],
            handoff_speeds=(speed,),
            param_services=[service.set],
            param_get_services=[service.get],
        )

    def test_correct_readbacks_succeed_and_preserve_px4_safety_parameters(self):
        service = FakePx4Parameters()
        self.assertTrue(self.configure(self.controller(service, speed=20.0), 0))
        expected = {
            "COM_ARM_ARSP_EN": (0, 0.0), "CBRK_AIRSPD_CHK": (162128, 0.0),
            "FW_ARSP_MODE": (1, 0.0), "VT_F_TR_OL_TM": (0, 3.0),
            "MPC_TKO_SPEED": (0, 5.0), "MPC_Z_VEL_MAX_UP": (0, 8.0),
            "MPC_XY_VEL_MAX": (0, 18.0), "MPC_XY_CRUISE": (0, 18.0),
            "FW_AIRSPD_TRIM": (0, 20.0),
        }
        self.assertEqual({name: (value.integer, value.real)
                          for name, value in service.values.items()}, expected)
        self.assertEqual(service.events,
                         [("get", "FW_AIRSPD_MIN"), ("get", "FW_AIRSPD_MAX")]
                         + [(operation, name) for name in expected for operation in ("set", "get")])
        for unchanged in ("VT_ARSP_TRANS", "FW_AIRSPD_MIN", "FW_AIRSPD_MAX"):
            self.assertNotIn(unchanged, service.values)

    def test_set_failure_prevents_success_and_readback_of_rejected_write(self):
        service = FakePx4Parameters(fail_set="MPC_XY_CRUISE")
        self.assertFalse(self.configure(self.controller(service), 0))
        self.assertEqual(service.events[-1], ("set", "MPC_XY_CRUISE"))
        self.assertNotIn("FW_AIRSPD_TRIM", service.values)

    def test_successful_set_with_failed_get_is_rejected(self):
        service = FakePx4Parameters(fail_get="MPC_XY_VEL_MAX")
        self.assertFalse(self.configure(self.controller(service), 0))
        self.assertEqual(service.events[-1], ("get", "MPC_XY_VEL_MAX"))
        self.assertNotIn("MPC_XY_CRUISE", service.values)

    def test_successful_set_with_wrong_integer_zero_readback_is_rejected(self):
        service = FakePx4Parameters(overrides={
            "COM_ARM_ARSP_EN": SimpleNamespace(integer=1, real=0.0)})
        self.assertFalse(self.configure(self.controller(service), 0))
        self.assertEqual(service.events, [("get", "FW_AIRSPD_MIN"), ("get", "FW_AIRSPD_MAX"),
                                          ("set", "COM_ARM_ARSP_EN"),
                                          ("get", "COM_ARM_ARSP_EN")])

    def test_successful_set_with_wrong_float_readback_is_rejected(self):
        service = FakePx4Parameters(overrides={
            "MPC_XY_VEL_MAX": SimpleNamespace(integer=0, real=8.0)})
        self.assertFalse(self.configure(self.controller(service), 0))
        self.assertEqual(service.events[-1], ("get", "MPC_XY_VEL_MAX"))

    def test_airspeed_mode_zero_must_be_read_back_as_zero(self):
        service = FakePx4Parameters(overrides={
            "FW_ARSP_MODE": SimpleNamespace(integer=1, real=0.0)})
        self.assertFalse(self.configure(self.controller(service, airspeedless=False), 0))
        self.assertEqual(service.events[-1], ("get", "FW_ARSP_MODE"))

    def test_small_float_readback_roundoff_is_accepted(self):
        service = FakePx4Parameters(overrides={
            "FW_AIRSPD_TRIM": SimpleNamespace(integer=0, real=14.0001)})
        self.assertTrue(self.configure(self.controller(service), 0))

    def test_handoff_above_existing_fw_airspeed_max_is_rejected_before_writes(self):
        service = FakePx4Parameters()
        self.assertFalse(self.configure(self.controller(service, speed=22.0), 0))
        self.assertEqual(service.values, {})
        self.assertTrue(all(operation == "get" for operation, _name in service.events))

    def test_unavailable_fw_airspeed_bounds_are_rejected_before_writes(self):
        for name in ("FW_AIRSPD_MIN", "FW_AIRSPD_MAX"):
            with self.subTest(failed_parameter=name):
                service = FakePx4Parameters(fail_get=name)
                self.assertFalse(self.configure(self.controller(service), 0))
                self.assertEqual(service.values, {})
                self.assertTrue(all(operation == "get" for operation, _name in service.events))

    def test_invalid_fw_airspeed_bounds_are_rejected_before_writes(self):
        for lower, upper in ((math.nan, 20.0), (10.0, math.inf),
                             (-math.inf, 20.0), (10.0, math.nan),
                             (0.0, 20.0), (-1.0, 20.0), (15.0, 20.0),
                             (10.0, 13.0), (20.0, 10.0)):
            with self.subTest(lower=lower, upper=upper):
                service = FakePx4Parameters(overrides={
                    "FW_AIRSPD_MIN": SimpleNamespace(integer=0, real=lower),
                    "FW_AIRSPD_MAX": SimpleNamespace(integer=0, real=upper)})
                self.assertFalse(self.configure(self.controller(service), 0))
                self.assertEqual(service.values, {})
                self.assertTrue(all(operation == "get" for operation, _name in service.events))


if __name__ == "__main__":
    unittest.main()
