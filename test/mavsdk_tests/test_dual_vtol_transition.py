"""Live SITL acceptance tests for the experimental dual-VTOL airframe.

Launch the vehicle separately with:
  . CustomImports/setup_env.sh
  HEADLESS=1 PX4_SYS_AUTOSTART=4501 make px4_sitl gz_advanced_plane

Then run this file directly (it intentionally has no broad pytest marker):
  python3 -m pytest -s test/mavsdk_tests/test_dual_vtol_transition.py \
    --url udpin://0.0.0.0:14540

The detailed actuator and handoff assertions live in
Tools/simulation/gz/tests/check_dual_vtol_transition_log.py.
"""

import math
import os
from typing import Callable, Tuple

import pytest
from mavsdk.plugins.action import ActionError  # type: ignore
from mavsdk.plugins.param import ParamError  # type: ignore
from mavsdk.plugins.telemetry import LandedState, VtolState  # type: ignore

from autopilot_tester import AutopilotTester, log


MAV_CMD_DO_VTOL_TRANSITION = 3000
MAV_VTOL_STATE_FW = 4
MAV_RESULT_TEMPORARILY_REJECTED = 1

TAKEOFF_ALTITUDE_M = float(os.environ.get("DVT_TEST_TAKEOFF_ALT_M", "5.0"))
EARLY_TRANSITION_REQUEST_HEIGHT_M = float(
    os.environ.get("DVT_TEST_EARLY_TRANSITION_ALT_M", "2.0"))
MAX_TAKEOFF_HORIZONTAL_DISPLACEMENT_M = float(
    os.environ.get("DVT_TEST_TAKEOFF_XY_M", "1.0"))
MAX_TAKEOFF_HORIZONTAL_SPEED_M_S = float(
    os.environ.get("DVT_TEST_TAKEOFF_VXY_M_S", "0.5"))
CRUISE_DISTANCE_M = float(os.environ.get("DVT_TEST_CRUISE_DISTANCE_M", "50.0"))
MIN_CRUISE_SPEED_M_S = float(os.environ.get("DVT_TEST_CRUISE_SPEED_M_S", "8.0"))
CRUISE_ALTITUDE_TOLERANCE_M = float(
    os.environ.get("DVT_TEST_CRUISE_ALT_TOL_M", "2.0"))
BARO_CALIBRATION_TIMEOUT_S = float(
    os.environ.get("DVT_TEST_BARO_CAL_TIMEOUT_S", "15.0"))
BARO_REFERENCE_DWELL_S = float(
    os.environ.get("DVT_TEST_BARO_DWELL_S", "2.0"))


def _position_velocity(tester: AutopilotTester) -> Tuple[float, float, float, float, float, float]:
    value = tester._telemetry.position_velocity_ned()
    return (
        float(value.position.north_m),
        float(value.position.east_m),
        float(value.position.down_m),
        float(value.velocity.north_m_s),
        float(value.velocity.east_m_s),
        float(value.velocity.down_m_s),
    )


def _horizontal_distance(a: Tuple[float, float], b: Tuple[float, float]) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _horizontal_speed(sample: Tuple[float, float, float, float, float, float]) -> float:
    return math.hypot(sample[3], sample[4])


def _get_float_or_skip(tester: AutopilotTester, name: str) -> float:
    try:
        return tester.get_param_float(name)
    except (ParamError, RuntimeError) as error:
        pytest.skip("Required dual-VTOL parameter {} is unavailable: {}".format(name, error))


def _set_int_or_skip(tester: AutopilotTester, name: str, value: int) -> None:
    try:
        tester.set_param_int(name, value)
    except (ParamError, RuntimeError) as error:
        pytest.skip("Required dual-VTOL parameter {} is unavailable: {}".format(name, error))


def _wait_for_stable_baro_reference(tester: AutopilotTester) -> None:
    """Keep a fresh SITL parameter store on the ground through baro/GNSS autocal."""
    calibration_threshold_pa = 100.0

    if abs(_get_float_or_skip(tester, "CAL_BARO0_OFF")) < calibration_threshold_pa:
        assert tester.poll_condition_with_timeout(
            lambda: abs(_get_float_or_skip(tester, "CAL_BARO0_OFF"))
            >= calibration_threshold_pa,
            BARO_CALIBRATION_TIMEOUT_S,
        ), "SITL barometer/GNSS autocalibration did not complete"

    stable_since_us = 0
    reference_down_m = 0.0

    def reference_is_stable() -> bool:
        nonlocal stable_since_us, reference_down_m
        now_us = tester._autopilot_time_us()
        sample = _position_velocity(tester)
        down_m = sample[2]
        vertical_speed_m_s = sample[5]

        if not (math.isfinite(down_m) and math.isfinite(vertical_speed_m_s)):
            stable_since_us = 0
            return False

        if (stable_since_us == 0
                or abs(down_m - reference_down_m) > 0.2
                or abs(vertical_speed_m_s) > 0.1):
            stable_since_us = now_us
            reference_down_m = down_m
            return False

        return (now_us - stable_since_us) / 1e6 >= BARO_REFERENCE_DWELL_S

    assert tester.poll_condition_with_timeout(
        reference_is_stable, BARO_CALIBRATION_TIMEOUT_S), (
        "Local altitude reference did not settle after barometer calibration")
    down_m = _position_velocity(tester)[2]
    assert abs(down_m) <= 1.0, (
        "Vehicle is on the Gazebo launch pad but local down is {:.1f} m. "
        "Restart SITL with the saved pressure calibration before arming.".format(down_m))


def _assert_for_sim_time(tester: AutopilotTester, duration_s: float,
                         invariant: Callable[[], None]) -> None:
    start_us = tester._autopilot_time_us()
    assert start_us > 0, "PX4 simulation time is unavailable"

    while (tester._autopilot_time_us() - start_us) / 1e6 < duration_s:
        invariant()
        tester.sleep_for(0.02)

    invariant()


def _wait_with_invariant(tester: AutopilotTester, condition: Callable[[], bool],
                         invariant: Callable[[], None], timeout_s: float,
                         description: str) -> None:
    def checked_condition() -> bool:
        invariant()
        return condition()

    assert tester.poll_condition_with_timeout(checked_condition, timeout_s), (
        "{} not reached within {} s".format(description, timeout_s))


def _recover_to_land(tester: AutopilotTester) -> None:
    try:
        if tester._telemetry.vtol_state() in (
                VtolState.FW, VtolState.TRANSITION_TO_FW):
            tester.transition_to_multicopter()
            tester.wait_until_multicopter(30)
    except Exception:
        pass

    try:
        if tester._telemetry.armed():
            tester.land()
            tester.wait_for_landed_state(LandedState.ON_GROUND, 60)
            tester.wait_until_disarmed(30)
    except Exception as error:
        log("Cleanup landing did not complete: {}".format(error))


def test_dual_vtol_takeoff_altitude_lockout(tester: AutopilotTester) -> None:
    """A native front-transition request during takeoff must be rejected, not queued."""
    assert TAKEOFF_ALTITUDE_M > EARLY_TRANSITION_REQUEST_HEIGHT_M + 1.0

    tester.wait_until_ready()
    _wait_for_stable_baro_reference(tester)
    tester.wait_until_ready()

    if tester._telemetry.vtol_state() == VtolState.UNDEFINED:
        pytest.skip("Airframe 4501 does not advertise native VTOL state")

    tester.set_takeoff_altitude(TAKEOFF_ALTITUDE_M)
    _set_int_or_skip(tester, "DVH_RUN", 1)

    hover_z_error = _get_float_or_skip(tester, "DVT_HOV_ZERR")
    hover_time = _get_float_or_skip(tester, "DVT_HOV_T")
    origin_sample = _position_velocity(tester)
    origin_xy = (origin_sample[0], origin_sample[1])
    origin_down = origin_sample[2]
    target_down = origin_down - TAKEOFF_ALTITUDE_M

    def takeoff_invariant() -> None:
        sample = _position_velocity(tester)
        displacement = _horizontal_distance((sample[0], sample[1]), origin_xy)
        speed = _horizontal_speed(sample)
        assert displacement <= MAX_TAKEOFF_HORIZONTAL_DISPLACEMENT_M, (
            "Forward displacement started before takeoff completion: {:.2f} m"
            .format(displacement))
        assert speed <= MAX_TAKEOFF_HORIZONTAL_SPEED_M_S, (
            "Forward speed started before takeoff completion: {:.2f} m/s"
            .format(speed))
        assert tester._telemetry.vtol_state() == VtolState.MC, (
            "Rejected front-transition request was accepted or queued")

    try:
        tester.arm()
        tester.takeoff()

        # Deliberately issue the command during the climb, before calling
        # wait_until_hovering(), so this exercises the native takeoff interlock.
        _wait_with_invariant(
            tester,
            lambda: origin_down - _position_velocity(tester)[2]
            >= EARLY_TRANSITION_REQUEST_HEIGHT_M,
            takeoff_invariant,
            30,
            "early transition-request height",
        )

        tester.send_command_long(
            MAV_CMD_DO_VTOL_TRANSITION, param1=MAV_VTOL_STATE_FW,
            expected_result=MAV_RESULT_TEMPORARILY_REJECTED)
        takeoff_invariant()

        tester.wait_until_hovering()
        _wait_with_invariant(
            tester,
            lambda: abs(_position_velocity(tester)[2] - target_down)
            <= hover_z_error,
            takeoff_invariant,
            45,
            "commanded takeoff altitude",
        )

        def stable_takeoff_invariant() -> None:
            takeoff_invariant()
            altitude_error = abs(_position_velocity(tester)[2] - target_down)
            assert altitude_error <= hover_z_error + 0.1, (
                "Altitude left the takeoff target while checking the request lockout")

        # A rejected command must remain rejected for the entire qualification
        # dwell; it may not be queued and start later when the altitude gate opens.
        _assert_for_sim_time(tester, hover_time + 0.5, stable_takeoff_invariant)

        tester.land()
        tester.wait_for_landed_state(LandedState.ON_GROUND, 60)
        tester.wait_until_disarmed(30)

    finally:
        _recover_to_land(tester)


def test_dual_vtol_native_full_transition_cycle(tester: AutopilotTester) -> None:
    """Native VTOL takeoff, wing-borne cruise, reverse transition, and LAND."""
    tester.wait_until_ready()
    _wait_for_stable_baro_reference(tester)
    tester.wait_until_ready()

    if tester._telemetry.vtol_state() == VtolState.UNDEFINED:
        pytest.skip(
            "Airframe does not yet advertise native VTOL state; run the ULog checker "
            "against assisted-flight logs until the native supervisor is integrated"
        )

    tester.set_takeoff_altitude(TAKEOFF_ALTITUDE_M)
    _set_int_or_skip(tester, "DVH_RUN", 1)
    hover_time = _get_float_or_skip(tester, "DVT_HOV_T")
    hover_vz = _get_float_or_skip(tester, "DVT_HOV_VZ")
    hover_vxy = _get_float_or_skip(tester, "DVT_HOV_VXY")
    hover_z_error = _get_float_or_skip(tester, "DVT_HOV_ZERR")
    ground_sample = _position_velocity(tester)
    target_down = ground_sample[2] - TAKEOFF_ALTITUDE_M

    try:
        tester.arm()
        tester.takeoff()
        tester.wait_until_hovering()
        assert tester.poll_condition_with_timeout(
            lambda: abs(_position_velocity(tester)[2] - target_down)
            <= hover_z_error,
            45,
        ), "Commanded takeoff altitude was not reached within 45 s"

        def stable_hover() -> None:
            sample = _position_velocity(tester)
            assert _horizontal_speed(sample) <= hover_vxy + 0.1
            assert abs(sample[5]) <= hover_vz + 0.1
            assert abs(sample[2] - target_down) <= hover_z_error + 0.1

        _assert_for_sim_time(tester, hover_time, stable_hover)

        try:
            tester.transition_to_fixedwing()
        except ActionError as error:
            pytest.fail("Native front-transition command was rejected: {}".format(error))

        tester.wait_until_fixedwing(45)
        cruise_origin = _position_velocity(tester)
        cruise_xy = (cruise_origin[0], cruise_origin[1])
        cruise_down = cruise_origin[2]

        def cruise_invariant() -> None:
            sample = _position_velocity(tester)
            assert tester._telemetry.vtol_state() == VtolState.FW
            assert abs(sample[2] - cruise_down) <= CRUISE_ALTITUDE_TOLERANCE_M, (
                "Cruise altitude error exceeded {:.1f} m".format(
                    CRUISE_ALTITUDE_TOLERANCE_M))

        def cruise_complete() -> bool:
            sample = _position_velocity(tester)
            distance = _horizontal_distance((sample[0], sample[1]), cruise_xy)
            return (
                distance >= CRUISE_DISTANCE_M
                and _horizontal_speed(sample) >= MIN_CRUISE_SPEED_M_S)

        _wait_with_invariant(
            tester, cruise_complete, cruise_invariant, 90,
            "{:.0f} m of stable pusher-only cruise".format(CRUISE_DISTANCE_M))

        try:
            tester.transition_to_multicopter()
        except ActionError as error:
            pytest.fail("Native back-transition command was rejected: {}".format(error))

        tester.wait_until_multicopter(45)
        tester.wait_until_speed_lower_than(hover_vxy, 45)

        def hover_recovered() -> bool:
            sample = _position_velocity(tester)
            return (
                _horizontal_speed(sample) <= hover_vxy + 0.1
                and abs(sample[5]) <= hover_vz + 0.1
                and abs(sample[2] - target_down) <= hover_z_error + 0.1)

        assert tester.poll_condition_with_timeout(hover_recovered, 45), (
            "Stable hover was not recovered after back-transition")
        _assert_for_sim_time(tester, hover_time, stable_hover)

        tester.land()
        tester.wait_for_landed_state(LandedState.ON_GROUND, 60)
        tester.wait_until_disarmed(30)

    finally:
        _recover_to_land(tester)
