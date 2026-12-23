import time

import pytest
from pymavlink.mavextra import gps_newpos

from helpers.flight_constants import (
    ALTITUDE_TOLERANCE_M, ALTITUDE_WATCH_S, GROUND_TOLERANCE_M, HOVER_ALTITUDE_M, LANDING_TIMEOUT_S,
    MOVE_DISTANCE_M, MOVE_TIMEOUT_S, NORTH_DEG, POSITION_TOLERANCE_M,
)
from helpers.mavlink_constants import (
    ACCEPTED, ARM_DISARM, CUSTOM_MODE_FLAG, DENIED, DO_SET_MODE, FAILED,
)
from helpers.mavlink_helpers import (
    capture_positions, distance_to, hold_throttle, is_armed, override_throttle, read_home,
    read_position, record_altitudes, reposition, send_command, set_mode, wait_for_altitude,
    wait_for_disarm, wait_for_point, wait_for_text,
)

# Param 1 of DO_SET_MODE with no mode flags set
NO_MODE_FLAGS = 0

# Mode number that no Copter flight mode uses
UNKNOWN_MODE_NUMBER = 99

# First mode number that does not fit in 8 bits
MODE_NUMBER_ABOVE_8_BITS = 256

# Throttle stick in the middle, in microseconds; too high to enter STABILIZE on the ground, holds the altitude in flight
MID_THROTTLE_PWM = 1500

# Max time from the LAND command to disarm (measured ~1 s; must end before the 10 s auto-disarm)
LAND_DISARM_TIMEOUT_S = 5

# Max time from the RTL command until the vehicle is on the ground at home (measured ~41 s; margin for CI)
RTL_TIMEOUT_S = 90


# Checks that every mode in scope can be entered on the ground while disarmed (EP: valid modes)
@pytest.mark.sitl
@pytest.mark.parametrize("start_mode, mode", [
    ("ALT_HOLD", "STABILIZE"),
    ("STABILIZE", "ALT_HOLD"),
    ("STABILIZE", "LOITER"),
    ("STABILIZE", "GUIDED"),
    ("STABILIZE", "AUTO"),
    ("STABILIZE", "RTL"),
    ("STABILIZE", "LAND"),
])
def test_mode_accepted_while_disarmed(armable_mav, start_mode, mode):
    # Arrange
    start_reply = set_mode(armable_mav, start_mode)
    assert start_reply.result == ACCEPTED, f"Mode change to {start_mode} refused: {start_reply.texts}"

    # Act
    reply = set_mode(armable_mav, mode)

    # Assert
    assert reply.result == ACCEPTED, f"Mode change to {mode} refused: {reply.texts}"
    assert not is_armed(armable_mav), f"Motors armed after the change to {mode}"
    assert armable_mav.flightmode == mode, f"Mode is {armable_mav.flightmode}, expected {mode}"


# Checks that an armed vehicle on the ground can leave STABILIZE and stays armed (state transition: allowed)
@pytest.mark.sitl
@pytest.mark.parametrize("mode", ["ALT_HOLD", "LOITER", "GUIDED", "RTL"])
def test_mode_accepted_while_armed(positioned_mav, mode):
    # Arrange: positioned_mav has a position estimate; mode is STABILIZE
    arm_reply = send_command(positioned_mav, ARM_DISARM, 1)
    assert arm_reply.result == ACCEPTED, f"Arming refused: {arm_reply.texts}"

    # Act
    reply = set_mode(positioned_mav, mode)

    # Assert
    assert reply.result == ACCEPTED, f"Mode change to {mode} refused: {reply.texts}"
    assert is_armed(positioned_mav), f"Vehicle disarmed after the change to {mode}"
    assert positioned_mav.flightmode == mode, f"Mode is {positioned_mav.flightmode}, expected {mode}"


# Checks that an armed vehicle on the ground can return to STABILIZE at zero throttle (state transition: allowed)
@pytest.mark.sitl
@pytest.mark.parametrize("start_mode", ["ALT_HOLD", "LOITER", "GUIDED"])
def test_return_to_stabilize_while_armed(positioned_mav, start_mode):
    # Arrange: the simulator's default throttle is zero
    start_reply = set_mode(positioned_mav, start_mode)
    assert start_reply.result == ACCEPTED, f"Mode change to {start_mode} refused: {start_reply.texts}"
    arm_reply = send_command(positioned_mav, ARM_DISARM, 1)
    assert arm_reply.result == ACCEPTED, f"Arming in {start_mode} refused: {arm_reply.texts}"

    # Act
    reply = set_mode(positioned_mav, "STABILIZE")

    # Assert
    assert reply.result == ACCEPTED, f"Mode change to STABILIZE refused: {reply.texts}"
    assert is_armed(positioned_mav), f"Vehicle disarmed after the change from {start_mode}"
    assert positioned_mav.flightmode == "STABILIZE", f"Mode is {positioned_mav.flightmode}"


# Checks that LAND on the ground disarms the vehicle before the 10 s auto-disarm (state transition: armed to disarmed)
@pytest.mark.sitl
def test_land_on_ground_disarms(positioned_mav):
    # Arrange: mode is STABILIZE
    arm_reply = send_command(positioned_mav, ARM_DISARM, 1)
    assert arm_reply.result == ACCEPTED, f"Arming refused: {arm_reply.texts}"

    # Act: the disarm text can arrive in the reply or just after it
    start = time.monotonic()
    reply = set_mode(positioned_mav, "LAND")
    disarmed = "Disarming motors" in reply.texts or wait_for_text(
        positioned_mav, "Disarming motors",
        LAND_DISARM_TIMEOUT_S - (time.monotonic() - start)) is not None

    # Assert
    assert reply.result == ACCEPTED, f"Mode change to LAND refused: {reply.texts}"
    assert disarmed, f"Vehicle did not disarm within {LAND_DISARM_TIMEOUT_S} s of the LAND command"
    assert not is_armed(positioned_mav), "HEARTBEAT still shows armed"
    assert positioned_mav.flightmode == "LAND", f"Mode is {positioned_mav.flightmode}"


# Checks that an armed vehicle on the ground cannot enter STABILIZE with high throttle (state transition: refused)
@pytest.mark.sitl
def test_stabilize_refused_with_high_throttle(throttle_mav):
    # Arrange: arm at zero throttle, then raise the stick
    start_reply = set_mode(throttle_mav, "GUIDED")
    assert start_reply.result == ACCEPTED, f"Mode change to GUIDED refused: {start_reply.texts}"
    arm_reply = send_command(throttle_mav, ARM_DISARM, 1)
    assert arm_reply.result == ACCEPTED, f"Arming in GUIDED refused: {arm_reply.texts}"
    assert override_throttle(throttle_mav, MID_THROTTLE_PWM), "Throttle override not applied"

    # Act
    reply = set_mode(throttle_mav, "STABILIZE")

    # Assert
    assert reply.result == FAILED, "Mode change to STABILIZE with high throttle was not refused"
    assert "Mode change to Stabilize failed: throttle too high" in reply.texts, reply.texts
    assert is_armed(throttle_mav), "Vehicle disarmed after the refused mode change"
    assert throttle_mav.flightmode == "GUIDED", f"Mode is {throttle_mav.flightmode}"


# Checks that a mode number no flight mode uses is refused, with a reason (EP: invalid mode)
@pytest.mark.sitl
def test_unknown_mode_number_refused(armable_mav):
    # Arrange
    start_reply = set_mode(armable_mav, "ALT_HOLD")
    assert start_reply.result == ACCEPTED, f"Mode change to ALT_HOLD refused: {start_reply.texts}"

    # Act
    reply = send_command(armable_mav, DO_SET_MODE, CUSTOM_MODE_FLAG, UNKNOWN_MODE_NUMBER)

    # Assert
    assert reply.result == FAILED, f"Mode number {UNKNOWN_MODE_NUMBER} was not refused"
    assert f"No such mode {UNKNOWN_MODE_NUMBER}" in reply.texts, reply.texts
    assert not is_armed(armable_mav), "Motors armed after the refused mode change"
    assert armable_mav.flightmode == "ALT_HOLD", f"Mode is {armable_mav.flightmode}"


# Checks that a mode change without the custom mode flag is denied (EP: invalid parameter)
@pytest.mark.sitl
def test_mode_change_without_custom_flag_denied(armable_mav):
    # Arrange
    start_reply = set_mode(armable_mav, "ALT_HOLD")
    assert start_reply.result == ACCEPTED, f"Mode change to ALT_HOLD refused: {start_reply.texts}"
    guided_number = armable_mav.mode_mapping()["GUIDED"]

    # Act
    reply = send_command(armable_mav, DO_SET_MODE, NO_MODE_FLAGS, guided_number)

    # Assert: look only for mode texts, because unrelated texts can arrive at any time
    assert reply.result == DENIED, f"Wrong result: {reply.result}, texts: {reply.texts}"
    assert not [text for text in reply.texts if "mode" in text.lower()], reply.texts
    assert not is_armed(armable_mav), "Motors armed after the denied mode change"
    assert armable_mav.flightmode == "ALT_HOLD", f"Mode is {armable_mav.flightmode}"


# Checks that requesting the active mode is accepted and changes nothing (error guessing: repeated command)
@pytest.mark.sitl
def test_request_active_mode(armable_mav):
    # Arrange
    first_reply = set_mode(armable_mav, "ALT_HOLD")
    assert first_reply.result == ACCEPTED, f"Mode change to ALT_HOLD refused: {first_reply.texts}"

    # Act
    reply = set_mode(armable_mav, "ALT_HOLD")

    # Assert
    assert reply.result == ACCEPTED, f"Repeated mode change refused: {reply.texts}"
    assert not is_armed(armable_mav), "Motors armed after the repeated mode change"
    assert armable_mav.flightmode == "ALT_HOLD", f"Mode is {armable_mav.flightmode}"


# Checks that a mode number above 255 is refused (BVA: first value above 8 bits); known bug, so it must fail for now
@pytest.mark.sitl
@pytest.mark.xfail(
    strict=True, raises=AssertionError,
    reason="Copter-4.7.3 keeps only the low 8 bits of the mode number, so 256 is accepted as 0 (STABILIZE): "
           "https://github.com/serhii-voronyi/ardupilot-sitl-tests/issues/7")
def test_mode_number_above_8_bits_refused(armable_mav):
    # Arrange: pytest.fail, not assert, so that a setup problem is not hidden by the expected failure
    start_reply = set_mode(armable_mav, "ALT_HOLD")
    if start_reply.result != ACCEPTED:
        pytest.fail(f"Mode change to ALT_HOLD refused: {start_reply.texts}")

    # Act
    reply = send_command(armable_mav, DO_SET_MODE, CUSTOM_MODE_FLAG, MODE_NUMBER_ABOVE_8_BITS)
    if reply.result is None:
        pytest.fail("No COMMAND_ACK for the mode change")
    armed_after = is_armed(armable_mav)

    # Assert
    assert reply.result in (FAILED, DENIED) and armable_mav.flightmode == "ALT_HOLD", (
        f"Mode number {MODE_NUMBER_ABOVE_8_BITS}: result {reply.result}, mode {armable_mav.flightmode}")
    assert not armed_after, "Motors armed after the refused mode change"


# Checks that the mode can be changed in flight and the vehicle holds its altitude (state transition: allowed in flight)
@pytest.mark.sitl
@pytest.mark.parametrize("mode", ["LOITER", "ALT_HOLD"])
def test_mode_change_in_flight_holds_altitude(flying_mav, mode):
    # Arrange: flying_mav can still be climbing just below HOVER_ALTITUDE_M, so let it settle first
    record_altitudes(flying_mav, ALTITUDE_WATCH_S)
    # With the stick at zero the vehicle would descend in the new mode
    with hold_throttle(flying_mav, MID_THROTTLE_PWM) as throttle_applied:
        assert throttle_applied, "Throttle override not applied"

        # Act
        with capture_positions(flying_mav) as positions:
            reply = set_mode(flying_mav, mode)
            record_altitudes(flying_mav, ALTITUDE_WATCH_S)
        armed_after = is_armed(flying_mav)

    # Assert
    assert reply.result == ACCEPTED, f"Mode change to {mode} in flight refused: {reply.texts}"
    assert flying_mav.flightmode == mode, f"Mode is {flying_mav.flightmode}, expected {mode}"
    assert armed_after, f"Motors disarmed in flight after the change to {mode}"
    assert positions, "No position received after the mode change"
    altitudes_m = [position.altitude_m for position in positions]
    assert all(abs(altitude_m - HOVER_ALTITUDE_M) <= ALTITUDE_TOLERANCE_M for altitude_m in altitudes_m), (
        f"Vehicle did not stay at {HOVER_ALTITUDE_M} m in {mode}: {altitudes_m}")


# Checks that RTL flies back, lands at home and disarms (state transition: flight to ground at home)
@pytest.mark.sitl
def test_rtl_returns_home_and_disarms(flying_mav):
    # Arrange: fly away from home
    home = read_home(flying_mav)
    assert home is not None, "No home position received"
    away_point = gps_newpos(*home, NORTH_DEG, MOVE_DISTANCE_M)
    move_reply = reposition(flying_mav, *away_point, HOVER_ALTITUDE_M)
    assert move_reply.result == ACCEPTED, f"Move away from home refused: {move_reply}"
    away_m = wait_for_point(flying_mav, *away_point, POSITION_TOLERANCE_M, MOVE_TIMEOUT_S)
    assert away_m is not None and away_m <= POSITION_TOLERANCE_M, (
        f"Point {MOVE_DISTANCE_M} m from home not reached within {MOVE_TIMEOUT_S} s: last distance {away_m} m")

    # Act: armed at the ground means that the vehicle landed and did not fall
    reply = set_mode(flying_mav, "RTL")
    ground_m = wait_for_altitude(flying_mav, 0, GROUND_TOLERANCE_M, RTL_TIMEOUT_S)
    armed_at_ground = is_armed(flying_mav)
    disarmed = wait_for_disarm(flying_mav, LANDING_TIMEOUT_S)
    end = read_position(flying_mav)

    # Assert
    assert reply.result == ACCEPTED, f"Mode change to RTL refused: {reply.texts}"
    assert ground_m is not None, "No altitude received during RTL"
    assert abs(ground_m) <= GROUND_TOLERANCE_M, (
        f"Ground not reached within {RTL_TIMEOUT_S} s: last altitude {ground_m} m")
    assert armed_at_ground, "Motors disarmed before the vehicle reached the ground"
    assert disarmed, f"Vehicle did not disarm within {LANDING_TIMEOUT_S} s after reaching the ground"
    assert end is not None, "No position received after the landing"
    end_distance_m = distance_to(end, *home)
    assert end_distance_m <= POSITION_TOLERANCE_M, f"Vehicle landed {end_distance_m} m from home"
    assert flying_mav.flightmode == "RTL", f"Mode is {flying_mav.flightmode}, expected RTL"
