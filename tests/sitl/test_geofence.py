import allure
import pytest
from pymavlink.mavextra import gps_newpos

from helpers.flight_constants import (
    ALTITUDE_TOLERANCE_M, ALTITUDE_WATCH_S, HOVER_ALTITUDE_M, MOVE_DISTANCE_M, MOVE_TIMEOUT_S, NORTH_DEG,
    POSITION_TOLERANCE_M, TAKEOFF_TIMEOUT_S,
)
from helpers.mavlink_constants import (
    ACCEPTED, ARM_DISARM, FAILED, FENCE_CEILING, FENCE_CIRCLE, FENCE_FLOOR, FENCE_POLYGON,
)
from helpers.mavlink_helpers import (
    capture_positions, distance_to, is_armed, last_position, read_home, read_position, record_altitudes,
    record_flight, reposition, send_command, set_mode, set_param, set_params, takeoff, upload_fence_polygon,
    wait_for_altitude, wait_for_mode, wait_for_point, wait_for_text,
)

# Groups the tests of this file in the Allure report
pytestmark = allure.feature("6. Geofence")

# Values of FENCE_ACTION: what to do after a breach
REPORT_ONLY, RTL_ACTION, LAND_ACTION = 0, 1, 2

# Compass direction of the polygon's width, in degrees
EAST_DEG = 90

# Radius of the circle and distance from the centre to each side of the square polygon, in metres
FENCE_DISTANCE_M = 30

# Distance of the target far outside the fence, in metres; the vehicle crosses the fence at speed
FAR_TARGET_M = 60

# Distance flown before the fence is switched on, in metres; well inside the fence
FENCE_ON_DISTANCE_M = 5

# Targets 1 m outside and 1 m inside the circle, in metres from home
TARGET_OUTSIDE_M, TARGET_INSIDE_M = 31, 29

# Near and far side of a polygon that starts more than 100 m away, in metres; the vehicle must land
FAR_POLYGON_M = (120, 180)

# Near and far side of a polygon that does not contain the vehicle on the ground, in metres
NEAR_POLYGON_M = (30, 60)

# Ceiling for a breach during the takeoff, and the altitude of that takeoff, in metres
BREACH_CEILING_M, BREACH_TAKEOFF_M = 10, 15

# Ceiling for the refused target, and the target altitude 1 m above it, in metres
TARGET_CEILING_M, TARGET_ABOVE_CEILING_M = 15, 16

# Ceiling just above the hover altitude, in metres
LOW_CEILING_M = 11

# Ceiling lower than the normal RTL altitude of 15 m, in metres
RTL_CEILING_M = 13

# FENCE_MARGIN: RTL stays this far below the ceiling, in metres
FENCE_MARGIN_M = 2

# Floor, and a target below it, in metres
FLOOR_M, TARGET_BELOW_FLOOR_M = 6, 3

# Ceiling below the hovering vehicle, in metres; the backup fence is 20 m above the first breach, so it is not reached
CEILING_BELOW_HOVER_M = 8

# Allowed distance between the limit and the place where the action starts, in metres (measured under 1 m; at about
# 12 m/s the vehicle flies 3 m between two position messages)
BREACH_DISTANCE_TOLERANCE_M = 5

# Allowed altitude difference between the limit and the place where the action starts, in metres (measured 0.1 m)
BREACH_ALTITUDE_TOLERANCE_M = 1.5

# Distance from home that proves that the vehicle is back inside the circle or the polygon, in metres
BACK_INSIDE_M = 25

# Distance from home at which the climb of RTL is finished, in metres
NEAR_HOME_M = 3

# Max time until the action starts (measured ~6 s with the flight to the limit; margin for CI)
BREACH_TIMEOUT_S = 20

# Max time until RTL brings the vehicle back inside or near home (measured ~10 s; margin for CI)
RETURN_TIMEOUT_S = 40

# How long to keep recording after the mode change, in seconds; the text arrives just after it, and the climb stops
AFTER_BREACH_WATCH_S = 4

# Time until a fence that was just switched on is checked, in seconds (measured under 0.2 s; margin for CI)
FENCE_START_S = 2

# Pause before the fence is switched on again, in seconds; longer than the 10 s manual recovery time
MANUAL_RECOVERY_WAIT_S = 13

# How long to wait for a reaction after the fence is switched on again, in seconds (a normal reaction takes under 1 s)
SECOND_REACTION_TIMEOUT_S = 6


# Returns only the texts about a fence breach
def breach_texts(texts):
    return [text for text in texts if "fence breached" in text]


# Returns the corners of a rectangle north of a point: near and far side in metres (negative = south), as wide as the square
def rectangle_points(latitude_deg, longitude_deg, near_m, far_m):
    corners_m = [
        (near_m, -FENCE_DISTANCE_M), (far_m, -FENCE_DISTANCE_M), (far_m, FENCE_DISTANCE_M), (near_m, FENCE_DISTANCE_M)]
    return [
        gps_newpos(*gps_newpos(latitude_deg, longitude_deg, NORTH_DEG, north_m), EAST_DEG, east_m)
        for north_m, east_m in corners_m]


# Uploads a rectangle north of the vehicle's current position; returns True or False
def upload_rectangle(mav, near_m, far_m):
    position = read_position(mav)
    return position is not None and upload_fence_polygon(
        mav, rectangle_points(position.latitude_deg, position.longitude_deg, near_m, far_m))


# Checks that a breach of the ceiling starts RTL and stops the climb (state transition: GUIDED to RTL)
@pytest.mark.sitl
def test_ceiling_breach_starts_rtl(fence_cleanup, guided_mav):
    # Arrange
    not_set = set_params(guided_mav, {
        "FENCE_TYPE": FENCE_CEILING, "FENCE_ALT_MAX": BREACH_CEILING_M, "FENCE_ACTION": RTL_ACTION, "FENCE_ENABLE": 1})
    assert not not_set, f"Parameters not set: {not_set}"

    # Act
    with record_flight(guided_mav) as record:
        reply = takeoff(guided_mav, BREACH_TAKEOFF_M)
        mode = wait_for_mode(guided_mav, "RTL", BREACH_TIMEOUT_S)
        breach = last_position(guided_mav)
        record_altitudes(guided_mav, AFTER_BREACH_WATCH_S)

    # Assert
    assert reply.result == ACCEPTED, f"Takeoff refused: {reply}"
    assert mode == "RTL", f"Mode is {mode}, expected RTL above {BREACH_CEILING_M} m"
    assert abs(breach.altitude_m - BREACH_CEILING_M) <= BREACH_ALTITUDE_TOLERANCE_M, (
        f"RTL started at {breach.altitude_m} m, expected about {BREACH_CEILING_M} m")
    assert "Max Alt fence breached" in record.texts, f"No breach reported: {record.texts}"
    assert max(record.altitudes_m) < BREACH_TAKEOFF_M - ALTITUDE_TOLERANCE_M, (
        f"Climb not stopped: reached {max(record.altitudes_m)} m")
    assert is_armed(guided_mav), "Motors disarmed in flight"


# Checks that a breach of the circle or the polygon starts RTL, which brings the vehicle back inside (state transition: GUIDED to RTL)
@pytest.mark.sitl
@pytest.mark.parametrize("fence_type, breach_text", [
    (FENCE_CIRCLE, "Circle fence breached"), (FENCE_POLYGON, "Polygon fence breached")], ids=["circle", "polygon"])
def test_side_breach_returns_inside(fence_cleanup, flying_mav, fence_type, breach_text):
    # Arrange: a target outside an active fence is refused, so send the target first and then switch the fence on
    home = read_home(flying_mav)
    assert home is not None, "No home position received"
    not_set = set_params(flying_mav, {
        "FENCE_TYPE": fence_type, "FENCE_RADIUS": FENCE_DISTANCE_M, "FENCE_ACTION": RTL_ACTION})
    assert not not_set, f"Parameters not set: {not_set}"
    if fence_type == FENCE_POLYGON:
        assert upload_fence_polygon(
            flying_mav, rectangle_points(*home, -FENCE_DISTANCE_M, FENCE_DISTANCE_M)), "Polygon not uploaded"
    target = gps_newpos(*home, NORTH_DEG, FAR_TARGET_M)
    move_reply = reposition(flying_mav, *target, HOVER_ALTITUDE_M)
    assert move_reply.result == ACCEPTED, f"Move refused: {move_reply}"
    left_m = wait_for_point(flying_mav, *target, FAR_TARGET_M - FENCE_ON_DISTANCE_M, MOVE_TIMEOUT_S)
    assert left_m is not None and left_m <= FAR_TARGET_M - FENCE_ON_DISTANCE_M, (
        f"Vehicle did not start the move: {left_m} m to the target")

    # Act
    with record_flight(flying_mav) as record:
        enabled = set_param(flying_mav, "FENCE_ENABLE", 1)
        fence_on = last_position(flying_mav)
        mode = wait_for_mode(flying_mav, "RTL", BREACH_TIMEOUT_S)
        breach = last_position(flying_mav)
        cleared_s = wait_for_text(flying_mav, "Fence breach cleared", RETURN_TIMEOUT_S)
        home_m = wait_for_point(flying_mav, *home, BACK_INSIDE_M, RETURN_TIMEOUT_S)

    # Assert: the fence must be switched on inside, or the vehicle did not cross it
    assert enabled, "FENCE_ENABLE not set to 1"
    assert distance_to(fence_on, *home) < FENCE_DISTANCE_M - BREACH_DISTANCE_TOLERANCE_M, (
        f"Test problem: the fence was switched on too late, {distance_to(fence_on, *home)} m from home")
    assert mode == "RTL", f"Mode is {mode}, expected RTL more than {FENCE_DISTANCE_M} m from home"
    breach_m = distance_to(breach, *home)
    assert abs(breach_m - FENCE_DISTANCE_M) <= BREACH_DISTANCE_TOLERANCE_M, (
        f"RTL started {breach_m} m from home, expected about {FENCE_DISTANCE_M} m")
    assert breach_text in record.texts, f"No breach reported: {record.texts}"
    assert cleared_s is not None, f"Breach not cleared within {RETURN_TIMEOUT_S} s: {record.texts}"
    assert home_m is not None and home_m <= BACK_INSIDE_M, f"Vehicle did not come back inside: {home_m} m from home"
    assert is_armed(flying_mav), "Motors disarmed in flight"


# Checks that a target 1 m outside the active fence is refused and nothing changes (BVA: above the boundary)
@pytest.mark.sitl
@pytest.mark.parametrize("distance_m, altitude_m", [
    (TARGET_OUTSIDE_M, HOVER_ALTITUDE_M), (0, TARGET_ABOVE_CEILING_M)], ids=["circle", "ceiling"])
def test_target_outside_fence_refused(fence_cleanup, flying_mav, distance_m, altitude_m):
    # Arrange: flying_mav can still be climbing just below HOVER_ALTITUDE_M, so let it settle first
    not_set = set_params(flying_mav, {
        "FENCE_TYPE": FENCE_CEILING | FENCE_CIRCLE, "FENCE_RADIUS": FENCE_DISTANCE_M, "FENCE_ALT_MAX": TARGET_CEILING_M,
        "FENCE_ACTION": RTL_ACTION, "FENCE_ENABLE": 1})
    assert not not_set, f"Parameters not set: {not_set}"
    record_altitudes(flying_mav, ALTITUDE_WATCH_S)
    home = read_home(flying_mav)
    assert home is not None, "No home position received"
    start = read_position(flying_mav)
    assert start is not None, "No position received before the move command"

    # Act
    with record_flight(flying_mav) as record, capture_positions(flying_mav) as positions:
        reply = reposition(flying_mav, *gps_newpos(*home, NORTH_DEG, distance_m), altitude_m)
        record_altitudes(flying_mav, ALTITUDE_WATCH_S)

    # Assert
    assert reply.result == FAILED, f"Target outside the fence was not refused: {reply}"
    assert positions, "No position received after the refused move"
    distances_m = [distance_to(position, start.latitude_deg, start.longitude_deg) for position in positions]
    assert max(distances_m) <= POSITION_TOLERANCE_M, f"Vehicle left its position: {distances_m}"
    assert all(abs(seen_m - HOVER_ALTITUDE_M) <= ALTITUDE_TOLERANCE_M for seen_m in record.altitudes_m), (
        f"Altitude not held: {record.altitudes_m}")
    assert set(record.modes) == {"GUIDED"}, f"Mode changed: {record.modes}"
    assert not breach_texts(record.texts), f"Breach reported: {record.texts}"
    assert is_armed(flying_mav), "Motors disarmed in flight"


# Checks that arming is refused, with a reason, outside the polygon (state transition: refused)
@pytest.mark.sitl
def test_arm_refused_outside_fence(fence_cleanup, positioned_mav):
    # Arrange
    assert set_param(positioned_mav, "FENCE_TYPE", FENCE_POLYGON), "FENCE_TYPE not set"
    assert upload_rectangle(positioned_mav, *NEAR_POLYGON_M), "Polygon not uploaded"
    assert set_param(positioned_mav, "FENCE_ENABLE", 1), "FENCE_ENABLE not set to 1"
    record_altitudes(positioned_mav, FENCE_START_S)

    # Act
    reply = send_command(positioned_mav, ARM_DISARM, 1)

    # Assert
    assert reply.result == FAILED, f"Arming outside the fence was not refused: {reply}"
    assert "Arm: Vehicle breaching Polygon fence" in reply.texts, reply.texts
    assert not is_armed(positioned_mav), "Motors armed outside the fence"


# Checks that the vehicle lands instead of flying back when it is more than 100 m outside (decision table: far outside, RTL)
@pytest.mark.sitl
def test_far_outside_fence_lands(fence_cleanup, flying_mav):
    # Arrange
    not_set = set_params(flying_mav, {"FENCE_TYPE": FENCE_POLYGON, "FENCE_ACTION": RTL_ACTION})
    assert not not_set, f"Parameters not set: {not_set}"
    assert upload_rectangle(flying_mav, *FAR_POLYGON_M), "Polygon not uploaded"
    assert is_armed(flying_mav) and flying_mav.flightmode == "GUIDED", f"Mode is {flying_mav.flightmode} before the breach"

    # Act
    with record_flight(flying_mav) as record:
        enabled = set_param(flying_mav, "FENCE_ENABLE", 1)
        mode = wait_for_mode(flying_mav, "LAND", BREACH_TIMEOUT_S)
        record_altitudes(flying_mav, AFTER_BREACH_WATCH_S)

    # Assert
    assert enabled, "FENCE_ENABLE not set to 1"
    assert mode == "LAND", f"Mode is {mode}, expected LAND"
    assert "RTL" not in record.modes, f"RTL started more than 100 m outside the fence: {record.modes}"
    assert "Polygon fence breached" in record.texts, f"No breach reported: {record.texts}"
    assert is_armed(flying_mav), "Motors disarmed in flight"


# Checks that RTL does not climb to its normal altitude through a low ceiling (error guessing: ceiling below RTL_ALT_M)
@pytest.mark.sitl
def test_rtl_stays_below_ceiling(fence_cleanup, flying_mav):
    # Arrange
    home = read_home(flying_mav)
    assert home is not None, "No home position received"
    not_set = set_params(flying_mav, {
        "FENCE_TYPE": FENCE_CEILING, "FENCE_ALT_MAX": RTL_CEILING_M, "FENCE_ACTION": RTL_ACTION, "FENCE_ENABLE": 1})
    assert not not_set, f"Parameters not set: {not_set}"
    away_point = gps_newpos(*home, NORTH_DEG, MOVE_DISTANCE_M)
    move_reply = reposition(flying_mav, *away_point, HOVER_ALTITUDE_M)
    assert move_reply.result == ACCEPTED, f"Move away from home refused: {move_reply}"
    away_m = wait_for_point(flying_mav, *away_point, POSITION_TOLERANCE_M, MOVE_TIMEOUT_S)
    assert away_m is not None and away_m <= POSITION_TOLERANCE_M, f"Point not reached: last distance {away_m} m"

    # Act
    with record_flight(flying_mav) as record:
        reply = set_mode(flying_mav, "RTL")
        home_m = wait_for_point(flying_mav, *home, NEAR_HOME_M, RETURN_TIMEOUT_S)

    # Assert
    assert reply.result == ACCEPTED, f"Mode change to RTL refused: {reply}"
    assert home_m is not None and home_m <= NEAR_HOME_M, f"Vehicle did not return: {home_m} m from home"
    highest_m = max(record.altitudes_m)
    expected_m = RTL_CEILING_M - FENCE_MARGIN_M
    assert abs(highest_m - expected_m) <= ALTITUDE_TOLERANCE_M, (
        f"RTL climbed to {highest_m} m, expected {expected_m} m")
    assert not breach_texts(record.texts), f"Breach reported: {record.texts}"
    assert is_armed(flying_mav), "Motors disarmed in flight"


# Checks that a breach of the floor starts RTL (state transition: GUIDED to RTL)
@pytest.mark.sitl
def test_floor_breach_starts_rtl(fence_cleanup, flying_mav):
    # Arrange: a target below an active floor is refused, so send the target first and then switch the fence on
    not_set = set_params(flying_mav, {
        "FENCE_TYPE": FENCE_FLOOR, "FENCE_ALT_MIN": FLOOR_M, "FENCE_ACTION": RTL_ACTION})
    assert not not_set, f"Parameters not set: {not_set}"
    start = read_position(flying_mav)
    assert start is not None, "No position received before the descent"

    # Act
    with record_flight(flying_mav) as record:
        reply = reposition(flying_mav, start.latitude_deg, start.longitude_deg, TARGET_BELOW_FLOOR_M)
        enabled = set_param(flying_mav, "FENCE_ENABLE", 1)
        fence_on = last_position(flying_mav)
        mode = wait_for_mode(flying_mav, "RTL", BREACH_TIMEOUT_S)
        breach = last_position(flying_mav)
        record_altitudes(flying_mav, FENCE_START_S)

    # Assert: the fence must be switched on above the floor, or the vehicle did not cross it
    assert reply.result == ACCEPTED, f"Descent refused: {reply}"
    assert enabled, "FENCE_ENABLE not set to 1"
    assert fence_on.altitude_m > FLOOR_M + BREACH_ALTITUDE_TOLERANCE_M, (
        f"Test problem: the fence was switched on too late, at {fence_on.altitude_m} m")
    assert mode == "RTL", f"Mode is {mode}, expected RTL below {FLOOR_M} m"
    assert abs(breach.altitude_m - FLOOR_M) <= BREACH_ALTITUDE_TOLERANCE_M, (
        f"RTL started at {breach.altitude_m} m, expected about {FLOOR_M} m")
    assert "Min Alt fence breached" in record.texts, f"No breach reported: {record.texts}"
    assert is_armed(flying_mav), "Motors disarmed in flight"


# Checks that a breach starts a landing with the LAND action (decision table: FENCE_ACTION 2)
@pytest.mark.sitl
def test_ceiling_breach_starts_land(fence_cleanup, guided_mav):
    # Arrange
    not_set = set_params(guided_mav, {
        "FENCE_TYPE": FENCE_CEILING, "FENCE_ALT_MAX": BREACH_CEILING_M, "FENCE_ACTION": LAND_ACTION, "FENCE_ENABLE": 1})
    assert not not_set, f"Parameters not set: {not_set}"

    # Act
    with record_flight(guided_mav) as record:
        reply = takeoff(guided_mav, BREACH_TAKEOFF_M)
        mode = wait_for_mode(guided_mav, "LAND", BREACH_TIMEOUT_S)
        breach = last_position(guided_mav)
        record_altitudes(guided_mav, AFTER_BREACH_WATCH_S)

    # Assert
    assert reply.result == ACCEPTED, f"Takeoff refused: {reply}"
    assert mode == "LAND", f"Mode is {mode}, expected LAND above {BREACH_CEILING_M} m"
    assert abs(breach.altitude_m - BREACH_CEILING_M) <= BREACH_ALTITUDE_TOLERANCE_M, (
        f"LAND started at {breach.altitude_m} m, expected about {BREACH_CEILING_M} m")
    assert "Max Alt fence breached" in record.texts, f"No breach reported: {record.texts}"
    assert is_armed(guided_mav), "Motors disarmed in flight"


# Checks that a breach is only reported when the action is switched off (decision table: FENCE_ACTION 0)
@pytest.mark.sitl
def test_ceiling_breach_only_reports(fence_cleanup, guided_mav):
    # Arrange
    not_set = set_params(guided_mav, {
        "FENCE_TYPE": FENCE_CEILING, "FENCE_ALT_MAX": BREACH_CEILING_M, "FENCE_ACTION": REPORT_ONLY, "FENCE_ENABLE": 1})
    assert not not_set, f"Parameters not set: {not_set}"

    # Act
    with record_flight(guided_mav) as record:
        reply = takeoff(guided_mav, BREACH_TAKEOFF_M)
        altitude_m = wait_for_altitude(guided_mav, BREACH_TAKEOFF_M, ALTITUDE_TOLERANCE_M, TAKEOFF_TIMEOUT_S)
        record_altitudes(guided_mav, AFTER_BREACH_WATCH_S)

    # Assert
    assert reply.result == ACCEPTED, f"Takeoff refused: {reply}"
    assert altitude_m is not None and abs(altitude_m - BREACH_TAKEOFF_M) <= ALTITUDE_TOLERANCE_M, (
        f"Altitude {BREACH_TAKEOFF_M} m not reached: last altitude {altitude_m} m")
    assert "Max Alt fence breached" in record.texts, f"No breach reported: {record.texts}"
    assert set(record.modes) == {"GUIDED"}, f"Mode changed: {record.modes}"
    assert is_armed(guided_mav), "Motors disarmed in flight"


# Checks that a flight 1 m inside the limits does not start the action (BVA: below the boundary)
@pytest.mark.sitl
def test_flight_just_inside_fence(fence_cleanup, flying_mav):
    # Arrange
    home = read_home(flying_mav)
    assert home is not None, "No home position received"
    not_set = set_params(flying_mav, {
        "FENCE_TYPE": FENCE_CEILING | FENCE_CIRCLE, "FENCE_RADIUS": FENCE_DISTANCE_M, "FENCE_ALT_MAX": LOW_CEILING_M,
        "FENCE_ACTION": RTL_ACTION, "FENCE_ENABLE": 1})
    assert not not_set, f"Parameters not set: {not_set}"
    target = gps_newpos(*home, NORTH_DEG, TARGET_INSIDE_M)
    # The fence starts just after the parameter is confirmed, so an early target would not be checked
    record_altitudes(flying_mav, FENCE_START_S)

    # Act
    with record_flight(flying_mav) as record:
        outside_reply = reposition(flying_mav, *gps_newpos(*home, NORTH_DEG, TARGET_OUTSIDE_M), HOVER_ALTITUDE_M)
        reply = reposition(flying_mav, *target, HOVER_ALTITUDE_M)
        reached_m = wait_for_point(flying_mav, *target, POSITION_TOLERANCE_M, MOVE_TIMEOUT_S)
        record_altitudes(flying_mav, ALTITUDE_WATCH_S)

    # Assert: the refused target proves that the fence is on, or the test proves nothing
    assert outside_reply.result == FAILED, f"Test problem: the fence is not active: {outside_reply}"
    assert reply.result == ACCEPTED, f"Target inside the fence refused: {reply}"
    assert reached_m is not None and reached_m <= POSITION_TOLERANCE_M, (
        f"Point not reached within {MOVE_TIMEOUT_S} s: last distance {reached_m} m")
    assert set(record.modes) == {"GUIDED"}, f"Mode changed: {record.modes}"
    assert not breach_texts(record.texts), f"Breach reported: {record.texts}"
    assert is_armed(flying_mav), "Motors disarmed in flight"


# Checks that the fence reacts when it is switched off and on again outside (error guessing: old breach is kept); known bug, so it must fail for now
@pytest.mark.sitl
@pytest.mark.xfail(
    strict=True, raises=AssertionError,
    reason="Copter-4.7.3 keeps the old breach after FENCE_ENABLE = 0, so the fence does not react when it is "
           "switched on again outside: https://github.com/serhii-voronyi/ardupilot-sitl-tests/issues/19")
def test_fence_reacts_after_off_and_on(fence_cleanup, flying_mav):
    # Arrange: pytest.fail, not assert, so that a setup problem is not hidden by the expected failure
    not_set = set_params(flying_mav, {
        "FENCE_TYPE": FENCE_CEILING, "FENCE_ALT_MAX": CEILING_BELOW_HOVER_M, "FENCE_ACTION": RTL_ACTION, "FENCE_ENABLE": 1})
    if not_set:
        pytest.fail(f"Parameters not set: {not_set}")
    first_mode = wait_for_mode(flying_mav, "RTL", BREACH_TIMEOUT_S)
    if first_mode != "RTL":
        pytest.fail(f"Mode is {first_mode} after the first FENCE_ENABLE = 1, expected RTL")
    if not set_param(flying_mav, "FENCE_ENABLE", 0):
        pytest.fail("FENCE_ENABLE not set to 0")
    guided_reply = set_mode(flying_mav, "GUIDED")
    if guided_reply.result != ACCEPTED:
        pytest.fail(f"Switch back to GUIDED refused: {guided_reply}")
    # The mode change can start the manual recovery time, in which the fence does not react
    altitudes_m = record_altitudes(flying_mav, MANUAL_RECOVERY_WAIT_S)
    if not altitudes_m or min(altitudes_m) <= CEILING_BELOW_HOVER_M:
        pytest.fail(f"Vehicle did not stay above the ceiling of {CEILING_BELOW_HOVER_M} m: {altitudes_m}")
    if not is_armed(flying_mav) or flying_mav.flightmode != "GUIDED":
        pytest.fail(f"Vehicle is not flying in GUIDED before the second FENCE_ENABLE = 1: {flying_mav.flightmode}")

    # Act
    if not set_param(flying_mav, "FENCE_ENABLE", 1):
        pytest.fail("FENCE_ENABLE not set to 1 again")
    second_mode = wait_for_mode(flying_mav, "RTL", SECOND_REACTION_TIMEOUT_S)
    # The known bug keeps GUIDED; any other mode, or no HEARTBEAT, is a new problem
    if second_mode not in ("GUIDED", "RTL"):
        pytest.fail(f"Mode is {second_mode} after the second FENCE_ENABLE = 1, expected RTL or the known GUIDED")

    # Assert
    assert second_mode == "RTL", f"Mode is {second_mode} after the second FENCE_ENABLE = 1, expected RTL"
