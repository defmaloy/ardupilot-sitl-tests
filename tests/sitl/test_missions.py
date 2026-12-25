import allure
import pytest
from pymavlink import mavutil
from pymavlink.mavextra import gps_newpos

from helpers.flight_constants import (
    ALTITUDE_TOLERANCE_M, ALTITUDE_WATCH_S, GROUND_TOLERANCE_M, HOVER_ALTITUDE_M, LANDING_TIMEOUT_S, MOVE_TIMEOUT_S,
    NORTH_DEG, POSITION_TOLERANCE_M, TAKEOFF_TIMEOUT_S,
)
from helpers.mavlink_constants import ACCEPTED, ARM_DISARM, FAILED, MISSION_START, NAV_TAKEOFF, SET_MISSION_CURRENT
from helpers.mavlink_helpers import (
    DEG_TO_INT, MissionItem, capture_positions, clear_mission, distance_to, is_armed, read_home, read_mission,
    read_mission_count, read_position, record_altitudes, record_mission, send_command, set_mode, set_param,
    upload_mission, wait_for_altitude, wait_for_current_item, wait_for_disarm, wait_for_item_reached, wait_for_point,
)

# Groups the tests of this file in the Allure report
pytestmark = allure.feature("7. Missions in AUTO mode")

# Mission commands: fly to a point, return home and land, land at the current place
WAYPOINT = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT
RETURN_HOME = mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH
LAND_HERE = mavutil.mavlink.MAV_CMD_NAV_LAND

# MISSION_ACK results: accepted, refused, wrong latitude, unknown command
UPLOAD_ACCEPTED = mavutil.mavlink.MAV_MISSION_ACCEPTED
MISSION_ERROR = mavutil.mavlink.MAV_MISSION_ERROR
INVALID_LATITUDE = mavutil.mavlink.MAV_MISSION_INVALID_PARAM5_X
UNSUPPORTED_COMMAND = mavutil.mavlink.MAV_MISSION_UNSUPPORTED

# Values of MIS_RESTART: what AUTO does with a mission that was interrupted
CONTINUE_MISSION, RESTART_MISSION = 0, 1

# Compass direction from the first to the second waypoint of the full mission, in degrees
EAST_DEG = 90

# Length of each leg of the full mission, in metres
LEG_M = 20

# Allowed distance to a waypoint in the middle of a mission, in metres (it counts as reached at WP_RADIUS_M = 2 m; 1 m is
# added for the time between two position messages)
WAYPOINT_TOLERANCE_M = 3

# Altitude of the missions that are interrupted or only take off, in metres
LOW_ALTITUDE_M = 5

# Distances of the two waypoints of the interrupted mission, in metres north of home
FIRST_POINT_M, SECOND_POINT_M = 15, 45

# Distance of the only waypoint of the one-item mission, in metres north of home
SINGLE_POINT_M = 30

# How long GUIDED interrupts the mission, in seconds
INTERRUPTION_S = 4

# How long to wait after a stop before the position is compared, in seconds (measured ~1 s; margin for CI)
SETTLE_S = 2

# How long the vehicle must wait on the ground in AUTO, in seconds; it must end before the auto-disarm 10 s after arming
GROUND_WAIT_S = 5

# How long to watch the vehicle after the last waypoint, in seconds
HOLD_WATCH_S = 5

# Max time of the full mission from the start until the disarm (measured ~65 s; margin for CI)
FULL_MISSION_TIMEOUT_S = 150

# Max time until the next waypoint of a mission is reached (measured ~12 s with the takeoff; margin for CI)
ITEM_TIMEOUT_S = 40

# How long to watch for a late request after a refused upload, in seconds (the vehicle repeats a request after 1 s)
LATE_REQUEST_WAIT_S = 2

# How long to keep recording after an item is reached, in seconds; the vehicle still comes closer to the waypoint
AFTER_REACHED_S = 1

# Invalid values for a mission item: latitude in degrees and command number
LATITUDE_OUT_OF_RANGE_DEG, UNKNOWN_COMMAND = 91, 9999


# Returns the mission with two waypoints around a start point, and the coordinates of the waypoints
def full_mission(latitude_deg, longitude_deg):
    first = gps_newpos(latitude_deg, longitude_deg, NORTH_DEG, LEG_M)
    second = gps_newpos(*first, EAST_DEG, LEG_M)
    items = [
        MissionItem(NAV_TAKEOFF, altitude_m=HOVER_ALTITUDE_M),
        MissionItem(WAYPOINT, *first, HOVER_ALTITUDE_M),
        MissionItem(WAYPOINT, *second, HOVER_ALTITUDE_M),
        MissionItem(RETURN_HOME)]
    return items, [first, second]


# Returns the number of the first recorded position that is close to the waypoint at the mission altitude, or None
def first_position_near(positions, point, altitude_m):
    for number, position in enumerate(positions):
        if (distance_to(position, *point) <= WAYPOINT_TOLERANCE_M
                and abs(position.altitude_m - altitude_m) <= ALTITUDE_TOLERANCE_M):
            return number
    return None


# Returns the smallest distance between the recorded positions and a point, in metres
def closest_distance(positions, point):
    return min(distance_to(position, *point) for position in positions)


# Starts a mission with two waypoints and a landing, and interrupts it with GUIDED on the way to item 3; returns the
# coordinates of the waypoints, the positions during the interruption and a list of problems
def interrupt_mission(mav, record, restart):
    home = read_home(mav)
    if home is None:
        return None, [], ["no home position received"]
    points = [gps_newpos(*home, NORTH_DEG, distance_m) for distance_m in (FIRST_POINT_M, SECOND_POINT_M)]
    problems = []
    if not set_param(mav, "MIS_RESTART", restart):
        problems.append(f"MIS_RESTART not set to {restart}")
    upload = upload_mission(mav, [
        MissionItem(NAV_TAKEOFF, altitude_m=LOW_ALTITUDE_M),
        *(MissionItem(WAYPOINT, *point, LOW_ALTITUDE_M) for point in points),
        MissionItem(LAND_HERE)])
    if upload.result != UPLOAD_ACCEPTED:
        problems.append(f"mission not uploaded: {upload}")
    start_reply = send_command(mav, MISSION_START)
    if start_reply.result != ACCEPTED:
        problems.append(f"mission not started: {start_reply}")
    if not wait_for_item_reached(mav, record, 2, ITEM_TIMEOUT_S):
        problems.append(f"item 2 not reached: {record.reached}")
    guided_reply = set_mode(mav, "GUIDED")
    if guided_reply.result != ACCEPTED:
        problems.append(f"switch to GUIDED refused: {guided_reply}")
    record_altitudes(mav, SETTLE_S)
    with capture_positions(mav) as held:
        record_altitudes(mav, INTERRUPTION_S)
    if not held:
        problems.append("no position received during the interruption")
    if record.reached != [1, 2]:
        problems.append(f"items {record.reached} reached before the interruption, expected 1 and 2")
    return points, held, problems


# Uploads a mission with one waypoint in flight and switches to AUTO; returns the waypoint and a list of problems
def start_single_waypoint(mav):
    home = read_home(mav)
    if home is None:
        return None, ["no home position received"]
    point = gps_newpos(*home, NORTH_DEG, SINGLE_POINT_M)
    problems = []
    upload = upload_mission(mav, [MissionItem(WAYPOINT, *point, HOVER_ALTITUDE_M)])
    if upload.result != UPLOAD_ACCEPTED:
        problems.append(f"mission not uploaded: {upload}")
    reply = set_mode(mav, "AUTO")
    if reply.result != ACCEPTED:
        problems.append(f"switch to AUTO refused: {reply}")
    return point, problems


# Checks that a mission is flown in the right order, returns home and disarms (state transition: takeoff, waypoints, RTL)
@pytest.mark.sitl
def test_full_mission_flies_in_order(mission_cleanup, guided_mav):
    # Arrange
    home = read_home(guided_mav)
    assert home is not None, "No home position received"
    items, (first, second) = full_mission(*home)
    upload = upload_mission(guided_mav, items)
    assert upload.result == UPLOAD_ACCEPTED, f"Mission not uploaded: {upload}"

    # Act
    with record_mission(guided_mav) as record:
        reply = send_command(guided_mav, MISSION_START)
        disarmed = wait_for_disarm(guided_mav, FULL_MISSION_TIMEOUT_S)
        landed = read_position(guided_mav)

    # Assert: the recorded positions prove the route, because MISSION_ITEM_REACHED is the vehicle's own report
    assert reply.result == ACCEPTED, f"Mission not started: {reply}"
    assert "AUTO" in record.modes, f"Mode did not change to AUTO: {record.modes}"
    assert disarmed, f"Motors not disarmed within {FULL_MISSION_TIMEOUT_S} s, items reached: {record.reached}"
    first_seen = first_position_near(record.positions, first, HOVER_ALTITUDE_M)
    second_seen = first_position_near(record.positions, second, HOVER_ALTITUDE_M)
    assert first_seen is not None, (
        f"Vehicle was never at the first waypoint: closest {closest_distance(record.positions, first)} m")
    assert second_seen is not None, (
        f"Vehicle was never at the second waypoint: closest {closest_distance(record.positions, second)} m")
    assert first_seen < second_seen, "Vehicle was at the second waypoint before the first one"
    assert record.reached == [1, 2, 3, 4], f"Items reported in the wrong order: {record.reached}"
    assert landed is not None, "No position received after the landing"
    home_m = distance_to(landed, *home)
    assert home_m <= POSITION_TOLERANCE_M, f"Vehicle landed {home_m} m from home"
    assert abs(landed.altitude_m) <= GROUND_TOLERANCE_M, f"Vehicle disarmed at {landed.altitude_m} m"


# Checks that an interrupted mission continues with the same item (state transition: AUTO to GUIDED to AUTO)
@pytest.mark.sitl
def test_mission_continues_after_interruption(mission_cleanup, guided_mav):
    # Arrange
    with record_mission(guided_mav) as before:
        points, held, problems = interrupt_mission(guided_mav, before, CONTINUE_MISSION)
        current = wait_for_current_item(guided_mav, 3)
    assert not problems, f"Mission not interrupted: {problems}"
    first, second = points

    # Act
    with record_mission(guided_mav) as after:
        reply = set_mode(guided_mav, "AUTO")
        disarmed = wait_for_disarm(guided_mav, ITEM_TIMEOUT_S + LANDING_TIMEOUT_S)
        landed = read_position(guided_mav)

    # Assert
    held_m = [distance_to(position, held[0].latitude_deg, held[0].longitude_deg) for position in held]
    assert max(held_m) <= POSITION_TOLERANCE_M, f"Position not held in GUIDED: {held_m}"
    assert current == 3, f"Current item is {current} during the interruption, expected 3"
    assert reply.result == ACCEPTED, f"Return to AUTO refused: {reply}"
    assert disarmed, f"Vehicle did not land and disarm, items reached: {after.reached}"
    assert after.reached == [3], f"Items {after.reached} reached after the return to AUTO, expected only 3"
    # A restarted mission flies back to the first waypoint, so the positions show it too
    back_m = closest_distance(after.positions, first)
    assert back_m > WAYPOINT_TOLERANCE_M, f"Vehicle flew back to the first waypoint: {back_m} m"
    assert landed is not None, "No position received after the landing"
    landed_m = distance_to(landed, *second)
    assert landed_m <= POSITION_TOLERANCE_M, f"Vehicle landed {landed_m} m from the last waypoint"
    assert abs(landed.altitude_m) <= GROUND_TOLERANCE_M, f"Vehicle disarmed at {landed.altitude_m} m"


# Checks that an interrupted mission starts again from item 1 (decision table: MIS_RESTART 1)
@pytest.mark.sitl
def test_mission_restarts_after_interruption(mission_cleanup, guided_mav):
    # Arrange
    with record_mission(guided_mav) as before:
        points, held, problems = interrupt_mission(guided_mav, before, RESTART_MISSION)
    assert not problems, f"Mission not interrupted: {problems}"
    first = points[0]
    start_m = distance_to(held[-1], *first)
    assert start_m > WAYPOINT_TOLERANCE_M, f"Test problem: interrupted only {start_m} m after the first waypoint"

    # Act
    with record_mission(guided_mav) as after:
        reply = set_mode(guided_mav, "AUTO")
        reached = wait_for_item_reached(guided_mav, after, 2, ITEM_TIMEOUT_S)
        record_altitudes(guided_mav, AFTER_REACHED_S)

    # Assert
    assert reply.result == ACCEPTED, f"Return to AUTO refused: {reply}"
    assert reached, f"Item 2 not reached again: {after.reached}"
    assert after.reached == [1, 2], f"Items {after.reached} reached after the return to AUTO, expected 1 and 2"
    back_m = closest_distance(after.positions, first)
    assert back_m <= WAYPOINT_TOLERANCE_M, f"Vehicle did not fly back to the first waypoint: closest {back_m} m"
    assert is_armed(guided_mav), "Motors disarmed in flight"


# Checks that AUTO alone does not start the takeoff, only MISSION_START does (state transition: waits on the ground)
@pytest.mark.sitl
def test_no_takeoff_without_mission_start(mission_cleanup, guided_mav):
    # Arrange
    home = read_home(guided_mav)
    assert home is not None, "No home position received"
    upload = upload_mission(guided_mav, [
        MissionItem(NAV_TAKEOFF, altitude_m=LOW_ALTITUDE_M),
        MissionItem(WAYPOINT, *gps_newpos(*home, NORTH_DEG, FIRST_POINT_M), LOW_ALTITUDE_M)])
    assert upload.result == UPLOAD_ACCEPTED, f"Mission not uploaded: {upload}"

    # Act
    auto_reply = set_mode(guided_mav, "AUTO")
    with record_mission(guided_mav) as waiting:
        ground_altitudes_m = record_altitudes(guided_mav, GROUND_WAIT_S)
    start_reply = send_command(guided_mav, MISSION_START)
    altitude_m = wait_for_altitude(guided_mav, LOW_ALTITUDE_M, ALTITUDE_TOLERANCE_M, TAKEOFF_TIMEOUT_S)
    flight_altitudes_m = record_altitudes(guided_mav, ALTITUDE_WATCH_S)

    # Assert: the climb after MISSION_START also proves that the motors stayed armed
    assert auto_reply.result == ACCEPTED, f"Switch to AUTO refused: {auto_reply}"
    assert set(waiting.modes) == {"AUTO"}, f"Mode is not AUTO on the ground: {waiting.modes}"
    assert ground_altitudes_m, "No altitude received on the ground"
    assert max(ground_altitudes_m) <= GROUND_TOLERANCE_M, (
        f"Vehicle took off without MISSION_START: {max(ground_altitudes_m)} m")
    assert start_reply.result == ACCEPTED, f"MISSION_START refused: {start_reply}"
    assert altitude_m is not None and abs(altitude_m - LOW_ALTITUDE_M) <= ALTITUDE_TOLERANCE_M, (
        f"Vehicle did not climb after MISSION_START: last altitude {altitude_m} m")
    assert flight_altitudes_m, "No altitude received after the climb"
    assert all(abs(seen_m - LOW_ALTITUDE_M) <= ALTITUDE_TOLERANCE_M for seen_m in flight_altitudes_m), (
        f"Altitude not held after the climb: {flight_altitudes_m}")


# Checks that AUTO is refused on the ground if the mission does not start with a takeoff (error guessing: missing takeoff)
@pytest.mark.sitl
def test_auto_refused_without_takeoff_item(mission_cleanup, positioned_mav):
    # Arrange
    start = read_position(positioned_mav)
    assert start is not None, "No position received"
    point = gps_newpos(start.latitude_deg, start.longitude_deg, NORTH_DEG, LEG_M)
    upload = upload_mission(positioned_mav, [
        MissionItem(WAYPOINT, *point, HOVER_ALTITUDE_M), MissionItem(RETURN_HOME)])
    assert upload.result == UPLOAD_ACCEPTED, f"Mission not uploaded: {upload}"
    arm_reply = send_command(positioned_mav, ARM_DISARM, 1)
    assert arm_reply.result == ACCEPTED, f"Arming refused: {arm_reply}"

    # Act
    reply = set_mode(positioned_mav, "AUTO")

    # Assert
    assert reply.result == FAILED, f"AUTO without a takeoff item was not refused: {reply}"
    assert "Auto: Missing Takeoff Cmd" in reply.texts, reply.texts
    assert is_armed(positioned_mav), "Motors disarmed after the refused mode change"
    assert positioned_mav.flightmode == "STABILIZE", f"Mode changed to {positioned_mav.flightmode}"
    position = read_position(positioned_mav)
    assert position is not None and abs(position.altitude_m) <= GROUND_TOLERANCE_M, f"Not on the ground: {position}"


# Checks that AUTO without a mission is refused in flight and nothing changes (state transition: refused)
@pytest.mark.sitl
def test_auto_refused_in_flight_without_mission(mission_cleanup, flying_mav):
    # Arrange: mission_cleanup checks that the vehicle has no mission

    # Act
    with record_mission(flying_mav) as record:
        reply = set_mode(flying_mav, "AUTO")
        altitudes_m = record_altitudes(flying_mav, ALTITUDE_WATCH_S)

    # Assert
    assert reply.result == FAILED, f"AUTO without a mission was not refused: {reply}"
    assert set(record.modes) == {"GUIDED"}, f"Mode changed: {record.modes}"
    assert altitudes_m, "No altitude received after the refused mode change"
    assert all(abs(seen_m - HOVER_ALTITUDE_M) <= ALTITUDE_TOLERANCE_M for seen_m in altitudes_m), (
        f"Altitude not held: {altitudes_m}")
    assert is_armed(flying_mav), "Motors disarmed in flight"


# Checks that a mission cannot be deleted while it is flown (error guessing: delete in flight)
@pytest.mark.sitl
def test_delete_refused_during_mission(mission_cleanup, flying_mav):
    # Arrange
    with record_mission(flying_mav) as record:
        point, problems = start_single_waypoint(flying_mav)
        assert not problems, f"Mission not started: {problems}"
        assert record.reached == [], "Test problem: the waypoint was reached before the delete"

        # Act
        result = clear_mission(flying_mav)
        count = read_mission_count(flying_mav)
        reached = wait_for_item_reached(flying_mav, record, 1, ITEM_TIMEOUT_S)
        point_m = wait_for_point(flying_mav, *point, POSITION_TOLERANCE_M, MOVE_TIMEOUT_S)

    # Assert
    assert result == MISSION_ERROR, f"Delete was not refused: MISSION_ACK {result}"
    assert count == 2, f"{count} mission items after the refused delete, expected home and 1 waypoint"
    assert reached, "Waypoint not reported as reached after the refused delete"
    assert point_m is not None and point_m <= POSITION_TOLERANCE_M, f"Waypoint not reached: last distance {point_m} m"
    assert is_armed(flying_mav) and flying_mav.flightmode == "AUTO", f"Mode is {flying_mav.flightmode}, expected AUTO"


# Checks that the vehicle holds its position after the last waypoint (error guessing: no RTL or land at the end)
@pytest.mark.sitl
def test_mission_end_holds_position(mission_cleanup, flying_mav):
    # Arrange
    with record_mission(flying_mav) as record:
        point, problems = start_single_waypoint(flying_mav)
        assert not problems, f"Mission not started: {problems}"
        assert wait_for_item_reached(flying_mav, record, 1, ITEM_TIMEOUT_S), "Waypoint not reached"
    record_altitudes(flying_mav, SETTLE_S)

    # Act
    with record_mission(flying_mav) as after:
        record_altitudes(flying_mav, HOLD_WATCH_S)

    # Assert
    assert after.positions, "No position received after the last waypoint"
    distances_m = [distance_to(position, *point) for position in after.positions]
    assert max(distances_m) <= POSITION_TOLERANCE_M, f"Position not held: {distances_m}"
    assert all(abs(position.altitude_m - HOVER_ALTITUDE_M) <= ALTITUDE_TOLERANCE_M for position in after.positions), (
        f"Altitude not held: {after.positions}")
    assert set(after.modes) == {"AUTO"}, f"Mode changed: {after.modes}"
    assert is_armed(flying_mav), "Motors disarmed in flight"


# Checks that an upload with an invalid item is refused with the right reason (EP: invalid latitude, unknown command)
@pytest.mark.sitl
@pytest.mark.parametrize("item, expected", [
    (MissionItem(WAYPOINT, LATITUDE_OUT_OF_RANGE_DEG, 0, HOVER_ALTITUDE_M), INVALID_LATITUDE),
    (MissionItem(UNKNOWN_COMMAND), UNSUPPORTED_COMMAND)], ids=["latitude", "command"])
def test_invalid_item_refused(mission_cleanup, ready_mav, item, expected):
    # Arrange
    items = [MissionItem(NAV_TAKEOFF, altitude_m=HOVER_ALTITUDE_M), item, MissionItem(RETURN_HOME)]

    # Act
    upload = upload_mission(ready_mav, items)
    late_request = ready_mav.recv_match(
        type=["MISSION_REQUEST", "MISSION_REQUEST_INT"], blocking=True, timeout=LATE_REQUEST_WAIT_S)

    # Assert
    assert upload.result == expected, f"MISSION_ACK {upload.result}, expected {expected}"
    assert 2 in upload.requested, f"Test problem: the vehicle did not ask for the invalid item: {upload.requested}"
    assert 3 not in upload.requested, f"Upload continued after the invalid item: {upload.requested}"
    assert late_request is None, f"Vehicle still asks for items after the refusal: {late_request}"


# Checks that a mission that is read back is the same as the uploaded one (EP: valid)
@pytest.mark.sitl
def test_mission_read_back(mission_cleanup, positioned_mav):
    # Arrange
    start = read_position(positioned_mav)
    assert start is not None, "No position received"
    items, _ = full_mission(start.latitude_deg, start.longitude_deg)

    # Act
    upload = upload_mission(positioned_mav, items)
    received = read_mission(positioned_mav)

    # Assert: item 0 is home, which the vehicle sets itself
    assert upload.result == UPLOAD_ACCEPTED, f"Mission not uploaded: {upload}"
    assert len(received) == len(items) + 1, f"{len(received)} items received, expected {len(items) + 1}"
    assert None not in received, f"Item not received: {received}"
    for sent, back in zip(items, received[1:]):
        assert back.command == sent.command, f"Item {back.seq}: command {back.command}, expected {sent.command}"
        sent_point = (round(sent.latitude_deg * DEG_TO_INT), round(sent.longitude_deg * DEG_TO_INT))
        assert (back.x, back.y) == sent_point, f"Item {back.seq}: point {(back.x, back.y)}, expected {sent_point}"
        assert back.z == pytest.approx(sent.altitude_m), f"Item {back.seq}: altitude {back.z}, expected {sent.altitude_m}"


# Checks that a mission can be deleted on the ground (state transition: loaded to empty)
@pytest.mark.sitl
def test_delete_mission_on_ground(mission_cleanup, ready_mav):
    # Arrange
    upload = upload_mission(ready_mav, [
        MissionItem(NAV_TAKEOFF, altitude_m=HOVER_ALTITUDE_M), MissionItem(RETURN_HOME)])
    assert upload.result == UPLOAD_ACCEPTED, f"Mission not uploaded: {upload}"
    before = read_mission_count(ready_mav)
    assert before == 3, f"{before} items before the delete, expected home and 2 commands"

    # Act
    result = clear_mission(ready_mav)
    after = read_mission_count(ready_mav)

    # Assert
    assert result == UPLOAD_ACCEPTED, f"Delete refused: MISSION_ACK {result}"
    assert after == 0, f"{after} items after the delete, expected 0"


# Checks that only the current item has the current flag when a mission is read back (error guessing: wrong item marked); known bug, so it must fail for now
@pytest.mark.sitl
@pytest.mark.xfail(
    strict=True, raises=AssertionError,
    reason="Copter-4.7.3 compares the command number, not the item number, with the current item, so the current item "
           "is not marked when a mission is read back: https://github.com/serhii-voronyi/ardupilot-sitl-tests/issues/21")
def test_only_current_item_has_current_flag(mission_cleanup, ready_mav):
    # Arrange: pytest.fail, not assert, so that a setup problem is not hidden by the expected failure
    items = [
        MissionItem(NAV_TAKEOFF, altitude_m=HOVER_ALTITUDE_M), MissionItem(LAND_HERE), MissionItem(RETURN_HOME)]
    upload = upload_mission(ready_mav, items)
    if upload.result != UPLOAD_ACCEPTED:
        pytest.fail(f"Mission not uploaded: {upload}")
    reply = send_command(ready_mav, SET_MISSION_CURRENT, 2)
    if reply.result != ACCEPTED:
        pytest.fail(f"Item 2 not selected: {reply}")
    current = wait_for_current_item(ready_mav, 2)
    if current != 2:
        pytest.fail(f"Current item is {current}, expected 2")

    # Act
    received = read_mission(ready_mav)
    if len(received) != len(items) + 1 or None in received:
        pytest.fail(f"Mission not read back completely: {received}")
    marked = [item.seq for item in received if item.current]
    # The known bug marks no item here; any other wrong answer is a new problem
    if marked not in ([], [2]):
        pytest.fail(f"Items {marked} are marked as current, expected 2 or the known empty list")

    # Assert
    assert marked == [2], f"Items marked as current: {marked}, expected only item 2"
