import pytest
from pymavlink import mavutil
from pymavlink.mavextra import gps_newpos

from helpers.flight_constants import (
    ALTITUDE_TOLERANCE_M, HOVER_ALTITUDE_M, LANDING_TIMEOUT_S, TAKEOFF_TIMEOUT_S,
)
from helpers.mavlink_constants import ACCEPTED, ARM_DISARM, DENIED, FAILED
from helpers.mavlink_helpers import (
    capture_positions, distance_to, is_armed, read_position, record_altitudes, reposition,
    send_command, set_mode, takeoff, wait_for_altitude, wait_for_disarm, wait_for_point,
    wait_for_system_status,
)

# Vehicle status on the ground
STANDBY = mavutil.mavlink.MAV_STATE_STANDBY

# Vehicle status in flight
ACTIVE = mavutil.mavlink.MAV_STATE_ACTIVE

# Altitude of the second takeoff command, in metres; far enough from the hover altitude to see a wrong climb
SECOND_TAKEOFF_ALTITUDE_M = 20

# Takeoff altitude below the limit, in metres; 0 m is not tested: the limit is the current altitude, which drifts by a few cm
ALTITUDE_BELOW_BOUNDARY_M = -1

# Allowed altitude drift of a vehicle that stays on the ground, in metres
GROUND_TOLERANCE_M = 0.3

# How long to watch that the altitude does not change (on the ground it must end before the 10 s auto-disarm)
ALTITUDE_WATCH_S = 4

# Compass direction of the move, in degrees
NORTH_DEG = 0

# Distance of the move, in metres
MOVE_DISTANCE_M = 20

# Allowed horizontal distance from the expected point, in metres
POSITION_TOLERANCE_M = 1

# Max time to wait until the vehicle reaches the point (measured ~5 s; margin for CI)
MOVE_TIMEOUT_S = 20

# Latitude that does not exist, in degrees (the highest valid latitude is 90)
INVALID_LATITUDE_DEG = 91

# Max time to wait for the expected status in HEARTBEAT (sent once per second; margin for CI)
STATUS_TIMEOUT_S = 5


# Checks that takeoff is refused while the motors are disarmed (state transition: refused)
@pytest.mark.sitl
def test_takeoff_refused_while_disarmed(positioned_mav):
    # Arrange
    mode_reply = set_mode(positioned_mav, "GUIDED")
    assert mode_reply.result == ACCEPTED, f"Mode change to GUIDED refused: {mode_reply.texts}"
    assert not is_armed(positioned_mav), "Vehicle is armed before the test"

    # Act
    reply = takeoff(positioned_mav, HOVER_ALTITUDE_M)

    # Assert
    assert reply.result == FAILED, f"Takeoff while disarmed was not refused: {reply}"
    assert not is_armed(positioned_mav), "Motors armed after the refused takeoff"


# Checks that takeoff is refused in modes that do not support this command (EP: modes without this takeoff)
@pytest.mark.sitl
@pytest.mark.parametrize("mode", ["STABILIZE", "ALT_HOLD"])
def test_takeoff_refused_in_wrong_mode(positioned_mav, mode):
    # Arrange
    mode_reply = set_mode(positioned_mav, mode)
    assert mode_reply.result == ACCEPTED, f"Mode change to {mode} refused: {mode_reply.texts}"
    arm_reply = send_command(positioned_mav, ARM_DISARM, 1)
    assert arm_reply.result == ACCEPTED, f"Arming in {mode} refused: {arm_reply.texts}"

    # Act
    reply = takeoff(positioned_mav, HOVER_ALTITUDE_M)
    altitudes_m = record_altitudes(positioned_mav, ALTITUDE_WATCH_S)

    # Assert: still armed means that auto-disarm did not hide a wrong climb
    assert reply.result == FAILED, f"Takeoff in {mode} was not refused: {reply}"
    assert altitudes_m, "No altitude received after the refused takeoff"
    assert max(altitudes_m) <= GROUND_TOLERANCE_M, f"Vehicle left the ground in {mode}: {altitudes_m}"
    assert is_armed(positioned_mav), "Vehicle disarmed before the end of the altitude check"


# Checks that takeoff to an altitude below the current one is refused (BVA: below the boundary)
@pytest.mark.sitl
def test_takeoff_refused_below_boundary(guided_mav):
    # Arrange: guided_mav is armed in GUIDED on the ground

    # Act
    reply = takeoff(guided_mav, ALTITUDE_BELOW_BOUNDARY_M)
    altitudes_m = record_altitudes(guided_mav, ALTITUDE_WATCH_S)

    # Assert: still armed means that auto-disarm did not hide a wrong climb
    assert reply.result == FAILED, f"Takeoff to {ALTITUDE_BELOW_BOUNDARY_M} m was not refused: {reply}"
    assert altitudes_m, "No altitude received after the refused takeoff"
    assert max(altitudes_m) <= GROUND_TOLERANCE_M, f"Vehicle left the ground: {altitudes_m}"
    assert is_armed(guided_mav), "Vehicle disarmed before the end of the altitude check"


# Checks that takeoff to a valid altitude is accepted, reaches it and stays there (BVA: above the boundary; EP: valid altitudes)
@pytest.mark.sitl
@pytest.mark.parametrize("altitude_m", [1, HOVER_ALTITUDE_M])
def test_takeoff_reaches_valid_altitude(guided_mav, altitude_m):
    # Arrange: guided_mav is armed in GUIDED on the ground

    # Act
    reply = takeoff(guided_mav, altitude_m)
    reached_m = wait_for_altitude(guided_mav, altitude_m, ALTITUDE_TOLERANCE_M, TAKEOFF_TIMEOUT_S)
    altitudes_m = record_altitudes(guided_mav, ALTITUDE_WATCH_S)

    # Assert
    assert reply.result == ACCEPTED, f"Takeoff to {altitude_m} m refused: {reply}"
    assert reached_m is not None, "No altitude received after takeoff"
    assert abs(reached_m - altitude_m) <= ALTITUDE_TOLERANCE_M, (
        f"Altitude {altitude_m} m not reached within {TAKEOFF_TIMEOUT_S} s: last altitude {reached_m} m")
    assert altitudes_m, "No altitude received after the target altitude was reached"
    assert all(abs(seen_m - altitude_m) <= ALTITUDE_TOLERANCE_M for seen_m in altitudes_m), (
        f"Vehicle did not stay at {altitude_m} m: {altitudes_m}")


# Checks that the vehicle status changes from STANDBY to ACTIVE on takeoff (state transition: ground to flight)
@pytest.mark.sitl
def test_status_active_after_takeoff(guided_mav):
    # Arrange
    status_before = wait_for_system_status(guided_mav, STANDBY, STATUS_TIMEOUT_S)
    assert status_before == STANDBY, f"Status before takeoff is {status_before}, expected STANDBY"

    # Act
    reply = takeoff(guided_mav, HOVER_ALTITUDE_M)
    status_after = wait_for_system_status(guided_mav, ACTIVE, STATUS_TIMEOUT_S)

    # Assert
    assert reply.result == ACCEPTED, f"Takeoff refused: {reply}"
    assert status_after == ACTIVE, f"Status after takeoff is {status_after}, expected ACTIVE"


# Checks that a normal disarm command is refused in flight (state transition: refused)
@pytest.mark.sitl
def test_disarm_refused_in_flight(flying_mav):
    # Arrange: flying_mav hovers at HOVER_ALTITUDE_M

    # Act
    reply = send_command(flying_mav, ARM_DISARM, 0)
    altitudes_m = record_altitudes(flying_mav, ALTITUDE_WATCH_S)

    # Assert
    assert reply.result == FAILED, f"Disarm in flight was not refused: {reply}"
    assert is_armed(flying_mav), "Motors disarmed in flight"
    assert altitudes_m, "No altitude received after the refused disarm"
    assert all(abs(altitude_m - HOVER_ALTITUDE_M) <= ALTITUDE_TOLERANCE_M for altitude_m in altitudes_m), (
        f"Vehicle did not stay at {HOVER_ALTITUDE_M} m: {altitudes_m}")


# Checks that a second takeoff command in flight is refused and changes nothing (error guessing: repeated command)
@pytest.mark.sitl
def test_second_takeoff_refused_in_flight(flying_mav):
    # Arrange: flying_mav hovers at HOVER_ALTITUDE_M

    # Act
    reply = takeoff(flying_mav, SECOND_TAKEOFF_ALTITUDE_M)
    altitudes_m = record_altitudes(flying_mav, ALTITUDE_WATCH_S)

    # Assert
    assert reply.result == FAILED, f"Second takeoff was not refused: {reply}"
    assert altitudes_m, "No altitude received after the refused takeoff"
    assert all(abs(altitude_m - HOVER_ALTITUDE_M) <= ALTITUDE_TOLERANCE_M for altitude_m in altitudes_m), (
        f"Vehicle did not stay at {HOVER_ALTITUDE_M} m: {altitudes_m}")
    assert is_armed(flying_mav), "Motors disarmed after the refused takeoff"
    assert flying_mav.flightmode == "GUIDED", f"Mode is {flying_mav.flightmode}, expected GUIDED"


# Checks that the vehicle flies to a valid point and stays there at the same altitude (EP: valid position)
@pytest.mark.sitl
def test_move_to_valid_point(flying_mav):
    # Arrange
    start = read_position(flying_mav)
    assert start is not None, "No position received before the move"
    latitude_deg, longitude_deg = gps_newpos(
        start.latitude_deg, start.longitude_deg, NORTH_DEG, MOVE_DISTANCE_M)

    # Act
    with capture_positions(flying_mav) as all_positions:
        reply = reposition(flying_mav, latitude_deg, longitude_deg, HOVER_ALTITUDE_M)
        reached_m = wait_for_point(
            flying_mav, latitude_deg, longitude_deg, POSITION_TOLERANCE_M, MOVE_TIMEOUT_S)
        with capture_positions(flying_mav) as end_positions:
            record_altitudes(flying_mav, ALTITUDE_WATCH_S)

    # Assert
    assert reply.result == ACCEPTED, f"Move refused: {reply}"
    assert reached_m is not None, "No position received during the move"
    assert reached_m <= POSITION_TOLERANCE_M, (
        f"Point not reached within {MOVE_TIMEOUT_S} s: last distance {reached_m} m")
    assert end_positions, "No position received after the point was reached"
    end_distances_m = [distance_to(position, latitude_deg, longitude_deg) for position in end_positions]
    assert max(end_distances_m) <= POSITION_TOLERANCE_M, f"Vehicle did not stay at the point: {end_distances_m}"
    altitudes_m = [position.altitude_m for position in all_positions]
    assert all(abs(altitude_m - HOVER_ALTITUDE_M) <= ALTITUDE_TOLERANCE_M for altitude_m in altitudes_m), (
        f"Vehicle did not stay at {HOVER_ALTITUDE_M} m during the move: {altitudes_m}")


# Checks that a move to a latitude that does not exist is denied and changes nothing (EP: invalid position)
@pytest.mark.sitl
def test_move_to_invalid_point_denied(flying_mav):
    # Arrange
    start = read_position(flying_mav)
    assert start is not None, "No position received before the move command"

    # Act
    with capture_positions(flying_mav) as positions:
        reply = reposition(flying_mav, INVALID_LATITUDE_DEG, start.longitude_deg, HOVER_ALTITUDE_M)
        record_altitudes(flying_mav, ALTITUDE_WATCH_S)

    # Assert: is_armed reads a new heartbeat, which also updates flightmode
    assert reply.result == DENIED, f"Move to latitude {INVALID_LATITUDE_DEG} was not denied: {reply}"
    assert positions, "No position received after the denied move"
    distances_m = [distance_to(position, start.latitude_deg, start.longitude_deg) for position in positions]
    assert max(distances_m) <= POSITION_TOLERANCE_M, f"Vehicle left the start position: {distances_m}"
    altitudes_m = [position.altitude_m for position in positions]
    assert all(abs(altitude_m - HOVER_ALTITUDE_M) <= ALTITUDE_TOLERANCE_M for altitude_m in altitudes_m), (
        f"Vehicle did not stay at {HOVER_ALTITUDE_M} m: {altitudes_m}")
    assert is_armed(flying_mav), "Motors disarmed after the denied move"
    assert flying_mav.flightmode == "GUIDED", f"Mode is {flying_mav.flightmode}, expected GUIDED"


# Checks that LAND brings the vehicle down still armed, then disarms it without a disarm command (state transition: flight to ground)
@pytest.mark.sitl
def test_land_disarms_and_returns_to_standby(flying_mav):
    # Arrange
    status_before = wait_for_system_status(flying_mav, ACTIVE, STATUS_TIMEOUT_S)
    assert status_before == ACTIVE, f"Status in flight is {status_before}, expected ACTIVE"

    # Act
    reply = set_mode(flying_mav, "LAND")
    ground_m = wait_for_altitude(flying_mav, 0, GROUND_TOLERANCE_M, LANDING_TIMEOUT_S)
    armed_at_ground = is_armed(flying_mav)
    disarmed = wait_for_disarm(flying_mav, LANDING_TIMEOUT_S)
    status_after = wait_for_system_status(flying_mav, STANDBY, STATUS_TIMEOUT_S)

    # Assert
    assert reply.result == ACCEPTED, f"Mode change to LAND refused: {reply.texts}"
    assert ground_m is not None, "No altitude received during the landing"
    assert abs(ground_m) <= GROUND_TOLERANCE_M, (
        f"Ground not reached within {LANDING_TIMEOUT_S} s: last altitude {ground_m} m")
    assert armed_at_ground, "Motors disarmed before the vehicle reached the ground"
    assert disarmed, f"Vehicle did not disarm within {LANDING_TIMEOUT_S} s after reaching the ground"
    assert status_after == STANDBY, f"Status after landing is {status_after}, expected STANDBY"
