import pytest
from helpers.mavlink_helpers import wait_for_system_status
from pymavlink import mavutil


# Max time to wait for the simulator (CI machines are slower)
TIMEOUT_S = 30


# Checks that the simulator sends a HEARTBEAT after we connect
@pytest.mark.sitl
def test_heartbeat_received(mav):
    # Arrange: the connection is opened by the mav fixture

    # Act
    heartbeat = mav.wait_heartbeat(timeout=TIMEOUT_S)

    # Assert
    assert heartbeat is not None, f"NoHEARTBEAT within {TIMEOUT_S} s"


# Checks that the simulator reports a quadrotor running ArduPilot
@pytest.mark.sitl
def test_vehicle_is_ardupilot_quadrotor(mav):
    # Arrange
    expected_type = mavutil.mavlink.MAV_TYPE_QUADROTOR
    expected_autopilot = mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA

    # Act
    heartbeat = mav.wait_heartbeat(timeout=TIMEOUT_S)

    # Assert
    assert heartbeat is not None, f"No HEARTBEAT within {TIMEOUT_S} s"
    assert heartbeat.type == expected_type, f"Wrong vehicle type: {heartbeat.type}"
    assert heartbeat.autopilot == expected_autopilot, f"Wrong autopilot: {heartbeat.autopilot}"


# Checks that the autopilot finishes booting and reports STANDBY (ready)
@pytest.mark.sitl
def test_boot_reaches_standby(mav):
    # Arrange
    expected_state = mavutil.mavlink.MAV_STATE_STANDBY

    # Act
    last_state = wait_for_system_status(mav, expected_state, TIMEOUT_S)

    # Assert
    assert last_state == expected_state, (
        f"Not STANDBY after {TIMEOUT_S} s, last state: {last_state}"
    )


# Checks that the vehicle is in STABILIZE mode after boot
@pytest.mark.sitl
def test_mode_after_boot_is_stabilize(ready_mav):
    # Arrange
    expected_mode = "STABILIZE"

    # Act
    heartbeat = ready_mav.wait_heartbeat(timeout=TIMEOUT_S)

    # Assert
    assert heartbeat is not None, f"No HEARTBEAT within {TIMEOUT_S} s"
    assert ready_mav.flightmode == expected_mode, (
        f"Wrong mode after boot: {ready_mav.flightmode}"
    )


# Checks that the motors are disarmed after boot
@pytest.mark.sitl
def test_motors_disarmed_after_boot(ready_mav):
    # Arrange
    armed_flag = mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED

    # Act
    heartbeat = ready_mav.wait_heartbeat(timeout=TIMEOUT_S)

    # Assert
    assert heartbeat is not None, f"No HEARTBEAT within {TIMEOUT_S} s"
    assert heartbeat.base_mode & armed_flag == 0, (
        f"Motors armed after boot, base_mode: {heartbeat.base_mode}"
    )