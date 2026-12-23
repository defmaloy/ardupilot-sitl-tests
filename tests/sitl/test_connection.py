import pytest
from pymavlink import mavutil


# Max time to wait for the simulator (CI machines are slower)
TIMEOUT_S = 30


# Checks that the simulator sends a HEARTBEAT after we connect (smoke)
@pytest.mark.sitl
def test_heartbeat_received(mav):
    # Arrange: the connection is opened by the mav fixture

    # Act
    heartbeat = mav.wait_heartbeat(timeout=TIMEOUT_S)

    # Assert
    assert heartbeat is not None, f"No HEARTBEAT within {TIMEOUT_S} s"


# Checks that the simulator reports a quadrotor running ArduPilot (smoke)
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


# Checks that the autopilot finishes booting and reports STANDBY (state transition: boot to ready)
@pytest.mark.sitl
def test_boot_reaches_standby(boot_state):
    # Arrange
    expected_status = mavutil.mavlink.MAV_STATE_STANDBY

    # Act: boot_state read the status before the first test

    # Assert
    assert boot_state.status == expected_status, f"STANDBY not reached after boot: {boot_state}"


# Checks that the vehicle is in STABILIZE mode after boot (state transition: initial state)
@pytest.mark.sitl
def test_mode_after_boot_is_stabilize(boot_state):
    # Arrange
    expected_mode = "STABILIZE"

    # Act: boot_state read the mode before the first test

    # Assert
    assert boot_state.mode == expected_mode, f"Wrong mode after boot: {boot_state}"


# Checks that the motors are disarmed after boot (state transition: initial state)
@pytest.mark.sitl
def test_motors_disarmed_after_boot(boot_state):
    # Arrange: boot_state is saved once per session

    # Act: boot_state read the armed flag before the first test

    # Assert: None means that no HEARTBEAT arrived
    assert boot_state.armed is False, f"Motors not disarmed after boot: {boot_state}"
