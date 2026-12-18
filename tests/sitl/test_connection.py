import pytest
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