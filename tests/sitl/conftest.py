import pytest
from pymavlink import mavutil
from helpers.mavlink_constants import ARM_DISARM
from helpers.mavlink_helpers import (
    release_rc_override, request_telemetry, send_command, set_mode, wait_for_position,
    wait_for_prearm, wait_for_system_status,
)


# Address of the simulator's MAVLink TCP port (from the Docker port mapping)
SITL_ADDRESS = "tcp:127.0.0.1:5760"

# Max time to wait until the vehicle is ready
READY_TIMEOUT_S = 30

# How often the autopilot sends telemetry streams, in Hz
TELEMETRY_RATE_HZ = 4

# Max time to wait for pre-arm checks (measured ~20 s; margin for CI)
PREARM_TIMEOUT_S = 90

# Max time to wait for a position estimate (measured ~40 s; margin for CI)
POSITION_TIMEOUT_S = 120


# Opens one MAVLink connection to the simulator for the whole test session
@pytest.fixture(scope="session")
def mav():
    connection = mavutil.mavlink_connection(SITL_ADDRESS)
    yield connection
    connection.close()


# Makes sure the vehicle is in STANDBY (ready) before each test that uses it
@pytest.fixture
def ready_mav(mav):
    standby = mavutil.mavlink.MAV_STATE_STANDBY
    last_state = wait_for_system_status(mav, standby, READY_TIMEOUT_S)
    if last_state != standby:
        pytest.fail(f"Vehicle not ready: last state {last_state}")
    return mav


# Makes the vehicle ready to arm; after the test, disarms and returns to STABILIZE
@pytest.fixture
def armable_mav(ready_mav):
    request_telemetry(ready_mav, TELEMETRY_RATE_HZ)
    if not wait_for_prearm(ready_mav, PREARM_TIMEOUT_S):
        pytest.fail(f"Pre-arm checks did not pass within {PREARM_TIMEOUT_S} s")
    yield ready_mav
    send_command(ready_mav, ARM_DISARM, 0)
    set_mode(ready_mav, "STABILIZE")


# Makes the vehicle ready to arm and waits for a position estimate (needed by GPS modes)
@pytest.fixture
def positioned_mav(armable_mav):
    if not wait_for_position(armable_mav, POSITION_TIMEOUT_S):
        pytest.fail(f"No position estimate within {POSITION_TIMEOUT_S} s")
    return armable_mav


# Same as positioned_mav, for tests that override the throttle; releases the override after the test
@pytest.fixture
def throttle_mav(positioned_mav):
    yield positioned_mav
    release_rc_override(positioned_mav)
