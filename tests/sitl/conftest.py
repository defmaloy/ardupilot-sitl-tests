import pytest
from pymavlink import mavutil
from helpers.mavlink_helpers import wait_for_system_status


# Address of the simulator's MAVLink TCP port (from the Docker port mapping)
SITL_ADDRESS = "tcp:127.0.0.1:5760"


# Opens one MAVLink connection to the simulator for the whole test session
@pytest.fixture(scope="session")
def mav():
    connection = mavutil.mavlink_connection(SITL_ADDRESS)
    yield connection
    connection.close()


# Max time to wait until the vehicle is ready
READY_TIMEOUT_S = 30


# Makes sure the vehicle is in STANDBY (ready) before each test that uses it
@pytest.fixture
def ready_mav(mav):
    standby = mavutil.mavlink.MAV_STATE_STANDBY
    last_state = wait_for_system_status(mav, standby, READY_TIMEOUT_S)
    if last_state != standby:
        pytest.fail(f"Vehicle not ready: last state {last_state}")
    return mav