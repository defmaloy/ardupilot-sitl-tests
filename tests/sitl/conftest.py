import pytest
from pymavlink import mavutil


# Address of the simulator's MAVLink TCP port (from the Docker port mapping)
SITL_ADDRESS = "tcp:127.0.0.1:5760"


# Opens one MAVLink connection to the simulator for the whole test session
@pytest.fixture(scope="session")
def mav():
    connection = mavutil.mavlink_connection(SITL_ADDRESS)
    yield connection
    connection.close()