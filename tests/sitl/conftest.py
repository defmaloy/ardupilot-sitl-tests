from dataclasses import dataclass

import pytest
from pymavlink import mavutil
from helpers.flight_constants import (
    ALTITUDE_TOLERANCE_M, HOVER_ALTITUDE_M, LANDING_TIMEOUT_S, TAKEOFF_TIMEOUT_S,
)
from helpers.mavlink_constants import ACCEPTED, ARM_DISARM
from helpers.mavlink_helpers import (
    CommandReply, is_armed, release_rc_override, request_telemetry, send_command, set_mode,
    takeoff, wait_for_altitude, wait_for_disarm, wait_for_position, wait_for_prearm,
    wait_for_system_status,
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


# Vehicle state right after boot: status, mode name and armed flag (None if no HEARTBEAT arrived)
@dataclass
class BootState:
    status: int | None
    mode: str
    armed: bool | None


# Saves the state from the first STANDBY heartbeat before any test runs; without STANDBY, saves the last state seen
@pytest.fixture(scope="session", autouse=True)
def boot_state(mav):
    status = wait_for_system_status(mav, mavutil.mavlink.MAV_STATE_STANDBY, READY_TIMEOUT_S)
    heartbeat = mav.messages.get("HEARTBEAT")
    armed = None
    if heartbeat is not None:
        armed = bool(heartbeat.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
    return BootState(status, mav.flightmode, armed)


# Answer to an arm command sent right after boot, and the armed flag after it (None if no HEARTBEAT arrived)
@dataclass
class EarlyArm:
    reply: CommandReply
    armed: bool | None


# Sends one arm command before the pre-arm checks can pass and before any test runs; disarms at once if it worked
@pytest.fixture(scope="session", autouse=True)
def early_arm(mav, boot_state):
    # Without a HEARTBEAT there is no vehicle to talk to; the tests report that themselves
    if boot_state.armed is None:
        return EarlyArm(CommandReply(result=None), None)
    reply = send_command(mav, ARM_DISARM, 1)
    armed = is_armed(mav)
    if armed or reply.result == ACCEPTED:
        send_command(mav, ARM_DISARM, 0)
    return EarlyArm(reply, armed)


# Makes sure the vehicle is in STANDBY (ready) and disarmed before each test that uses it
@pytest.fixture
def ready_mav(mav):
    standby = mavutil.mavlink.MAV_STATE_STANDBY
    last_state = wait_for_system_status(mav, standby, READY_TIMEOUT_S)
    if last_state != standby:
        pytest.fail(f"Vehicle not ready: last state {last_state}")
    # An armed vehicle on the ground is also in STANDBY, so check the armed flag too
    if is_armed(mav):
        pytest.fail("Vehicle not ready: it is armed before the test")
    return mav


# Makes the vehicle ready to arm; after the test, disarms, returns to STABILIZE and checks both
@pytest.fixture
def armable_mav(ready_mav):
    request_telemetry(ready_mav, TELEMETRY_RATE_HZ)
    if not wait_for_prearm(ready_mav, PREARM_TIMEOUT_S):
        pytest.fail(f"Pre-arm checks did not pass within {PREARM_TIMEOUT_S} s")
    yield ready_mav
    disarm_reply = send_command(ready_mav, ARM_DISARM, 0)
    mode_reply = set_mode(ready_mav, "STABILIZE")
    # is_armed reads a new heartbeat, which also updates flightmode
    armed = is_armed(ready_mav)
    if armed or ready_mav.flightmode != "STABILIZE":
        pytest.fail(
            f"Cleanup failed: armed={armed}, mode={ready_mav.flightmode}, expected disarmed in STABILIZE; "
            f"disarm: {disarm_reply}, mode change: {mode_reply}")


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


# Armed in GUIDED on the ground; after the test, lands if still armed (before the armable_mav cleanup)
@pytest.fixture
def guided_mav(positioned_mav):
    reply = set_mode(positioned_mav, "GUIDED")
    if reply.result != ACCEPTED:
        pytest.fail(f"Switch to GUIDED was not accepted: {reply}")
    reply = send_command(positioned_mav, ARM_DISARM, 1)
    if reply.result != ACCEPTED:
        pytest.fail(f"Arming in GUIDED was not accepted: {reply}")
    yield positioned_mav
    # A normal disarm command is refused in flight, so land first
    if is_armed(positioned_mav):
        reply = set_mode(positioned_mav, "LAND")
        if reply.result != ACCEPTED:
            pytest.fail(f"Switch to LAND after the test was not accepted: {reply}")
        if not wait_for_disarm(positioned_mav, LANDING_TIMEOUT_S):
            pytest.fail(f"Vehicle did not land and disarm within {LANDING_TIMEOUT_S} s")


# Hovering in GUIDED at HOVER_ALTITUDE_M; guided_mav lands the vehicle after the test
@pytest.fixture
def flying_mav(guided_mav):
    reply = takeoff(guided_mav, HOVER_ALTITUDE_M)
    if reply.result != ACCEPTED:
        pytest.fail(f"Takeoff was not accepted: {reply}")
    altitude_m = wait_for_altitude(
        guided_mav, HOVER_ALTITUDE_M, ALTITUDE_TOLERANCE_M, TAKEOFF_TIMEOUT_S)
    if altitude_m is None:
        pytest.fail(f"No altitude received within {TAKEOFF_TIMEOUT_S} s after takeoff")
    # wait_for_altitude also returns the last altitude when time runs out, so check it here
    if abs(altitude_m - HOVER_ALTITUDE_M) > ALTITUDE_TOLERANCE_M:
        pytest.fail(
            f"Hover altitude {HOVER_ALTITUDE_M} m not reached within {TAKEOFF_TIMEOUT_S} s: "
            f"last altitude {altitude_m} m")
    return guided_mav
