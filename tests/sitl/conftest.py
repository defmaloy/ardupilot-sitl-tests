from dataclasses import dataclass

import pytest
from pymavlink import mavutil
from helpers.flight_constants import (
    ALTITUDE_TOLERANCE_M, BATTERY_DELAY_S, GPS_ON, HOVER_ALTITUDE_M, LANDING_TIMEOUT_S, TAKEOFF_TIMEOUT_S,
    VOLTAGE_TIMEOUT_S, VOLTAGE_TOLERANCE_V,
)
from helpers.mavlink_constants import (
    ACCEPTED, ARM_DISARM, DO_FENCE_ENABLE, FENCE_CEILING, FENCE_CIRCLE, FENCE_POLYGON,
)
from helpers.mavlink_helpers import (
    RECONNECT_TIMEOUT_S, CommandReply, GcsLink, clear_fence_points, clear_mission, is_armed, peek_connection,
    read_mission_count, read_param, release_rc_override, reopen_connection, request_telemetry, reset_battery,
    send_command, set_mode, set_param, set_params, takeoff, wait_for_altitude, wait_for_clean_prearm,
    wait_for_disarm, wait_for_position, wait_for_prearm, wait_for_system_status, wait_for_voltage,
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

# Parameters the failsafe tests change; FS_GCS_ENABLE is last, because the link failsafe is not cleared while it is 0
FAILSAFE_PARAMS = [
    "SIM_BATT_VOLTAGE", "BATT_FS_LOW_ACT", "BATT_FS_CRT_ACT", "BATT_CRT_VOLT", "BATT_LOW_TIMER",
    "FS_GCS_ENABLE",
]

# Battery settings for the failsafe tests: critical limit in volts and a short delay
FAILSAFE_BATTERY_SETUP = {"BATT_CRT_VOLT": 10.0, "BATT_LOW_TIMER": BATTERY_DELAY_S}

# Max time until no failsafe blocks arming after the cleanup (measured ~1 s; margin for CI)
FAILSAFE_CLEAR_TIMEOUT_S = 30

# Max time until the position is back after the GPS is switched on (measured ~0.5 s; margin for CI)
GPS_BACK_TIMEOUT_S = 60

# Parameters the geofence tests change; FENCE_ENABLE is first, so that the fence is off while the others change
FENCE_PARAMS = [
    "FENCE_ENABLE", "FENCE_TYPE", "FENCE_ACTION", "FENCE_ALT_MAX", "FENCE_ALT_MIN", "FENCE_RADIUS",
]

# Params of DO_FENCE_ENABLE: off, for all fence types except the floor (switching the floor off with this command
# would block its automatic start until the simulator restarts)
FENCE_OFF, ALL_FENCES_EXCEPT_FLOOR = 0, FENCE_CEILING | FENCE_CIRCLE | FENCE_POLYGON

# Max time until the fence does not block arming after the cleanup (measured ~1 s; margin for CI)
FENCE_CLEAR_TIMEOUT_S = 30

# Parameters the parameter tests change
CHANGED_PARAMS = ["PILOT_TKO_ALT_M", "PILOT_SPD_UP", "MIS_RESTART"]


# Opens one MAVLink connection to the simulator for the whole test session
@pytest.fixture(scope="session")
def mav():
    connection = mavutil.mavlink_connection(SITL_ADDRESS)
    yield connection
    # There is no port if the simulator did not come back after a restart
    if connection.port is not None:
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


# Clears every failsafe and restores the parameters; returns a list of problems, empty if the cleanup worked
def clear_failsafes(mav, gcs_link, saved_params):
    problems = []
    gcs_link.start()
    for name in FAILSAFE_PARAMS[:-1]:
        if not set_param(mav, name, saved_params[name]):
            problems.append(f"{name} not restored to {saved_params[name]}")
    # The reset checks the voltage again, so the voltage must be normal before it
    normal_v = saved_params["SIM_BATT_VOLTAGE"]
    voltage_v = wait_for_voltage(mav, normal_v, VOLTAGE_TOLERANCE_V, VOLTAGE_TIMEOUT_S)
    if voltage_v is None or abs(voltage_v - normal_v) > VOLTAGE_TOLERANCE_V:
        problems.append(f"battery voltage is {voltage_v} V, expected {normal_v} V")
    reset_reply = reset_battery(mav)
    if reset_reply.result != ACCEPTED:
        problems.append(f"battery reset not accepted: {reset_reply}")
    # An active failsafe makes the pre-arm checks fail
    prearm_reply, clean = wait_for_clean_prearm(mav, FAILSAFE_CLEAR_TIMEOUT_S)
    if not clean:
        problems.append(f"arming is still blocked: {prearm_reply}")
    name = FAILSAFE_PARAMS[-1]
    if not set_param(mav, name, saved_params[name]):
        problems.append(f"{name} not restored to {saved_params[name]}")
    gcs_link.stop()
    return problems


# Running GCS link, and battery limits for the failsafe tests; name it before flying_mav or guided_mav in a test,
# so that its cleanup runs after the landing (in flight the cleanup reports a failure)
@pytest.fixture
def gcs_link(ready_mav):
    request_telemetry(ready_mav, TELEMETRY_RATE_HZ)
    saved_params = {name: read_param(ready_mav, name) for name in FAILSAFE_PARAMS}
    if None in saved_params.values():
        pytest.fail(f"Parameters not received before the test: {saved_params}")
    link = GcsLink(ready_mav)
    try:
        link.start()
        for name, value in FAILSAFE_BATTERY_SETUP.items():
            if not set_param(ready_mav, name, value):
                pytest.fail(f"{name} not set to {value}")
        yield link
    finally:
        problems = clear_failsafes(ready_mav, link, saved_params)
        if problems:
            pytest.fail(f"Failsafe cleanup failed: {'; '.join(problems)}")


# Switches the GPS on, waits for a good position and repairs SMART_RTL; returns a list of problems
def restore_gps(mav):
    if not set_param(mav, "SIM_GPS1_ENABLE", GPS_ON):
        return [f"SIM_GPS1_ENABLE not restored to {GPS_ON}"]
    problems = []
    if not wait_for_position(mav, GPS_BACK_TIMEOUT_S):
        problems.append(f"no position within {GPS_BACK_TIMEOUT_S} s after the GPS was switched on")
    prearm_reply, clean = wait_for_clean_prearm(mav, FAILSAFE_CLEAR_TIMEOUT_S)
    if not clean:
        problems.append(f"arming is still blocked: {prearm_reply}")
    status = wait_for_system_status(mav, mavutil.mavlink.MAV_STATE_STANDBY, READY_TIMEOUT_S)
    if status != mavutil.mavlink.MAV_STATE_STANDBY:
        problems.append(f"vehicle not ready: last state {status}")
    if is_armed(mav) or mav.flightmode != "STABILIZE":
        problems.append(f"vehicle is not disarmed in STABILIZE: mode {mav.flightmode}")
    if problems:
        return problems
    # A GPS loss leaves SMART_RTL without a path; arming once with a good position saves a new one
    arm_reply = send_command(mav, ARM_DISARM, 1)
    if arm_reply.result != ACCEPTED:
        problems.append(f"arming with a good position refused: {arm_reply}")
    disarm_reply = send_command(mav, ARM_DISARM, 0)
    if is_armed(mav):
        problems.append(f"vehicle is still armed: {disarm_reply}")
    return problems


# Restores the GPS after the test; name it before flying_mav or positioned_mav in a test, so that its cleanup runs after
# the landing and in STABILIZE (LAND works without GPS)
@pytest.fixture
def gps_cleanup(ready_mav):
    request_telemetry(ready_mav, TELEMETRY_RATE_HZ)
    enabled = read_param(ready_mav, "SIM_GPS1_ENABLE")
    if enabled != GPS_ON:
        pytest.fail(f"The GPS must be on before the test: SIM_GPS1_ENABLE is {enabled}")
    yield
    problems = restore_gps(ready_mav)
    if problems:
        pytest.fail(f"GPS cleanup failed: {'; '.join(problems)}")


# Switches the fence off, clears its breach and points and restores the parameters; returns a list of problems
def clear_fence(mav, saved_params):
    problems = []
    # Only this command clears an old breach; it must come before FENCE_ENABLE = 0, which would make it do nothing
    off_reply = send_command(mav, DO_FENCE_ENABLE, FENCE_OFF, ALL_FENCES_EXCEPT_FLOOR)
    if off_reply.result != ACCEPTED:
        problems.append(f"fence not switched off: {off_reply}")
    not_restored = set_params(mav, saved_params)
    if not_restored:
        problems.append(f"parameters not restored: {not_restored}")
    if not clear_fence_points(mav):
        problems.append("fence points not deleted")
    total = read_param(mav, "FENCE_TOTAL")
    if total != 0:
        problems.append(f"FENCE_TOTAL is {total}, expected 0")
    prearm_reply, clean = wait_for_clean_prearm(mav, FENCE_CLEAR_TIMEOUT_S)
    if not clean:
        problems.append(f"arming is still blocked: {prearm_reply}")
    return problems


# Restores the geofence after the test; name it before flying_mav or positioned_mav in a test, so that its cleanup
# runs after the landing
@pytest.fixture
def fence_cleanup(ready_mav):
    request_telemetry(ready_mav, TELEMETRY_RATE_HZ)
    saved_params = {name: read_param(ready_mav, name) for name in FENCE_PARAMS}
    if None in saved_params.values():
        pytest.fail(f"Parameters not received before the test: {saved_params}")
    if saved_params["FENCE_ENABLE"] != 0:
        pytest.fail("The fence is on before the test")
    yield
    problems = clear_fence(ready_mav, saved_params)
    if problems:
        pytest.fail(f"Fence cleanup failed: {'; '.join(problems)}")


# Deletes the mission after the test and restores MIS_RESTART; name it before flying_mav, guided_mav or positioned_mav in a
# test, so that its cleanup runs after the landing and in STABILIZE (a running mission cannot be deleted)
@pytest.fixture
def mission_cleanup(ready_mav):
    request_telemetry(ready_mav, TELEMETRY_RATE_HZ)
    restart = read_param(ready_mav, "MIS_RESTART")
    if restart is None:
        pytest.fail("MIS_RESTART not received before the test")
    count = read_mission_count(ready_mav)
    # A vehicle without a mission has 0 items, or only home
    if count is None or count > 1:
        pytest.fail(f"The vehicle must have no mission before the test: {count} items")
    yield
    problems = []
    result = clear_mission(ready_mav)
    if result != mavutil.mavlink.MAV_MISSION_ACCEPTED:
        problems.append(f"mission not deleted: MISSION_ACK {result}")
    count = read_mission_count(ready_mav)
    if count != 0:
        problems.append(f"{count} mission items left, expected 0")
    if not set_param(ready_mav, "MIS_RESTART", restart):
        problems.append(f"MIS_RESTART not restored to {restart}")
    if problems:
        pytest.fail(f"Mission cleanup failed: {'; '.join(problems)}")


# Restores the parameters after the test, and first the connection if a restart left it broken; name it before
# armable_mav in a test, so that its cleanup runs after the disarm
@pytest.fixture
def param_cleanup(ready_mav):
    saved_params = {name: read_param(ready_mav, name) for name in CHANGED_PARAMS}
    if None in saved_params.values():
        pytest.fail(f"Parameters not received before the test: {saved_params}")
    yield
    if peek_connection(ready_mav, READY_TIMEOUT_S) is not True:
        if not reopen_connection(ready_mav, RECONNECT_TIMEOUT_S):
            pytest.fail(f"Parameter cleanup failed: no connection to the simulator within {RECONNECT_TIMEOUT_S} s")
    not_restored = set_params(ready_mav, saved_params)
    if not_restored:
        pytest.fail(f"Parameter cleanup failed: not restored: {not_restored}")
