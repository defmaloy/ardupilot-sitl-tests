import math
import time
from contextlib import contextmanager
from dataclasses import dataclass, field
from pymavlink import mavutil
from pymavlink.mavextra import distance_lat_lon

from helpers.mavlink_constants import (
    CUSTOM_MODE_FLAG, DO_REPOSITION, DO_SET_MODE, NAV_TAKEOFF, REQUEST_MESSAGE,
)

# How long to keep collecting STATUSTEXT messages after a COMMAND_ACK
TEXT_WAIT_S = 1.0

# GLOBAL_POSITION_INT sends altitudes in millimetres
MM_PER_M = 1000

# MAVLink integer coordinates are in degrees * 1e7
DEG_TO_INT = 1e7

# Param 1 of DO_REPOSITION: fly at the default speed
DEFAULT_SPEED = -1


# Reads heartbeats until system_status equals the expected state or time runs out; returns the last state seen
def wait_for_system_status(mav, expected_state, timeout_s):
    deadline = time.monotonic() + timeout_s
    last_state = None
    while time.monotonic() < deadline:
        heartbeat = mav.wait_heartbeat(timeout=1)
        if heartbeat is None:
            continue
        last_state = heartbeat.system_status
        if last_state == expected_state:
            break
    return last_state


# Asks the autopilot to send all telemetry streams (SYS_STATUS and others) at the given rate
def request_telemetry(mav, rate_hz):
    mav.mav.request_data_stream_send(
        mav.target_system, mav.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_ALL, rate_hz, 1,
    )


# Waits until SYS_STATUS reports that all pre-arm checks pass; returns True or False
def wait_for_prearm(mav, timeout_s):
    prearm_bit = mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        status = mav.recv_match(type="SYS_STATUS", blocking=True, timeout=1)
        if status is not None and status.onboard_control_sensors_health & prearm_bit:
            return True
    return False


# Answer to a command: the COMMAND_ACK result and the STATUSTEXT messages sent with it
@dataclass
class CommandReply:
    result: int | None
    texts: list[str] = field(default_factory=list)


# Collects the COMMAND_ACK and STATUSTEXT messages of a command that was just sent; returns the CommandReply
def read_command_reply(mav, command, timeout_s):
    reply = CommandReply(result=None)
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        msg = mav.recv_match(type=["COMMAND_ACK", "STATUSTEXT"], blocking=True, timeout=1)
        if msg is None:
            continue
        if msg.get_type() == "STATUSTEXT":
            reply.texts.append(msg.text)
        elif msg.command == command:
            reply.result = msg.result
            break
    # Reason texts can arrive just after the ACK, so keep reading them a little longer
    text_deadline = time.monotonic() + TEXT_WAIT_S
    while time.monotonic() < text_deadline:
        msg = mav.recv_match(type="STATUSTEXT", blocking=True, timeout=0.1)
        if msg is not None:
            reply.texts.append(msg.text)
    return reply


# Sends a COMMAND_LONG and collects its COMMAND_ACK and STATUSTEXT messages
def send_command(mav, command, *params, timeout_s=5):
    params = list(params) + [0] * (7 - len(params))
    mav.mav.command_long_send(mav.target_system, mav.target_component, command, 0, *params)
    return read_command_reply(mav, command, timeout_s)


# Waits for a STATUSTEXT with exactly this text; returns the seconds waited, or None if time runs out
def wait_for_text(mav, text, timeout_s):
    start = time.monotonic()
    while (remaining_s := start + timeout_s - time.monotonic()) > 0:
        msg = mav.recv_match(type="STATUSTEXT", blocking=True, timeout=min(1, remaining_s))
        if msg is not None and msg.text == text:
            return time.monotonic() - start
    return None


# Reads the next heartbeat and returns True if the motors are armed
def is_armed(mav):
    heartbeat = mav.wait_heartbeat(timeout=5)
    return bool(heartbeat.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)


# Waits until the EKF reports a usable horizontal position (needed by GPS modes); returns True or False
def wait_for_position(mav, timeout_s):
    needed = (mavutil.mavlink.EKF_POS_HORIZ_ABS
              | mavutil.mavlink.EKF_PRED_POS_HORIZ_ABS)
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        report = mav.recv_match(type="EKF_STATUS_REPORT", blocking=True, timeout=1)
        if report is not None and report.flags & needed == needed:
            return True
    return False


# Overrides the throttle stick (RC channel 3) and waits until RC_CHANNELS shows the value; returns True or False
def override_throttle(mav, pwm, timeout_s=5):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        # Repeat the override, because the autopilot drops it after a few seconds
        mav.mav.rc_channels_override_send(
            mav.target_system, mav.target_component, 0, 0, pwm, 0, 0, 0, 0, 0)
        channels = mav.recv_match(type="RC_CHANNELS", blocking=True, timeout=1)
        if channels is not None and channels.chan3_raw == pwm:
            return True
    return False


# Releases all RC overrides, so the simulator's own stick values apply again (0 means release)
def release_rc_override(mav):
    mav.mav.rc_channels_override_send(
        mav.target_system, mav.target_component, 0, 0, 0, 0, 0, 0, 0, 0)


# Holds the throttle stick inside the with block, also while other helpers read messages; yields True if it was applied
@contextmanager
def hold_throttle(mav, pwm):
    # Called by pymavlink for each received message; repeats the override once per second, before it expires
    def repeat_override(connection, msg):
        if msg.get_type() == "HEARTBEAT":
            connection.mav.rc_channels_override_send(
                connection.target_system, connection.target_component, 0, 0, pwm, 0, 0, 0, 0, 0)

    mav.message_hooks.append(repeat_override)
    try:
        yield override_throttle(mav, pwm)
    finally:
        mav.message_hooks.remove(repeat_override)
        release_rc_override(mav)


# Switches the flight mode by name; returns the CommandReply of the mode change
def set_mode(mav, mode_name):
    return send_command(mav, DO_SET_MODE, CUSTOM_MODE_FLAG, mav.mode_mapping()[mode_name])


# Sends the takeoff command with a target altitude above home in metres; returns the CommandReply
def takeoff(mav, altitude_m):
    return send_command(mav, NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, altitude_m)


# Waits until the altitude above home is within the tolerance; returns the last altitude seen in metres, or None
def wait_for_altitude(mav, altitude_m, tolerance_m, timeout_s):
    deadline = time.monotonic() + timeout_s
    last_altitude_m = None
    while time.monotonic() < deadline:
        position = mav.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=1)
        if position is None:
            continue
        last_altitude_m = position.relative_alt / MM_PER_M
        if abs(last_altitude_m - altitude_m) <= tolerance_m:
            break
    return last_altitude_m


# Reads heartbeats until the motors are disarmed; returns True or False
def wait_for_disarm(mav, timeout_s):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        heartbeat = mav.wait_heartbeat(timeout=1)
        if heartbeat is None:
            continue
        if not heartbeat.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
            return True
    return False


# Records the altitude above home for the whole duration; returns the list of altitudes in metres
def record_altitudes(mav, duration_s):
    deadline = time.monotonic() + duration_s
    altitudes_m = []
    while (remaining_s := deadline - time.monotonic()) > 0:
        position = mav.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=remaining_s)
        if position is not None:
            altitudes_m.append(position.relative_alt / MM_PER_M)
    return altitudes_m


# Vehicle position: latitude and longitude in degrees, altitude above home in metres
@dataclass
class Position:
    latitude_deg: float
    longitude_deg: float
    altitude_m: float


# Converts a GLOBAL_POSITION_INT message to a Position
def to_position(msg):
    return Position(msg.lat / DEG_TO_INT, msg.lon / DEG_TO_INT, msg.relative_alt / MM_PER_M)


# Waits for the next position message; returns the Position, or None if time runs out
def read_position(mav, timeout_s=5):
    msg = mav.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=timeout_s)
    return None if msg is None else to_position(msg)


# Asks for the home position; returns (latitude, longitude) in degrees, or None if time runs out
def read_home(mav, timeout_s=5):
    mav.mav.command_long_send(
        mav.target_system, mav.target_component, REQUEST_MESSAGE, 0,
        mavutil.mavlink.MAVLINK_MSG_ID_HOME_POSITION, 0, 0, 0, 0, 0, 0)
    msg = mav.recv_match(type="HOME_POSITION", blocking=True, timeout=timeout_s)
    return None if msg is None else (msg.latitude / DEG_TO_INT, msg.longitude / DEG_TO_INT)


# Collects every position received inside the with block, also while other helpers read messages
@contextmanager
def capture_positions(mav):
    positions = []

    # Called by pymavlink for each received message
    def save_position(_connection, msg):
        if msg.get_type() == "GLOBAL_POSITION_INT":
            positions.append(to_position(msg))

    mav.message_hooks.append(save_position)
    try:
        yield positions
    finally:
        mav.message_hooks.remove(save_position)


# Returns the horizontal distance between a Position and a point, in metres
def distance_to(position, latitude_deg, longitude_deg):
    return distance_lat_lon(
        position.latitude_deg, position.longitude_deg, latitude_deg, longitude_deg)


# Sends DO_REPOSITION as COMMAND_INT (exact coordinates), altitude above home; returns the CommandReply
def reposition(mav, latitude_deg, longitude_deg, altitude_m, timeout_s=5):
    mav.mav.command_int_send(
        mav.target_system, mav.target_component,
        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT, DO_REPOSITION, 0, 0,
        DEFAULT_SPEED, 0, 0, math.nan,
        round(latitude_deg * DEG_TO_INT), round(longitude_deg * DEG_TO_INT), altitude_m)
    return read_command_reply(mav, DO_REPOSITION, timeout_s)


# Waits until the vehicle is within the radius of a point; returns the last distance seen in metres, or None
def wait_for_point(mav, latitude_deg, longitude_deg, radius_m, timeout_s):
    deadline = time.monotonic() + timeout_s
    last_distance_m = None
    while time.monotonic() < deadline:
        position = read_position(mav, timeout_s=1)
        if position is None:
            continue
        last_distance_m = distance_to(position, latitude_deg, longitude_deg)
        if last_distance_m <= radius_m:
            break
    return last_distance_m
