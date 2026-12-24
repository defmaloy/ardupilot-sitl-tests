import math
import select
import socket
import time
from contextlib import contextmanager
from dataclasses import dataclass, field
from pymavlink import mavutil
from pymavlink.mavextra import distance_lat_lon

from helpers.mavlink_constants import (
    ACCEPTED, BATTERY_RESET, CUSTOM_MODE_FLAG, DO_REPOSITION, DO_SET_MODE, FENCE_MISSION, FLIGHT_MISSION,
    NAV_TAKEOFF, REQUEST_MESSAGE, RESTART, RUN_PREARM_CHECKS,
)

# How long to keep collecting STATUSTEXT messages after a COMMAND_ACK
TEXT_WAIT_S = 1.0

# GLOBAL_POSITION_INT sends altitudes in millimetres
MM_PER_M = 1000

# SYS_STATUS sends the battery voltage in millivolts
MV_PER_V = 1000

# Allowed difference between a parameter value and its 32-bit float copy in PARAM_VALUE
PARAM_TOLERANCE = 1e-4

# EKF flags that show a usable horizontal position: the current one, and the one predicted for the time after arming
POSITION_FLAGS = mavutil.mavlink.EKF_POS_HORIZ_ABS | mavutil.mavlink.EKF_PRED_POS_HORIZ_ABS

# Index in a PARAM_VALUE that is not a part of the full parameter list
NO_PARAM_INDEX = 65535

# Pause between two attempts to open the connection again, in seconds
RECONNECT_PAUSE_S = 0.5

# Max time until the simulator sends data again after a restart (measured ~4 s; margin for CI)
RECONNECT_TIMEOUT_S = 60

# How long to drop old parameter answers before a new request, in seconds (an answer takes up to ~0.1 s)
OLD_ANSWERS_S = 0.3

# Start of every STATUSTEXT that gives a reason why the pre-arm checks fail
PREARM_REASON_PREFIX = "PreArm: "

# Params of BATTERY_RESET: mask of the first battery, and full charge in percent
FIRST_BATTERY_MASK, FULL_CHARGE_PERCENT = 1, 100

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
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        report = mav.recv_match(type="EKF_STATUS_REPORT", blocking=True, timeout=1)
        if report is not None and report.flags & POSITION_FLAGS == POSITION_FLAGS:
            return True
    return False


# Waits until the EKF reports no horizontal position, for example after a GPS loss; returns True or False
def wait_for_position_lost(mav, timeout_s):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        report = mav.recv_match(type="EKF_STATUS_REPORT", blocking=True, timeout=1)
        if report is not None and not report.flags & POSITION_FLAGS:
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


# Returns the last Position received so far, without waiting; None if there was none
def last_position(mav):
    msg = mav.messages.get("GLOBAL_POSITION_INT")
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


# Waits until HEARTBEAT shows the flight mode; returns the last mode seen, or None
def wait_for_mode(mav, mode_name, timeout_s):
    deadline = time.monotonic() + timeout_s
    last_mode = None
    while time.monotonic() < deadline:
        heartbeat = mav.wait_heartbeat(timeout=1)
        if heartbeat is None:
            continue
        last_mode = mavutil.mode_string_v10(heartbeat)
        if last_mode == mode_name:
            break
    return last_mode


# Reads a parameter; returns its value, or None if time runs out
def read_param(mav, name, timeout_s=5):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        mav.mav.param_request_read_send(mav.target_system, mav.target_component, name.encode(), -1)
        msg = mav.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
        if msg is not None and msg.param_id == name:
            return msg.param_value
    return None


# Sets a parameter and waits until PARAM_VALUE confirms the new value; returns True or False
def set_param(mav, name, value, timeout_s=5):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        mav.mav.param_set_send(
            mav.target_system, mav.target_component, name.encode(), value,
            mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        msg = mav.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
        if msg is not None and msg.param_id == name and abs(msg.param_value - value) <= PARAM_TOLERANCE:
            return True
    return False


# Sets several parameters in the given order; returns the names of those that were not confirmed
def set_params(mav, values):
    return [name for name, value in values.items() if not set_param(mav, name, value)]


# Answer to one parameter request: the PARAM_VALUE values, the PARAM_ERROR reasons and the STATUSTEXT messages
@dataclass
class ParamReply:
    values: list[float] = field(default_factory=list)
    errors: list[int] = field(default_factory=list)
    texts: list[str] = field(default_factory=list)


# Drops late answers to earlier requests: read_param and set_param can send a request twice and read only one answer
def drop_old_param_answers(mav):
    deadline = time.monotonic() + OLD_ANSWERS_S
    while (remaining_s := deadline - time.monotonic()) > 0:
        mav.recv_match(type="PARAM_VALUE", blocking=True, timeout=remaining_s)


# Collects the answers for one parameter, selected by name or by index, and all texts; returns the ParamReply
def read_param_reply(mav, name=None, index=None, timeout_s=5):
    reply = ParamReply()
    deadline = time.monotonic() + timeout_s
    while (remaining_s := deadline - time.monotonic()) > 0:
        msg = mav.recv_match(
            type=["PARAM_VALUE", "PARAM_ERROR", "STATUSTEXT"], blocking=True, timeout=min(1, remaining_s))
        if msg is None:
            continue
        if msg.get_type() == "STATUSTEXT":
            reply.texts.append(msg.text)
            continue
        if (msg.param_id != name) if index is None else (msg.param_index != index):
            continue
        # An error can be followed by the value and a text, so keep reading a little longer after the first answer
        if not reply.values and not reply.errors:
            deadline = time.monotonic() + TEXT_WAIT_S
        if msg.get_type() == "PARAM_VALUE":
            reply.values.append(msg.param_value)
        else:
            reply.errors.append(msg.error)
    return reply


# Sends one PARAM_SET, without repeating it; returns the ParamReply
def write_param(mav, name, value):
    drop_old_param_answers(mav)
    mav.mav.param_set_send(
        mav.target_system, mav.target_component, name.encode(), value, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    return read_param_reply(mav, name=name)


# Asks once for a parameter by name; returns the ParamReply
def request_param(mav, name):
    drop_old_param_answers(mav)
    mav.mav.param_request_read_send(mav.target_system, mav.target_component, name.encode(), -1)
    return read_param_reply(mav, name=name)


# Asks once for a parameter by its index in the full list; returns the ParamReply
def request_param_by_index(mav, index):
    mav.mav.param_request_read_send(mav.target_system, mav.target_component, b"", index)
    return read_param_reply(mav, index=index)


# Asks for the full parameter list; returns its PARAM_VALUE messages up to the last index, or until time runs out
def read_param_list(mav, timeout_s):
    mav.mav.param_request_list_send(mav.target_system, mav.target_component)
    deadline = time.monotonic() + timeout_s
    received = []
    while time.monotonic() < deadline:
        msg = mav.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
        # The vehicle also sends single values by itself, they are not a part of the list
        if msg is None or msg.param_index == NO_PARAM_INDEX:
            continue
        received.append(msg)
        if msg.param_index == msg.param_count - 1:
            break
    return received


# Asks for the time since the autopilot started; returns it in milliseconds, or None if time runs out
def read_boot_time(mav, timeout_s=5):
    mav.mav.command_long_send(
        mav.target_system, mav.target_component, REQUEST_MESSAGE, 0,
        mavutil.mavlink.MAVLINK_MSG_ID_SYSTEM_TIME, 0, 0, 0, 0, 0, 0)
    msg = mav.recv_match(type="SYSTEM_TIME", blocking=True, timeout=timeout_s)
    return None if msg is None else msg.time_boot_ms


# Sends the restart command; returns the COMMAND_ACK result, or None if there was no answer
def request_restart(mav, timeout_s=5):
    mav.mav.command_long_send(mav.target_system, mav.target_component, RESTART, 0, 1, 0, 0, 0, 0, 0, 0)
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        msg = mav.recv_match(type="COMMAND_ACK", blocking=True, timeout=1)
        # Return at once: the connection breaks right after the answer
        if msg is not None and msg.command == RESTART:
            return msg.result
    return None


# Looks for incoming bytes without removing them; returns True if there are some, False if the simulator closed the
# connection, None if nothing arrived in time
def peek_connection(mav, timeout_s):
    if mav.port is None:
        return False
    try:
        if not select.select([mav.port], [], [], timeout_s)[0]:
            return None
        return bool(mav.port.recv(1, socket.MSG_PEEK))
    except OSError:
        return False


# Reads and drops all bytes until the simulator closes the connection; returns True or False
def wait_for_disconnect(mav, timeout_s):
    deadline = time.monotonic() + timeout_s
    while (remaining_s := deadline - time.monotonic()) > 0:
        state = peek_connection(mav, remaining_s)
        if state is False:
            return True
        if state:
            try:
                mav.port.recv(4096)
            except OSError:
                return True
    return False


# Opens the TCP connection again inside the same connection object, so all fixtures and tests can still use it; returns
# True when the simulator sends data, or False if time runs out
def reopen_connection(mav, timeout_s):
    deadline = time.monotonic() + timeout_s
    while (remaining_s := deadline - time.monotonic()) > 0:
        if mav.port is not None:
            mav.port.close()
            mav.port = None
        try:
            mav.do_connect()
        except OSError:
            continue
        # Docker can accept the connection before the simulator listens, and then closes it
        if peek_connection(mav, remaining_s):
            # pymavlink waits for data on this number
            mav.fd = mav.port.fileno()
            return True
        time.sleep(RECONNECT_PAUSE_S)
    return False


# Waits for the MISSION_ACK of the geofence points; returns True if they were accepted
def wait_for_fence_ack(mav, timeout_s):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        msg = mav.recv_match(type="MISSION_ACK", blocking=True, timeout=1)
        if msg is not None and msg.mission_type == FENCE_MISSION:
            return msg.type == mavutil.mavlink.MAV_MISSION_ACCEPTED
    return False


# Uploads one inclusion polygon (the vehicle must stay inside) from (latitude, longitude) points; returns True or False
def upload_fence_polygon(mav, points, timeout_s=10):
    # Called by pymavlink for each received message; sends the point that the autopilot asks for
    def send_point(connection, msg):
        if msg.get_type() not in ("MISSION_REQUEST", "MISSION_REQUEST_INT") or msg.mission_type != FENCE_MISSION:
            return
        latitude_deg, longitude_deg = points[msg.seq]
        connection.mav.mission_item_int_send(
            connection.target_system, connection.target_component, msg.seq,
            mavutil.mavlink.MAV_FRAME_GLOBAL, mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION,
            0, 0, len(points), 0, 0, 0,
            round(latitude_deg * DEG_TO_INT), round(longitude_deg * DEG_TO_INT), 0, FENCE_MISSION)

    mav.message_hooks.append(send_point)
    try:
        mav.mav.mission_count_send(mav.target_system, mav.target_component, len(points), FENCE_MISSION)
        return wait_for_fence_ack(mav, timeout_s)
    finally:
        mav.message_hooks.remove(send_point)


# Deletes all geofence points; returns True or False
def clear_fence_points(mav, timeout_s=5):
    mav.mav.mission_clear_all_send(mav.target_system, mav.target_component, FENCE_MISSION)
    return wait_for_fence_ack(mav, timeout_s)


# One command of a mission: latitude and longitude in degrees, altitude above home in metres
@dataclass
class MissionItem:
    command: int
    latitude_deg: float = 0
    longitude_deg: float = 0
    altitude_m: float = 0


# Answer to a mission upload: the MISSION_ACK result (None if there was no answer) and the item numbers the vehicle asked for
@dataclass
class UploadReply:
    result: int | None
    requested: list[int] = field(default_factory=list)


# Waits for the MISSION_ACK of the flight plan; returns its result, or None if time runs out
def wait_for_mission_ack(mav, timeout_s):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        msg = mav.recv_match(type="MISSION_ACK", blocking=True, timeout=1)
        if msg is not None and msg.mission_type == FLIGHT_MISSION:
            return msg.type
    return None


# Uploads a mission; adds item 0 (home, which the vehicle replaces with its own), so items[0] is item 1; returns the UploadReply
def upload_mission(mav, items, timeout_s=10):
    all_items = [MissionItem(mavutil.mavlink.MAV_CMD_NAV_WAYPOINT), *items]
    requested = []

    # Called by pymavlink for each received message; sends the item that the autopilot asks for
    def send_item(connection, msg):
        if msg.get_type() not in ("MISSION_REQUEST", "MISSION_REQUEST_INT") or msg.mission_type != FLIGHT_MISSION:
            return
        requested.append(msg.seq)
        item = all_items[msg.seq]
        connection.mav.mission_item_int_send(
            connection.target_system, connection.target_component, msg.seq,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT, item.command, 0, 1, 0, 0, 0, 0,
            round(item.latitude_deg * DEG_TO_INT), round(item.longitude_deg * DEG_TO_INT), item.altitude_m,
            FLIGHT_MISSION)

    mav.message_hooks.append(send_item)
    try:
        mav.mav.mission_count_send(mav.target_system, mav.target_component, len(all_items), FLIGHT_MISSION)
        return UploadReply(wait_for_mission_ack(mav, timeout_s), requested)
    finally:
        mav.message_hooks.remove(send_item)


# Asks how many mission items the vehicle has, with home as item 0; returns the number, or None if time runs out
def read_mission_count(mav, timeout_s=5):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        mav.mav.mission_request_list_send(mav.target_system, mav.target_component, FLIGHT_MISSION)
        msg = mav.recv_match(type="MISSION_COUNT", blocking=True, timeout=1)
        if msg is not None and msg.mission_type == FLIGHT_MISSION:
            return msg.count
    return None


# Asks for one mission item; returns the MISSION_ITEM_INT message, or None if time runs out
def read_mission_item(mav, seq, timeout_s=5):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        mav.mav.mission_request_int_send(mav.target_system, mav.target_component, seq, FLIGHT_MISSION)
        msg = mav.recv_match(type="MISSION_ITEM_INT", blocking=True, timeout=1)
        if msg is not None and msg.mission_type == FLIGHT_MISSION and msg.seq == seq:
            return msg
    return None


# Reads the whole mission back, with home as item 0; returns the MISSION_ITEM_INT messages, None for a missing item
def read_mission(mav):
    return [read_mission_item(mav, seq) for seq in range(read_mission_count(mav) or 0)]


# Deletes the mission; returns the MISSION_ACK result, or None if time runs out
def clear_mission(mav, timeout_s=5):
    mav.mav.mission_clear_all_send(mav.target_system, mav.target_component, FLIGHT_MISSION)
    return wait_for_mission_ack(mav, timeout_s)


# What the vehicle did during a mission: its own reports of reached items, and its positions and modes, in the order of arrival
@dataclass
class MissionRecord:
    reached: list[int] = field(default_factory=list)
    positions: list[Position] = field(default_factory=list)
    modes: list[str] = field(default_factory=list)


# Records reached items, positions and modes inside the with block, also while other helpers read messages
@contextmanager
def record_mission(mav):
    record = MissionRecord()

    # Called by pymavlink for each received message
    def save_message(_connection, msg):
        msg_type = msg.get_type()
        if msg_type == "MISSION_ITEM_REACHED":
            record.reached.append(msg.seq)
        elif msg_type == "GLOBAL_POSITION_INT":
            record.positions.append(to_position(msg))
        elif msg_type == "HEARTBEAT":
            record.modes.append(mavutil.mode_string_v10(msg))

    mav.message_hooks.append(save_message)
    try:
        yield record
    finally:
        mav.message_hooks.remove(save_message)


# Reads messages until the MissionRecord contains the reached item; returns True or False
def wait_for_item_reached(mav, record, seq, timeout_s):
    deadline = time.monotonic() + timeout_s
    while seq not in record.reached and time.monotonic() < deadline:
        mav.recv_match(blocking=True, timeout=1)
    return seq in record.reached


# Waits until MISSION_CURRENT shows the item number; returns the last number seen, or None
def wait_for_current_item(mav, seq, timeout_s=5):
    deadline = time.monotonic() + timeout_s
    last_seq = None
    while time.monotonic() < deadline:
        msg = mav.recv_match(type="MISSION_CURRENT", blocking=True, timeout=1)
        if msg is None:
            continue
        last_seq = msg.seq
        if last_seq == seq:
            break
    return last_seq


# Waits until the measured battery voltage is within the tolerance; returns the last voltage seen, or None
def wait_for_voltage(mav, voltage_v, tolerance_v, timeout_s):
    deadline = time.monotonic() + timeout_s
    last_voltage_v = None
    while time.monotonic() < deadline:
        status = mav.recv_match(type="SYS_STATUS", blocking=True, timeout=1)
        if status is None:
            continue
        last_voltage_v = status.voltage_battery / MV_PER_V
        if abs(last_voltage_v - voltage_v) <= tolerance_v:
            break
    return last_voltage_v


# Resets the first battery to full charge, which also ends its failsafe if the voltage is normal; returns the CommandReply
def reset_battery(mav):
    return send_command(mav, BATTERY_RESET, FIRST_BATTERY_MASK, FULL_CHARGE_PERCENT)


# Repeats the pre-arm checks until they give no reason to refuse arming; returns the last CommandReply and True or False
def wait_for_clean_prearm(mav, timeout_s):
    deadline = time.monotonic() + timeout_s
    while True:
        reply = send_command(mav, RUN_PREARM_CHECKS)
        clean = reply.result == ACCEPTED and not any(
            text.startswith(PREARM_REASON_PREFIX) for text in reply.texts)
        if clean or time.monotonic() >= deadline:
            return reply, clean


# The link with the GCS: sends our HEARTBEAT at an interval, also while other helpers read messages
class GcsLink:
    def __init__(self, mav):
        self._mav = mav
        self._interval_s = None
        # Time of every HEARTBEAT that was sent, in seconds
        self.sent_at_s = []

    # Sends a HEARTBEAT now and then one per interval; also changes the interval of a running link
    def start(self, interval_s=1):
        self.stop()
        self._interval_s = interval_s
        self._send()
        self._mav.message_hooks.append(self._send_when_due)

    # Stops sending, so the autopilot sees a lost link; safe to call twice
    def stop(self):
        if self._send_when_due in self._mav.message_hooks:
            self._mav.message_hooks.remove(self._send_when_due)

    # Called by pymavlink for each received message; many arrive per second, so the interval is kept closely
    def _send_when_due(self, _connection, _msg):
        if time.monotonic() - self.sent_at_s[-1] >= self._interval_s:
            self._send()

    # Sends one HEARTBEAT of a ground station
    def _send(self):
        self._mav.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        self.sent_at_s.append(time.monotonic())


# Everything the vehicle reported during a with block, in the order of arrival
@dataclass
class FlightRecord:
    texts: list[str] = field(default_factory=list)
    modes: list[str] = field(default_factory=list)
    altitudes_m: list[float] = field(default_factory=list)
    voltages_v: list[float] = field(default_factory=list)


# Records texts, modes, altitudes and voltages inside the with block, also while other helpers read messages
@contextmanager
def record_flight(mav):
    record = FlightRecord()

    # Called by pymavlink for each received message
    def save_message(_connection, msg):
        msg_type = msg.get_type()
        if msg_type == "STATUSTEXT":
            record.texts.append(msg.text)
        elif msg_type == "HEARTBEAT":
            record.modes.append(mavutil.mode_string_v10(msg))
        elif msg_type == "GLOBAL_POSITION_INT":
            record.altitudes_m.append(msg.relative_alt / MM_PER_M)
        elif msg_type == "SYS_STATUS":
            record.voltages_v.append(msg.voltage_battery / MV_PER_V)

    mav.message_hooks.append(save_message)
    try:
        yield record
    finally:
        mav.message_hooks.remove(save_message)
