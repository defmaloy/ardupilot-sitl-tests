import time
from dataclasses import dataclass, field
from pymavlink import mavutil

from helpers.mavlink_constants import CUSTOM_MODE_FLAG, DO_SET_MODE

# How long to keep collecting STATUSTEXT messages after a COMMAND_ACK
TEXT_WAIT_S = 1.0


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


# Sends a COMMAND_LONG and collects its COMMAND_ACK and STATUSTEXT messages
def send_command(mav, command, *params, timeout_s=5):
    params = list(params) + [0] * (7 - len(params))
    mav.mav.command_long_send(mav.target_system, mav.target_component, command, 0, *params)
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


# Switches the flight mode by name; returns the CommandReply of the mode change
def set_mode(mav, mode_name):
    return send_command(mav, DO_SET_MODE, CUSTOM_MODE_FLAG, mav.mode_mapping()[mode_name])