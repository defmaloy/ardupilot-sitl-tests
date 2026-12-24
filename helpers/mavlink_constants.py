from pymavlink import mavutil

# COMMAND_ACK result: the command was accepted
ACCEPTED = mavutil.mavlink.MAV_RESULT_ACCEPTED

# COMMAND_ACK result: the command was refused
FAILED = mavutil.mavlink.MAV_RESULT_FAILED

# COMMAND_ACK result: the command is supported but has invalid parameters
DENIED = mavutil.mavlink.MAV_RESULT_DENIED

# MAVLink command that arms (param 1 = 1) or disarms (param 1 = 0) the motors
ARM_DISARM = mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM

# MAVLink command that changes the flight mode (param 1 = mode flags, param 2 = mode number)
DO_SET_MODE = mavutil.mavlink.MAV_CMD_DO_SET_MODE

# MAVLink command that takes off and climbs (param 7 = target altitude above home, in metres)
NAV_TAKEOFF = mavutil.mavlink.MAV_CMD_NAV_TAKEOFF

# MAVLink command that flies to a point (x, y = latitude, longitude in degrees * 1e7; z = altitude in metres)
DO_REPOSITION = mavutil.mavlink.MAV_CMD_DO_REPOSITION

# MAVLink command that asks for one message (param 1 = message ID)
REQUEST_MESSAGE = mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE

# MAVLink command that resets the battery state (param 1 = battery mask, param 2 = remaining charge in percent)
BATTERY_RESET = mavutil.mavlink.MAV_CMD_BATTERY_RESET

# MAVLink command that runs the pre-arm checks now; the reasons arrive as STATUSTEXT messages
RUN_PREARM_CHECKS = mavutil.mavlink.MAV_CMD_RUN_PREARM_CHECKS

# MAVLink command that switches the geofence (param 1 = 0 for off, 1 for on; param 2 = mask of fence types)
DO_FENCE_ENABLE = mavutil.mavlink.MAV_CMD_DO_FENCE_ENABLE

# Geofence types (a bit mask): maximum altitude, circle around home, polygon, minimum altitude
FENCE_CEILING = mavutil.mavlink.FENCE_TYPE_ALT_MAX
FENCE_CIRCLE = mavutil.mavlink.FENCE_TYPE_CIRCLE
FENCE_POLYGON = mavutil.mavlink.FENCE_TYPE_POLYGON
FENCE_FLOOR = mavutil.mavlink.FENCE_TYPE_ALT_MIN

# Mission type of the geofence points in the mission messages
FENCE_MISSION = mavutil.mavlink.MAV_MISSION_TYPE_FENCE

# Mission type of the flight plan (the mission that AUTO mode flies)
FLIGHT_MISSION = mavutil.mavlink.MAV_MISSION_TYPE_MISSION

# MAVLink command that switches to AUTO and starts the mission, also with the throttle stick down
MISSION_START = mavutil.mavlink.MAV_CMD_MISSION_START

# MAVLink command that selects the current mission item (param 1 = item number)
SET_MISSION_CURRENT = mavutil.mavlink.MAV_CMD_DO_SET_MISSION_CURRENT

# MAVLink command that restarts the autopilot (param 1 = 1); refused while the vehicle is armed
RESTART = mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN

# Mode flag which says that param 2 of DO_SET_MODE is an ArduPilot mode number
CUSTOM_MODE_FLAG = mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
