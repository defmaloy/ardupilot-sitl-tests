from pymavlink import mavutil

# COMMAND_ACK result: the command was accepted
ACCEPTED = mavutil.mavlink.MAV_RESULT_ACCEPTED

# COMMAND_ACK result: the command was refused
FAILED = mavutil.mavlink.MAV_RESULT_FAILED

# MAVLink command that arms (param 1 = 1) or disarms (param 1 = 0) the motors
ARM_DISARM = mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM

# MAVLink command that changes the flight mode (param 1 = mode flags, param 2 = mode number)
DO_SET_MODE = mavutil.mavlink.MAV_CMD_DO_SET_MODE

# Mode flag which says that param 2 of DO_SET_MODE is an ArduPilot mode number
CUSTOM_MODE_FLAG = mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
