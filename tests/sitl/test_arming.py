import pytest
from pymavlink import mavutil

from helpers.mavlink_helpers import is_armed, send_command, set_mode

# COMMAND_ACK result: the command was refused
FAILED = mavutil.mavlink.MAV_RESULT_FAILED

# MAVLink command that arms (param 1 = 1) or disarms (param 1 = 0) the motors
ARM_DISARM = mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM
# COMMAND_ACK result: the command was accepted
ACCEPTED = mavutil.mavlink.MAV_RESULT_ACCEPTED


# Checks that the vehicle arms in STABILIZE once pre-arm checks pass
@pytest.mark.sitl
def test_arm_in_stabilize_after_prearm(armable_mav):
    # Arrange: armable_mav waited for pre-arm checks; mode is STABILIZE

    # Act
    reply = send_command(armable_mav, ARM_DISARM, 1)

    # Assert
    assert reply.result == ACCEPTED, f"Arming refused: {reply.texts}"
    assert is_armed(armable_mav), "HEARTBEAT does not show armed"


# Checks that arming is accepted in every mode that allows arming (EP: armable partition)
@pytest.mark.sitl
@pytest.mark.parametrize("mode", ["STABILIZE", "ALT_HOLD", "LOITER", "POSHOLD", "GUIDED"])
def test_arm_accepted_in_armable_mode(positioned_mav, mode):
    # Arrange
    mode_reply = set_mode(positioned_mav, mode)
    assert mode_reply.result == ACCEPTED, f"Mode change to {mode} refused"

    # Act
    reply = send_command(positioned_mav, ARM_DISARM, 1)

    # Assert
    assert reply.result == ACCEPTED, f"Arming in {mode} refused: {reply.texts}"
    assert is_armed(positioned_mav), f"HEARTBEAT does not show armed in {mode}"


# Checks that arming is refused, with a reason, in modes that do not allow arming (EP: not-armable partition)
@pytest.mark.sitl
@pytest.mark.parametrize("mode, mode_text", [
    ("LAND", "Land"),
    ("RTL", "RTL"),
    ("BRAKE", "Brake"),
    ("CIRCLE", "Circle"),
    ("SMART_RTL", "Smart RTL"),
])
def test_arm_refused_in_not_armable_mode(positioned_mav, mode, mode_text):
    # Arrange
    mode_reply = set_mode(positioned_mav, mode)
    assert mode_reply.result == ACCEPTED, f"Mode change to {mode} refused"

    # Act
    reply = send_command(positioned_mav, ARM_DISARM, 1)

    # Assert
    assert reply.result == FAILED, f"Arming in {mode} was not refused"
    assert f"Arm: {mode_text} mode not armable" in reply.texts, reply.texts
    assert not is_armed(positioned_mav), f"Motors armed in {mode}"