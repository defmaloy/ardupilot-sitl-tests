import time

import pytest
from pymavlink import mavutil

from helpers.mavlink_helpers import is_armed, send_command, set_mode, wait_for_text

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


# Checks that arming in AUTO is refused, with a reason, when no mission is loaded (error guessing: missing mission)
@pytest.mark.sitl
def test_arm_refused_in_auto_without_mission(positioned_mav):
    # Arrange: the simulator starts with no mission
    mode_reply = set_mode(positioned_mav, "AUTO")
    assert mode_reply.result == ACCEPTED, f"Mode change to AUTO refused: {mode_reply.texts}"

    # Act
    reply = send_command(positioned_mav, ARM_DISARM, 1)

    # Assert
    assert reply.result == FAILED, "Arming in AUTO without a mission was not refused"
    assert "Arm: Mode requires mission" in reply.texts, reply.texts
    assert not is_armed(positioned_mav), "Motors armed in AUTO without a mission"


# Checks that an armed vehicle on the ground cannot enter AUTO without a mission (state transition: refused)
@pytest.mark.sitl
def test_auto_refused_when_armed_without_mission(positioned_mav):
    # Arrange: the simulator starts with no mission; mode is STABILIZE
    arm_reply = send_command(positioned_mav, ARM_DISARM, 1)
    assert arm_reply.result == ACCEPTED, f"Arming refused: {arm_reply.texts}"

    # Act
    reply = set_mode(positioned_mav, "AUTO")

    # Assert
    assert reply.result == FAILED, "Mode change to AUTO without a mission was not refused"
    assert "Mode change to Auto failed: init failed" in reply.texts, reply.texts
    assert is_armed(positioned_mav), "Vehicle disarmed after the refused mode change"
    assert positioned_mav.flightmode == "STABILIZE", f"Mode is {positioned_mav.flightmode}"


# Checks that the disarm command stops the motors on the ground (state transition: armed to disarmed)
@pytest.mark.sitl
def test_disarm_on_ground(armable_mav):
    # Arrange
    arm_reply = send_command(armable_mav, ARM_DISARM, 1)
    assert arm_reply.result == ACCEPTED, f"Arming refused: {arm_reply.texts}"
    assert is_armed(armable_mav), "HEARTBEAT does not show armed before the disarm command"

    # Act
    reply = send_command(armable_mav, ARM_DISARM, 0)

    # Assert
    assert reply.result == ACCEPTED, f"Disarming refused: {reply.texts}"
    assert "Disarming motors" in reply.texts, reply.texts
    assert not is_armed(armable_mav), "HEARTBEAT still shows armed"


# Checks that arming an already armed vehicle is accepted and changes nothing (error guessing: repeated command)
@pytest.mark.sitl
def test_arm_when_already_armed(armable_mav):
    # Arrange
    first_reply = send_command(armable_mav, ARM_DISARM, 1)
    assert first_reply.result == ACCEPTED, f"Arming refused: {first_reply.texts}"
    assert is_armed(armable_mav), "HEARTBEAT does not show armed before the repeated command"

    # Act
    reply = send_command(armable_mav, ARM_DISARM, 1)

    # Assert
    assert reply.result == ACCEPTED, f"Repeated arm command refused: {reply.texts}"
    assert "Arming motors" not in reply.texts, "Vehicle armed a second time"
    assert is_armed(armable_mav), "HEARTBEAT does not show armed after the repeated command"


# Checks that disarming an already disarmed vehicle is accepted and changes nothing (error guessing: repeated command)
@pytest.mark.sitl
def test_disarm_when_already_disarmed(armable_mav):
    # Arrange
    assert not is_armed(armable_mav), "Vehicle is armed before the test"

    # Act
    reply = send_command(armable_mav, ARM_DISARM, 0)

    # Assert
    assert reply.result == ACCEPTED, f"Repeated disarm command refused: {reply.texts}"
    assert "Disarming motors" not in reply.texts, "Vehicle disarmed a second time"
    assert not is_armed(armable_mav), "HEARTBEAT shows armed after the repeated command"


# Time after the arm command when the vehicle must still be armed (DISARM_DELAY is 10 s; margin for CI)
STILL_ARMED_S = 5

# Max time to wait for auto-disarm (measured ~10 s after the arm command; margin for CI)
AUTO_DISARM_TIMEOUT_S = 30


# Checks that a vehicle that does not take off disarms by itself, but not too early (BVA: both sides of the delay)
@pytest.mark.sitl
def test_auto_disarm_without_takeoff(armable_mav):
    # Arrange: start the clock before arming, because send_command returns about 1 s after the ACK
    start = time.monotonic()
    arm_reply = send_command(armable_mav, ARM_DISARM, 1)
    assert arm_reply.result == ACCEPTED, f"Arming refused: {arm_reply.texts}"

    # Act: send nothing and wait, first below the delay, then past it
    early_disarm_s = wait_for_text(
        armable_mav, "Disarming motors", STILL_ARMED_S - (time.monotonic() - start))
    armed_below_delay = is_armed(armable_mav)
    auto_disarm_s = wait_for_text(armable_mav, "Disarming motors", AUTO_DISARM_TIMEOUT_S)

    # Assert
    assert early_disarm_s is None, f"Vehicle disarmed within {STILL_ARMED_S} s"
    assert armed_below_delay, f"HEARTBEAT does not show armed {STILL_ARMED_S} s after arming"
    assert auto_disarm_s is not None, f"No auto-disarm within {AUTO_DISARM_TIMEOUT_S} s"
    assert not is_armed(armable_mav), "HEARTBEAT still shows armed after auto-disarm"
