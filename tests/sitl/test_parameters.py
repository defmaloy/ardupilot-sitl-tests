import math

import allure
import pytest
from pymavlink import mavutil

from helpers.mavlink_constants import ACCEPTED, ARM_DISARM, FAILED
from helpers.mavlink_helpers import (
    PARAM_TOLERANCE, RECONNECT_TIMEOUT_S, is_armed, read_boot_time, read_param, read_param_list,
    reopen_connection, request_param, request_param_by_index, request_restart, send_command, set_param,
    wait_for_disconnect, wait_for_system_status, write_param,
)

# Groups the tests of this file in the Allure report
pytestmark = allure.feature("8. Parameters")

# Reasons in PARAM_ERROR: unknown name or index, not a finite number, read-only parameter
DOES_NOT_EXIST = mavutil.mavlink.MAV_PARAM_ERROR_DOES_NOT_EXIST
VALUE_OUT_OF_RANGE = mavutil.mavlink.MAV_PARAM_ERROR_VALUE_OUT_OF_RANGE
PERMISSION_DENIED = mavutil.mavlink.MAV_PARAM_ERROR_PERMISSION_DENIED

# Decimal parameter, documented range 0 to 10
DECIMAL_PARAM = "PILOT_TKO_ALT_M"

# 8-bit integer parameter
INTEGER_PARAM = "MIS_RESTART"

# Parameter that only the vehicle itself may change: the number of mission items
READ_ONLY_PARAM = "MIS_TOTAL"

# Parameter that is checked before arming, and a value that is not allowed there (documented range 0.5 to 5)
CHECKED_PARAM, UNUSABLE_VALUE = "PILOT_SPD_UP", 0

# Name that no parameter has
UNKNOWN_PARAM = "NO_SUCH_PARAM"

# Value that must survive the restart; the default is 0
SAVED_VALUE = 7.5

# Value inside the documented range that is set before each write, different from all tested values
START_VALUE = 5

# Value that a mission without 3 items does not have
WRONG_MISSION_TOTAL = 3

# Max time to receive the full list (measured ~0.7 s; margin for CI)
LIST_TIMEOUT_S = 30

# Max time until the simulator closes the connection after the restart command (measured below 1 s; margin for CI)
DISCONNECT_TIMEOUT_S = 15

# Max time until the vehicle is ready after the connection is open again (measured ~2 s; margin for CI)
STANDBY_TIMEOUT_S = 30


# Checks that arming is refused with an unusable parameter value, although the write is accepted (EP: invalid value)
@pytest.mark.sitl
def test_arm_refused_with_unusable_value(param_cleanup, armable_mav):
    # Arrange
    assert set_param(armable_mav, CHECKED_PARAM, UNUSABLE_VALUE), f"{CHECKED_PARAM} not set to {UNUSABLE_VALUE}"

    # Act
    reply = send_command(armable_mav, ARM_DISARM, 1)
    armed = is_armed(armable_mav)

    # Assert
    assert reply.result == FAILED, f"Arming was not refused: {reply}"
    assert any(f"Check {CHECKED_PARAM}" in text for text in reply.texts), f"No reason text: {reply}"
    assert not armed, "Vehicle is armed"


# Checks that the full parameter list has no missing and no repeated parameter (error guessing: lost messages)
@pytest.mark.sitl
def test_param_list_is_complete(ready_mav):
    # Arrange: ready_mav is ready to answer

    # Act
    received = read_param_list(ready_mav, LIST_TIMEOUT_S)
    assert received, f"No parameters received within {LIST_TIMEOUT_S} s"
    count = received[0].param_count
    after_last = request_param_by_index(ready_mav, count)

    # Assert
    missing = sorted(set(range(count)) - {msg.param_index for msg in received})
    assert not missing, f"{len(missing)} of {count} parameters not received, first indexes: {missing[:10]}"
    assert len(received) == count, f"{len(received)} messages received, expected {count}"
    names = {msg.param_id for msg in received}
    assert len(names) == count, f"{len(names)} different names, expected {count}"
    assert after_last.errors == [DOES_NOT_EXIST], f"Index {count} after the last one exists: {after_last}"


# Checks that a read-only parameter cannot be written (EP: invalid target)
@pytest.mark.sitl
def test_read_only_param_refused(mission_cleanup, positioned_mav):
    # Arrange: positioned_mav, because the vehicle itself changes the value once when it gets its first position
    before = read_param(positioned_mav, READ_ONLY_PARAM)
    assert before is not None, f"{READ_ONLY_PARAM} not received"
    assert before != WRONG_MISSION_TOTAL, f"{READ_ONLY_PARAM} already has the test value {before}"

    # Act
    reply = write_param(positioned_mav, READ_ONLY_PARAM, WRONG_MISSION_TOTAL)
    after = read_param(positioned_mav, READ_ONLY_PARAM)

    # Assert
    assert reply.errors == [PERMISSION_DENIED], f"Write was not refused: {reply}"
    assert f"Param write denied ({READ_ONLY_PARAM})" in reply.texts, f"No reason text: {reply}"
    assert after == before, f"{READ_ONLY_PARAM} changed from {before} to {after}"


# Checks that values at and outside the documented range are stored without a change (BVA: 0 and 10 are the limits)
@pytest.mark.sitl
@pytest.mark.parametrize("value", [-0.1, 0, 10, 10.1])
def test_documented_range_not_enforced(param_cleanup, ready_mav, value):
    # Arrange
    assert set_param(ready_mav, DECIMAL_PARAM, START_VALUE), f"{DECIMAL_PARAM} not set to {START_VALUE}"

    # Act
    reply = write_param(ready_mav, DECIMAL_PARAM, value)
    stored = read_param(ready_mav, DECIMAL_PARAM)

    # Assert
    assert reply.errors == [], f"Write of {value} was refused: {reply}"
    assert reply.values == [pytest.approx(value, abs=PARAM_TOLERANCE)], f"Wrong answer to {value}: {reply}"
    assert stored == pytest.approx(value, abs=PARAM_TOLERANCE), f"Stored {stored}, expected {value}"


# Checks that a value that does not fit an 8-bit integer is changed to one that fits (BVA: just outside; EP: decimals)
@pytest.mark.sitl
@pytest.mark.parametrize("value, expected", [(128, 127), (-129, -128), (1.5, 1)])
def test_value_fitted_to_integer_param(param_cleanup, ready_mav, value, expected):
    # Arrange
    assert set_param(ready_mav, INTEGER_PARAM, START_VALUE), f"{INTEGER_PARAM} not set to {START_VALUE}"

    # Act
    reply = write_param(ready_mav, INTEGER_PARAM, value)
    stored = read_param(ready_mav, INTEGER_PARAM)

    # Assert
    assert reply.errors == [], f"Write of {value} was refused: {reply}"
    assert reply.values == [expected], f"Wrong answer to {value}, expected {expected}: {reply}"
    assert stored == expected, f"Stored {stored}, expected {expected}"


# Checks that a value that is not a finite number is refused (EP: invalid)
@pytest.mark.sitl
@pytest.mark.parametrize("value", [math.nan, math.inf])
def test_not_finite_value_refused(param_cleanup, ready_mav, value):
    # Arrange
    assert set_param(ready_mav, DECIMAL_PARAM, START_VALUE), f"{DECIMAL_PARAM} not set to {START_VALUE}"

    # Act
    reply = write_param(ready_mav, DECIMAL_PARAM, value)
    stored = read_param(ready_mav, DECIMAL_PARAM)

    # Assert
    assert reply.errors == [VALUE_OUT_OF_RANGE], f"Write of {value} was not refused: {reply}"
    assert stored == START_VALUE, f"{DECIMAL_PARAM} changed from {START_VALUE} to {stored}"


# Checks that reading and writing an unknown name gives an error (EP: invalid name)
@pytest.mark.sitl
@pytest.mark.parametrize("action", ["read", "write"])
def test_unknown_param_refused(ready_mav, action):
    # Arrange: no parameter has the name UNKNOWN_PARAM

    # Act
    if action == "read":
        reply = request_param(ready_mav, UNKNOWN_PARAM)
    else:
        reply = write_param(ready_mav, UNKNOWN_PARAM, 1)

    # Assert
    assert reply.errors == [DOES_NOT_EXIST], f"No error for an unknown name: {reply}"
    assert reply.values == [], f"Value received for an unknown name: {reply}"


# Checks that a changed value survives a restart of the autopilot (state transition: running to restarted); keep it last
# in this file, because the next test waits for the position again
@pytest.mark.sitl
def test_value_survives_restart(param_cleanup, ready_mav):
    # Arrange
    assert set_param(ready_mav, DECIMAL_PARAM, SAVED_VALUE), f"{DECIMAL_PARAM} not set to {SAVED_VALUE}"
    before_ms = read_boot_time(ready_mav)
    assert before_ms is not None, "Time since boot not received before the restart"

    # Act
    result = request_restart(ready_mav)
    assert result == ACCEPTED, f"Restart was not accepted: COMMAND_ACK {result}"
    assert wait_for_disconnect(ready_mav, DISCONNECT_TIMEOUT_S), (
        f"The simulator did not restart: the connection is still open after {DISCONNECT_TIMEOUT_S} s")
    assert reopen_connection(ready_mav, RECONNECT_TIMEOUT_S), (
        f"No connection to the simulator within {RECONNECT_TIMEOUT_S} s after the restart")
    status = wait_for_system_status(ready_mav, mavutil.mavlink.MAV_STATE_STANDBY, STANDBY_TIMEOUT_S)
    after_ms = read_boot_time(ready_mav)
    stored = read_param(ready_mav, DECIMAL_PARAM)

    # Assert
    assert status == mavutil.mavlink.MAV_STATE_STANDBY, f"Vehicle not ready after the restart: last state {status}"
    assert after_ms is not None, "Time since boot not received after the restart"
    assert after_ms < before_ms, f"Time since boot did not start again: {before_ms} ms before, {after_ms} ms after"
    assert stored == SAVED_VALUE, f"{DECIMAL_PARAM} is {stored} after the restart, expected {SAVED_VALUE}"
