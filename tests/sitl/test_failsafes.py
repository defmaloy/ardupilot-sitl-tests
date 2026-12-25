import time

import allure
import pytest

from helpers.flight_constants import (
    ALTITUDE_TOLERANCE_M, BATTERY_DELAY_S, GPS_OFF, GPS_ON, GROUND_TOLERANCE_M, HOVER_ALTITUDE_M, LANDING_TIMEOUT_S,
    MID_THROTTLE_PWM, VOLTAGE_TIMEOUT_S, VOLTAGE_TOLERANCE_V,
)
from helpers.mavlink_constants import ACCEPTED, ARM_DISARM, FAILED
from helpers.mavlink_helpers import (
    hold_throttle, is_armed, record_altitudes, record_flight, reset_battery, send_command, set_mode, set_param,
    wait_for_altitude, wait_for_disarm, wait_for_mode, wait_for_position_lost, wait_for_text, wait_for_voltage,
)

# Groups the tests of this file in the Allure report
pytestmark = allure.feature("5. Failsafes")

# Values of FS_GCS_ENABLE: what to do when the link with the GCS is lost
GCS_NO_ACTION, GCS_RTL, GCS_LAND = 0, 1, 5

# Values of BATT_FS_LOW_ACT and BATT_FS_CRT_ACT: what to do when the battery is low or critical
BATTERY_NO_ACTION, BATTERY_LAND, BATTERY_RTL = 0, 1, 2

# FS_GCS_TIMEOUT: the link is lost this long after our last HEARTBEAT, in seconds
GCS_TIMEOUT_S = 5

# Pause between our HEARTBEAT messages just below the timeout, in seconds
SLOW_HEARTBEAT_S = 4

# How long to watch the slow link, in seconds; long enough for four pauses
SLOW_LINK_WATCH_S = 18

# Battery voltages around the low limit of 10.5 V and below the critical limit of 10.0 V
NORMAL_V, ABOVE_LOW_V, BELOW_LOW_V, BELOW_CRITICAL_V = 12.6, 10.6, 10.4, 9.9

# How long the short voltage drop lasts, in seconds; half of the 3 s delay
SHORT_DROP_S = 1.5

# How long to watch that no failsafe starts, in seconds; longer than the 5 s and 3 s delays plus the reaction
NO_FAILSAFE_WATCH_S = 9

# How long to watch that the mode does not change after the link comes back, in seconds
LINK_BACK_WATCH_S = 4

# Max time from the cause to the failsafe (measured ~5 s for the link, ~3 s for the battery; margin for CI)
FAILSAFE_TIMEOUT_S = 15

# How long to keep recording after the mode change, in seconds; the failsafe text can arrive just after it
TEXT_AFTER_MODE_S = 2

# Max time from the cause to disarm on the ground; must end before the 10 s auto-disarm, which the texts also exclude
GROUND_FAILSAFE_TIMEOUT_S = 9

# Lowest altitude which proves that the vehicle was still landing and not on the ground, in metres
STILL_FLYING_ALTITUDE_M = 2

# Start of the STATUSTEXT warning about a low battery; the voltage follows
LOW_BATTERY_WARNING = "Battery 1 is low"

# Max time from the GPS loss to the lost position and to the failsafe (measured ~7 s and ~8 s; margin for CI)
GPS_FAILSAFE_TIMEOUT_S = 20

# STATUSTEXT messages of the EKF failsafe: with a change to LAND, without a mode change, and at its end
EKF_FAILSAFE_LAND, EKF_FAILSAFE_REPORT = "EKF Failsafe: changed to Land Mode", "EKF Failsafe"
EKF_FAILSAFE_CLEARED = "EKF Failsafe Cleared"

# How long to watch that the mode does not change after the EKF failsafe, in seconds
AFTER_EKF_FAILSAFE_WATCH_S = 6

# How long the failsafe landing runs before the GPS comes back, in seconds
LANDING_WITHOUT_GPS_S = 2

# How long to watch the landing after the failsafe is cleared, in seconds; the vehicle stays high above the ground
LANDING_WITH_GPS_S = 5

# Smallest descent which proves that the landing continues, in metres (measured 1.9 m)
MIN_DESCENT_M = 0.5

# How long to watch the altitude after the return to GUIDED, in seconds
GUIDED_AGAIN_WATCH_S = 4


# Returns only the texts about a failsafe or the battery
def failsafe_texts(texts):
    return [text for text in texts if "failsafe" in text.lower() or text.startswith("Battery")]


# Returns True if all recorded altitudes are close to the hover altitude
def stayed_at_hover(altitudes_m):
    return all(abs(altitude_m - HOVER_ALTITUDE_M) <= ALTITUDE_TOLERANCE_M for altitude_m in altitudes_m)


# Checks the action after the link with the GCS is lost in flight (decision table: FS_GCS_ENABLE 1 and 5)
@pytest.mark.sitl
@pytest.mark.parametrize("action, expected_mode", [(GCS_RTL, "RTL"), (GCS_LAND, "LAND")])
def test_link_lost_in_flight_starts_action(gcs_link, flying_mav, action, expected_mode):
    # Arrange
    assert set_param(flying_mav, "FS_GCS_ENABLE", action), f"FS_GCS_ENABLE not set to {action}"

    # Act
    with record_flight(flying_mav) as record:
        gcs_link.stop()
        mode = wait_for_mode(flying_mav, expected_mode, FAILSAFE_TIMEOUT_S)
        record_altitudes(flying_mav, TEXT_AFTER_MODE_S)

    # Assert
    assert record.modes[0] == "GUIDED", f"Mode changed before the link was lost: {record.modes}"
    assert mode == expected_mode, (
        f"Mode is {mode} {FAILSAFE_TIMEOUT_S} s after the link was lost, expected {expected_mode}")
    assert "GCS Failsafe" in record.texts, f"No link failsafe reported: {record.texts}"
    assert is_armed(flying_mav), "Motors disarmed in flight"


# Checks that a lost link changes nothing when the action is switched off (decision table: FS_GCS_ENABLE 0)
@pytest.mark.sitl
def test_link_lost_in_flight_without_action(gcs_link, flying_mav):
    # Arrange: flying_mav can still be climbing just below HOVER_ALTITUDE_M, so let it settle first
    assert set_param(flying_mav, "FS_GCS_ENABLE", GCS_NO_ACTION), "FS_GCS_ENABLE not set to 0"
    record_altitudes(flying_mav, LINK_BACK_WATCH_S)

    # Act
    with record_flight(flying_mav) as record:
        gcs_link.stop()
        record_altitudes(flying_mav, NO_FAILSAFE_WATCH_S)

    # Assert
    assert set(record.modes) == {"GUIDED"}, f"Mode changed after the link was lost: {record.modes}"
    assert not failsafe_texts(record.texts), f"Failsafe reported: {record.texts}"
    assert record.altitudes_m, "No altitude received after the link was lost"
    assert stayed_at_hover(record.altitudes_m), f"Altitude not held: {record.altitudes_m}"
    assert is_armed(flying_mav), "Motors disarmed in flight"


# Checks that pauses shorter than the timeout do not start the failsafe (BVA: below the boundary)
@pytest.mark.sitl
def test_link_pause_below_timeout(gcs_link, flying_mav):
    # Arrange
    assert set_param(flying_mav, "FS_GCS_ENABLE", GCS_RTL), "FS_GCS_ENABLE not set to 1"

    # Act
    with record_flight(flying_mav) as record:
        first = len(gcs_link.sent_at_s)
        gcs_link.start(interval_s=SLOW_HEARTBEAT_S)
        record_altitudes(flying_mav, SLOW_LINK_WATCH_S)
        sent_at_s = gcs_link.sent_at_s[first:]

    # Assert: the pauses must be near the boundary, or the test proves nothing
    pauses_s = [after - before for before, after in zip(sent_at_s, sent_at_s[1:])]
    assert len(pauses_s) >= 3, f"Too few HEARTBEAT pauses: {pauses_s}"
    assert SLOW_HEARTBEAT_S <= min(pauses_s) and max(pauses_s) < GCS_TIMEOUT_S, (
        f"Test problem: pauses are not between {SLOW_HEARTBEAT_S} s and {GCS_TIMEOUT_S} s: {pauses_s}")
    assert set(record.modes) == {"GUIDED"}, f"Mode changed: {record.modes}"
    assert not failsafe_texts(record.texts), f"Failsafe reported: {record.texts}"
    assert is_armed(flying_mav), "Motors disarmed in flight"


# Checks that the failsafe ends when the link comes back, but RTL continues (state transition: failsafe to cleared)
@pytest.mark.sitl
def test_link_back_keeps_rtl(gcs_link, flying_mav):
    # Arrange
    assert set_param(flying_mav, "FS_GCS_ENABLE", GCS_RTL), "FS_GCS_ENABLE not set to 1"
    gcs_link.stop()
    mode = wait_for_mode(flying_mav, "RTL", FAILSAFE_TIMEOUT_S)
    assert mode == "RTL", f"Mode is {mode} after the link was lost, expected RTL"

    # Act
    with record_flight(flying_mav) as record:
        gcs_link.start()
        cleared_s = wait_for_text(flying_mav, "GCS Failsafe Cleared", FAILSAFE_TIMEOUT_S)
        record_altitudes(flying_mav, LINK_BACK_WATCH_S)

    # Assert
    assert cleared_s is not None, f"Failsafe not cleared after the link came back: {record.texts}"
    assert set(record.modes) == {"RTL"}, f"Mode changed after the link came back: {record.modes}"
    assert is_armed(flying_mav), "Motors disarmed in flight"


# Checks that a lost link disarms the vehicle on the ground (state transition: armed to disarmed)
@pytest.mark.sitl
def test_link_lost_on_ground_disarms(gcs_link, guided_mav):
    # Arrange: guided_mav is armed in GUIDED on the ground
    assert set_param(guided_mav, "FS_GCS_ENABLE", GCS_RTL), "FS_GCS_ENABLE not set to 1"
    assert is_armed(guided_mav), "Vehicle is not armed before the link is lost"

    # Act
    gcs_link.stop()
    disarmed_s = wait_for_text(guided_mav, "GCS Failsafe - Disarming", GROUND_FAILSAFE_TIMEOUT_S)

    # Assert: the text names the failsafe, so the 10 s auto-disarm cannot make the test pass
    assert disarmed_s is not None, f"No disarm by the link failsafe within {GROUND_FAILSAFE_TIMEOUT_S} s"
    assert not is_armed(guided_mav), "HEARTBEAT still shows armed"


# Checks that arming is refused, with a reason, while the link is lost (state transition: refused)
@pytest.mark.sitl
def test_arm_refused_without_link(gcs_link, positioned_mav):
    # Arrange
    assert set_param(positioned_mav, "FS_GCS_ENABLE", GCS_RTL), "FS_GCS_ENABLE not set to 1"
    gcs_link.stop()
    failsafe_s = wait_for_text(positioned_mav, "GCS Failsafe", FAILSAFE_TIMEOUT_S)
    assert failsafe_s is not None, f"No link failsafe within {FAILSAFE_TIMEOUT_S} s"

    # Act
    reply = send_command(positioned_mav, ARM_DISARM, 1)

    # Assert
    assert reply.result == FAILED, f"Arming without a link was not refused: {reply}"
    assert "Arm: GCS failsafe on" in reply.texts, reply.texts
    assert not is_armed(positioned_mav), "Motors armed without a link"


# Checks the action at a low voltage in flight (decision table: BATT_FS_LOW_ACT 2 and 1)
@pytest.mark.sitl
@pytest.mark.parametrize("action, expected_mode", [(BATTERY_RTL, "RTL"), (BATTERY_LAND, "LAND")])
def test_low_battery_in_flight_starts_action(gcs_link, flying_mav, action, expected_mode):
    # Arrange
    assert set_param(flying_mav, "BATT_FS_LOW_ACT", action), f"BATT_FS_LOW_ACT not set to {action}"

    # Act
    with record_flight(flying_mav) as record:
        voltage_set = set_param(flying_mav, "SIM_BATT_VOLTAGE", BELOW_LOW_V)
        mode = wait_for_mode(flying_mav, expected_mode, FAILSAFE_TIMEOUT_S)
        record_altitudes(flying_mav, TEXT_AFTER_MODE_S)

    # Assert
    assert voltage_set, f"Voltage not set to {BELOW_LOW_V} V"
    assert record.modes[0] == "GUIDED", f"Mode changed before the failsafe: {record.modes}"
    assert mode == expected_mode, (
        f"Mode is {mode} {FAILSAFE_TIMEOUT_S} s after the voltage drop, expected {expected_mode}")
    assert "Battery Failsafe" in record.texts, f"No battery failsafe reported: {record.texts}"
    assert is_armed(flying_mav), "Motors disarmed in flight"


# Checks that a low voltage gives only a warning when the action is switched off (decision table: BATT_FS_LOW_ACT 0)
@pytest.mark.sitl
def test_low_battery_in_flight_only_warns(gcs_link, flying_mav):
    # Arrange: flying_mav can still be climbing just below HOVER_ALTITUDE_M, so let it settle first
    assert set_param(flying_mav, "BATT_FS_LOW_ACT", BATTERY_NO_ACTION), "BATT_FS_LOW_ACT not set to 0"
    record_altitudes(flying_mav, LINK_BACK_WATCH_S)

    # Act
    with record_flight(flying_mav) as record:
        voltage_set = set_param(flying_mav, "SIM_BATT_VOLTAGE", BELOW_LOW_V)
        record_altitudes(flying_mav, NO_FAILSAFE_WATCH_S)

    # Assert
    assert voltage_set, f"Voltage not set to {BELOW_LOW_V} V"
    assert any(text.startswith(LOW_BATTERY_WARNING) for text in record.texts), (
        f"No low battery warning: {record.texts}")
    assert set(record.modes) == {"GUIDED"}, f"Mode changed: {record.modes}"
    assert record.altitudes_m, "No altitude received after the voltage drop"
    assert stayed_at_hover(record.altitudes_m), f"Altitude not held: {record.altitudes_m}"
    assert is_armed(flying_mav), "Motors disarmed in flight"


# Checks that a voltage just above the low limit does not start the failsafe (BVA: above the boundary)
@pytest.mark.sitl
def test_voltage_above_limit(gcs_link, flying_mav):
    # Arrange
    assert set_param(flying_mav, "BATT_FS_LOW_ACT", BATTERY_RTL), "BATT_FS_LOW_ACT not set to 2"

    # Act
    assert set_param(flying_mav, "SIM_BATT_VOLTAGE", ABOVE_LOW_V), f"Voltage not set to {ABOVE_LOW_V} V"
    voltage_v = wait_for_voltage(flying_mav, ABOVE_LOW_V, VOLTAGE_TOLERANCE_V, VOLTAGE_TIMEOUT_S)
    with record_flight(flying_mav) as record:
        record_altitudes(flying_mav, NO_FAILSAFE_WATCH_S)

    # Assert: the voltage must be near the limit the whole time, or the test proves nothing
    assert voltage_v is not None, "No voltage received"
    assert record.voltages_v, "No voltage received while watching"
    assert all(abs(seen_v - ABOVE_LOW_V) <= VOLTAGE_TOLERANCE_V for seen_v in record.voltages_v), (
        f"Test problem: voltage is not {ABOVE_LOW_V} V: {record.voltages_v}")
    assert set(record.modes) == {"GUIDED"}, f"Mode changed: {record.modes}"
    assert not failsafe_texts(record.texts), f"Failsafe reported: {record.texts}"
    assert is_armed(flying_mav), "Motors disarmed in flight"


# Checks that a voltage drop shorter than the delay does not start the failsafe (BVA: below the boundary)
@pytest.mark.sitl
def test_short_voltage_drop(gcs_link, flying_mav):
    # Arrange
    assert set_param(flying_mav, "BATT_FS_LOW_ACT", BATTERY_RTL), "BATT_FS_LOW_ACT not set to 2"

    # Act
    with record_flight(flying_mav) as record:
        start = time.monotonic()
        dropped = set_param(flying_mav, "SIM_BATT_VOLTAGE", BELOW_LOW_V)
        record_altitudes(flying_mav, SHORT_DROP_S)
        restored = set_param(flying_mav, "SIM_BATT_VOLTAGE", NORMAL_V)
        drop_s = time.monotonic() - start
        record_altitudes(flying_mav, NO_FAILSAFE_WATCH_S)

    # Assert: the drop must be seen by the autopilot, or the test proves nothing
    assert dropped and restored, f"Voltage not changed: dropped={dropped}, restored={restored}"
    assert drop_s < BATTERY_DELAY_S, f"Test problem: the drop lasted {drop_s} s, not under {BATTERY_DELAY_S} s"
    assert any(abs(seen_v - BELOW_LOW_V) <= VOLTAGE_TOLERANCE_V for seen_v in record.voltages_v), (
        f"Test problem: the autopilot did not measure {BELOW_LOW_V} V: {record.voltages_v}")
    assert set(record.modes) == {"GUIDED"}, f"Mode changed: {record.modes}"
    assert not failsafe_texts(record.texts), f"Failsafe reported: {record.texts}"
    assert is_armed(flying_mav), "Motors disarmed in flight"


# Checks that a critical voltage during RTL changes the action to LAND (state transition: low to critical)
@pytest.mark.sitl
def test_low_then_critical_battery(gcs_link, flying_mav):
    # Arrange
    assert set_param(flying_mav, "BATT_FS_LOW_ACT", BATTERY_RTL), "BATT_FS_LOW_ACT not set to 2"
    assert set_param(flying_mav, "BATT_FS_CRT_ACT", BATTERY_LAND), "BATT_FS_CRT_ACT not set to 1"

    # Act
    low_set = set_param(flying_mav, "SIM_BATT_VOLTAGE", BELOW_LOW_V)
    low_mode = wait_for_mode(flying_mav, "RTL", FAILSAFE_TIMEOUT_S)
    critical_set = set_param(flying_mav, "SIM_BATT_VOLTAGE", BELOW_CRITICAL_V)
    critical_mode = wait_for_mode(flying_mav, "LAND", FAILSAFE_TIMEOUT_S)

    # Assert
    assert low_set and critical_set, f"Voltage not changed: low={low_set}, critical={critical_set}"
    assert low_mode == "RTL", f"Mode is {low_mode} at {BELOW_LOW_V} V, expected RTL"
    assert critical_mode == "LAND", f"Mode is {critical_mode} at {BELOW_CRITICAL_V} V, expected LAND"
    assert is_armed(flying_mav), "Motors disarmed in flight"


# Checks that a low battery disarms the vehicle on the ground (state transition: armed to disarmed)
@pytest.mark.sitl
def test_low_battery_on_ground_disarms(gcs_link, guided_mav):
    # Arrange: guided_mav is armed in GUIDED on the ground
    assert set_param(guided_mav, "BATT_FS_LOW_ACT", BATTERY_RTL), "BATT_FS_LOW_ACT not set to 2"
    assert is_armed(guided_mav), "Vehicle is not armed before the voltage drop"

    # Act
    voltage_set = set_param(guided_mav, "SIM_BATT_VOLTAGE", BELOW_LOW_V)
    disarmed_s = wait_for_text(guided_mav, "Battery Failsafe - Disarming", GROUND_FAILSAFE_TIMEOUT_S)

    # Assert: the text names the failsafe, so the 10 s auto-disarm cannot make the test pass
    assert voltage_set, f"Voltage not set to {BELOW_LOW_V} V"
    assert disarmed_s is not None, f"No disarm by the battery failsafe within {GROUND_FAILSAFE_TIMEOUT_S} s"
    assert not is_armed(guided_mav), "HEARTBEAT still shows armed"


# Checks that arming stays refused after a low battery until the battery is reset (error guessing: voltage is normal again)
@pytest.mark.sitl
def test_arm_refused_until_battery_reset(gcs_link, guided_mav):
    # Arrange: start the failsafe on the ground, then make the voltage normal again
    assert set_param(guided_mav, "SIM_BATT_VOLTAGE", BELOW_LOW_V), f"Voltage not set to {BELOW_LOW_V} V"
    failsafe_s = wait_for_text(guided_mav, "Battery Failsafe - Disarming", GROUND_FAILSAFE_TIMEOUT_S)
    assert failsafe_s is not None, f"No battery failsafe within {GROUND_FAILSAFE_TIMEOUT_S} s"
    assert set_param(guided_mav, "SIM_BATT_VOLTAGE", NORMAL_V), f"Voltage not set to {NORMAL_V} V"
    voltage_v = wait_for_voltage(guided_mav, NORMAL_V, VOLTAGE_TOLERANCE_V, VOLTAGE_TIMEOUT_S)
    assert voltage_v is not None and abs(voltage_v - NORMAL_V) <= VOLTAGE_TOLERANCE_V, (
        f"Voltage is {voltage_v} V, expected {NORMAL_V} V")

    # Act
    refused_reply = send_command(guided_mav, ARM_DISARM, 1)
    armed_before_reset = is_armed(guided_mav)
    reset_reply = reset_battery(guided_mav)
    accepted_reply = send_command(guided_mav, ARM_DISARM, 1)
    armed_after_reset = is_armed(guided_mav)

    # Assert
    assert refused_reply.result == FAILED, f"Arming after a low battery was not refused: {refused_reply}"
    assert "Arm: Battery failsafe" in refused_reply.texts, refused_reply.texts
    assert not armed_before_reset, "Motors armed before the battery reset"
    assert reset_reply.result == ACCEPTED, f"Battery reset refused: {reset_reply}"
    assert accepted_reply.result == ACCEPTED, f"Arming after the battery reset refused: {accepted_reply}"
    assert armed_after_reset, "HEARTBEAT does not show armed after the battery reset"


# Checks that a lost link does not stop a landing started by the battery (decision table: battery LAND, then link RTL)
@pytest.mark.sitl
def test_link_lost_during_battery_landing(gcs_link, flying_mav):
    # Arrange
    assert set_param(flying_mav, "FS_GCS_ENABLE", GCS_RTL), "FS_GCS_ENABLE not set to 1"
    assert set_param(flying_mav, "BATT_FS_LOW_ACT", BATTERY_LAND), "BATT_FS_LOW_ACT not set to 1"
    assert set_param(flying_mav, "SIM_BATT_VOLTAGE", BELOW_LOW_V), f"Voltage not set to {BELOW_LOW_V} V"
    mode = wait_for_mode(flying_mav, "LAND", FAILSAFE_TIMEOUT_S)
    assert mode == "LAND", f"Mode is {mode} at {BELOW_LOW_V} V, expected LAND"

    # Act
    with record_flight(flying_mav) as record:
        gcs_link.stop()
        failsafe_s = wait_for_text(
            flying_mav, "GCS + Battery Failsafe - Continuing Landing", FAILSAFE_TIMEOUT_S)
        altitude_at_failsafe_m = record.altitudes_m[-1] if record.altitudes_m else None
        disarmed = wait_for_disarm(flying_mav, LANDING_TIMEOUT_S)

    # Assert: the link failsafe must start in the air, or there was no landing to continue
    assert failsafe_s is not None, f"No link failsafe during the landing: {record.texts}"
    assert altitude_at_failsafe_m is not None, "No altitude received before the link failsafe"
    assert altitude_at_failsafe_m >= STILL_FLYING_ALTITUDE_M, (
        f"Link failsafe started too late, at {altitude_at_failsafe_m} m")
    assert set(record.modes) == {"LAND"}, f"Mode changed during the landing: {record.modes}"
    assert disarmed, f"Vehicle did not land and disarm within {LANDING_TIMEOUT_S} s"
    assert abs(record.altitudes_m[-1]) <= GROUND_TOLERANCE_M, (
        f"Vehicle disarmed at {record.altitudes_m[-1]} m, not on the ground")


# Checks that a low battery changes RTL to LAND after a lost link (decision table: link RTL, then battery LAND)
@pytest.mark.sitl
def test_low_battery_during_link_rtl(gcs_link, flying_mav):
    # Arrange
    assert set_param(flying_mav, "FS_GCS_ENABLE", GCS_RTL), "FS_GCS_ENABLE not set to 1"
    assert set_param(flying_mav, "BATT_FS_LOW_ACT", BATTERY_LAND), "BATT_FS_LOW_ACT not set to 1"
    gcs_link.stop()
    link_mode = wait_for_mode(flying_mav, "RTL", FAILSAFE_TIMEOUT_S)
    assert link_mode == "RTL", f"Mode is {link_mode} after the link was lost, expected RTL"

    # Act
    with record_flight(flying_mav) as record:
        voltage_set = set_param(flying_mav, "SIM_BATT_VOLTAGE", BELOW_LOW_V)
        mode = wait_for_mode(flying_mav, "LAND", FAILSAFE_TIMEOUT_S)
        record_altitudes(flying_mav, TEXT_AFTER_MODE_S)

    # Assert
    assert voltage_set, f"Voltage not set to {BELOW_LOW_V} V"
    assert mode == "LAND", f"Mode is {mode} at {BELOW_LOW_V} V, expected LAND"
    assert "Battery Failsafe" in record.texts, f"No battery failsafe reported: {record.texts}"
    assert is_armed(flying_mav), "Motors disarmed in flight"


# Checks that a lost GPS in GUIDED starts a landing, which ends on the ground (state transition: GUIDED to LAND)
@pytest.mark.sitl
def test_gps_lost_in_guided_lands(gps_cleanup, flying_mav):
    # Arrange: flying_mav hovers in GUIDED, which needs a position

    # Act: armed at the ground means that the vehicle landed and did not fall
    with record_flight(flying_mav) as record:
        gps_off = set_param(flying_mav, "SIM_GPS1_ENABLE", GPS_OFF)
        mode = wait_for_mode(flying_mav, "LAND", GPS_FAILSAFE_TIMEOUT_S)
        ground_m = wait_for_altitude(flying_mav, 0, GROUND_TOLERANCE_M, LANDING_TIMEOUT_S)
        armed_at_ground = is_armed(flying_mav)
        disarmed = wait_for_disarm(flying_mav, LANDING_TIMEOUT_S)

    # Assert: the text proves that the GPS loss caused the landing
    assert gps_off, "GPS not switched off"
    assert record.modes[0] == "GUIDED", f"Mode changed before the GPS loss: {record.modes}"
    assert mode == "LAND", f"Mode is {mode} {GPS_FAILSAFE_TIMEOUT_S} s after the GPS loss, expected LAND"
    assert EKF_FAILSAFE_LAND in record.texts, f"No EKF failsafe with a landing reported: {record.texts}"
    assert ground_m is not None and abs(ground_m) <= GROUND_TOLERANCE_M, (
        f"Ground not reached within {LANDING_TIMEOUT_S} s: last altitude {ground_m} m")
    assert armed_at_ground, "Motors disarmed before the vehicle reached the ground"
    assert disarmed, f"Vehicle did not disarm within {LANDING_TIMEOUT_S} s after reaching the ground"


# Checks that a lost GPS is only reported in ALT_HOLD, which needs no position (decision table: mode without a position)
@pytest.mark.sitl
def test_gps_lost_in_alt_hold_keeps_flying(gps_cleanup, flying_mav):
    # Arrange: flying_mav can still be climbing just below HOVER_ALTITUDE_M, so let it settle first
    record_altitudes(flying_mav, LINK_BACK_WATCH_S)
    with hold_throttle(flying_mav, MID_THROTTLE_PWM) as throttle_applied:
        assert throttle_applied, "Throttle override not applied"
        mode_reply = set_mode(flying_mav, "ALT_HOLD")
        assert mode_reply.result == ACCEPTED, f"Mode change to ALT_HOLD refused: {mode_reply}"

        # Act
        with record_flight(flying_mav) as record:
            gps_off = set_param(flying_mav, "SIM_GPS1_ENABLE", GPS_OFF)
            failsafe_s = wait_for_text(flying_mav, EKF_FAILSAFE_REPORT, GPS_FAILSAFE_TIMEOUT_S)
            record_altitudes(flying_mav, AFTER_EKF_FAILSAFE_WATCH_S)
        armed_after = is_armed(flying_mav)

    # Assert: the text proves that the autopilot noticed the GPS loss, or the test proves nothing
    assert gps_off, "GPS not switched off"
    assert set(record.modes) == {"ALT_HOLD"}, f"Mode changed after the GPS loss: {record.modes}"
    assert failsafe_s is not None, f"No EKF failsafe within {GPS_FAILSAFE_TIMEOUT_S} s: {record.texts}"
    assert record.altitudes_m, "No altitude received after the GPS loss"
    assert stayed_at_hover(record.altitudes_m), f"Altitude not held: {record.altitudes_m}"
    assert armed_after, "Motors disarmed in flight"


# Checks that the landing continues when the GPS comes back, until GUIDED is requested (state transition: failsafe to cleared)
@pytest.mark.sitl
def test_gps_back_keeps_landing(gps_cleanup, flying_mav):
    # Arrange
    assert set_param(flying_mav, "SIM_GPS1_ENABLE", GPS_OFF), "GPS not switched off"
    mode = wait_for_mode(flying_mav, "LAND", GPS_FAILSAFE_TIMEOUT_S)
    assert mode == "LAND", f"Mode is {mode} after the GPS loss, expected LAND"
    record_altitudes(flying_mav, LANDING_WITHOUT_GPS_S)

    # Act
    with record_flight(flying_mav) as landing:
        gps_on = set_param(flying_mav, "SIM_GPS1_ENABLE", GPS_ON)
        cleared_s = wait_for_text(flying_mav, EKF_FAILSAFE_CLEARED, GPS_FAILSAFE_TIMEOUT_S)
        landing_altitudes_m = record_altitudes(flying_mav, LANDING_WITH_GPS_S)
    guided_reply = set_mode(flying_mav, "GUIDED")
    with record_flight(flying_mav) as guided:
        record_altitudes(flying_mav, GUIDED_AGAIN_WATCH_S)

    # Assert
    assert gps_on, "GPS not switched on"
    assert cleared_s is not None, f"Failsafe not cleared after the GPS came back: {landing.texts}"
    assert set(landing.modes) == {"LAND"}, f"Mode changed after the GPS came back: {landing.modes}"
    assert landing_altitudes_m, "No altitude received after the failsafe was cleared"
    descent_m = landing_altitudes_m[0] - landing_altitudes_m[-1]
    assert descent_m >= MIN_DESCENT_M, f"Landing did not continue: descent {descent_m} m"
    assert guided_reply.result == ACCEPTED, f"Return to GUIDED refused: {guided_reply}"
    assert set(guided.modes) == {"GUIDED"}, f"Mode is not GUIDED after the return: {guided.modes}"
    assert guided.altitudes_m, "No altitude received after the return to GUIDED"
    assert min(guided.altitudes_m) >= STILL_FLYING_ALTITUDE_M, f"Vehicle was too low: {guided.altitudes_m}"
    assert max(guided.altitudes_m) - min(guided.altitudes_m) <= ALTITUDE_TOLERANCE_M, (
        f"Altitude not held in GUIDED: {guided.altitudes_m}")
    assert is_armed(flying_mav), "Motors disarmed in flight"


# Checks that an armed vehicle without GPS can enter ALT_HOLD but not GUIDED (EP: modes without and with a position)
@pytest.mark.sitl
def test_mode_change_on_ground_without_gps(gps_cleanup, positioned_mav):
    # Arrange: lose the position before arming, because the vehicle disarms by itself 10 s after it
    assert set_param(positioned_mav, "SIM_GPS1_ENABLE", GPS_OFF), "GPS not switched off"
    assert wait_for_position_lost(positioned_mav, GPS_FAILSAFE_TIMEOUT_S), (
        f"Position not lost within {GPS_FAILSAFE_TIMEOUT_S} s after the GPS loss")
    arm_reply = send_command(positioned_mav, ARM_DISARM, 1)
    assert arm_reply.result == ACCEPTED, f"Arming in STABILIZE refused: {arm_reply}"

    # Act: is_armed reads a new heartbeat, which also updates flightmode
    guided_reply = set_mode(positioned_mav, "GUIDED")
    armed_after_guided, mode_after_guided = is_armed(positioned_mav), positioned_mav.flightmode
    alt_hold_reply = set_mode(positioned_mav, "ALT_HOLD")
    armed_after_alt_hold, mode_after_alt_hold = is_armed(positioned_mav), positioned_mav.flightmode

    # Assert
    assert guided_reply.result == FAILED, f"GUIDED without a position was not refused: {guided_reply}"
    assert "Mode change to Guided failed: requires position" in guided_reply.texts, guided_reply.texts
    assert armed_after_guided, "Vehicle disarmed after the refused mode change"
    assert mode_after_guided == "STABILIZE", f"Mode is {mode_after_guided}, expected STABILIZE"
    assert alt_hold_reply.result == ACCEPTED, f"ALT_HOLD without a position refused: {alt_hold_reply}"
    assert armed_after_alt_hold, "Vehicle disarmed after the change to ALT_HOLD"
    assert mode_after_alt_hold == "ALT_HOLD", f"Mode is {mode_after_alt_hold}, expected ALT_HOLD"
