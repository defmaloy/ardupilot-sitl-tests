# Area 5: failsafes

Tests: `tests/sitl/test_failsafes.py`

A failsafe is what the vehicle does by itself when something goes wrong.

## Lost link with the GCS (Ground Control Station)

| ID | What is checked | Technique | Condition | Expected result | Test |
|---|---|---|---|---|---|
| A5-01 | Action after the link is lost | Decision table | In flight, `FS_GCS_ENABLE` = 1, 5, 0 | RTL, LAND, stays in GUIDED | `test_link_lost_in_flight_starts_action`, `test_link_lost_in_flight_without_action` |
| A5-02 | Pause shorter than the timeout | BVA | A HEARTBEAT every 4 s, timeout 5 s | No failsafe, stays in GUIDED | `test_link_pause_below_timeout` |
| A5-03 | The link comes back | State transition | After RTL started | "GCS Failsafe Cleared", stays in RTL | `test_link_back_keeps_rtl` |
| A5-04 | Link lost on the ground | State transition | Armed, not flying | Disarms | `test_link_lost_on_ground_disarms` |
| A5-05 | Arming without a link | State transition | Failsafe active | FAILED, "GCS failsafe on" | `test_arm_refused_without_link` |

## Low battery

The low limit is 10.5 V. The critical limit is set to 10.0 V, and the delay to 3 s instead of 10 s, to keep the tests short.

| ID | What is checked | Technique | Condition | Expected result | Test |
|---|---|---|---|---|---|
| A5-06 | Action at low voltage | Decision table | In flight, 10.4 V, `BATT_FS_LOW_ACT` = 2, 1, 0 | RTL, LAND, stays in GUIDED with a warning | `test_low_battery_in_flight_starts_action`, `test_low_battery_in_flight_only_warns` |
| A5-07 | Voltage just above the limit | BVA | 10.6 V | No failsafe | `test_voltage_above_limit` |
| A5-08 | Voltage drop shorter than the delay | BVA | 10.4 V for about 1.5 s | No failsafe | `test_short_voltage_drop` |
| A5-09 | Low, then critical | State transition | 10.4 V, then 9.9 V | RTL, then LAND | `test_low_then_critical_battery` |
| A5-10 | Low battery on the ground | State transition | Armed, not flying | Disarms | `test_low_battery_on_ground_disarms` |
| A5-11 | Arming after a low battery | Error guessing | Voltage is normal again | FAILED, "Battery failsafe", until the battery is reset | `test_arm_refused_until_battery_reset` |

## Both at once

| ID | What is checked | Technique | Condition | Expected result | Test |
|---|---|---|---|---|---|
| A5-12 | Low battery, then lost link | Decision table | LAND because of the battery, link action = RTL | Keeps landing | `test_link_lost_during_battery_landing` |
| A5-13 | Lost link, then low battery | Decision table | RTL because of the link, battery action = LAND | Changes to LAND | `test_low_battery_during_link_rtl` |

## Lost GPS (Global Positioning System)

`SIM_GPS1_ENABLE` = 0 switches the simulated GPS off. The position estimate is lost about 7 s later, and the failsafe of the position estimator, the EKF (Extended Kalman Filter), starts at about 8 s. In every row, `FS_EKF_ACTION` = 1 (the default: LAND, but only in modes that need a position). Rows are in order of risk.

| ID | What is checked | Technique | Condition | Expected result | Test |
|---|---|---|---|---|---|
| A5-14 | GPS lost in a mode that needs a position | State transition | Hover at 10 m in GUIDED, GPS off | LAND after about 8 s, "EKF Failsafe: changed to Land Mode"; reaches the ground still armed, then disarms (about 35 s after the loss) | `test_gps_lost_in_guided_lands` |
| A5-15 | GPS lost in a mode that does not need a position | Decision table | Hover at 10 m in ALT_HOLD, throttle stick in the middle, GPS off for 14 s | "EKF Failsafe" after about 8 s without a mode change; stays armed in ALT_HOLD, altitude held within 0.5 m | `test_gps_lost_in_alt_hold_keeps_flying` |
| A5-16 | GPS comes back during the failsafe landing | State transition | As A5-14, GPS on 2 s after LAND started, then GUIDED after 6 s | "EKF Failsafe Cleared" after about 1 s; stays in LAND and descends; then GUIDED is ACCEPTED and the altitude is held | `test_gps_back_keeps_landing` |
| A5-17 | Mode changes on the ground without GPS | EP, valid and invalid | GPS off, position lost, then armed in STABILIZE; to GUIDED, then to ALT_HOLD | GUIDED: FAILED, "Mode change to Guided failed: requires position", stays armed in STABILIZE. ALT_HOLD: ACCEPTED, stays armed | `test_mode_change_on_ground_without_gps` |

## Decisions

- **Cleanup fixture:** a failsafe stays active after a test and blocks arming. The cleanup restores the link, the voltage and the parameters, resets the battery and checks that no failsafe is active. The link is restored before `FS_GCS_ENABLE` is set to 0, because the failsafe is not cleared while it is disabled.
- **Deliberate faults:** A5-01 (the action after a lost link is switched off) and A5-09 (the critical action is switched off).
- **A5-14 to A5-16 do not check the horizontal position:** without GPS the vehicle drifts and its reported position is wrong. Measured with the simulator's true position: about 1 m until LAND starts and 6.5 m until the ground, without wind.
- **A5-14 and A5-15 must prove the GPS loss:** both fail without their "EKF Failsafe" text. Otherwise A5-15 would also pass with the GPS on.
- **The text "EKF variance" is not checked:** the vehicle sends it at most once in 30 s. The "EKF Failsafe" texts have no such limit.
- **A5-17 arms only after the position is lost** (`EKF_STATUS_REPORT` shows no absolute and no predicted position). The vehicle disarms by itself about 10 s after arming, so there is no time to lose the position after it.
- **A5-17 must be armed:** a disarmed vehicle accepts every tested mode without GPS, also GUIDED, LOITER, AUTO and RTL. There the arming check protects it.
- **Deliberate faults for lost GPS:** A5-14 (`FS_EKF_ACTION` = 0, only a report) and A5-15 (`FS_EKF_ACTION` = 3, LAND from all modes). Both tests must fail.

## Cleanup after lost GPS

The cleanup runs after the landing. LAND works without GPS, so a failed test can land too.

1. Set `SIM_GPS1_ENABLE` back to 1. The value is saved in the vehicle and would survive a restart.
2. Wait for the position (measured: 0.5 s), for pre-arm checks without a reason to refuse, and for STANDBY (measured: about 2 s). Until the failsafe is cleared, the status is CRITICAL.
3. Arm once in STABILIZE with the good position and disarm. This repairs SMART_RTL for later tests, for example A2-02 (the reason is in "Left out" below). Measured: after this step SMART_RTL is accepted and arming works.

Measured after the cleanup steps 1 and 2: the reported position is within 0.02 m of the true one.

## Left out for lost GPS

| What | Why |
|---|---|
| Arming without GPS (measured: LOITER and GUIDED are FAILED with "GPS 1: Bad fix", STABILIZE and ALT_HOLD are ACCEPTED) | A pre-arm check, not a mode change. First candidate to add |
| LOITER in flight (measured: LAND after about 8 s) and RTL in flight (measured: the same) | The same decision in the code as A5-14 |
| Loss shorter than the reaction time (measured: 4 s, no reaction, stays in GUIDED) | Lower risk than the rows above. Second candidate to add |
| GPS lost during a normal LAND (measured: only "EKF Failsafe", the landing continues and the vehicle disarms) | Low risk, the vehicle is already landing |
| SMART_RTL after a GPS loss (measured: refused with "init failed", or, after arming without GPS, an internal error that blocks arming until a restart) | ArduPilot already knows the internal error: [#17416](https://github.com/ArduPilot/ardupilot/issues/17416), [#22780](https://github.com/ArduPilot/ardupilot/issues/22780), proposed fix [#35755](https://github.com/ArduPilot/ardupilot/pull/35755). SMART_RTL flies back along a path that is saved from the moment of arming. Arming without a position clears this path, but SMART_RTL can still be entered with the empty path. So the cleanup arms and disarms once with a good position: this saves a new start point |
| Other modes on the ground (measured: LOITER, POSHOLD, RTL, AUTO, CIRCLE and BRAKE are FAILED) and mode changes in flight without GPS (measured: LOITER, GUIDED and RTL are FAILED) | The same check in the code as A5-17 |
| GPS lost while armed on the ground | The failsafe starts only about 8 s after the loss, too close to the automatic disarm at 10 s |
| `FS_EKF_ACTION` = 0, 2 and 3 | Not default settings. Measured only as deliberate faults: with 0 the vehicle stays in GUIDED, with 3 it changes from ALT_HOLD to LAND. 2 (ALT_HOLD) is not measured |
| Dead reckoning (`FS_DR_ENABLE`), wrong GPS position, a second GPS | Dead reckoning did not start in any measurement. The others are separate features, not measured |
