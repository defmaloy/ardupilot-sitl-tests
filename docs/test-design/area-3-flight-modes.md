# Area 3: flight modes

Tests: `tests/sitl/test_flight_modes.py`

| ID | What is checked | Technique | Condition | Expected result | Test |
|---|---|---|---|---|---|
| A3-01 | Entering each mode while disarmed | EP, valid | STABILIZE, ALT_HOLD, LOITER, GUIDED, AUTO, RTL, LAND | ACCEPTED, new mode, stays disarmed | `test_mode_accepted_while_disarmed` |
| A3-02 | Leaving STABILIZE while armed | State transition | On the ground, to ALT_HOLD, LOITER, GUIDED, RTL | ACCEPTED, new mode, stays armed | `test_mode_accepted_while_armed` |
| A3-03 | Returning to STABILIZE while armed | State transition | On the ground, from GUIDED, zero throttle | ACCEPTED, stays armed | `test_return_to_stabilize_while_armed` |
| A3-04 | LAND on the ground | State transition | Armed, not flying | ACCEPTED, disarms within 5 s | `test_land_on_ground_disarms` |
| A3-05 | STABILIZE with a high throttle | State transition | Armed in GUIDED on the ground, throttle stick at 1500 | FAILED, "throttle too high", stays in GUIDED | `test_stabilize_refused_with_high_throttle` |
| A3-06 | Unknown mode number | EP, invalid | 99 | FAILED, "No such mode 99", mode unchanged | `test_unknown_mode_number_refused` |
| A3-07 | Mode change without the custom mode flag | EP, invalid | Flag = 0 | DENIED, mode unchanged | `test_mode_change_without_custom_flag_denied` |
| A3-08 | Requesting the active mode | Error guessing | Already in ALT_HOLD | ACCEPTED, nothing changes | `test_request_active_mode` |
| A3-09 | Mode number above 8 bits | BVA | 256 | FAILED or DENIED, mode unchanged | `test_mode_number_above_8_bits_refused` (strict xfail, issue #7) |
| A3-10 | Changing the mode in flight | State transition | Hover at 10 m, throttle stick in the middle, to LOITER and ALT_HOLD | ACCEPTED, new mode, stays armed, altitude held within 0.5 m | `test_mode_change_in_flight_holds_altitude` |
| A3-11 | RTL in flight | State transition | At 10 m, 20 m away from home | ACCEPTED, returns to within 1 m of home, lands and disarms | `test_rtl_returns_home_and_disarms` |

## Decisions

- **A3-10 and A3-11 close a gap:** all other rows change the mode on the ground, but in real use modes are changed in flight.
- **A3-11 takes about 46 s:** RTL first climbs to 15 m (parameter `RTL_ALT_M`), then returns and lands.
- **A3-03 starts only from GUIDED:** the start modes ALT_HOLD and LOITER were removed. In the source code, none of the three modes has its own exit code, and at zero throttle the start mode does not affect the switch, so they are one class. GUIDED stays, because A3-05 checks the same change with a high throttle.
- **Moved to other areas:** mode changes without GPS go to area 5, AUTO with a mission goes to area 7.
- **Deliberate fault:** A3-11 (send LAND instead of RTL). The test must fail, because the vehicle lands away from home.
