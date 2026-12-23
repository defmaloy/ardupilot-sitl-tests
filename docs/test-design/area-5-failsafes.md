# Area 5: failsafes

Tests: `tests/sitl/test_failsafes.py` (planned)

A failsafe is what the vehicle does by itself when something goes wrong.

## Lost link with the GCS (Ground Control Station)

| ID | What is checked | Technique | Condition | Expected result | Test |
|---|---|---|---|---|---|
| A5-01 | Action after the link is lost | Decision table | In flight, `FS_GCS_ENABLE` = 1, 5, 0 | RTL, LAND, stays in GUIDED | planned |
| A5-02 | Pause shorter than the timeout | BVA | A HEARTBEAT every 4 s, timeout 5 s | No failsafe, stays in GUIDED | planned |
| A5-03 | The link comes back | State transition | After RTL started | "GCS Failsafe Cleared", stays in RTL | planned |
| A5-04 | Link lost on the ground | State transition | Armed, not flying | Disarms | planned |
| A5-05 | Arming without a link | State transition | Failsafe active | FAILED, "GCS failsafe on" | planned |

## Low battery

The low limit is 10.5 V. The critical limit is set to 10.0 V, and the delay to 3 s instead of 10 s, to keep the tests short.

| ID | What is checked | Technique | Condition | Expected result | Test |
|---|---|---|---|---|---|
| A5-06 | Action at low voltage | Decision table | In flight, 10.4 V, `BATT_FS_LOW_ACT` = 2, 1, 0 | RTL, LAND, stays in GUIDED with a warning | planned |
| A5-07 | Voltage just above the limit | BVA | 10.6 V | No failsafe | planned |
| A5-08 | Voltage drop shorter than the delay | BVA | 10.4 V for about 1.5 s | No failsafe | planned |
| A5-09 | Low, then critical | State transition | 10.4 V, then 9.9 V | RTL, then LAND | planned |
| A5-10 | Low battery on the ground | State transition | Armed, not flying | Disarms | planned |
| A5-11 | Arming after a low battery | Error guessing | Voltage is normal again | FAILED, "Battery failsafe", until the battery is reset | planned |

## Both at once

| ID | What is checked | Technique | Condition | Expected result | Test |
|---|---|---|---|---|---|
| A5-12 | Low battery, then lost link | Decision table | LAND because of the battery, link action = RTL | Keeps landing | planned |
| A5-13 | Lost link, then low battery | Decision table | RTL because of the link, battery action = LAND | Changes to LAND | planned |

## Decisions

- **Cleanup fixture:** a failsafe stays active after a test and blocks arming. The cleanup restores the link, the voltage and the parameters, resets the battery and checks that no failsafe is active. The link is restored before `FS_GCS_ENABLE` is set to 0, because the failsafe is not cleared while it is disabled.
- **Deliberate faults:** A5-01 (the action after a lost link is switched off) and A5-09 (the critical action is switched off).
- **Not designed yet:** mode changes without GPS, moved here from area 3.
