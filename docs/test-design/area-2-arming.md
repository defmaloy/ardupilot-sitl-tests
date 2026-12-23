# Area 2: arming and pre-arm checks

Tests: `tests/sitl/test_arming.py`

| ID | What is checked | Technique | Condition | Expected result | Test |
|---|---|---|---|---|---|
| A2-01 | Arming in modes that allow it | EP, valid | STABILIZE, ALT_HOLD, LOITER, POSHOLD, GUIDED | ACCEPTED, armed | `test_arm_accepted_in_armable_mode` |
| A2-02 | Arming in modes that do not allow it | EP, invalid | LAND, RTL, BRAKE, CIRCLE, SMART_RTL | FAILED with a reason, disarmed | `test_arm_refused_in_not_armable_mode` |
| A2-03 | Arming in AUTO without a mission | Error guessing | AUTO, no mission loaded | FAILED, "Mode requires mission" | `test_arm_refused_in_auto_without_mission` |
| A2-04 | Entering AUTO without a mission | State transition | Armed in STABILIZE, on the ground | FAILED, stays armed in STABILIZE | `test_auto_refused_when_armed_without_mission` |
| A2-05 | Disarming on the ground | State transition | Armed, not flying | ACCEPTED, disarmed | `test_disarm_on_ground` |
| A2-06 | Arming twice | Error guessing | Already armed | ACCEPTED, nothing changes | `test_arm_when_already_armed` |
| A2-07 | Disarming twice | Error guessing | Already disarmed | ACCEPTED, nothing changes | `test_disarm_when_already_disarmed` |
| A2-08 | Automatic disarm without a takeoff | BVA | 5 s after arming, then up to 30 s | Still armed at 5 s, then disarms (measured at about 10 s) | `test_auto_disarm_without_takeoff` |
| A2-09 | Arming before the pre-arm checks pass | State transition | Right after boot, fresh simulator | FAILED with a reason, disarmed | `test_arm_refused_before_prearm` |
| A2-10 | Arming with a high throttle | Error guessing | STABILIZE, throttle stick at 1700 | FAILED, "Throttle too high", disarmed | `test_arm_refused_with_high_throttle` |

## Decisions

- **A2-09 does not need its own simulator:** the session fixture `early_arm` sends one arm command right after the boot state is saved, before any test runs, and saves the answer. If the command is accepted by mistake, the fixture disarms at once. The full run must start with a fresh simulator, because the checks pass about 20 s after boot. The reason text can differ, so the test checks only that a reason is given.
- **A2-10 is safety-critical:** without this check, the vehicle could jump up right after arming.
- **`test_arm_in_stabilize_after_prearm` was removed:** A2-01 already checks arming in STABILIZE.
- **Deliberate faults:** A2-09 (arm after the checks have passed) and A2-10 (do not raise the throttle). Both tests must fail.
