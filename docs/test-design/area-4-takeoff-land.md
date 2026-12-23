# Area 4: takeoff, move and land in GUIDED mode

Tests: `tests/sitl/test_takeoff_land.py`

| ID | What is checked | Technique | Condition | Expected result | Test |
|---|---|---|---|---|---|
| A4-01 | Takeoff while disarmed | State transition | GUIDED, 10 m | FAILED, stays disarmed | `test_takeoff_refused_while_disarmed` |
| A4-02 | Takeoff in a wrong mode | EP, invalid | Armed, STABILIZE, ALT_HOLD | FAILED, stays on the ground | `test_takeoff_refused_in_wrong_mode` |
| A4-03 | Altitude below the boundary | BVA | −1 m | FAILED, stays on the ground | `test_takeoff_refused_below_boundary` |
| A4-04 | Valid altitude | BVA, EP | 1 m, 10 m | ACCEPTED, reaches the altitude and stays within 0.5 m | `test_takeoff_reaches_valid_altitude` |
| A4-05 | Status after takeoff | State transition | 10 m | STANDBY → ACTIVE | `test_status_active_after_takeoff` |
| A4-06 | Disarming in flight | State transition | Hover at 10 m | FAILED, stays armed, altitude held | `test_disarm_refused_in_flight` |
| A4-07 | Second takeoff in flight | Error guessing | 20 m, while hovering at 10 m | FAILED, stays armed in GUIDED at 10 m | `test_second_takeoff_refused_in_flight` |
| A4-08 | Moving to a point | EP, valid | 20 m north | ACCEPTED, within 1 m of the point and stays there, altitude held | `test_move_to_valid_point` |
| A4-09 | Moving to an impossible point | EP, invalid | Latitude 91° | DENIED, position held, stays in GUIDED | `test_move_to_invalid_point_denied` |
| A4-10 | Landing | State transition | LAND from 10 m | Reaches the ground still armed, then disarms, STANDBY | `test_land_disarms_and_returns_to_standby` |

## Decisions

- **No test for exactly 0 m:** the limit is the current altitude, which drifts by a few centimetres, so the test could be flaky.
- **A4-02 has no landing cleanup:** it matters only if the vehicle takes off in a wrong mode, and then A4-02 fails first.
- **A4-09 uses `DO_REPOSITION`,** because it returns an answer. A lost message cannot make the test pass.
- **A4-10 checks "still armed near the ground":** without this check, the test passed even when the motors were stopped at 10 m.
