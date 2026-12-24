# Area 6: geofence

Tests: `tests/sitl/test_geofence.py`

A geofence is a limit in the air that the vehicle must not cross. Copter has four types: maximum altitude (ceiling), minimum altitude (floor), a circle around home, and a polygon. `FENCE_ACTION` sets what the vehicle does after a breach.

Rows A6-01 to A6-10 are in order of risk. In every row, the hover altitude is 10 m and `FENCE_ACTION` = 1 (RTL), unless the row says otherwise.

| ID | What is checked | Technique | Condition | Expected result | Test |
|---|---|---|---|---|---|
| A6-01 | Breach of the ceiling | State transition | Takeoff to 15 m, ceiling 10 m | Takeoff ACCEPTED, RTL at about 10 m, "Max Alt fence breached", never reaches 15 m | `test_ceiling_breach_starts_rtl` |
| A6-02 | Breach of the circle | State transition | Radius 30 m. Fence off: a target 60 m away is sent; fence on after about 5 m, so the vehicle flies out | RTL at about 30 m, "Circle fence breached", then comes back inside: "Fence breach cleared" | `test_side_breach_returns_inside` (circle) |
| A6-03 | Breach of the polygon | State transition | Square with its sides 30 m from home. The vehicle flies out as in A6-02 | RTL at about 30 m, "Polygon fence breached", then comes back inside: "Fence breach cleared" | `test_side_breach_returns_inside` (polygon) |
| A6-04 | Target outside the fence | BVA, EP invalid | Radius 30 m, ceiling 15 m; target 31 m away, target at 16 m | FAILED, position and altitude held, stays in GUIDED, no breach | `test_target_outside_fence_refused` |
| A6-05 | Arming outside the fence | State transition | On the ground, polygon starts 30 m away | FAILED, "Vehicle breaching Polygon fence", disarmed | `test_arm_refused_outside_fence` |
| A6-06 | More than 100 m outside the fence | Decision table | Hover with the fence off, polygon starts 120 m away; then the fence is switched on, so the vehicle is outside at once without crossing it | LAND instead of RTL, "Polygon fence breached" | `test_far_outside_fence_lands` |
| A6-07 | RTL under a low ceiling | Error guessing | RTL from 20 m away, ceiling 13 m, `RTL_ALT_M` = 15 m | Climbs to about 11 m (ceiling minus the 2 m margin), no breach | `test_rtl_stays_below_ceiling` |
| A6-08 | Breach of the floor | State transition | Floor 6 m. Fence off: a target at 3 m is sent; fence on while still above the floor | RTL at about 6 m, "Min Alt fence breached" | `test_floor_breach_starts_rtl` |
| A6-09 | Other actions after a breach | Decision table | As A6-01, `FENCE_ACTION` = 2, 0 | LAND; stays in GUIDED with the text "Max Alt fence breached" and climbs to 15 m | `test_ceiling_breach_starts_land`, `test_ceiling_breach_only_reports` |
| A6-10 | Flight just inside the fence | BVA | Radius 30 m, ceiling 11 m; target 29 m away at 10 m | ACCEPTED, reaches the point, stays in GUIDED, no breach | `test_flight_just_inside_fence` |
| A6-11 | Fence switched off and on again while the vehicle is outside | Error guessing | Hover at 10 m, ceiling 8 m; `FENCE_ENABLE` = 1 starts RTL, then 0, back to GUIDED, 13 s pause, then 1 again | RTL again | `test_fence_reacts_after_off_and_on` (strict xfail, [issue #19](https://github.com/serhii-voronyi/ardupilot-sitl-tests/issues/19)) |

## Decisions

- **How the fence is crossed:** a target outside an active fence is refused (A6-04). So in A6-02, A6-03 and A6-08 the target is sent first, and the fence is switched on while the vehicle is still inside. A6-01 and A6-09 need no trick, because the takeoff command does not check the ceiling.
- **A takeoff above the ceiling is expected to be accepted:** Copter checks the fence for a move, but not for a takeoff. The breach action then stops the climb (A6-01).
- **A6-11 is a confirmed bug:** `FENCE_ENABLE` = 0 switches the fence off but keeps the old breach, so the autopilot sees no new breach after `FENCE_ENABLE` = 1. `DO_FENCE_ENABLE` clears the breach and works correctly.
- **A6-11 excludes other reasons:** the pause is longer than the 10 s manual recovery time, and the vehicle stays far below the backup fence, 20 m above the first breach. The expected failure covers only the last check: a problem before it is a real failure.
- **The vehicle does not stop at the fence:** the action starts at the limit, but the vehicle needs space to stop. Measured: up to 13.5 m with a 10 m ceiling, up to 51 m with a 30 m radius, down to 4.8 m with a 6 m floor. The tests check where the action starts, not the stopping distance.
- **Arming inside an active fence** has no own row: A6-01 and A6-09 arm with the fence on.
- **A6-10 also sends a target 31 m away,** which must be refused. This proves that the fence is on; without it, the test would also pass with the fence off.
- **Polygon position:** it is calculated from the current position or from home, which is set at arming, because earlier tests can land away from the start point.
- **Deliberate faults:** A6-01 (`FENCE_ACTION` = 0), A6-04 (the fence is not switched on) and A6-05 (the polygon is placed around the vehicle). All three tests must fail.

## Cleanup

The cleanup runs after the landing, in this order:

1. Send `DO_FENCE_ENABLE` with param 1 = 0 and param 2 = 7. This clears the breach and the 10 s "manual recovery" window, in which the autopilot ignores new breaches. A breach of the floor is already cleared by the landing.
2. Set `FENCE_ENABLE` to 0. On its own this is not enough, because it keeps the old breach.
3. Restore `FENCE_TYPE`, `FENCE_ACTION`, `FENCE_ALT_MAX`, `FENCE_ALT_MIN` and `FENCE_RADIUS`.
4. Delete the polygon (`MISSION_CLEAR_ALL` for the fence) and check that `FENCE_TOTAL` is 0.
5. Check that the pre-arm checks give no reason to refuse arming.

Param 2 = 7 means all types except the floor. Without it, the command also blocks the automatic start of the floor until the next restart, and A6-08 could not work after it.

## Left out

| What | Why |
|---|---|
| Armed on the ground, then a breach (measured: disarms at once) | Low risk on the ground. First candidate to add, about 10 s |
| `FENCE_ACTION` = 4 (BRAKE; measured: works), 3 and 5 (SMART_RTL; not measured) | The same decision in the code as RTL and LAND, only another mode |
| Target outside the polygon (measured: FAILED) or below the floor (measured: FAILED) | The same check as A6-04 |
| Wrong fence settings, for example ceiling below floor (measured: arming FAILED) | A setup mistake found on the ground |
| Exactly 100 m outside | The position drifts, so the test could be flaky |
| Pilot takes over after a breach, `FENCE_OPTIONS` = 1 | Not a default setting. It also refuses LAND after a breach, so it needs its own cleanup |
| Exclusion zones, several polygons, `FENCE_AUTOENABLE`, altitude above terrain | Less common settings |
| Stopping before the fence (`AVOID_ENABLE`) | A separate feature, not a reaction to a breach |
