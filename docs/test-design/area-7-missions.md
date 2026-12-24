# Area 7: missions in AUTO mode

Tests: `tests/sitl/test_missions.py`

A mission is a numbered list of commands that the ground station uploads to the vehicle: takeoff, waypoints, then RTL or land. In AUTO mode the vehicle flies the list by itself. Item 0 is always the home position, so the first real command is item 1.

Rows are in order of importance. "Reached" means the `MISSION_ITEM_REACHED` message. North and east distances are from home. Unless the row says otherwise, `MIS_RESTART` = 0 (the default) and the throttle stick is down.

| ID | What is checked | Technique | Condition | Expected result | Test |
|---|---|---|---|---|---|
| A7-01 | Full mission | State transition | Takeoff to 10 m, waypoint 20 m north, waypoint 20 m north and 20 m east, RTL. Armed in GUIDED, then `MISSION_START` | ACCEPTED, AUTO; items reached in the order 1, 2, 3, 4; the recorded positions show the vehicle within 3 m of the first waypoint and then of the second, at 10 m; lands within 1 m of home and disarms | `test_full_mission_flies_in_order` |
| A7-02 | Return to AUTO continues the mission | State transition | Takeoff to 5 m, waypoints 15 m and 45 m north, land. GUIDED for 4 s on the way to item 3, then AUTO | In GUIDED: holds position, the current item stays 3. In AUTO: continues with item 3, items 1 and 2 are not reached again; lands within 1 m of item 3 and disarms | `test_mission_continues_after_interruption` |
| A7-03 | Return to AUTO starts the mission again | Decision table | As A7-02, `MIS_RESTART` = 1 | Starts from item 1: flies back, and item 2 is reached a second time before item 3 | `test_mission_restarts_after_interruption` |
| A7-04 | No takeoff without a start command | State transition | Armed on the ground, mission with a takeoff to 5 m; AUTO, 5 s pause, then `MISSION_START` | AUTO is ACCEPTED, but the vehicle stays on the ground, armed; after `MISSION_START` it climbs to 5 m | `test_no_takeoff_without_mission_start` |
| A7-05 | Mission without a takeoff, on the ground | Error guessing | Armed in STABILIZE on the ground, the first item is a waypoint; AUTO | FAILED, "Auto: Missing Takeoff Cmd", stays in STABILIZE on the ground | `test_auto_refused_without_takeoff_item` |
| A7-06 | AUTO in flight without a mission | State transition | Hover at 10 m in GUIDED, no mission | FAILED, stays in GUIDED, altitude held within 0.5 m | `test_auto_refused_in_flight_without_mission` |
| A7-07 | Deleting the mission while it is flown | Error guessing | Hover at 10 m, mission with one waypoint 30 m north; AUTO, then `MISSION_CLEAR_ALL` on the way | `MAV_MISSION_ERROR`, the mission is still there, the waypoint is reached | `test_delete_refused_during_mission` |
| A7-08 | End of a mission without RTL or land | Error guessing | As A7-07, without the delete | Stays armed in AUTO, within 1 m of the waypoint and at 10 m for 5 s | `test_mission_end_holds_position` |
| A7-09 | Upload with an invalid item | EP, invalid | Item 2 has latitude 91°; item 2 has the unknown command 9999 | `MAV_MISSION_INVALID_PARAM5_X`; `MAV_MISSION_UNSUPPORTED`. The vehicle does not ask for item 3 | `test_invalid_item_refused` |
| A7-10 | Upload and read back | EP, valid | The mission of A7-01 | `MAV_MISSION_ACCEPTED`; 5 items with home; commands, coordinates and altitudes of items 1 to 4 are the same | `test_mission_read_back` |
| A7-11 | Deleting a mission on the ground | State transition | Disarmed, mission loaded; `MISSION_CLEAR_ALL` | `MAV_MISSION_ACCEPTED`, 0 items | `test_delete_mission_on_ground` |
| A7-12 | Current item in a mission that is read back | Error guessing | Disarmed on the ground, takeoff, land and RTL loaded, `DO_SET_MISSION_CURRENT` = 2 | Only item 2 has `current` = 1 | `test_only_current_item_has_current_flag` (strict xfail, [issue #21](https://github.com/serhii-voronyi/ardupilot-sitl-tests/issues/21)) |

## Estimated time

About 7 minutes in total, from the measured flight times plus about 7 s of preparation and cleanup per test. The last full CI (Continuous Integration) run took 38 minutes, so the new total is about 45 minutes.

| Tests | Seconds, about |
|---|---|
| A7-01 | 75 |
| A7-02, A7-03 | 50 + 45 |
| A7-04 | 35 |
| A7-06, A7-07, A7-08 | 45 + 50 + 60 |
| A7-05, A7-09, A7-10, A7-11, A7-12 | 30 together |

## Decisions

- **A7-01 does not trust only the vehicle's own report:** `MISSION_ITEM_REACHED` shows what the autopilot thinks. The recorded positions prove that the vehicle was really at the waypoints, and in the right order.
- **A7-12 is a confirmed bug:** `MissionItemProtocol_Waypoints::get_item()` compares the command number of each item, not its item number, with the current item. So the current item is not marked. If item 16 is current, all waypoints are marked, because 16 is the command number of a waypoint. The expected failure covers only the last check: a problem before it is a real failure.
- **`MISSION_START` starts the flight:** by default, arming in AUTO is refused ("Auto mode not armable"). So the tests arm in GUIDED and then send `MISSION_START`, which also switches to AUTO. With the mode change alone, the vehicle waits on the ground for a raised throttle stick, and it disarms by itself about 10 s after arming. The 5 s pause in A7-04 ends before that.
- **The mission is interrupted with GUIDED, not LOITER:** in LOITER with the throttle stick down the vehicle descends and lands.
- **3 m at a waypoint (A7-01):** the vehicle does not stop at a waypoint in the middle of a mission. It counts as reached inside `WP_RADIUS_M` = 2 m (measured: 1.9 m and 0.3 m), and 1 m is added for the delay between two position messages.
- **A7-02 ends with a land item** and A7-01 with RTL, so both ways to end a mission are flown.
- **A7-03 ends after item 2 is reached again:** the rest of the flight is the same as in A7-02.
- **A7-07 and A7-08 upload the mission in flight** without a takeoff item. This is accepted, because the vehicle is already in the air.
- **A7-09 checks only the answer, not the stored mission:** after a refused upload, the vehicle keeps a mix of the new and the old mission. ArduPilot documents this ([MAVLink mission protocol](https://mavlink.io/en/services/mission.html), "Mission uploads are not atomic"), so it is not a bug.
- **A7-10 compares only commands, coordinates and altitudes:** the vehicle replaces item 0 with its home position and changes the altitude frame of the RTL item.
- **AUTO without a mission on the ground** is already tested: A2-03 (arming) and A2-04 (mode change). A3-01 enters AUTO while disarmed.
- **Deliberate faults:** A7-01 (the two waypoints are uploaded in the wrong order), A7-02 (`MIS_RESTART` = 1) and A7-04 (`MISSION_START` is sent before the pause). All three tests must fail.

## Cleanup

A mission stays in the vehicle after the landing, and A2-03, A2-04 and A7-06 need a vehicle without one. The cleanup runs after the landing, in this order:

1. Leave AUTO: switch to STABILIZE. While the vehicle is armed and flies the mission, the delete is refused (A7-07).
2. Delete the mission with `MISSION_CLEAR_ALL` and check that 0 items are left. This also resets the current item. Measured: after it, arming in AUTO is refused with "Mode requires mission", as A2-03 expects.
3. Restore `MIS_RESTART`.

A refused upload (A7-09) needs the same cleanup, because a part of the new mission stays in the vehicle.

## Left out

| What | Why |
|---|---|
| Jump to another item, `DO_SET_MISSION_CURRENT` (measured: works; an item that does not exist is DENIED) | Less common than the rows above. First candidate to add, about 45 s |
| Waypoint below the ground (measured: accepted, and the vehicle flies into the ground) | ArduPilot does not check it. The rest is in the next row |
| LAND after the vehicle touches the ground while it still moves forward (measured in 5 of 5 runs, in AUTO and in GUIDED: LAND did not disarm during the whole watch time, 30 s in four runs and 60 s in one) | It can be only a simulator effect, because the simulated ground holds the vehicle in place. The flight log of one run shows the reason: the autopilot still asks for a lean of 30°, and the landing detector does not accept more than 15°. After a switch to STABILIZE the vehicle disarmed in 1.3 s |
| Other invalid items (measured: refused): longitude 181°, altitude 90 km or not a number, wrong frame, negative delay, jump to an item that does not exist, too many items, wrong item number | The same kind of check as A7-09 |
| Command that is valid but not for a copter (measured: accepted, then skipped in flight with a text) | Low risk, the mission continues |
| Upload that stops in the middle (measured: `MAV_MISSION_OPERATION_CANCELLED` after about 8 s) | Low risk, the ground station sees the answer |
| New or empty mission uploaded while a mission is flown (measured: accepted, the vehicle first finishes the current waypoint) | Documented ArduPilot behaviour, less common |
| AUTO again after the mission is complete (measured: starts from item 1) | The same start as in A7-03 |
| Start by raising the throttle stick, `AUTO_OPTIONS` | Pilot action, or not a default setting |
| Loops, delays, speed changes, splines, circles, camera commands | Many commands, each with its own logic. The basic mission comes first |
| Failsafe or geofence during a mission | They belong to areas 5 and 6. Not measured |
