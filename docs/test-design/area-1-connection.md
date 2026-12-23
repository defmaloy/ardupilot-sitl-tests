# Area 1: connection and boot

Tests: `tests/sitl/test_connection.py`

| ID | What is checked | Technique | Condition | Expected result | Test |
|---|---|---|---|---|---|
| A1-01 | The simulator answers | Smoke | After the connection opens | A HEARTBEAT arrives | `test_heartbeat_received` |
| A1-02 | The right vehicle is connected | Smoke | Any HEARTBEAT | Quadrotor, ArduPilot | `test_vehicle_is_ardupilot_quadrotor` |
| A1-03 | The autopilot finishes booting | State transition | First seconds after boot | STANDBY | `test_boot_reaches_standby` |
| A1-04 | Flight mode after boot | State transition | First STANDBY HEARTBEAT | STABILIZE | `test_mode_after_boot_is_stabilize` |
| A1-05 | Motors after boot | State transition | First STANDBY HEARTBEAT | Disarmed | `test_motors_disarmed_after_boot` |

## Decisions

- **The boot state is saved once, before the first test.** Later tests change the mode and the armed state, so checking them later would hide a wrong boot state.
