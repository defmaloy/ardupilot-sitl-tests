# Area 8: parameters

Tests: `tests/sitl/test_parameters.py`

Parameters are the settings of the vehicle. The ground station reads them with `PARAM_REQUEST_READ` (one) or `PARAM_REQUEST_LIST` (all) and writes them with `PARAM_SET`. The vehicle answers with `PARAM_VALUE`, or with `PARAM_ERROR` and a reason.

Rows are in order of importance. No row needs a flight. After every write, the value is also read back with a separate request.

| ID | What is checked | Technique | Condition | Expected result | Test |
|---|---|---|---|---|---|
| A8-01 | A changed value survives a restart | State transition | `PILOT_TKO_ALT_M` = 7.5 (default 0), then the restart command, disarmed | ACCEPTED; the time since boot starts again; STANDBY; the value is still 7.5 | `test_value_survives_restart` |
| A8-02 | Arming with an unusable value | EP, invalid | `PILOT_SPD_UP` = 0 (documented range 0.5 to 5), arm in STABILIZE | The write is accepted, but arming is FAILED, "Check PILOT_SPD_UP", disarmed | `test_arm_refused_with_unusable_value` |
| A8-03 | The full list is complete | Error guessing | `PARAM_REQUEST_LIST`, then a read of the index after the last one | Every index from 0 to `param_count` - 1 arrives, all names are different; the next index gives `DOES_NOT_EXIST` | `test_param_list_is_complete` |
| A8-04 | Writing to a read-only parameter | EP, invalid | `MIS_TOTAL` = 3 | `PERMISSION_DENIED`, "Param write denied (MIS_TOTAL)", value unchanged | `test_read_only_param_refused` |
| A8-05 | Values at and outside the documented range | BVA | `PILOT_TKO_ALT_M` (range 0 to 10) = -0.1, 0, 10, 10.1 | All four are accepted and stored without a change, no error | `test_documented_range_not_enforced` |
| A8-06 | Values that do not fit an integer parameter | BVA, EP | `MIS_RESTART` (8-bit integer) = 128, -129, 1.5 | Stored as 127, -128, 1. No error, the answer shows the stored value | `test_value_fitted_to_integer_param` |
| A8-07 | Values that are not a finite number | EP, invalid | `PILOT_TKO_ALT_M` = not a number, infinity | `VALUE_OUT_OF_RANGE`, value unchanged | `test_not_finite_value_refused` |
| A8-08 | A name that does not exist | EP, invalid | Read and write `NO_SUCH_PARAM` | `DOES_NOT_EXIST` for both, no `PARAM_VALUE` with this name | `test_unknown_param_refused` |

## Decisions

- **The vehicle does not check the documented range (A8-05):** the range is only a hint for the ground station. A few values are checked later, before arming. A8-02 shows this second protection for one of them.
- **A8-01 restarts the shared simulator with a MAVLink command** (`PREFLIGHT_REBOOT_SHUTDOWN`), so it needs no access to Docker. The connection breaks, and the simulator waits for a new one. The test opens the TCP port again inside the same connection object, so later tests can still use it. Measured: STANDBY after about 6 s, the value kept in 10 of 10 restarts in a row.
- **A8-01 fails with its own message** if the restart is refused, if the connection does not break, or if it cannot be opened again.
- **A8-01 is the last test in its file:** after the restart, the next test waits again for the pre-arm checks and the position.
- **A8-03 does not check a fixed number:** the number depends on the version (measured: 1370). The vehicle can also send single `PARAM_VALUE` messages by itself during the list. They have the index 65535 and are ignored.
- **A8-04 waits for a position first:** when the vehicle gets its first position, it changes `MIS_TOTAL` by itself (measured: 0 to 1).
- **A8-06 has a different value before each write**, so an ignored write cannot pass. The vehicle adds 0.01 and then cuts off the decimals (measured: 0.98 becomes 0, 0.99 becomes 1).
- **The tested parameters do not affect the other tests** while they are changed: the vehicle stays on the ground.
- **Deliberate faults:** A8-01 (the default value is written back just before the restart), A8-02 (`PILOT_SPD_UP` stays at 2.5) and A8-03 (one message of the list is dropped). All three tests must fail.

## Cleanup

Values are saved in the vehicle and survive a restart, so a forgotten value would affect all later tests.

1. Restore `PILOT_TKO_ALT_M`, `PILOT_SPD_UP` and `MIS_RESTART` to the values read before the test, also after a failure.
2. A8-01: if the test fails while the connection is broken, open it again first.
3. A8-02: disarm if the vehicle armed by mistake, and return to STABILIZE.
4. A8-04: delete the mission, because an accepted write would leave a wrong number of mission items.

A8-03 and A8-08 change nothing and need no cleanup.

## Left out

| What | Why |
|---|---|
| Reading one existing parameter, writing a normal value | The other areas do this in most tests through `read_param` and `set_param` |
| Very large values for a 32-bit integer parameter (measured: 2147483520 is stored, 2147483647 or more stops the simulator) | A confirmed bug without a test ([issue #23](https://github.com/serhii-voronyi/ardupilot-sitl-tests/issues/23)): the test would stop the shared simulator, and all tests after it would fail |
| Limits of 16-bit integer parameters (measured: limited to -32768 and 32767) | The same rule as in A8-06 |
| Wrong type in the `param_type` field of `PARAM_SET` (measured: ignored, the vehicle uses its own type) | Low risk, the value is stored correctly |
| Wrong type in the answer when the default value is written and no value was saved before (measured for `MIS_RESTART`, `FENCE_ACTION` and `CIRCLE_OPTIONS`: 32-bit float instead of the integer type) | Possibly a small ArduPilot bug, but the value itself is correct. The result depends on what was saved before, so a test would not be reliable |
| Name in small letters (measured: accepted), reading by index | Low risk. A8-03 reads one index |
| `FENCE_TOTAL`, "do not update manually" (measured: the write is accepted) | It is not marked as read-only in the source code |
| Other values that block arming, for example `FS_THR_VALUE` and `ACRO_BAL_ROLL` | The same kind of check as A8-02 |
| Effect of a value on the flight | Areas 5, 6 and 7 test this for the failsafe, geofence and mission parameters |
| Writing parameters in flight | Areas 5 and 6 do this already |
| Reset of all parameters to the defaults | It would change the setup of the shared simulator |
