# ArduPilot Copter SITL tests

[![Tests](https://github.com/serhii-voronyi/ardupilot-sitl-tests/actions/workflows/tests.yml/badge.svg?branch=main)](https://github.com/serhii-voronyi/ardupilot-sitl-tests/actions/workflows/tests.yml)

System and system integration tests for the ArduPilot Copter autopilot (ArduCopter `Copter-4.7.3`). The tests act as a ground control station: they send MAVLink (Micro Air Vehicle Link) commands to the SITL (Software-in-the-Loop) simulator and check its responses, treating the autopilot as a black box.

- Simulator: ArduCopter `Copter-4.7.3`, built in Docker from the official ArduPilot source
- Tests: Python 3.14, pytest 9.2.0, pymavlink 2.4.50
- Test design: ISTQB (International Software Testing Qualifications Board) black-box techniques; see [TEST_STRATEGY.md](TEST_STRATEGY.md)

## Coverage

Areas 1-4 of the 8 areas in [TEST_STRATEGY.md](TEST_STRATEGY.md) are covered (54 tests, counting parametrized cases):

| # | Area | Tests | What is checked |
|---|---|---|---|
| 1 | Connection and boot | 5 | Heartbeat, vehicle type, STANDBY after boot, STABILIZE mode, disarmed |
| 2 | Arming and pre-arm checks | 17 | Arming per mode, refusal reasons, disarm, repeated commands, auto-disarm delay |
| 3 | Flight modes | 20 | Entering each mode in scope, allowed and refused transitions, invalid mode numbers |
| 4 | Takeoff, move and land | 12 | Takeoff to valid and invalid altitudes, refused takeoff and disarm commands, moving to valid and invalid points, landing with automatic disarm |

Failsafes, geofence, missions and parameters (areas 5-8) are not covered yet.

## Running the tests

Requirements: Docker and Python 3.14.

```
# Build the simulator image (first build takes ~5 minutes)
docker build -t ardupilot-sitl:copter-4.7.3 .

# Start the simulator in the background (MAVLink on TCP port 5760)
docker run -d --rm -p 5760:5760 --name sitl ardupilot-sitl:copter-4.7.3

# Install the test dependencies
pip install -r requirements.txt

# Run all tests (or only the tests that need the simulator: pytest -v -m sitl)
pytest -v

# Stop the simulator
docker stop sitl
```

CI (Continuous Integration) on GitHub Actions builds the image and runs all tests on every pull request and every push to `main`, except when only `.md` files changed (`.github/workflows/tests.yml`).

## Project structure

```
CLAUDE.md                   Project rules for the Claude Code agent
.claude/agents/             Claude Code subagents (test-reviewer: read-only test review)
Dockerfile                  Builds ArduCopter Copter-4.7.3 SITL
TEST_STRATEGY.md            Scope, test levels, risks and order of work
helpers/
  flight_constants.py       Shared flight values: altitude, tolerance, timeouts
  mavlink_constants.py      Shared MAVLink constants
  mavlink_helpers.py        Send commands, set modes, wait for states
tests/sitl/
  conftest.py               Fixtures: connection and vehicle start states
  test_connection.py        Area 1: connection and boot
  test_arming.py            Area 2: arming and pre-arm checks
  test_flight_modes.py      Area 3: flight modes
  test_takeoff_land.py      Area 4: takeoff, move and land
.github/workflows/tests.yml CI workflow
```

## Known issues

- [#7](https://github.com/serhii-voronyi/ardupilot-sitl-tests/issues/7): Copter-4.7.3 accepts flight mode numbers above 255 in `MAV_CMD_DO_SET_MODE` and keeps only the low 8 bits, so 256 switches to STABILIZE. The test `test_mode_number_above_8_bits_refused` is marked as a strict xfail (expected failure) and will start failing when the bug is fixed upstream.
