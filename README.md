# ArduPilot Copter SITL tests

[![Tests](https://github.com/serhii-voronyi/ardupilot-sitl-tests/actions/workflows/tests.yml/badge.svg?branch=main)](https://github.com/serhii-voronyi/ardupilot-sitl-tests/actions/workflows/tests.yml)

### ➡ [Open the test report (Allure)](https://serhii-voronyi.github.io/ardupilot-sitl-tests/)

Automated system tests for ArduCopter (version `Copter-4.7.3`), the ArduPilot autopilot for multirotor drones. The autopilot code is real; the drone, its sensors and GPS (Global Positioning System) are simulated (SITL, Software-in-the-Loop). The tests act as a ground control station: they send commands over MAVLink (Micro Air Vehicle Link) and check how the vehicle reacts. There are 117 tests in 8 areas.

**Tools:** Python, pytest, pymavlink, Docker, GitHub Actions, Allure.

## What is tested

| Area | Why it matters | Test cases |
|---|---|---|
| 1. Connection and boot | Every other area depends on it | [Table](docs/test-design/area-1-connection.md) |
| 2. Arming and pre-arm checks | The motors must not start when the vehicle is not ready | [Table](docs/test-design/area-2-arming.md) |
| 3. Flight modes | The mode decides how the vehicle flies, so a wrong mode is dangerous | [Table](docs/test-design/area-3-flight-modes.md) |
| 4. Takeoff, move and land | The flight tests in the areas below depend on it | [Table](docs/test-design/area-4-takeoff-land.md) |
| 5. Failsafes | The vehicle must react by itself to a lost link, a low battery or lost GPS | [Table](docs/test-design/area-5-failsafes.md) |
| 6. Geofence | The vehicle must react when it leaves the allowed space | [Table](docs/test-design/area-6-geofence.md) |
| 7. Missions | In AUTO mode the vehicle flies a list of commands by itself | [Table](docs/test-design/area-7-missions.md) |
| 8. Parameters | They are the settings of the vehicle, and they must be stored correctly | [Table](docs/test-design/area-8-parameters.md) |

## Bugs found

All four are in ArduCopter `Copter-4.7.3`.

| Issue | What happens | Status in ArduPilot |
|---|---|---|
| [#7](https://github.com/serhii-voronyi/ardupilot-sitl-tests/issues/7) | A flight mode number above 255 can be accepted as another mode: 256 switches to STABILIZE | Reported in [a comment on #33416](https://github.com/ArduPilot/ardupilot/issues/33416#issuecomment-7971414428) |
| [#19](https://github.com/serhii-voronyi/ardupilot-sitl-tests/issues/19) | The geofence does not react after `FENCE_ENABLE` is switched off and on again while the vehicle is outside the fence | Reported in [#35829](https://github.com/ArduPilot/ardupilot/issues/35829). A fix by another contributor is proposed in [#35831](https://github.com/ArduPilot/ardupilot/pull/35831): open, not merged (25 December 2026) |
| [#21](https://github.com/serhii-voronyi/ardupilot-sitl-tests/issues/21) | When a mission is read back, the current item is not marked as current | Not reported yet |
| [#23](https://github.com/serhii-voronyi/ardupilot-sitl-tests/issues/23) | A value of 2147483647 or more for a 32-bit integer parameter stops the simulator | Not reported yet |

The tests for #7, #19 and #21 are marked as a strict xfail: the test is expected to fail while the bug exists, the run turns red when the test starts to pass, and Allure shows it as "skipped". #23 has no test, because it would stop the shared simulator and all tests after it would fail.

## Why the tests can be trusted

- **Design before code:** the rule is to approve a test design table first and then write the test code. Every area has its table.
- **Expected results are not guessed:** they come from the ArduPilot source code or from a measurement in the simulator. For a known bug, the test expects the correct behaviour.
- **Deliberate faults:** for selected safety-critical tests, the behaviour is broken on purpose, and the test must fail. For example, the landing test must fail when the motors are stopped in the air.
- **Waiting for a condition:** a test waits until something happens, with a time limit. To check that nothing happens, it watches the vehicle for a few seconds when a reaction needs time.

More in [TEST_STRATEGY.md](TEST_STRATEGY.md).

## Running the tests

Requirements: Docker and Python 3.14. The report also needs Node.js 24 or newer.

```
# Build the simulator image (first build takes ~5 minutes)
docker build -t ardupilot-sitl:copter-4.7.3 .

# Start the simulator in the background (MAVLink on TCP port 5760)
docker run -d --rm -p 5760:5760 --name sitl ardupilot-sitl:copter-4.7.3

# Install the test dependencies
pip install -r requirements.txt

# Run all tests (this takes a while: the simulator runs in real time)
pytest -v

# Stop the simulator
docker stop sitl
```

To create the report locally, start a fresh simulator first (see above).

```
# Run the tests and save the results, without the results of earlier runs
pytest -v --alluredir=allure-results --clean-alluredir

# Create the report: allure-report/index.html
npx -y allure@3.34.1 awesome allure-results --single-file --group-by feature --report-language en -o allure-report
```

CI (Continuous Integration) on GitHub Actions builds the image and runs all tests on every pull request and every push to `main`, except when only documents or agent settings changed (`.github/workflows/tests.yml`). After a run on `main`, it publishes the report.

## How AI is used

A Claude Code agent prepares the test design tables and writes most of the code. A person approves every table, makes the important decisions and does the final check. A second, read-only agent (`test-reviewer`) reviews the tests.

## Documents

| Document | What it answers |
|---|---|
| [TEST_STRATEGY.md](TEST_STRATEGY.md) | What is tested and why: test levels, risks, how false passes are prevented |
| [docs/test-design/](docs/test-design/README.md) | The exact test cases for each area, with the technique and the expected result |
| [CLAUDE.md](CLAUDE.md) | How the Claude Code agent works in this project |
