# ArduPilot Copter SITL tests

[![Tests](https://github.com/serhii-voronyi/ardupilot-sitl-tests/actions/workflows/tests.yml/badge.svg?branch=main)](https://github.com/serhii-voronyi/ardupilot-sitl-tests/actions/workflows/tests.yml)

System and system integration tests for the ArduPilot Copter autopilot (ArduCopter `Copter-4.7.3`). The tests act as a ground control station: they send MAVLink (Micro Air Vehicle Link) commands to the SITL (Software-in-the-Loop) simulator and check its responses, treating the autopilot as a black box.

The project is in progress. The finished and planned test cases are in the [test design tables](docs/test-design/README.md).

- **Simulator:** built in Docker from the official ArduPilot source
- **Tests:** Python, pytest and pymavlink
- **Test design:** ISTQB (International Software Testing Qualifications Board) black-box techniques

## Documents

| Document | What it answers |
|---|---|
| [TEST_STRATEGY.md](TEST_STRATEGY.md) | What is tested and why: test levels, risks, how false passes are prevented |
| [docs/test-design/](docs/test-design/README.md) | The exact test cases for each area, with the technique and the expected result |
| [CLAUDE.md](CLAUDE.md) | How the Claude Code agent works in this project |

## Running the tests

Requirements: Docker and Python 3.14.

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

CI (Continuous Integration) on GitHub Actions builds the image and runs all tests on every pull request and every push to `main`, except when only documents or agent settings changed (`.github/workflows/tests.yml`).

## Test report

The [Allure report](https://serhii-voronyi.github.io/ardupilot-sitl-tests/) shows the result of the last run on `main`. The expected failures (xfail) are shown as "skipped" in Allure.

To create the report locally, start a fresh simulator first (see above). Node.js 24 or newer is required.

```
# Run the tests and save the results, without the results of earlier runs
pytest -v --alluredir=allure-results --clean-alluredir

# Create the report: allure-report/index.html
npx -y allure@3.34.1 awesome allure-results --single-file --group-by feature --report-language en -o allure-report
```

## How AI is used

The test design, the decisions and the final check are made by a person. A Claude Code agent writes most of the code from approved design tables, and a second, read-only agent (`test-reviewer`) reviews it. Safety-critical tests are proved with a deliberate fault: the behaviour is broken on purpose, and the test must fail.

## Known issues

- [#7](https://github.com/serhii-voronyi/ardupilot-sitl-tests/issues/7): Copter-4.7.3 accepts flight mode numbers above 255 in `MAV_CMD_DO_SET_MODE` and keeps only the low 8 bits, so 256 switches to STABILIZE. The test `test_mode_number_above_8_bits_refused` is marked as a strict xfail (expected failure) and will start failing when the bug is fixed upstream. Reported to ArduPilot in [#33416](https://github.com/ArduPilot/ardupilot/issues/33416#issuecomment-7971414428).
- [#19](https://github.com/serhii-voronyi/ardupilot-sitl-tests/issues/19): in Copter-4.7.3 the geofence does not react when `FENCE_ENABLE` is switched off and on again while the vehicle is outside the fence. The test `test_fence_reacts_after_off_and_on` is marked as a strict xfail and will start failing when the bug is fixed upstream. Reported to ArduPilot in [#35829](https://github.com/ArduPilot/ardupilot/issues/35829).
- [#21](https://github.com/serhii-voronyi/ardupilot-sitl-tests/issues/21): in Copter-4.7.3 the current item is not marked with the `current` flag when a mission is read back. The test `test_only_current_item_has_current_flag` is marked as a strict xfail and will start failing when the bug is fixed upstream.
- [#23](https://github.com/serhii-voronyi/ardupilot-sitl-tests/issues/23): in Copter-4.7.3 a value of 2147483647 or more for a 32-bit integer parameter stops the simulator. There is no test for it, because the test would stop the shared simulator and all tests after it would fail.
