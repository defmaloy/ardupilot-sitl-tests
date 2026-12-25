# Test Strategy: ArduPilot Copter SITL

This document says what we test and why. The exact test cases are in the test design tables in `docs/test-design/`.

## 1. Goal

Check the core behaviour of the ArduCopter autopilot from the outside, as an external QA (Quality Assurance) team would. The tests act as a ground control station: they send MAVLink (Micro Air Vehicle Link) commands to the SITL (Software-in-the-Loop) simulator and check its responses.

## 2. System under test and environment

| Item | Value |
|---|---|
| Autopilot | ArduCopter `Copter-4.7.3`, built in Docker from the official ArduPilot source |
| Simulator | One Docker container, real-time speed (1×) |
| Connection | MAVLink over TCP, port 5760 |
| Local runs | Docker Desktop on Windows |
| CI (Continuous Integration) | GitHub Actions, Linux |

The exact versions of the Python packages are in `requirements.txt`.

## 3. Test levels

The levels follow the ISTQB (International Software Testing Qualifications Board) CTFL (Certified Tester Foundation Level) v4 syllabus.

| Level | Covered | Where | What and why |
|---|---|---|---|
| Component | Planned | `tests/unit/` | Only our own Python helpers, with mocks and without the simulator. ArduPilot tests its own C++ code |
| Component integration | No | — | ArduPilot covers how its internal parts work together |
| System | Yes, main level | `tests/sitl/` | The autopilot is tested as a black box |
| System integration | Yes | `tests/sitl/` | The MAVLink interface: commands, answers, message fields and value ranges |
| Acceptance | No | — | Needs real hardware and real flights |

## 4. Areas and risk

| # | Area | Risk | Main techniques |
|---|---|---|---|
| 1 | Connection and boot | Low, but every other area depends on it | Smoke, state transition |
| 2 | Arming and pre-arm checks | High | EP, BVA, state transition, error guessing |
| 3 | Flight modes: STABILIZE, ALT_HOLD, LOITER, GUIDED, AUTO, RTL, LAND | High | EP, BVA, state transition, error guessing |
| 4 | Takeoff, move and land in GUIDED mode | Medium, but the areas below depend on it | EP, BVA, state transition, error guessing |
| 5 | Failsafes: lost ground station link, low battery, lost GPS | High | Decision table, BVA, state transition, error guessing |
| 6 | Geofence | High | State transition, BVA, EP, decision table, error guessing |
| 7 | Missions in AUTO mode | Medium | State transition, EP, decision table, error guessing |
| 8 | Parameters: read, write, out-of-range values | Low | State transition, EP, BVA, error guessing |

EP = Equivalence Partitioning, BVA = Boundary Value Analysis.

**Order of work:** first come the areas that others depend on, then the rest by risk. For example, takeoff and landing come before failsafes, because a failsafe in flight can be tested only when the vehicle can take off and land safely.

**Techniques:** for an area without tests, the techniques are a plan. They are updated when its test design table is approved.

### Out of scope

- Other flight modes (niche, or they need special sensors): AUTOTUNE, FLOWHOLD, THROW, AVOID_ADSB and others
- Real radio links and hardware interfaces
- Performance testing

## 5. Test design

1. Each area starts with a test design table: what is checked, technique, condition and expected result.
2. Expected results come from the ArduPilot source code or from a measurement in the simulator, not from memory.
3. The table is approved before any test code is written.
4. Each table is stored in `docs/test-design/`, so every test can be traced back to its row.

## 6. Can we trust the tests?

- **False passes:** a test must fail when the behaviour is broken. For safety-critical tests we create a deliberate fault and check that the test fails. Example: the motors are stopped in the air, and the landing test must fail. The faults and their results are written in the pull request.
- **Checks over time:** "nothing happened" is checked for a few seconds when the reaction needs time to show (movement, altitude, a failsafe). For a mode or the armed state, one new HEARTBEAT after the answer is enough.
- **Flaky tests:** a timeout is a measured time plus a margin for slower CI machines. A test must not check a value at a limit that drifts by itself.

## 7. Test independence

- A full run starts with a fresh simulator. The boot state and the answer to one early arm command are saved before the first test.
- Every test must start from the same state: connected, STANDBY, disarmed, on the ground. The fixtures are responsible for this. The boot tests and the early arming test use the saved data instead.
- Every test leaves the vehicle on the ground, disarmed, in STABILIZE, with changed parameters restored and no active failsafe.

## 8. Entry and exit criteria

- **Entry:** the Docker image builds, and the simulator reaches STANDBY.
- **Exit for an area:** every row of its table has a test, all tests pass or have a documented bug, and CI is green.

## 9. Bug handling

1. Each confirmed bug gets a GitHub issue with steps to reproduce.
2. The test stays in the suite as a strict xfail (an expected failure). It alerts us when the bug is fixed. Exception: a bug that stops the simulator gets an issue but no test, because all tests after it would fail.
3. A confirmed ArduPilot bug can be reported to the ArduPilot project.

## 10. CI pipeline

**Works today:** on every pull request and every push to `main`, the Docker image is built, a fresh simulator starts, and all tests run. The run is skipped when only documents or agent settings changed. After a run on `main`, also when tests failed, the Allure report is published to GitHub Pages.

**Planned:**

- Unit tests for the helpers, before the Docker build
- SITL tests split between several simulators, to keep the run short

## 11. Known limits

- SITL physics is simpler than real flight: the results show the autopilot's logic, not real flight quality.
- The tests run on one autopilot version. Another version needs a new check of the expected results.
