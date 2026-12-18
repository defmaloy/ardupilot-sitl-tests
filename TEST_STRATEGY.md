# Test Strategy: ArduPilot Copter SITL

## 1. Goal

Check the core behaviour of the ArduCopter autopilot from the outside, as an external QA (Quality Assurance) team would. Tests send MAVLink (Micro Air Vehicle Link) commands to the SITL (Software-in-the-Loop) simulator and check its responses.

## 2. System under test

| Item | Value |
|---|---|
| Autopilot | ArduCopter `Copter-4.7.3`, built in Docker from the official ArduPilot source |
| Connection | TCP port 5760, tests act as a ground control station |
| MAVLink library | `pymavlink` 2.4.50 |

## 3. Test levels

Levels follow the ISTQB (International Software Testing Qualifications Board) CTFL v4 syllabus.

| Level | Covered | Where | Reason |
|---|---|---|---|
| Component | No | — | ArduPilot covers its own C++ code with GTest unit tests on every commit |
| Component integration | Yes, small | `tests/unit/` | Tests our own Python helper functions with mocks, no simulator |
| System | Yes, main level | `tests/sitl/` | The autopilot is tested as a black box |
| System integration | Yes | `tests/sitl/` | The MAVLink interface: message types, fields and value ranges |
| Acceptance | No | — | Needs real hardware and real flights |

Note: `tests/unit/` tests only this project's Python helpers. It is not related to ArduPilot's own C++ unit tests.

## 4. Feature map and risk

| # | Area | Risk | Main techniques |
|---|---|---|---|
| 1 | Connection and boot | Low, but every other test depends on it | Smoke, state transition |
| 2 | Arming and pre-arm checks | High | Decision table, state transition |
| 3 | Flight modes: STABILIZE, ALT_HOLD, LOITER, GUIDED, AUTO, RTL, LAND | High | EP (Equivalence Partitioning), state transition |
| 4 | Takeoff, move and land in GUIDED mode | Medium | BVA (Boundary Value Analysis), state transition |
| 5 | Failsafes: lost ground station link, low battery | High | Decision table, state transition |
| 6 | Geofence | High | BVA |
| 7 | Missions in AUTO mode | Medium | State transition, error guessing |
| 8 | Parameters: read, write, out-of-range values | Low | EP, BVA |

**Order of work:** areas are covered in the order of the table. Connection comes first because all other areas depend on it; high-risk areas come before medium and low ones.

### Out of scope

- The other flight modes (niche or need special sensors): AUTOTUNE, FLOWHOLD, THROW, AVOID_ADSB and others
- Real radio links and hardware interfaces
- Performance testing

## 5. Test environment

| Item | Value |
|---|---|
| Simulator | Docker image `ardupilot-sitl:copter-4.7.3`, real-time speed (1×) |
| Python / pytest | Python 3.14, pytest 9.2.0 |
| Local | Docker Desktop on Windows |
| CI (Continuous Integration) | GitHub Actions, Linux |

## 6. Test independence

Every SITL test starts from the same state: connected, STANDBY, disarmed, on the ground. A fixture checks this before each test. Tests that fly return the vehicle to the ground and disarm it. If a test module cannot do this reliably, it runs with a fresh container.

## 7. Entry and exit criteria

- **Entry:** the Docker image builds, and the simulator reaches STANDBY.
- **Exit:** all planned tests pass, or each failure is documented as a bug with a strict xfail test, and CI is green.

## 8. Bug handling

Each confirmed bug gets a GitHub issue with steps to reproduce, plus a strict xfail test (an expected-failure test that alerts us if the bug is ever fixed). Confirmed ArduPilot bugs can be reported upstream to the ArduPilot project.

## 9. CI pipeline

1. Unit tests run first (fast, no Docker).
2. The Docker image is built and the SITL tests run.
3. An Allure report is attached to every run.

## 10. Known limits

- SITL physics is simpler than real flight: results show the autopilot's logic, not real-world flight quality.
- CI machines are slower than a local PC, so timeouts include a safety margin.
