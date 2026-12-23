# CLAUDE.md

## Project

System and system integration tests for the ArduPilot Copter autopilot, run against the SITL (Software-in-the-Loop) simulator over MAVLink.

- Autopilot: ArduCopter `Copter-4.7.3`, built in Docker from the official ArduPilot source (`Dockerfile`)
- Tests: Python 3.14, pytest 9.2.0, pymavlink 2.4.50, allure-pytest 2.16.2 (`requirements.txt`)
- Scope, test levels, risks and order of work: `TEST_STRATEGY.md`

## Commands

```
# Build the simulator image (first build takes ~5 minutes)
docker build -t ardupilot-sitl:copter-4.7.3 .

# Start the simulator in the background (MAVLink on TCP port 5760)
docker run -d --rm -p 5760:5760 --name sitl ardupilot-sitl:copter-4.7.3

# The virtual environment is sitl_venv. Use sitl_venv/Scripts/python.exe (Windows) to run Python; plain python is a different interpreter without the project packages.

# Run all tests
pytest -v

# Run only the tests that need the simulator
pytest -v -m sitl

# Stop the simulator
docker stop sitl
```

## Structure

- `helpers/mavlink_helpers.py`: reusable MAVLink helpers (`send_command`, `set_mode`, `wait_for_*`, `is_armed`)
- `helpers/mavlink_constants.py`: shared MAVLink constants (command results, commands, mode flag)
- `helpers/flight_constants.py`: flight values shared by fixtures and tests (hover altitude, altitude tolerance, takeoff and landing timeouts)
- `tests/sitl/conftest.py`: fixtures `mav` (one connection per session), `boot_state` (state saved once at boot, before any test; the boot tests need a fresh simulator), `ready_mav` (STANDBY), `armable_mav` (pre-arm passed, cleanup after the test), `positioned_mav` (position estimate ready), `throttle_mav` (same, releases the throttle override after the test), `guided_mav` (armed in GUIDED on the ground, lands after the test), `flying_mav` (hovering at 10 m in GUIDED)
- `tests/sitl/`: SITL tests, one file per area of `TEST_STRATEGY.md` (`test_connection.py`, `test_arming.py`, ...)
- `tests/unit/`: planned, unit tests for `helpers/` with mocks, no simulator
- `.claude/agents/`: Claude Code subagents; `test-reviewer` reviews tests against the approved table (read-only)

## Test design

- Design tests before writing code. For each area, first make a test design table: what is checked, technique, condition / test value, expected result. Wait for review of the table, then write the code.
- Use ISTQB (International Software Testing Qualifications Board) black-box techniques; the main techniques per area are listed in `TEST_STRATEGY.md`, section 4:
  - EP (Equivalence Partitioning): one test value per group that behaves the same way, valid and invalid groups
  - BVA (Boundary Value Analysis): values at each boundary and on both sides of it
  - Decision table: combinations of conditions and the expected outcome for each
  - State transition: allowed transitions, and transitions that must be refused
  - Error guessing: likely mistakes, such as repeated commands or commands sent too early
- Name the technique in the test's comment, for example `# Checks ... (EP: not-armable partition)`.
- Turn each table row into a test; use parametrize for rows that share the same logic.

## Code rules

- Put a short one-line comment before every test, fixture, helper function, class and constant.
- Put all module constants at the top of the file, right after the imports.
- Write tests in AAA style with `# Arrange`, `# Act` and `# Assert` comments.
- Use named constants from `mavutil.mavlink` (for example `MAV_STATE_STANDBY`), never bare numbers.
- Helpers return values and do not assert. Tests assert, with a clear failure message.
- Mark every SITL test with `@pytest.mark.sitl`.
- Use `@pytest.mark.parametrize` when only the data changes between cases, not the logic.
- Timeouts are a maximum wait, not a speed requirement: measure the real time and add a margin for slower CI machines.
- Tests must not depend on order. Get the start state from fixtures, and leave the vehicle disarmed and in STABILIZE.
- Reason texts (STATUSTEXT) can arrive just after `COMMAND_ACK`; `send_command` already waits for them.

## Facts and versions

- Take expected results from the real system, not from memory: check the ArduPilot `Copter-4.7.3` source or run the command in SITL first.
- Before adding or upgrading a package or GitHub Action, check its current version on PyPI or its official release page, and pin the version.
- Say clearly when something has not been verified.

## Workflow

- Make one change at a time and explain it briefly in plain English. Do not stop for review after each change; show one report at the end. A test design table still needs approval before any code is written.
- While writing or fixing tests, run only the new or changed tests.
- Then use the `test-reviewer` subagent. Give it the approved table and the list of changed files. Check each finding, and fix only the real ones.
- After all changes, run the full suite once on a fresh simulator. If code changes after that, run it again. Changes only in `.md` files do not need a local run.
- Then show one short report: tests added, full suite result, findings fixed, findings rejected and why, files changed, anything not verified.
- Commit, push and open the pull request only after the user's OK.
- Spell out abbreviations on first use in documents (for example "EP (Equivalence Partitioning)").
- Every change goes through a branch and a pull request. Never commit or push directly to `main`.
- In pull request descriptions, do not use checkboxes; write what was checked as plain text.
- Merge only after the CI check is green, with "Squash and merge". Exception: a pull request with only `.md` files has no CI run.
- Do not change the ArduPilot tag in `Dockerfile` or pinned versions in `requirements.txt` without asking.
- Never commit secrets, keys or `.env` files.
