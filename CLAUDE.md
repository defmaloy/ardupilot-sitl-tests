# CLAUDE.md

System and system integration tests for the ArduPilot Copter autopilot, run against the SITL (Software-in-the-Loop) simulator over MAVLink.

- `TEST_STRATEGY.md`: what we test and why
- `docs/test-design/`: approved test design tables, one file per area
- This file: how to work in this project

## Commands

Use `sitl_venv/Scripts/python.exe` (Windows). Plain `python` is another interpreter without the project packages.

```
# Build the simulator image
docker build -t ardupilot-sitl:copter-4.7.3 .

# Start a fresh simulator
docker run -d --rm -p 5760:5760 --name sitl ardupilot-sitl:copter-4.7.3

# Run one file, one test, or everything
sitl_venv/Scripts/python.exe -m pytest -v tests/sitl/test_arming.py
sitl_venv/Scripts/python.exe -m pytest -v -k test_disarm_on_ground
sitl_venv/Scripts/python.exe -m pytest -v

# Stop the simulator
docker stop sitl
```

## Workflow: explore, plan, code, commit

For a small fix (a typo, a comment, a document), skip phases 1 and 2.

**1. Explore.** Read the related tests, helpers and the ArduPilot `Copter-4.7.3` source. Measure the real behaviour in the simulator. Do not change project files.

**2. Plan.** For a new area, or a new or changed row in an existing area, write or update the test design table in `docs/test-design/`, in the same format as the existing ones. Every expected result comes from the source code or a measurement. Name 2-3 safety-critical tests for a deliberate fault. **Stop and wait for approval.** Approving a table also approves its planned rows and the test removals named in it. Rows marked "planned" in an approved table start at phase 3.

**3. Code.** Work without stopping after each change.

1. Write the tests from the approved table. While working, run only the new or changed tests.
2. For the chosen safety-critical tests, create the deliberate fault and check that the test fails. The fault never stays in the project.
3. Fill in the test names in the design table. Do not write test counts in documents.
4. Use the `test-reviewer` subagent. Give it the area and the list of changed files. Check each finding, and fix only the real ones.
5. Run the full suite once on a fresh simulator. If code changes after that, run it again. A change only in documents or `.claude/` needs no local run and has no CI run.
6. Show one short report: tests added, full suite result, deliberate faults, reviewer findings (fixed, and rejected with the reason), decisions you made, files changed, anything not verified.

**4. Commit.** Only after the user's OK: commit, push the branch and open a pull request. The pull request description includes the deliberate faults and their results, and the result of the full local run. The user merges on GitHub.

## Decide or ask

Decide small things yourself (names, helpers, comments, timeouts) and list them in the report. Ask the user only about:

- Approving a test design table
- Deleting a test that no approved table names, or changing an expected result
- Adding a package, or changing a version in `requirements.txt` or `Dockerfile`
- A simulator result that differs from the approved table: it can be a bug. Never change an expected result just to make a test pass
- Commit, push and pull request

## Test code

- One short comment line before every test, fixture, helper, class and constant. In a test, end it with the technique, for example `(BVA: below the boundary)`.
- AAA style with `# Arrange`, `# Act` and `# Assert`. Mark every SITL test with `@pytest.mark.sitl`.
- Use `parametrize` when only the data changes.
- Constants go at the top of the file. A constant used in two files goes to `helpers/`. Use names from `mavutil.mavlink`, never bare numbers.
- Helpers return values and do not assert. Tests assert, with a clear failure message.
- Get the start state from fixtures. Leave the vehicle on the ground, disarmed, in STABILIZE, with changed parameters restored and no active failsafe.
- Check "nothing happened" for a few seconds when the reaction needs time (movement, altitude, a failsafe). For a mode or the armed state, one new HEARTBEAT after the answer is enough.
- A timeout is a measured time plus a margin for slower CI (Continuous Integration) machines.

## Good to know

- The boot tests and A2-09 need a fresh simulator: `boot_state` and `early_arm` are saved once, before the first test.
- All tests share one MAVLink connection. Remove everything a test adds to it, for example a message hook.
- A normal disarm command is refused in flight, so land first.
- `wait_for_*` helpers can return the last value seen after a timeout. Check the value, not only that it exists.

## Git and documents

- One branch and one pull request per change. Never work on `main`.
- After a pull request is merged: switch to main, pull, run git fetch --prune, and delete the local branch. A squash merge needs git branch -D, so first check with gh pr view that the pull request is merged. Never delete a branch that is not merged.
- Every commit message ends with the line `Assisted-by: Claude` (set in `.claude/settings.json`). No other AI signature, email or link.
- In pull request descriptions, use plain text, no checkboxes.
- Write documents in plain English. Spell out an abbreviation on its first use.
- Each fact lives in one document. Link to it instead of repeating it.
- Check the current version on the official page before you suggest a package or a GitHub Action. Say clearly what is not verified.
