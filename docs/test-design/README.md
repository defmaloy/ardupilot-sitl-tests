# Test design tables

One file per area of [TEST_STRATEGY.md](../../TEST_STRATEGY.md). A table is approved before any test code is written.

| Column | Meaning |
|---|---|
| ID | Area number and row number, for example `A4-03` |
| What is checked | One behaviour per row |
| Technique | EP (Equivalence Partitioning), BVA (Boundary Value Analysis), decision table, state transition, error guessing or smoke |
| Condition | Start state and test value. Several values mean one test per value |
| Expected result | From the ArduPilot source code or a measurement in the simulator |
| Test | Name of the test function, or "planned" if the test is not written yet. "Strict xfail" marks an expected failure because of a known bug, with its issue |

`ACCEPTED`, `FAILED` and `DENIED` are the results in the MAVLink `COMMAND_ACK` answer.
