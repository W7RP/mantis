# Phase 1 gate

Branch `phase-1-specify`. Ready for review; not approved. The evidence files below were produced at commit `b1332aa`; the commit after it changes only this file.

## Gate items

- [x] Every requirement has a test that will judge it. The "Requirement to test" table in `docs/VERIFICATION.md` gives each of R1 to R9 its test, the phase that builds it, the set it runs on and its pass line. The scenario sets have the runs those pass lines need: per-scene counts and minutes are printed in [scenarios_dev.txt](scenarios_dev.txt) and [scenarios_held_out.txt](scenarios_held_out.txt). Dev: 20 S1 runs (R1), 20 S5 runs (R7), 6.08 minutes of S3 and S4 (R2), 3.75 minutes of S4 (R7). Held-out: 20 S1, 20 S2 with 10 per side (R8), 20 S5, 6.37 minutes of S3 and S4, 3.75 minutes of S4. `pytest` enforces the dev minimums: [pytest_sim.txt](pytest_sim.txt)
- [x] Remaining TBDs name the phase that will set them. `docs/SPEC.md` has no TBD left in the requirement table; the "Still open" table lists seven items, each with its phase (R1 braking distance: 5; R3 rate, X3 size, gyro signs, plugin topics: 2; detector config: 3; dodge speeds if they fail: 7).
- [x] The goal and non-goals fit in one minute: "In one minute" at the top of `docs/SPEC.md`, three short paragraphs.

## What was set

| Item | Value | Decision |
|---|---|---|
| R1 | lead time >= d_brake(v)/v + 0.3 s in >= 95% of >= 20 S1 runs | 8 |
| R2 | <= 0.5 false actions per minute over >= 6 minutes of S3 and S4 | 9 |
| R5 | <= 2,000 cycles (20 µs), timed on action changes | 10 |
| R7 | compensation on: S5 meets R1 lead time in >= 90% of >= 20 runs; S4 <= 0.5 false actions per minute over >= 3.5 minutes | 11 |
| R8 | no contact in >= 90% of >= 20 held-out S2 runs, 10 per side | 12 |
| R9 | BRAKE within 10 ms (1,000,000 cycles); timer fires at 999,000 cycles | 13 |
| Scene | 60° field of view, camera level 0.15 m ahead of `base_link`; 1.5 to 4.0 m/s at 1.5 m; poles 0.2 to 0.4 m, boxes 1.0 m | 14 |
| Interfaces | valid-only sensor inputs; `gyro_t`, `cmd_t`, `counters_t`, `fault_t`, `cfg_t` | 15 |
| Scenario format | TOML, 22 dev and 23 held-out configs, 5 seeds each | 16 |
| Flight adapter | turns actions into X3 setpoints; may read odometry | 17 |

The requirement targets were proposed to Jonathan in the project thread on 2026-11-29 and are waiting for him to confirm or change them.

## Checks run

| Check | Result | Evidence |
|---|---|---|
| `verilator --lint-only -Wall rtl/common/mantis_pkg.sv` | clean, one waiver | [lint_mantis_pkg.txt](lint_mantis_pkg.txt) |
| `pytest -v` (scenario checker) | 18 passed | [pytest_sim.txt](pytest_sim.txt) |
| `python -m sim.scenario_config sim/scenarios/dev` | 22 configs, 110 runs, all valid | [scenarios_dev.txt](scenarios_dev.txt) |
| `python -m sim.scenario_config sim/scenarios/held-out` | 23 configs, 115 runs, all valid | [scenarios_held_out.txt](scenarios_held_out.txt) |
| `make -C tb/smoke` (all existing RTL tests) | 1 test, 1 pass | [smoke_test.txt](smoke_test.txt) |

## Changes to interfaces, tests and criteria

- Interface: the top-level event input lost its `ready`. `docs/ARCHITECTURE.md` used to say back-pressure reaches the bridge; now the sensor inputs are valid-only and `event_fifo` drops and counts (decision 15). No RTL used the old port, so nothing else changed.
- Requirement wording: R1 changed from "braking time + margin" to "braking distance / speed + margin" (decision 8). Every other change fills a TBD.
- Decisions 11 and 13 were corrected on this branch, before merge, after the review below. Both rows are new in this phase.
- Lint waiver: `UNUSEDPARAM` on `SRC_TIMEOUT_CYCLES` in `mantis_pkg.sv`, because linting the package alone finds no user. It should become unnecessary in Phase 4, when `control_fsm` uses the constant.
- New files: `sim/scenario_config.py`, `sim/tests/`, `pytest.ini`, `sim/scenarios/`. `sim/.gitkeep` removed.

## Held-out set

The held-out configs were written in this phase, before any detector exists, so nothing could be tuned to them. They were loaded only by the format checker above, to confirm they parse and match their scene. No test loads them; the pytest suite reads `dev/` only.

## Open problems

- The X3's real size against the 0.5 m collision allowance, and the gyro axis signs, are written from definitions and checked only in Phase 2.
- The 2 m/s² acceleration limit comes from the Gazebo X3 example. If braking is much worse in practice, R1 gets harder; the target stays.
- The dev set has 6.08 minutes of S3 and S4 flight, just over the R2 minimum. Scoring in Phase 5 must count actual flight time; a run that ends in a false brake is shorter than its configured length.
- 32-bit event counters saturate after about 43 s at one event per cycle. Recheck the width once Phase 2 gives the R3 rate.

## Independent review

A separate review of `main..phase-1-specify` at `ad37654` checked the package rules, the consistency of all numbers across docs, the gate items, the scenario geometry and the commit history. It found:

| Finding | Fix |
|---|---|
| R7's "S4 meets R2" could never be judged: S4 has 3.75 minutes, R2 needs 6 | R7 now sets its own S4 minimum of 3.5 minutes (`b61d124`) |
| R9 timer at exactly 1,000,000 cycles leaves no room for registers before the command | timer now fires at 999,000 cycles (`b61d124`) |
| The timestamp wrap test passed for any non-zero offset | it now checks that a dev run crosses 2^32 µs (`b1332aa`) |
| Start jitter was not used in the clearance checks | checks now use the worst-case jitter, with two tests that fail without it (`b1332aa`) |
| "6.1 minutes" was not printed by any evidence file | the checker prints per-scene runs and minutes (`b1332aa`) |
| R5 not observable when the action does not change | R5 is timed on action changes (`b61d124`) |
| `cmd_t` had no bit ranges; counter-width claim depended on an unmeasured rate | both stated in `docs/ARCHITECTURE.md` (`b61d124`) |
| Unused `default` argument in the checker | removed (`b1332aa`) |

It found no problems with the SystemVerilog rules, the field widths, the geometry, the commit messages or held-out isolation. The run after the fixes is the evidence above. The reviewer did not re-check the fixes.
