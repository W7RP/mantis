# Phase 1 gate

Branch `phase-1-specify`. Ready for review; not approved. The evidence files below were produced at commit `4bff5ce`; later commits on the branch change only docs and this file.

## Gate items

- [x] Every requirement has a test that will judge it. The "Requirement to test" table in `docs/VERIFICATION.md` gives each of R1 to R9 its test, the phase that builds it, the set it runs on and its pass line. The scenario sets are sized for the run counts those pass lines need, and `pytest` checks this for dev (R1: 20 S1 runs, R2: 6.1 minutes of S3 and S4, R7: 20 S5 runs). Evidence: [pytest_sim.txt](pytest_sim.txt), [scenarios_dev.txt](scenarios_dev.txt)
- [x] Remaining TBDs name the phase that will set them. `docs/SPEC.md` has no TBD left in the requirement table; the "Still open" table lists seven items, each with its phase (R1 braking distance: 5; R3 rate, X3 size, gyro signs, plugin topics: 2; detector config: 3; dodge speeds if they fail: 7).
- [x] The goal and non-goals fit in one minute: "In one minute" at the top of `docs/SPEC.md`, three short paragraphs.

## What was set

| Item | Value | Decision |
|---|---|---|
| R1 | lead time >= d_brake(v)/v + 0.3 s in >= 95% of >= 20 S1 runs | 8 |
| R2 | <= 0.5 false actions per minute over >= 6 minutes of S3 and S4 | 9 |
| R5 | <= 2,000 cycles (20 µs) | 10 |
| R7 | compensation on: S5 meets R1 lead time in >= 90% of >= 20 runs, S4 meets R2 | 11 |
| R8 | no contact in >= 90% of >= 20 held-out S2 runs, 10 per side | 12 |
| R9 | BRAKE within 10 ms (1,000,000 cycles) | 13 |
| Scene | 60° field of view, camera level 0.15 m ahead of `base_link`; 1.5 to 4.0 m/s at 1.5 m; poles 0.2 to 0.4 m, boxes 1.0 m | 14 |
| Interfaces | valid-only sensor inputs; `gyro_t`, `cmd_t`, `counters_t`, `fault_t`, `cfg_t` | 15 |
| Scenario format | TOML, 22 dev and 23 held-out configs, 5 seeds each | 16 |
| Flight adapter | turns actions into X3 setpoints; may read odometry | 17 |

R1 through R9 targets other than R3 and the R1 braking distance were proposed in the project thread on 2026-11-29 for Jonathan to confirm or change.

## Checks run

| Check | Result | Evidence |
|---|---|---|
| `verilator --lint-only -Wall rtl/common/mantis_pkg.sv` | clean, one waiver | [lint_mantis_pkg.txt](lint_mantis_pkg.txt) |
| `pytest -v` (scenario checker) | 16 passed | [pytest_sim.txt](pytest_sim.txt) |
| `python -m sim.scenario_config sim/scenarios/dev` | 22 configs, 110 runs, all valid | [scenarios_dev.txt](scenarios_dev.txt) |
| `python -m sim.scenario_config sim/scenarios/held-out` | 23 configs, 115 runs, all valid | [scenarios_held_out.txt](scenarios_held_out.txt) |
| `make -C tb/smoke` (all existing RTL tests) | 1 test, 1 pass | [smoke_test.txt](smoke_test.txt) |

## Changes to interfaces, tests and criteria

- Interface: the top-level event input lost its `ready`. `docs/ARCHITECTURE.md` used to say back-pressure reaches the bridge; now the sensor inputs are valid-only and `event_fifo` drops and counts (decision 15). No RTL used the old port, so nothing else changed.
- Requirement wording: R1 changed from "braking time + margin" to "braking distance / speed + margin" (decision 8). Every other change fills a TBD.
- Lint waiver: `UNUSEDPARAM` on `SRC_TIMEOUT_CYCLES` in `mantis_pkg.sv`, because linting the package alone finds no user. It should become unnecessary in Phase 4, when `control_fsm` uses the constant.
- New files: `sim/scenario_config.py`, `sim/tests/`, `pytest.ini`, `sim/scenarios/`. `sim/.gitkeep` removed.

## Held-out set

The held-out configs were written in this phase, before any detector exists, so nothing could be tuned to them. They were loaded once, by the format checker above, to confirm they parse and match their scene. No test loads them; the pytest suite reads `dev/` only.

## Open problems

- The X3's real size against the 0.5 m collision allowance, and the gyro axis signs, are written from definitions and checked only in Phase 2.
- The 2 m/s² acceleration limit comes from the Gazebo X3 example. If braking is much worse in practice, R1 gets harder; the target stays.
- The dev set has 6.1 minutes of S3 and S4 flight, just over the R2 minimum. Runs that end early (a false brake) still count their full configured length; Phase 5 scoring must count actual flight time instead.

## Independent review
