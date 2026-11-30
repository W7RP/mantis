# Phase 3 gate

Branch `phase-3-model`. Ready for review; not approved. Every evidence file here was produced at commit `1ac9659`; later commits change only docs and this folder. Only the 22 Phase 2 dev recordings were used, one seed per config. Nothing under `sim/scenarios/held-out/` was loaded: `model.dataset.load_dev` refuses any recording whose config is not in `dev/`, and a test checks that.

## Gate items

- [x] Comparison table on dev scenarios, including the baseline: [comparison.txt](comparison.txt). Each detector was tuned on dev by the grid in [sweep.txt](sweep.txt), with the same front end (5 ms noise filter, rotation gate).

  | Detector | S1 in time | S2 in time | S2 side | S5 in time | S6 in time | False actions |
  |---|---|---|---|---|---|---|
  | Baseline: total event rate | 0/4 | 0/3 | 3/3 | 0/4 | 0/2 | 0 |
  | A: rate growth in the corridor | 4/4 | 3/3 | 3/3 | 0/4 | 2/2 | 0 |
  | A without its growth test | 4/4 | 3/3 | 3/3 | 0/4 | 2/2 | 0 |
  | B: time-surface time to contact | 4/4 | 3/3 | 3/3 | 0/4 | 2/2 | 0 |
  | B without the rotation gate | 0/4 | 0/3 | 3/3 | 0/4 | 0/2 | 407 |
  | B fixed point | 4/4 | 3/3 | 3/3 | 0/4 | 2/2 | 0 |

  False actions are counted over 2.46 minutes of flight with no collision course (S3, S4, S6 without an obstacle, S7 up to its fault, and collision runs before their last 3 s). The baseline only alarms 0.06 to 0.29 s before contact. A and B tie on hits. A's smallest margin over the required lead is 0.13 s (s1_pole40_v40); B's is 0.38 s (s1_pole20_v30). In the sweep, 95 of 720 settings of B tie with its best, against 8 of 1,260 for A. Per-run lead times are in comparison.txt.
- [x] Chosen algorithm recorded in `DECISIONS.md`: decision 27 (B), with the rotation gate (28), the map format (29) and the scoring rules (30). A and B tie on dev hits, so the choice rests on margin, on A scoring the same without its growth test (it reacts to any events above the horizon, which an empty sky makes easy), and on B measuring what Phase 6 can compensate. Jonathan was asked; B is the recommendation.
- [x] Fixed-point results reported against floating point: the last table in [comparison.txt](comparison.txt). Same hits, false actions and S2 sides, and the first alarm falls on the same tick in every run. Over all runs the float model raises 3,046 alarm ticks and the fixed model 3,055; 9 ticks differ, all in two S2 runs after the first alarm. The noise filter keeps slightly more events in fixed point (the "kept diff %" column). The likely cause, not checked event by event, is that ages are counted on the 32 us grid, so an age that passes the 5 ms window can be up to 31 us longer.

Memory and operations per event: [cost.txt](cost.txt). B needs two 128 x 128 maps (16 of the 50 BRAM36), 12 map reads, 2 writes and 2 multiplies per event, and 5 block RAM port cycles per event against 37 cycles available at the R3 rate. These are counts from the model's structure, not synthesis.

All 68 tests pass, the 47 from Phase 2 and 21 new: [pytest.txt](pytest.txt).

## Scoring rules

Open loop: the recordings were flown without braking, so on a collision course the contact time is the impact time.

- Required lead: d_brake(v)/v + 0.3 s with d_brake = v^2 / (2 x 2 m/s^2), the controller's limit. Phase 5 measures the real d_brake, which can only be longer, so these hits may not all survive.
- An alarm more than 3 s before contact is a false action, and that run is not a hit.
- S6 has no pass line and is reported as it came.

## What failed or is not covered

- **S5: every detector misses every run.** The rotation gate blocks decisions while the drone yaws, which in S5 is most of the run. Without the gate, B alarms on S5 but also on everything else (407 false actions). This is the Phase 6 problem: compensation should let the gate go.
- **Tiny sample.** One seed per config, 11 collision runs and 2.46 minutes of non-collision flight. One false action would be 0.4 per minute, close to R2's 0.5. The dev configs have 110 seeds; recording the rest would firm this up.
- **Tuned and scored on the same runs.** That is what dev is for, but expect held-out results to be worse.
- **Unequal tuning effort.** The sweep tried 24 baseline settings, 1,260 for A and 720 for B. The baseline has no hit at any setting, and its leads are far short, so more settings are unlikely to change its row. B's chosen setting was picked from an earlier, narrower sweep and ties with the best here; sweep.txt prints its rank. Any tied setting gives the same dev result.
- **Tick boundaries in Phase 4.** The model counts each event in the tick of the next heartbeat. If RTL pipeline delay lets late events of a batch land after the heartbeat, counts will differ. Phase 4 must fix that rule before the bit-exact comparison.
- **Side choice is thin.** It comes from a 20 ms count at the first alarm, and only three S2 runs test it. Phase 7 owns the latched side.
- **The corridor is fixed in pixels.** The detector does not know its speed, so it cannot turn a pixel offset into metres.
- **Scene help.** The sky above the obstacles is empty, which keeps the corridor quiet. The cluttered S6 runs passed, but a real background would add events there.
- **The map sweeper is assumed.** The fixed model treats entries older than 2^15 units as invalid; Phase 4 must build the sweeper that makes the RTL do the same.

## Changes to interfaces, tests and criteria

- No interface changed. The detector thresholds become `cfg_t` fields with `mantis_pkg.sv` at the start of Phase 4 (SPEC "Still open" updated).
- `pytest.ini` now also collects `model/tests`.
- An earlier sweep stopped at the edge of its grid for A (corridor width and rate floor), which made A look worse than it is. That output was replaced; the grids were widened and everything rerun for this gate.
- New scoring rules (decision 30) for open-loop lead time; no pass line was changed.

## Carried over

- From Phase 2: event-loss bursts last up to 18 ms, longer than the 10 ms timeout, so the Phase 5 heartbeat must come from the step clock.
