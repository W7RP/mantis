# Phase 5 gate

Branch `phase-5-brake`. Pushed for review; the gate is not approved. R1 is now met on dev at 19/20 (95%) with decision 41, which Jonathan approved on 2026-12-02 (next section). The sections after it describe the first submission, R1 17/20, and are kept as history. Only dev configs were flown; the runner and `scripts/closed_loop_all.sh` refuse `held-out/`.

Plan: [plan.md](plan.md). Independent review and what was done with each finding: [review.md](review.md).

## Gate items

- [x] **Demo video: the drone stops before a pole**: `phase5_demo_s1_pole30_v20_1101.mp4` (H.264, 1000 x 510, 25 fps, 15.5 s, 2.8 MB; kept out of git, hash in [video.txt](video.txt) and `results/manifest.md`; a copy is in `Z:\Projects\mantis-phase5\`). Run s1_pole30_v20 seed 1101 flown in closed loop from 87604ef with the chase camera and a 5 s hold after the scenario (the only modified tracked file at the start was STATUS.md). BRAKE at 6.18 s with 1.88 s of lead (0.96 s required), stopped at 7.87 s with 2.26 m between footprint and pole, then held 7.6 s while events fell from 57,500 per second to 1. Left: chase camera; right: event camera with the last 10 ms of events; bottom: FSM state, command, corridor count, alarm, and a timeline of events per 2 ms coloured by state; a top view and the clearance are ground truth, labelled display only. Command, score and run metadata in [video.txt](video.txt). The video was recorded before decision 41 and was not re-recorded. Seed 1101 flown with decision 41 braked at the same step: BRAKE at 6.180 s, 1.88 s of lead, stopped 2.26 m from the pole ([r1/scores_rtl_fix.txt](r1/scores_rtl_fix.txt)).
- [x] **It stays stopped after events fade**: in the video, and in scoring for every RTL run that braked (definition: from the stop to the end of the run the command stays BRAKE, the drone moves under 0.25 m, at least 2 s, and in the last second the event rate is under 0.1 of its rate before the brake with no alarm). Primary set: S1 20/20, S7 10/10 ([scores_rtl.txt](scores_rtl.txt)). Drift after the stop 0.015 to 0.018 m; event rate down from 47,000 to 172,000 per second before the brake to 0 to 9 per second at the end.
- [x] **S1, S3, S7 results over repeated runs**: every dev seed, RTL detector and baseline, below. **R1 is met on dev with decision 41: 19/20 (95%), with no run to spare.** The first submission had 17/20 (85%).

## R1 with decision 41 (current)

Decision 41 (`cfg_t.lever_min`, docs/DECISIONS.md) drops a time-to-contact axis term within 3.5 px of the image centre. It came from replaying the two early alarms of the first submission: each was a burst from one pole-top pixel 1.5 px from the centre column, not a real time to contact ([r1/diagnosis.md](r1/diagnosis.md)). It is an interface change (`cfg_t` gains a field), approved by Jonathan on 2026-12-02. The R1 follow-up was done on `phase-5-r1-fix` and merged into this branch by fast-forward. Full write-up: [r1/proposal.md](r1/proposal.md).

The same 45 dev configs and seeds as the primary set were flown again, with `HOLD_S=4` and the RTL detector through the bridge ([r1/scores_rtl_fix.txt](r1/scores_rtl_fix.txt)). One run failed at startup and was re-flown ([r1/closed_loop_log_retry.txt](r1/closed_loop_log_retry.txt)).

| Scene | Measure | Before (primary set) | After (decision 41) |
|---|---|---|---|
| S1 | R1 hits | 17/20 (85%) | **19/20 (95%)** |
| S1 | early (> 3 s) | 2 (1102: 4.49 s, 1105: 3.49 s) | 0 |
| S1 | short | 1 (1123: 1.26 s against 1.28 s) | 1 (1121: 1.24 s against 1.28 s) |
| S1 | collisions | 0/20 | 0/20 |
| S1 | stayed stopped | 20/20 | 20/20 |
| S1 | least footprint clearance at the stop | 1.03 m | 0.97 m |
| S3 | runs with a false action | 0/15 | 0/15 |
| S3 | collisions | 0/15 | 0/15 |
| S7 | BRAKE within 1,000,000 cycles (R9) | 10/10, max 999,002 | 10/10, max 999,002 |
| S7 | stayed stopped | 10/10 | 10/10 |
| all | lost batches / irregular gyro / dropped events | 0 / 0 / 0 | 0 / 0 / 0 |

Lead times of the 19 hits: minimum 1.25 s, median 1.43 s, maximum 1.90 s ([r1/leads_fix.txt](r1/leads_fix.txt)). No hit came within 1.10 s of the 3 s cap.

Caveats:
- **No slack.** 19/20 is exactly 95%; one more miss fails R1. The miss is in the 3.68 m/s config (s1_pole40_v40_1121, 40 ms short). At that speed the detector can alarm at most about 1.44 s before contact (tau_max 1.5 s) and R1 needs 1.284 s, so the count has to reach 40 inside a window of about 0.16 s. Whether it does depends on the flight: seed 1123 was a hit in three flights and 23 ms short in the fourth ([r1/proposal.md](r1/proposal.md)).
- **Near-miss burst in the 1105 replay.** With decision 41, s1_pole30_v20_1105 reached a count of 36 (threshold 40) about 4.1 s before contact. All 36 events came from one pixel, (65, 40), within 1.9 ms, and the vertical axis term gave 0.33 to 0.38 s against a true 4.21 s ([r1/alarm_trace_fix_1105.txt](r1/alarm_trace_fix_1105.txt)). Decision 41 removes the cases that failed, but a single pixel's burst can still count through the far axis.

Deferred by Jonathan on 2026-12-02 (open items in docs/DECISIONS.md, not decisions):
1. Widen the 3.68 m/s window by re-tuning `tau_max` or `count_threshold`.
2. Count a single pixel's burst once (per-pixel once-per-window counting or a refractory period), possibly in Phase 6.

Vivado after decision 41 and `control_fsm` ([vivado_mantis_top.txt](vivado_mantis_top.txt), reports copied beside it): xc7a35ticsg324-1L, out of context, 100 MHz, placed and routed at 7a80d08, same flow as Phase 4. Timing is met.

| | Phase 4 | Phase 5 | Delta |
|---|---|---|---|
| Setup WNS | 0.473 ns | 0.428 ns | -0.045 ns |
| Setup TNS | 0 | 0 | |
| Hold WHS | 0.085 ns | 0.082 ns | -0.003 ns |
| Slice LUTs | 1,593 (7.7 %) | 1,681 (8.1 %) | +88 |
| Flip-flops | 1,552 (3.7 %) | 1,663 (4.0 %) | +111 |
| Block RAM tiles | 18 of 50 | 18 of 50 | 0 |
| DSPs | 2 of 90 | 2 of 90 | 0 |

`control_fsm` takes 17 LUTs and 111 flip-flops; the lever cut adds 43 LUTs to `region_motion`. The worst path is now inside `looming_detect`.

Tests at 2e1115d (same `rtl/`, `tb/`, `model/` and `sim/` as 7a80d08), in [final/](final/):
- pytest: 99 passed ([final/pytest.txt](final/pytest.txt)).
- Verilator lint, whole design and every module: clean ([final/lint.txt](final/lint.txt)).
- Bridge clean build and gtests: 15 of 15 ([final/bridge_tests.txt](final/bridge_tests.txt)).
- cocotb ([final/cocotb_all.txt](final/cocotb_all.txt)): 13 of 14 bench runs pass, including `mantis_top` bit-exact against the fixed model on all 22 dev recordings with 0 mismatches and 0 dropped, R5 to `cmd_valid` max 13 cycles (bound 2,000), and both `control_fsm` builds.
- **One failure, `tb/tick_sync` (no extra delay), `test_reset_mid_stream_restarts_ticks_cleanly`.** The `a_marker_not_lost` assertion (rtl/tick_sync.sv:141) fired at 1,450 ns. The run's random seed was 1796261647. That seed fails every time, and seeds 1, 2 and 3 pass ([final/tick_sync_seed_repro.txt](final/tick_sync_seed_repro.txt); its header shows uncommitted changes because the docs were being edited). `tick_sync` and its bench have not changed since Phase 4 (1c8bf89), and every earlier run passed, so this is a seed the earlier runs did not hit, not an effect of decision 41. The assertion is written for the input contract, under which heartbeats come about 200,000 cycles apart and the 10-deep marker queue cannot fill. This test sends a heartbeat on about 5 % of cycles into a sink that is ready 30 % of the time, so with this seed more than 10 markers were waiting. The likely fix is in the stimulus (keep heartbeats far enough apart for the queue to drain), but that changes a Phase 4 test and needs a decision; it is not fixed here. The closed-loop and bit-exact runs keep real heartbeat spacing (one per 200,000 cycles).

## Results before decision 41 (history)

Primary set: every dev seed of S1 (4 configs x 5 = 20 runs), S3 (15) and S7 (10), each run followed by a 4 s hold ([scores_rtl.txt](scores_rtl.txt)). Baseline: the same 45 seeds without hold ([scores_baseline.txt](scores_baseline.txt)). A first RTL set without hold is reported too ([scores_rtl_first_set.txt](scores_rtl_first_set.txt)); why there are two sets is under "What failed".

| Scene | Measure | RTL, primary set | RTL, first set | Baseline |
|---|---|---|---|---|
| S1 | R1 hits (lead >= d_brake(v)/v + 0.3 s, alarm no earlier than 3 s) | 17/20 (85%) | 19/20 (95%) | 0/20 (0%) |
| S1 | collisions | 0/20 (0%) | 0/20 (0%) | 20/20 (100%) |
| S1 | least lead time / required | 1.26 s / 1.28 s | 1.33 s / 1.28 s | 0.06 s |
| S1 | least footprint clearance at the stop | 1.03 m | 1.29 m | 0.02 m (after contact) |
| S1 | stayed stopped after events faded | 20/20 | (no hold) | 0/20 |
| S3 | false actions per minute of cruising | 0 in 2.33 min, 0/15 runs | 0 in 2.33 min, 0/15 runs | 1 in 2.28 min (0.44/min), 1/15 runs |
| S7 | BRAKE within 1,000,000 cycles of the last sample (R9) | 10/10, max 999,002 cycles | 10/10, max 999,001 (bridge counted 1 short, F5) | 10/10 |
| S7 | false actions before the fault; stayed stopped | 0; 10/10 | 0; 5/10 (runs ended < 2 s after the stop) | 0; 5/10 |
| all | lost event batches, dropped events | 0, 0 | 0, 0 | 34, 228,896 (all after contact) |

The three S1 misses of the primary set:
- s1_pole30_v20_1102 and _1105: alarms 4.49 s and 3.49 s before impact, earlier than the 3 s window (decision 30), so they count as false actions and not hits. The drone stopped 7.1 m and 5.2 m short. The first set has the same early alarm in seed 1105 (3.49 s) and not in 1102.
- s1_pole40_v40_1123 (3.68 m/s): lead 1.26 s against 1.28 s required, 0.02 s short; it still stopped 1.03 m clear (footprint to surface), because the 0.3 s margin was not needed.

No RTL run touched an obstacle. Pooling both RTL sets gives 36/40 (90%). R1 is judged on the primary set, chosen as the scored set before it was flown; it does not pass on dev. Thresholds were not touched (no tuning in this phase).

R2 (<= 0.5 false actions per minute over >= 6 min of S3 and S4) is not judged here: S3 alone gives 2.33 min of cruising, and S4 is a Phase 6 measurement (VERIFICATION.md). R9 also passes its unit tests (below).

## Open issue: R1 not met on dev (history; resolved by decision 41)

Pushed as it stands on Jonathan's instruction (2026-12-01); the gate stays pending until this is resolved. The replay found the two early alarms were false triggers (case 3 below), fixed by decision 41; see "R1 with decision 41 (current)".

- S1 with the RTL detector: 17/20 (85%) against the 95% target. No RTL run collided.
- Two misses are early alarms: s1_pole30_v20_1102 and _1105 alarmed 4.49 s and 3.49 s before impact, outside the 3 s window of decision 30. The drone stopped about 7 m and 5 m short.
- One miss is a narrow shortfall: s1_pole40_v40_1123 at 3.68 m/s had 1.26 s of lead against 1.28 s required, and still stopped 1.03 m clear.

Next step, deferred to the next session:
1. Replay the two early-alarm runs and find what triggered the alarm: the pole, or something else (noise, background).
2. If it was the pole, propose a change to the decision 30 window for Jonathan's approval. Nothing is changed until he approves.
3. If it was not the pole, treat them as false triggers and fix them in the detector.
4. The 1.26 s case at 3.68 m/s is a genuine shortfall either way.

No criterion or scenario has been changed.

## R1 braking distance (set before any S1 run was scored)

[braking.txt](braking.txt): `scripts/brake_measure.sh`, 6 speeds x 3 runs, lockstep with the closed loop's flight adapter. d_brake from 0.79 m at 1.38 m/s to 3.62 m at 3.68 m/s; braking time 1.53 to 2.39 s; the three runs per speed were identical. The controller flies about 8 % under its setpoint (4.0 m/s config flies 3.68 m/s). Margin kept at 0.3 s (decision 39); required lead 0.87 s to 1.28 s. SPEC.md and `sim/braking.py` hold the table. The commit that set it (94c7b8e) comes before every scored run.

## Tests

- Lint: [lint.txt](lint.txt), whole design and every module, `verilator --lint-only -Wall`: clean.
- pytest (model, sim, scoring): [pytest.txt](pytest.txt).
- Bridge: [bridge_tests.txt](bridge_tests.txt), clean build with `-Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Werror`, 15 gtests.
- cocotb, every testbench including Phase 0 to 4 and both `control_fsm` builds: [cocotb_all.txt](cocotb_all.txt).
  - `control_fsm` (real timeout): start-up brake until both sources are seen, heartbeat stop and gyro stop each brake 999,002 cycles after the last sample (bound 1,000,000), 30 ms of event silence with live sources keeps cruising, the alarm latch holds through 20 ms of quiet decisions and a later fault, reset mid-stream. Short-timeout build: cycle-by-cycle comparison with a Python reference on random streams with resets, all four states reached. SVA: legal transitions, each transition's cause, latching, faults held, `cmd_valid` exactly on a change.
  - `mantis_top`: bit-exact with the fixed model on all 22 dev recordings, now also checking each command change (action, `t_us`, which decision) and that no fault is raised; R3, R4 and map-clear tests as in Phase 4; R5 now timed heartbeat to `cmd_valid` over 3 replays at the R3 rate (max 13 cycles), with every decision still timed to `dec_valid` (max 23 cycles in this run), bound 2,000. Bit-exact total: 22 of 22 recordings, 89,125,963 words, 0 mismatches.
  - The cocotb run was made at 490b40d; its header says "uncommitted changes" because four scripts had lost their executable bit in the working tree (mode only). The commit after it (87604ef) changes only `sim/closed_loop.py`, so `rtl/` and `tb/` are the same at the branch head. Lint, pytest and the bridge tests were rerun at the head.

## What failed, was redone or is not covered

- **R1 failed on dev in the first submission (17/20)**: two early alarms and one 0.02 s short. Not tuned; reported. Now 19/20 with decision 41 (above).
- **Two RTL sets.** The first set ran each scenario's own duration; 9 of its runs ended less than 2 s after the stop, too soon to show the drone stays stopped. I added a hold after the scenario (`--hold-s 4`, scoring judges alarms only inside the scenario) and flew all 45 again as the primary set. Both are reported.
- **Runs flown again**: one first-set run whose Gazebo did not deliver odometry at start (s1_pole40_v40_1122); three primary-set runs whose setpoints never reached the drone (it hovered at the start: s1_pole20_v30_1111, _1114, s1_pole40_v40_1122); the 10 primary S7 runs after the bridge latency fix (F5). The superseded runs are kept in `build/superseded/`. The harness now waits for the velocity controller to subscribe, and scoring lists a run whose drone never flew as invalid instead of scoring it.
- **Braking measurement attempts**: the first two attempts aborted on Gazebo step-request failures (a shared gz-transport partition between back-to-back worlds, then a rare failed request); fixed and rerun. Only the third, complete run is evidence.
- **Run provenance** ([run_provenance.txt](run_provenance.txt)): until 87604ef the runner read the commit when a run ended, not when it started, and the tree was often dirty because I was editing docs and scoring while runs flew. The code that flew each set: first set from 93143d2 and baseline from 7466d82, which has the same loop code (bridge as of f1c7fcb); primary S1 and S3 from 55b932c with the same bridge; primary S7 from 688dfea with the bridge of 153f9c1; the three re-flown runs from 490b40d. The dirty files were scoring, docs and tests, which the loop does not run, plus file modes.
- **Not determinism-tested under load**: Gazebo rendering is not bit-exact, so repeated runs differ slightly. Seed 1101 braked at the same step (6.180 s) alone, in the 5-slot batch, in the hold set and in the demo with 13 step retries.
- **Setpoint timing**: setpoints and step requests travel on separate gz-transport channels; a setpoint can apply late under load. Commands take effect at the next 2 ms step (up to 2 ms later than hardware). Both err slow.
- **Camera liveness in simulation** comes from the step clock, not from Gazebo rendering; only the injected S7 fault exercises the camera timeout. On hardware the heartbeat must come from the camera (decision 40).
- **Baseline** is software on the RTL's counters, one step faster than the RTL and with the previous tick's gate; both favour it.
- **`model/score.py`** keeps Phase 3's constant-deceleration required lead so Phase 3's numbers stay reproducible; closed-loop scoring uses the measured table.
- **Vivado**: not run for the first submission. Run after decision 41 on the whole `mantis_top`; timing met (above). Still out of context; the final run is Phase 8.
- Two commit subjects are over 72 characters (f1c7fcb, 93143d2); not rewritten.
- The untracked file `0` in the repo root predates this phase and was left alone.

## Changes to interfaces, tests and criteria

- Interface (8b220ef, `feat(rtl)!`): `mantis_top` gains `cmd_valid`, `cmd_data`, `fault`; ARCHITECTURE.md, `mantis_pkg.sv` (waiver removed), testbench and file list changed together.
- R5 test: timed to `cmd_valid` over three replays because the command latches (decision 38); the 2,000-cycle line and the Phase 4 checks are unchanged (VERIFICATION.md).
- SPEC.md: R1's d_brake(v) table (decision 39); the 0.3 s margin is unchanged. "Still open" no longer lists R1.
- New decisions 38 (control states and latch), 39 (R1 braking distance), 40 (bridge heartbeat, fault injection, command timing).
- Interface (e5b5acb, `feat(rtl)!`): `cfg_t` gains `lever_min` at its least significant end (decision 41, approved 2026-12-02); model, RTL, bridge and testbenches changed together.
- No criterion, scenario, threshold window or pass definition was changed for the R1 follow-up.
