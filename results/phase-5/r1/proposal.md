# R1 follow-up: results with decision 41, the 3.68 m/s margin, and proposals

Branch `phase-5-r1-fix`, off `phase-5-brake` (ca83cb8). Nothing here is approved, and `phase-5-brake`, `main` and the gate are unchanged. No criterion, scenario, threshold window or pass definition was changed, and no held-out config was flown.

Outcome (2026-12-02): Jonathan approved proposal 1 (decision 41), and the branch was merged into `phase-5-brake`. He deferred proposals 2 and 5; they are listed as open items in docs/DECISIONS.md. Proposals 3 and 4 were not taken up. The text below is unchanged from when it was written.

## Before and after, closed loop on dev

Same 45 configs and seeds as the primary set, `HOLD_S=4`, 5 slots, RTL detector through the bridge.

- Before: [../scores_rtl.txt](../scores_rtl.txt), flown at d7a5937, 153f9c1 and 490b40d.
- After: [scores_rtl_fix.txt](scores_rtl_fix.txt), flown at e5b5acb ([closed_loop_log.txt](closed_loop_log.txt)).

One run (s3_pole30_left_v30_1305) failed at startup with "no odometry for t = 4000000 ns" before the drone moved. Its folder is kept under `build/r1/fix/failed/`. I re-flew it alone ([closed_loop_log_retry.txt](closed_loop_log_retry.txt)). All 45 scored runs come from complete flights.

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

Lead times of the 19 hits after the fix ([leads_fix.txt](leads_fix.txt)): minimum 1.25 s, median 1.43 s, maximum 1.90 s. The closest any hit came to the 3 s cap is 1.10 s.

19/20 meets R1's 95% on dev, but only by one run. Treat it as marginal. The miss moved from 1123 to 1121, both in the 3.68 m/s config (next section).

Two more results:

- **Early peaks.** Before the fix, the highest count more than 3 s before contact reached 34 (1102) and 50 (1105) in the open-loop recordings. With the fix it is at most 19 in all 20 S1 recordings ([alarm_trace_early_fix.txt](alarm_trace_early_fix.txt)). In closed loop with the fix, one flight still came close: 1105 reached a count of 36 at 3.93 s, about 4.1 s before contact, under the 40 threshold ([early_peaks.txt](early_peaks.txt)). I re-flew it with capture to see what made that count; see "1105 near-miss with the fix" below.
- **Tests.** All tests were rerun at e5b5acb:
  - pytest: 99 passed ([pytest.txt](pytest.txt)).
  - Verilator lint: clean ([lint.txt](lint.txt)).
  - Bridge build and gtests: 15 of 15 ([bridge_tests.txt](bridge_tests.txt)).
  - All cocotb benches ([cocotb_all.txt](cocotb_all.txt)), including mantis_top bit-exact against the fixed model on all 22 dev recordings: 89,125,963 values compared, 0 mismatches, 0 dropped.
  - Not rerun: Vivado timing and utilisation. The change adds a 7-bit compare and a mux before each gradient register, inside stage 1 of `region_motion`.

## The 3.68 m/s config: where 1123 lost its 23 ms

Primary set, s1_pole40_v40_1123 ([lead_1123.txt](lead_1123.txt)): the brake flew at 4.670 s at 3.68 m/s with 1.260 s of lead. R1 needs 1.284 s, so it was 23 ms short. To meet R1 the brake had to fly by 4.646 s, which means a decision from the tick that closed at 4.644 s.

| Step | Contribution | Evidence |
|---|---|---|
| Rotation gate and `gate_hold_ticks` (25 ticks, 50 ms) | 0 | last gated decision 2.730 s, 1.9 s before the brake |
| Detection: the count over the 10-tick (20 ms) window against 40 | about 84 ms | the count sat at 35 to 39 from 4.572 to 4.606 s and reached 39 at 4.586 s. A brake there would have had 1.344 s of lead, a hit by 60 ms. The count then fell to about 10 and reached 40 only at 4.668 s |
| Bridge: a decision takes effect at the next 2 ms step (decision 40) | 2 ms | row k of run.npz holds the decision of the tick closed at row k − 1 |
| Speed command latency after BRAKE | 0 against R1 | the d_brake table was measured with the same flight adapter and setpoint period (decision 39), so it already contains this latency |
| Earliest possible lead at this speed | ceiling 1.44 s | tau_max is 1.5 s. The footprint reaches the pole 0.056 s before the camera does. Events cannot count before the camera's time to contact falls below 1.5 s, which is a lead of about 1.44 s |

At 3.68 m/s, the window between the earliest lead the detector can give (about 1.44 s) and the lead R1 needs (1.284 s) is about 0.16 s, or 80 ticks. That is the narrowest of the four S1 configs. Within it, the count has to reach 40 in a 20 ms window. Whether it does by 4.644 s depends on the flight.

The same seed shows the spread:

| Flight of seed 1123 | Lead | Result |
|---|---|---|
| Open-loop recording | 1.35 s | hit |
| First RTL set (no hold) | 1.46 s | hit |
| Primary set | 1.26 s | short |
| With decision 41 | 1.46 s | hit |

1121 shows it from the other side ([lead_fix_v40.txt](lead_fix_v40.txt)). Before the fix, its count jumped from about 31 to 42 in a single tick at 4.474 s (camera TTC 1.51 s), and it was a hit with 1.45 s of lead. That jump is consistent with the single-pixel bursts in [diagnosis.md](diagnosis.md), but there is no capture of that flight to confirm it. With the fix, its count peaked at 36 at 4.626 s and reached 45 at 4.684 s, 1.244 s of lead, 40 ms short.

The 2 ms bridge step is under a tenth of either shortfall. The miss is the count's timing within a 0.16 s window.

## Proposals (need Jonathan's approval; none implemented beyond decision 41)

1. **Adopt decision 41** (implemented on this branch). It is an interface change: `cfg_t` gains `lever_min` at its least significant end, flagged as a breaking change in commit e5b5acb, with decision 41 recorded. It needs your approval before it goes into `phase-5-brake`. Vivado timing has to be re-measured before the gate.
2. **Widen the 3.68 m/s window**, choosing one of these. Each is a detector re-tune and would need a dev sweep, then S1, S3 and S7 flown again:
   - Raise `tau_max` from 1.5 s to about 2.0 s, so events start counting earlier. Risk: earlier alarms in the slower configs, closer to the 3 s cap, and more counts from the walls and horizon. The 3 s cap itself stays.
   - Lower `count_threshold` (offline at 35 with decision 41: S1 20/20, least margin 0.049 s, [offline_variants.txt](offline_variants.txt)). Risk: S3 false actions. The open-loop dev set has only 15 S3 runs to check that against.
3. **Apply the decision in the same bridge step** (a decision 40 change, simulation only). It recovers 2 ms, which alone would not have saved 1123 or 1121. I don't recommend it by itself.
4. **Criteria.** I'm not proposing any change to decision 30 (3 s window), decision 39 (0.3 s margin), R1's 95%, or any scenario. The early alarms were false triggers and the fix removes them, so there is no case for moving the 3 s window.

## 1105 near-miss with the fix (open problem)

I re-flew 1105 with decision 41 and `--capture` ([capture_fix_log.txt](capture_fix_log.txt), [alarm_trace_fix_1105.txt](alarm_trace_fix_1105.txt), `s1_pole30_v20_1105_capture_early_alarm.png`). It reproduced the scored flight: a count of 36 at 3.934 s and a brake at 6.386 s. The model's count matches the RTL's 36 at that tick. Over the whole run the two agree in 6694 of 7249 ticks. The differences come from the bridge's background noise RNG, which is not the Python one.

All 36 events come from one pixel, (65, 40), the same pole-top pixel as before, fired within 1.9 ms. The horizontal term is now cut. The vertical one is not: the pixel above fired 14 to 16 ms earlier, and at 23.5 px from the centre row that gives 0.33 to 0.38 s, while the true camera time to contact was 4.21 s.

So decision 41 removes the case seen in the two scored failures, but not the underlying weakness. A single pixel's burst, with no refractory period in the plugin, is counted once per event, and a burst whose neighbour fired just before it can still report a short time to contact through the far axis. This flight stopped 4 events short of an early alarm.

5. **Count a burst once** (proposal, not implemented). Count at most one event per pixel per window, or apply a per-pixel refractory period before counting. The offline refractory of 128 µs needed the threshold lowered to 30 ([offline_variants.txt](offline_variants.txt)), which is a re-tune, and per-window counting needs a counter per pixel or a small recent-pixel table in RTL. Either way it needs a new dev sweep and a decision. I would design this before Phase 6 rather than adding more geometric cuts.
