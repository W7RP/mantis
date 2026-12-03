# R1 follow-up: why S1 seeds 1102 and 1105 alarmed early

Phase 5's primary RTL set scored R1 17/20 on dev ([../gate.md](../gate.md), "Open issue"). Two of the three misses were early: s1_pole30_v20_1102 braked 4.49 s before impact and s1_pole30_v20_1105 3.49 s before, outside decision 30's 3 s window. This file covers those two. The third miss (1123, short by 23 ms) is in [proposal.md](proposal.md).

All evidence here was produced with the unfixed detector (commits 8d10729 and 22d682f, configuration of decision 27). Ground truth is read only by the analysis tools (`sim/alarm_trace.py`, `sim/lead_budget.py`), never by the detector.

## Verdict

Both runs are a **false trigger on the pole**. The pole was in the corridor. The alarm came from one pixel on the pole's top edge, 1.5 px right of the centre column. That pixel fired a burst of 34 to 48 events within 5 to 20 ms. Every event in the burst read the same horizontal neighbour, whose age (79 to 195 ms) times the 1.5 px lever arm gave a time to contact of 0.12 to 0.30 s. The true camera time to contact was 3.6 to 4.6 s. The count is per event, so one pixel alone reached the threshold of 40.

So the pole caused the events, but the time to contact they reported was wrong by a factor of 12 to 38. The alarm was not an early but genuine detection.

| Run | Source | Alarm or peak (s) | Lead (s) | True camera TTC (s) | Counted events | Top pixel | Its events | Its tau_x (s) | Burst span |
|---|---|---|---|---|---|---|---|---|---|
| 1105 | closed-loop re-flight (capture) | 4.542 | 3.49 | 3.60 | 48 from 2 pixels | (65, 37) | 47 | 0.27 to 0.30 | 20 ms |
| 1105 | open-loop recording | 4.276 | 3.75 | 3.86 | 41 from 2 pixels | (65, 38) | 39 | 0.12 to 0.13 | 5 ms |
| 1102 | closed-loop re-flight (capture) | 3.552 | 4.49 | 4.61 | 40 from 4 pixels | (65, 42) | 34 | 0.18 to 0.20 | 10 ms |
| 1102 | open-loop recording, highest count > 3 s before contact (no alarm) | 3.550 | 4.50 | 4.61 | 34 from 1 pixel | (65, 42) | 34 | 0.18 to 0.19 | 8 ms |

Sources: [alarm_trace.txt](alarm_trace.txt) and [alarm_trace_early.txt](alarm_trace_early.txt). Figures: `s1_pole30_v20_110{2,5}_capture_alarm.png`, `_recording_alarm.png` and `_recording_early_alarm.png`. Each figure shows the camera frame with the counted events and the pole outline from truth, the count over the run, and each counted event's time to contact split into its horizontal and vertical terms.

For contrast, genuine alarms look different. The 1102 recording's first alarm at 6.318 s (lead 1.73 s) and the 1101 alarm at 6.364 s (lead 1.70 s) each count 40 to 41 events from 15 to 21 pixels along the pole's top and side edges, with event tau around 0.5 to 1.1 s.

## How the re-flights were checked

I re-flew both seeds in closed loop with `--capture`, which keeps the plugin's events ([capture_log.txt](capture_log.txt)). Both reproduced the scored runs exactly: 1102 braked at 3.554 s with 4.49 s of lead, and 1105 at 4.544 s with 3.49 s. The fixed model, run on the captured events, agrees with the RTL's count in 4859 of 5249 ticks for 1105. The differences (at most 14) are at takeoff, where the bridge's background noise (C++ `mt19937_64`) differs from the Python replay's (NumPy). At the alarm the model and RTL agree.

In the 1102 capture, the tracer labels the 34 burst events "sky". The capture keeps only yaw, so the pole outline ignores pitch and sits a few rows low. The open-loop recording has the full pose, and there the same pixel (65, 42) at the same moment is on the pole.

## Causes checked and ruled out

- **Gyro noise and bias.** Bias was (−0.0031, 0.0099, −0.0006) rad/s for 1102 and (0.0007, −0.0053, −0.0001) rad/s for 1105. The highest gyro reading after 2 s was 0.031 rad/s, under the 0.1 rad/s gate. The last gated tick was 1.44 s and 1.46 s, so the gate was off at both alarms. The gate can only suppress an alarm, never cause one ([inputs_1102_1105.txt](inputs_1102_1105.txt)).
- **Background noise.** 0.1 Hz per pixel, about 3 events per 2 ms step over the sensor. None of the counted events came from noise: every one is on the pole.
- **60 m walls, ground texture and horizon.** They contributed 0 counted events at either alarm ([alarm_summary.txt](alarm_summary.txt)).
- **Takeoff transients and pitch.** The takeoff count peak (up to about 400) lies under the rotation gate and ends by 1.5 s. The early alarms come 2 to 3 s later, in steady cruise.
- **TTC estimate against truth.** This is the cause. The counted events reported 0.12 to 0.30 s while the true camera time to contact was 3.6 to 4.6 s. The error is in the horizontal term at a pixel 1.5 px from the centre.

## Mechanism

An event's time to contact is tau = gx · cx + gy · cy. Each g is the age of the newer neighbour on that axis, and each c is the event's offset from the image centre. The age measures the time since the neighbour last fired. That equals the edge's crossing time only when an edge actually moved across both pixels.

The event plugin has no refractory period (decision 21). A large brightness step at one pixel produces a burst of 30 to 48 events. All of them read the same, unchanged neighbour, so they all get the same tau.

Close to the centre, a horizontal term is at most age_max × offset. With age_max 0.25 s and an offset of 1.5 px, that is 0.375 s. Any neighbour age between 67 ms and 250 ms therefore yields a tau inside the looming window [0.1, 1.5] s, whatever the real motion. Here the pole's top edge moved up across pixel (65, y) as the drone approached, and the pixel's horizontal neighbour had last fired 79 to 195 ms earlier. The burst's 34 to 48 events then all counted.

At 3.5 px or more from the centre, a term can reach 0.875 s, the smallest lead R1 needs (0.87 s at 1.38 m/s, decision 39). Closer in, a term can only report values below anything the brake can use. Those values describe sideways or along-edge motion, not approach. This is the basis of the fix (decision 41).

## Why one of the two is marginal

1102's early burst reached 34 in the open-loop recording, short of 40, so that recording's first alarm is a genuine hit at 6.318 s. In the closed-loop flight, 6 more pole events landed in the same 20 ms window and the count reached 40. The first RTL set (no hold, [../scores_rtl_first_set.txt](../scores_rtl_first_set.txt)) flew 1102 as a hit (lead 1.90 s). 1105 was early in both sets. Rendering is not bit-exact across runs, so whether a single-pixel burst crosses 40 varies from flight to flight. A fix that depends on the burst size would not be reliable.

## Lead times of the 17 hits

Primary set, from the closed-loop runs ([leads.txt](leads.txt), [leads_primary.png](leads_primary.png)): minimum 1.33 s, median 1.43 s, maximum 2.27 s (1113). The closest any hit came to the 3 s cap is 0.73 s. The hits sit well inside the window. The two early runs are outliers from the mechanism above, not the tail of the genuine distribution.

## Same mechanism in S3?

No. None of the 15 S3 open-loop recordings alarm at any point ([alarm_summary.txt](alarm_summary.txt)), and the primary closed-loop set had 0 false actions in S3 ([../scores_rtl.txt](../scores_rtl.txt)).

Outside R1's scenes, two S2 box recordings alarm on bursts from 2 to 3 pixels (s2_box_left_v20_1201: 38 of 43 events from one pixel; s2_box_right_v30_1211: 54 events from 2 pixels on the wall). S2 is not scored in Phase 5. In the offline comparison, S2 and S5 keep the same hits under every cut ([offline_variants.txt](offline_variants.txt)). I did not trace whether those bursts lie near the centre.

## Fix

Decision 41, on branch `phase-5-r1-fix`: an axis term counts only where that axis's offset from the centre is at least 3.5 px (`cfg_t.lever_min` = 7 half pixels). The value follows from age_max and the R1 table, not from the failing runs. Offline, on the 50 open-loop dev recordings ([offline_variants.txt](offline_variants.txt)):

- Uncut: S1 19/20 with 1 early (1105). In the recordings 1102 does not alarm early; see above.
- Dropping only the 0.5 px terms leaves 1105 early.
- Any cut that also drops the 1.5 px terms gives 20/20 with no early alarm. The 3.5 px cut leaves 6 ms less least margin than the 2 px cut (0.043 s against 0.049 s).
- S2 and S5 stay 3/7, and no run without contact alarms, at every cut.
- The alternative, a per-pixel refractory of 4 map units (128 µs), needed the count threshold lowered to 30 to keep 20/20, with 7 ms of margin. That is a re-tune, so I did not take it.

Closed-loop results with the fix are in [proposal.md](proposal.md).
