# Phase 2 gate

Branch `phase-2-events`. Ready for review; not approved. Every evidence file below was produced at commit `87d8a29`; later commits change only docs and this folder. The recordings were made at `d9b962e`, except `s5_sine_pole20_v40_1521`, re-recorded at `33a1b6c` after its amplitude was restored. `results/manifest.md` gives each one's commit and hash, and the replay loader refuses any recording whose config or world differs from what the code builds today.

## Gate items

- [x] A video shows events over the camera view for an approach and for pure rotation. `s1_pole30_v20_1101.mp4` flies head-on at a 0.3 m pole at 2 m/s. `cal_yaw_sine_9001.mp4` hovers and yaws 0.35 rad at 0.25 Hz with no translation. A third video, `s5_sine_pole30_v20_1501.mp4`, yaws while approaching. Green is ON and magenta OFF, with 10 ms of events per video frame at half speed. The videos are in `build/videos/`, not in git. The command and hashes are in [videos.txt](videos.txt).
- [x] Replaying a recording gives identical data every time. Each of the 24 recordings was loaded three times, each in a fresh process. The digests of the raw arrays and of the sensor stream, which includes its seeded noise, matched every time: [replay_determinism.txt](replay_determinism.txt)
- [x] Mean, p99 and peak event rates are written down, and R3 is set. Rates are per 2 ms batch, from the run start until the run ends or the X3 touches an obstacle or wall. Pooled over all runs: mean 0.21, p99 1.16 and peak 6.24 million events per second. The busiest recording, `s5_sine_box_v20` seed 1531, has p99 2.69 and peak 3.70. R3 is now zero drops while replaying that recording (decision 26): [event_rates.txt](event_rates.txt)

## Other Phase 2 items from the SPEC

| Item | Result | Evidence |
|---|---|---|
| Lost messages (the plugin publishes best-effort) | 29 of 122,774 event batches were lost (0.024 %). The image, IMU and odometry topics lost nothing. Every loss started 35 to 85 ms after contact, while the camera was passing through an obstacle, so none fell inside a replayed window. The longest run was 9 batches (18 ms) | [lost_messages.txt](lost_messages.txt) |
| X3 inside the 0.5 m collision allowance | The footprint is 0.356 m about `base_link` at any heading, and 0.320 m half-width across the path. It fits with 0.144 m to spare | [x3_size.txt](x3_size.txt) |
| Gyro axis signs against camera motion | Image shift against predicted shift: slope 0.974 (r 0.998) for yaw in the CAL run, and 1.088 (r 0.992) for pitch in the first 0.6 s of S1 cruise. The mapping is a proper rotation, so roll follows | [gyro_signs.txt](gyro_signs.txt) |
| Plugin topic names and message type | `/mantis/camera/events`, type `event_camera_plugin/msg/EventArray`. The full table is in `docs/ARCHITECTURE.md` under Recordings | |
| Counter width against R3 | A 32-bit counter lasts about 1,600 s at 2.69 million events per second | [event_rates.txt](event_rates.txt) |
| Scenario configs after the changes below | Dev has 22 configs and 110 runs, held-out 23 and 115, calib 2 and 2. All are valid, and 47 tests pass | [scenarios_dev.txt](scenarios_dev.txt), [scenarios_held_out.txt](scenarios_held_out.txt), [scenarios_calib.txt](scenarios_calib.txt), [pytest_sim.txt](pytest_sim.txt) |

The plugin worked, so the Python frame-to-event fallback was not built.

## Changes to interfaces, tests and criteria

- **Yaw profiles** (decision 18, Jonathan's choice). Every sine in dev and held-out now runs at 0.3 Hz or less, with its amplitude unchanged. The X3 could not fly the Phase 1 sines. At 0.5 and 0.8 Hz it reached 60 to 70 % of the swing and fell; at 1 Hz it reached 22 %: [x3_yaw_limits.txt](x3_yaw_limits.txt). The checker now rejects a peak yaw rate above 0.9 rad/s or a yaw acceleration above 1.2 rad/s². Two configs also had their amplitude changed by mistake; that was found in review and reverted.
- **Scene** (decision 25, Jonathan's choice). The walls moved from 30 m to 60 m. In the checker's reach column, 8 of the 45 dev and held-out configs reach 29.5 m or more, which means they hit the old wall. Another 16 end within 6 m of it. The longest reach is 49.4 m. The checker now rejects a run that ends within 6 m of a wall. The SPEC is updated.
- **R3** is set (decision 26). Four rows left the SPEC's "Still open" table: R3, the X3 fit, the gyro signs and the plugin topics.
- **New `CAL` scene** for rotate-in-place runs, in `sim/scenarios/calib/` (decision 19). It is not part of dev or held-out.
- **The plugin** is a submodule at 2652ef3, with one patch that also publishes empty batches (decision 20).
- **Collisions.** Phase 2 obstacles and walls have no collision shape, and data after contact is cut at replay (decision 23).
- **Gyro mapping.** The body-to-optical gyro mapping now lives in `sim/frames.py`. The Phase 5 bridge must use the same mapping.

## Held-out set

The held-out sine configs had their frequency edited, and were loaded only by the format checker, as in Phase 1. Nothing was recorded or run from them. `sim.record` refuses any config under `held-out/`.

## Open problems

- **Lost-batch bursts are longer than the camera timeout.** Lost batches come in bursts of up to 9 (18 ms), which is longer than the 9.99 ms camera timeout. If the Phase 5 bridge took its heartbeat from received event messages, one burst would latch `cam_timeout` and BRAKE. The heartbeat must come from the step clock, which knows a frame was rendered (that is what `sensor_stream` does), or the event path must not be lossy. All bursts here followed contact; whether they happen during a braking approach is untested.
- **Plugin licence.** The plugin declares Apache-2.0 only in its `package.xml`. Its repository has no LICENSE file, and its README shows MIT as a placeholder example. It is worth asking the author to add a LICENSE before publishing.
- **One seed per config.** The rates come from 24 runs, about 105,000 batches. More seeds would firm up R3. `scripts/record_all.sh` with no argument records all 112.
- **Simulated sensor.** The event rates depend on our textures and on the event model (threshold 0.15, spread 0.03, no refractory period), not on a real sensor.
- **Altitude is not checked.** In one early S1 test run, the drone dipped about 0.2 m when it started to cruise. No script checks altitude during the runs yet; Phase 5 scoring should.
- **Recordings are not reproducible.** Recording a run twice gives different events, because Gazebo's rendering is not bit-exact. Reproducibility comes from keeping and hashing the recordings.
- **Yaw limits use wall-clock timing.** The yaw-limit cases are closed on wall-clock time, so their percentages move by a few points between runs. The 0.3 Hz limit has a wide margin either way.

## Independent review

A separate read-only review of `main..phase-2-events` at `9d66188` checked the gate claims against the evidence, the Python behind every number, held-out isolation, ground-truth isolation and conventions. It confirmed every core number and the decoder, gap, heartbeat, contact, noise-seeding and frame-mapping logic. It found the following, all fixed before the evidence above was produced:

| Finding | Fix |
|---|---|
| Two sine amplitudes changed (0.2 to 0.25 rad) although decision 18 said frequency only | Restored to 0.2; the dev run re-recorded (`8a62dc0`) |
| Decision 18 overstated the yaw tests ("under half the swing", an untested torque claim) | The row now states only what x3_yaw_limits.txt prints |
| The architecture doc gave a yaw slope of 1.02; the evidence says 0.974 | Corrected |
| "Losses only after contact", the wall reach counts and the recording wall times were printed by no evidence file | check_lost, the scenario checker and the manifest now print them (`e05d127`) |
| Loss bursts longer than the camera timeout were not mentioned | Added to the open problems |
| The sensor stream carried the true gyro bias | Removed (`9d66188`) |
| The yaw-limit cases shared one simulation, so a case could start after a fall | Each case now runs in a fresh simulation (`33a1b6c`) |
| Small loader issues: pixel check after the 8-bit cast, reordering counted as loss, a wrap with no earlier event | Fixed with tests (`9d66188`) |
| No test for box contact or for `sensor_stream` end to end | Added (`e05d127`) |
| The gyro check's determinant used a copy of the mapping | It now uses `frames.BODY_FLU_TO_OPTICAL` |
| Videos had no evidence file; manifest formatting errors | videos.txt added; manifest rewritten |

Not changed: an older commit summary capitalises "Phase", and two commit bodies are not wrapped. Those commits are already pushed, so they stay as they are.
