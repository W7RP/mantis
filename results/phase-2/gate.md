# Phase 2 gate

Branch `phase-2-events`. Ready for review; not approved. The recordings and the evidence files below were produced at commit `d9b962e`; later commits change only docs and this folder.

## Gate items

- [x] A video shows events over the camera view for an approach and for pure rotation. `build/videos/s1_pole30_v20_1101.mp4` flies head-on at a 0.3 m pole at 2 m/s; `build/videos/cal_yaw_sine_9001.mp4` hovers and yaws 0.35 rad at 0.25 Hz with no translation. A third, `s5_sine_pole30_v20_1501.mp4`, yaws while approaching. Green is ON, magenta OFF, 10 ms of events per video frame at half speed. Videos are not in git; their SHA-256 values are in [../manifest.md](../manifest.md).
- [x] Replaying a recording gives identical data every time. Each of the 24 recordings was loaded three times in fresh processes; the digests of the raw arrays and of the sensor stream with its seeded noise matched every time: [replay_determinism.txt](replay_determinism.txt)
- [x] Mean, p99 and peak event rates are written down and R3 is set. Per 2 ms batch, from run start until the run ends or the X3 touches an obstacle or wall: pooled mean 0.21, pooled p99 1.16, peak 5.30 million events per second. The busiest recording, `s5_sine_box_v20` seed 1531, has p99 2.69 and peak 3.70. R3 is now zero drops while replaying that recording (decision 26): [event_rates.txt](event_rates.txt)

## Other Phase 2 items from the SPEC

| Item | Result | Evidence |
|---|---|---|
| Lost messages (plugin publishes best-effort) | 28 of 122,774 event batches lost (0.023 %); none on the image, IMU or odometry topics. Every loss came after contact, while the camera passed through an obstacle, so no batch was lost inside the windows used for rates (the `lost` column of event_rates.txt is 0 everywhere). | [lost_messages.txt](lost_messages.txt) |
| X3 inside the 0.5 m collision allowance | footprint 0.356 m about `base_link` at any heading, 0.320 m half-width across the path: fits with 0.144 m to spare | [x3_size.txt](x3_size.txt) |
| Gyro axis signs against camera motion | image shift against predicted shift: slope 0.974, r 0.998 for yaw (CAL run); slope 1.088, r 0.992 for pitch (S1 take-off tilt). The mapping is a proper rotation, so roll follows | [gyro_signs.txt](gyro_signs.txt) |
| Plugin topic names and message type | `/mantis/camera/events`, `event_camera_plugin/msg/EventArray`; full table in `docs/ARCHITECTURE.md` under Recordings | |
| Counter width against R3 | a 32-bit counter lasts about 1,600 s at 2.69 million events per second | [event_rates.txt](event_rates.txt) |
| Scenario configs after the changes below | dev 22 configs and 110 runs, held-out 23 and 115, calib 2 and 2, all valid; 44 tests pass | [scenarios_dev.txt](scenarios_dev.txt), [scenarios_held_out.txt](scenarios_held_out.txt), [scenarios_calib.txt](scenarios_calib.txt), [pytest_sim.txt](pytest_sim.txt) |

The plugin worked, so the Python frame-to-event fallback was not built.

## Changes to interfaces, tests and criteria

- Yaw profiles (decision 18, chosen by Jonathan): every sine in dev and held-out now runs at 0.3 Hz or less, keeping its amplitude. The X3 could not fly the Phase 1 sines (0.4 to 1 Hz): it reached under half the swing and fell: [x3_yaw_limits.txt](x3_yaw_limits.txt). The checker now rejects peak yaw above 0.9 rad/s or 1.2 rad/s².
- Scene (decision 25, chosen by Jonathan): walls moved from 30 m to 60 m. At 30 m, eight runs reached the far wall and most ended within alarm range of it. The checker now rejects a run that ends within 6 m of a wall. SPEC updated.
- R3 target set (decision 26). SPEC "Still open" lost four rows: R3, X3 fit, gyro signs, plugin topics.
- New `CAL` scene for rotate-in-place runs in `sim/scenarios/calib/` (decision 19). Not part of dev or held-out.
- The plugin is a submodule at 2652ef3 with one patch that publishes empty batches too (decision 20).
- Phase 2 obstacles and walls have no collision shape; data after contact is cut at replay (decision 23).
- The body-to-optical gyro mapping now lives in `sim/frames.py`. The Phase 5 bridge must use the same mapping.

## Held-out set

The held-out sine configs were edited for the yaw change (frequency only) and loaded by the format checker, as in Phase 1. Nothing was recorded or run from them, and no script except the checker loads them; `sim.record` refuses a config under `held-out/`.

## Open problems

- Licence: the plugin declares Apache-2.0 only in its `package.xml`. The repository has no LICENSE file, and its README shows MIT as a placeholder example. The submodule keeps upstream untouched; it is worth asking the author to add a LICENSE before publishing.
- Rates come from one seed per config (24 runs, about 105,000 batches). More seeds would firm up R3; `scripts/record_all.sh` with no argument records all 112.
- Event rates depend on our textures and the event model (threshold 0.15, spread 0.03, no refractory period), not on a real sensor.
- In one early S1 test run the drone dipped about 0.2 m when it started to cruise. Altitude during the runs is not checked by any script yet; Phase 5 scoring should.
- The event topic can drop batches under heavy bursts. Phase 5's bridge should read events over a path that cannot lose them, or check for gaps the way `sim.recording` does.
- Recording twice does not give the same events (Gazebo rendering is not bit-exact). Reproducibility comes from keeping and hashing the recordings.

## Independent review

See the section added after the review.
