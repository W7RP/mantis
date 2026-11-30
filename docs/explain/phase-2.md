# Phase 2: Get events

## What was built
A way to fly a scenario in Gazebo and keep everything the accelerator will see. `sim.record` builds the world from a scenario config, flies the X3 through its velocity controller, and writes an MCAP bag with the plugin's events, the camera frames, a 1 kHz IMU and 1 kHz ground truth. `sim.recording` replays a bag into NumPy arrays and adds the seeded sensor models (gyro noise and bias, background events) in the RTL formats. A viewer draws events over the camera frames, and small checks count lost messages, compare repeated replays, test the gyro signs against image motion and measure event rates. Twenty-four runs are recorded, one seed of every dev config plus two that only rotate.

## Why
Phases 3 to 5 need the same input every time: the Python model is compared against the RTL bit for bit, and that only means something if the events are fixed. Recording once and replaying with a seed gives that, and it keeps slow rendering out of every later test.

## Main trade-off
Noise is added at replay, not in Gazebo. The bag holds only what the simulator rendered, so noise levels can change without re-recording and every replay is reproducible. The cost is that the noise models are ours (white gyro noise plus a constant bias, uniform background events), not the simulator's, and they are only as good as those assumptions.

## What could break
- The event topic is best-effort. 29 of 122,774 batches were lost, in bursts of up to 18 ms, all after the drone flew into an obstacle. That is longer than the 10 ms camera timeout, so the Phase 5 heartbeat must come from the step clock, not from received messages. Every replay lists the lost batches.
- Event rates depend on the scene textures and the event model (threshold 0.15, no refractory period), and come from one seed per config. R3 is only as representative as these 24 runs.
- Gazebo's rendering is not bit-exact, so recording a run twice gives different events. Only replays are deterministic, which is why recordings are kept and hashed.
- The X3 cannot yaw fast. The yaw profiles were slowed to fit it, which makes rotation compensation easier than the Phase 1 numbers suggested.

## Interview questions
1. Why publish an event message for an empty camera frame, and what would a missing message be confused with otherwise?
2. Why is R3 set from the busiest recording's p99 rather than the peak, and what covers the batches above it?
3. How can you check the sign of each gyro axis using only rendered frames?
