# Decisions

| # | Decision | Alternatives | Reason |
|---|---|---|---|
| 1 | SystemVerilog, with one standalone VHDL block | all VHDL | FPGA/ASIC aim; keeps VHDL visible |
| 2 | Target xc7a35t (Arty A7-35T), synthesis only | larger part | modest, common part; no hardware owned |
| 3 | Settle the algorithm in Python before RTL | design in RTL | cheaper to compare options |
| 4 | Rotation compensation before dodging | dodge first | dodging itself causes self-motion |
| 5 | Lockstep co-simulation with Verilator | real-time | keeps timing honest on a PC |
| 6 | Gazebo velocity control, no flight stack | PX4 or ArduPilot | keeps focus on the accelerator |
| 7 | Input ports are `input wire logic` | `input var logic`; drop `` `default_nettype none `` | Vivado 2024.2 rejects bare `input logic` under `default_nettype none` (Synth 8-6735, see results/phase-0/synth_smoke_counter.txt); `wire` keeps the implicit-net check and is the form both Verilator and Vivado accept; `var` would also enforce a single driver but is less common in tool examples |
| 8 | R1: lead time >= d_brake(v)/v + 0.3 s, in >= 95% of >= 20 S1 runs | lead time >= braking time + margin | with constant deceleration the warning needed is braking distance over speed, half the braking time; the old form asked for twice the needed range |
| 9 | R2: <= 0.5 false actions per minute over >= 6 min of S3 and S4 | zero false alarms per run | a rate compares across run lengths; 6 min keeps CPU-rendered runs affordable |
| 10 | R5: <= 2,000 cycles (20 µs) from the deciding event or tick to the command | set after Phase 3 | 1% of the 2 ms camera period, so latency never dominates; fixing it first makes the algorithm fit it. Window length is reported separately |
| 11 | R7: with compensation on, S5 meets the R1 lead time in >= 90% of >= 20 runs and S4 has <= 0.5 false actions per minute over >= 3.5 min; off is reported beside it | compare only; S4 meets all of R2 | a requirement needs a pass line; S4 alone has 3.75 min per set, short of R2's 6 min |
| 12 | R8: no contact in >= 90% of >= 20 held-out S2 runs, 10 per side | 100% | 20 runs cannot show 100% with confidence; 90% leaves room for one or two edge cases |
| 13 | R9: BRAKE within 10 ms (1,000,000 cycles) of the last heartbeat or gyro sample; timer fires at 999,000 cycles; fault latched until reset; BRAKE after reset until both sources are seen | 20 ms; timeout in `t_us`; timer at exactly 10 ms | 5 camera batches; the heartbeat has no timestamp, so cycles are the only clock the design owns; the 1,000-cycle gap leaves room for registers between timer and command |
| 14 | Scene: 60° square field of view, camera level 0.15 m ahead of `base_link`; speeds 1.5 to 4.0 m/s at 1.5 m altitude; poles 0.2 to 0.4 m, boxes 1.0 m wide | 90° field of view; faster flight | a 0.3 m pole is about 7 px at 5 m (5 px at 90°); 4 m/s with the X3 example's 2 m/s² limit already needs an alarm 5.2 m out |
| 15 | Sensor inputs (`ev`, `gyro`, `hb`) are valid-only; `event_fifo` drops and counts when full | valid/ready at the top level | a sensor cannot wait; with no `ready`, the bridge cannot hide drops by waiting |
| 16 | Scenario configs are TOML, read with Python's `tomllib` | YAML | no new dependency; `tomllib` ships with Python 3.11+ |
| 17 | A flight adapter turns actions into X3 velocity setpoints and may read odometry | integrate the commanded yaw | stands in for an autopilot's own estimator; nothing from it reaches the bridge or the RTL |
| 18 | Yaw sines in dev and held-out slowed to 0.3 Hz or less (peak 0.42 to 0.57 rad/s); the checker caps yaw rate at 0.9 rad/s and yaw acceleration at 1.2 rad/s² | keep the Phase 1 sines and move the camera kinematically; retune the X3 controller | the X3 under Gazebo's velocity controller holds steady yaw to about 0.9 rad/s and tracks sines at 0.3 Hz, but at 0.5 to 1 Hz it reaches under half the swing and falls (results/phase-2/x3_yaw_limits.txt); the motor torque limit rules out the old 0.8 and 1 Hz configs whatever the tuning. Chosen by Jonathan on 2026-11-29 |
| 19 | `CAL` scene in `sim/scenarios/calib/`: hover and rotate, no obstacle | a speed-0 S4 | pure rotation is needed to check the gyro signs and to film rotation events; S4 must fly forward |
| 20 | Event plugin pinned as a git submodule at 2652ef3, built with one patch that publishes every batch, including empty ones | a copy in the repo; no patch | the submodule keeps the upstream source and its licence untouched; without the patch an empty batch and a lost message look the same |
| 21 | Event model: contrast threshold 0.15 both ways (plugin default), threshold spread 0.03 seeded by the run seed, no refractory period | real-sensor values, which we cannot measure | no refractory period gives the highest event rate, so R3 errs high |
| 22 | Recordings are MCAP bags written by `ros2 bag record`; gyro noise and bias and background events are added at replay from the run seed | add noise in Gazebo | the bag holds what the simulator produced; seeded replay keeps every run reproducible and lets noise levels change without re-recording |
| 23 | Phase 2 obstacles have no collision shape; data after the X3 footprint (0.356 m about `base_link`, results/phase-2/x3_size.txt) reaches an obstacle is cut at replay | let the drone crash | there is no braking yet, and a crash would flood the rates with tumbling events |
| 24 | Gazebo renders on the GPU through WSL's Mesa D3D12 driver (`scripts/sim_env.sh`); `MANTIS_GPU=0` falls back to llvmpipe | llvmpipe only | 500 Hz camera at a real-time factor near 1.0 instead of much slower |
