# Phase 5 plan

Branch `phase-5-brake` from `main` at c518c81.

## Order of work
1. **Braking measurement.** A lockstep run that cruises at a fixed speed and then commands BRAKE (zero velocity), through the same flight adapter the closed loop uses. Speeds 1.5 to 4.0 m/s in 0.5 m/s steps, 3 repeats each. Output: d_brake(v) and braking time per speed, saved with command and output. Set d_brake(v) and the R1 margin in `SPEC.md` and `DECISIONS.md` before any S1 run is scored.
2. **`control_fsm`** (RTL) with its cocotb test and SVA, then wire it into `mantis_top`.
   - States: START (BRAKE until a heartbeat and a gyro sample have been seen), CRUISE, BRAKE, FAULT. The state enum leaves room for the two dodge states of Phase 7.
   - An alarm while cruising latches BRAKE. In Phase 5 BRAKE is left only by reset, so the drone never resumes because events faded (SPEC known risk). Phase 7 adds a defined exit.
   - R9: one counter per source counts cycles since its last heartbeat or gyro sample; at `SRC_TIMEOUT_CYCLES` the fault is set and latched, and the command goes to BRAKE. Liveness comes from the heartbeat port, never from events, so an event burst loss cannot brake the drone (decision 34; Phase 2 lost up to 18 ms of events).
   - `cmd_valid` pulses when the action changes; `cmd_data.t_us` is the newest event the deciding decision used.
   - `mantis_top` gains `cmd_valid`, `cmd_data` and `fault` (interface change, already listed in ARCHITECTURE.md as Phase 5). R5 is retimed from the heartbeat to `cmd_valid` (decision 35/VERIFICATION); the 2,000-cycle line stays. Phase 4 tests, including the bit-exact run on all 22 dev recordings, stay and must pass; the bit-exact run also checks the command against a reference of the FSM.
3. **Bridge** (`sim/bridge`, ROS 2 `ament_cmake`, C++): links the verilated `mantis_top`; takes the event batches and IMU from ROS, applies the SPEC sensor models (gyro noise and bias, background events, seeded), converts to RTL formats, and releases each sample in the cycle of its timestamp, then the heartbeat. It answers one step request per 2 ms with the command, fault, decision and counters. It never subscribes to ground truth.
4. **Lockstep runner** (`sim/closed_loop.py`): starts Gazebo paused, steps it 2 ms at a time with `WorldControl.multi_step`, waits until odometry, IMU and the event batch for that time exist, calls the bridge, and turns the action into a velocity setpoint (flight adapter). Gazebo does not advance while the RTL runs. Faults for S7 are injected at the bridge input (the source stops sending: no heartbeats or no gyro samples).
5. **Scoring** (`sim/score_closed_loop.py`): the only code that reads ground truth. Lead time, miss, false action, stop distance, minimum clearance, collision, and whether the drone stayed stopped after events faded; S7 time and cycles to BRAKE.
6. **Runs**: every dev seed of S1 (20), S3 (15), S7 (10), with the RTL detector and with the baseline (alarm on total filtered event rate, decision 27's tuned setting, same latch rule). No held-out config is loaded.
7. **Demo video** of one S1 run with a side camera, the event camera with events, and the FSM state.
8. Docs, independent review, fixes, push.

## Risks
- Lockstep stepping speed: spike measured 5.8 ms of wall time per 2 ms step for Gazebo with rendering and the event plugin (s1_pole30_v20, 1,500 steps, no batch lost). The RTL adds 200,000 cycles per step.
- A command takes effect at the next 2 ms step boundary after `cmd_valid`. This adds up to 2 ms over the hardware's own latency; it is conservative.
- Twist setpoints go over gz-transport, which does not order a topic against the step service; a setpoint may apply one step late.
