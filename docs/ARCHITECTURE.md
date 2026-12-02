# Architecture and interfaces

## Data path

    Gazebo camera -> event plugin -> bridge -> [ ingress FIFO
                                                -> noise filter
                                                -> rotation compensation  <- gyro
                                                -> region motion estimate
                                                -> looming detector
                                                -> control FSM ] -> command -> bridge -> flight adapter -> drone velocity

Everything in brackets is SystemVerilog. Rotation compensation exists from Phase 4 as a pass-through with an enable bit, and is implemented in Phase 6.

## Modules (`rtl/`)
| Module | Job | Latency and throughput |
|---|---|---|
| `mantis_pkg` | shared types and parameters | |
| `sync_fifo` (`common/`) | FIFO with a registered read (block or LUT RAM) | 3 cycles from push to output; 1 word per cycle |
| `stream_reg` (`common/`) | two-entry register slice | 1 cycle; 1 word per cycle |
| `event_fifo` | buffer bursts (512 events), count drops | as `sync_fifo` |
| `tick_sync` | queue one marker per heartbeat with the count of events taken before it, merge markers into the event stream in order (decision 36) | combinational merge; 1 item per cycle |
| `pixel_age_map` | 128 x 128 map of stamps with valid bits; per event, reads K neighbour ages and writes its own stamp; reset clear and sweeper (decision 31) | input register, then K + 3 cycles per event, 2 per marker; 16,384 cycles to clear after reset |
| `noise_filter` | drop isolated events (an 8-neighbour fired within `filter_age_max`) | `pixel_age_map` with K = 8: 11 cycles per event |
| `ego_comp` | remove image motion predicted from the gyro; a registered pass-through until Phase 6 | 1 cycle; 1 item per cycle |
| `region_motion` | time surface (`pixel_age_map`, K = 4), per-event time to contact, per-tick counts of looming events | 7 cycles per event; tick counts 3 cycles after the marker leaves the map |
| `looming_detect` | sums over `window_ticks`, rotation gate hold, alarm and side | 1 cycle per tick |
| `control_fsm` | command from the decisions: brake until both sources are seen, cruise, latch BRAKE on an alarm; source timeouts (R9). DODGE_LEFT and DODGE_RIGHT join in Phase 7 | command registered at the edge that takes the decision or the timeout: 1 cycle |
| `mantis_top` | wiring, configuration, counters | |

The detection algorithm was chosen in Phase 3 (decision 27): each event estimates time to contact from the gradient of a time surface, and `looming_detect` alarms when enough events in a corridor ahead of the drone see a short one. `region_motion` holds that time surface and the per-tick counts. Decisions are blocked while the gyro reads above a threshold (decision 28) until `ego_comp` works. The bit-exact reference is `model/fixed_model.py`, with its formats in `model/fixed.py`.

Inside the design every stage passes `item_t` words: an event, or a tick marker. `tick_sync` makes one marker per heartbeat and puts it after every event that arrived before or with that heartbeat (decisions 32 and 36), so each stage closes a tick when the marker reaches it, however far behind the input it runs. The marker carries the gate flag (any gyro sample of its tick above `gate_q4_12`) and the newest gyro time, which the maps use as stream time for the sweeper. That needs the gyro clock never to run ahead of the camera clock (decision 37).

After reset both maps spend 16,384 cycles (164 µs) clearing before they take an item. Events offered in that time wait in the 512-event FIFO and are dropped and counted once it is full, so the bridge should start the sensor stream after the clear.

## `mantis_top` ports
One 100 MHz clock `clk`, synchronous active-high `rst`. Types are in `rtl/common/mantis_pkg.sv`.

| Port | Dir | Type | Meaning |
|---|---|---|---|
| `ev_valid` | in | `logic` | one event offered this cycle |
| `ev_data` | in | `event_t` | the event |
| `gyro_valid` | in | `logic` | one gyro sample this cycle |
| `gyro_data` | in | `gyro_t` | the sample |
| `hb_valid` | in | `logic` | camera heartbeat, one cycle per batch |
| `cfg` | in | `cfg_t` | configuration; change only while `rst` is high |
| `dec_valid` | out | `logic` | one cycle per closed tick, when its decision is ready |
| `dec_data` | out | `decision_t` | the detector's decision for that tick |
| `cmd_valid` | out | `logic` | one cycle whenever `cmd_data.action` changes |
| `cmd_data` | out | `cmd_t` | current command, held between changes |
| `counters` | out | `counters_t` | event, alarm and heartbeat counters |
| `fault` | out | `fault_t` | which source has timed out |

`control_fsm` reads `dec_valid` and `dec_data`; they stay on the top level for logging and tests.

**Control states** (decision 38): START brakes until a heartbeat and a gyro sample have both arrived, then CRUISE. An alarm in START or CRUISE goes to BRAKE, which only reset leaves in Phase 5: a stopped drone sees almost no events, so the alarm fades while the obstacle is still there (SPEC known risks). A timeout in any state goes to FAULT, which brakes and only reset leaves. Phase 7 adds the dodge states and the defined exit from BRAKE.

    START --both sources seen--> CRUISE --alarm--> BRAKE
      |  \--alarm---------------------------------> BRAKE
      +--timeout--> FAULT <--timeout-- CRUISE, BRAKE

The three inputs are sensor ports with no `ready`. A real camera or gyro cannot wait, so the design must take every sample in the cycle it is offered. When the ingress FIFO is full, `event_fifo` drops the event and counts it. The bridge reads `counters` after every step and logs drops; it never slows the source down. Inside the design, stages are joined by valid/ready streams.

**Event** (`event_t`, 48 bits):

| Bits | Field |
|---|---|
| 47:16 | `t_us`, simulation time in microseconds, wraps after 2^32 µs (about 71.6 minutes) |
| 15:9 | `y`, 0 at the top row |
| 8:2 | `x`, 0 at the left column |
| 1 | `pol`, 1 = brighter |
| 0 | reserved, 0 |

**Gyro** (`gyro_t`, 80 bits): `t_us` in bits 79:48 (same clock as events), then `wx` 47:32, `wy` 31:16, `wz` 15:0, each signed Q4.12 rad/s (range ±8 rad/s, step 0.000244 rad/s). Axes are the camera optical frame: x right, y down, z forward. 1 kHz, so two samples per camera batch.

**Heartbeat:** the bridge pulses `hb_valid` once per camera batch, after the batch's last event, even when the batch is empty. Every event and gyro sample with `t_us` up to the batch time must arrive before the heartbeat or in its cycle; a sample in the heartbeat's cycle belongs to the tick it closes (decision 32).

**Decision** (`decision_t`): `alarm`, `side` (`side_e`: none, left, right; the side to dodge toward), `gate` (rotation gate active), the window sums `count`, `left` and `right` (21 bits), and `newest_t_us`, the time of the newest filtered event before the tick closed (0 before the first one).

**Command** (`cmd_t`, 35 bits): `action` (`action_e`) in bits 34:32 and `t_us` of the newest event that the decision used in 31:0 (for a change caused by a timeout or by the sources appearing, the newest event of the last decision before it). R5 latency is timed on decisions that change the action, since only those pulse `cmd_valid`. After reset the action is BRAKE until both a heartbeat and a gyro sample have arrived; reset itself does not pulse `cmd_valid`.

**Counters** (`counters_t`): `accepted`, `filtered`, `dropped` (32 bits each), `alarms` (16 bits) and `ticks` (32 bits). `accepted` counts events taken into the FIFO, `dropped` events lost because it was full, `filtered` events the noise filter removed, `alarms` ticks whose alarm rose from 0 to 1, and `ticks` heartbeats at the input. `ticks` lets Phase 5 judge liveness from the step clock rather than from events, since Phase 2 saw event losses in bursts up to 18 ms. All saturate at their maximum instead of wrapping. At one event per cycle, 32 bits saturate after about 43 s; at the R3 rate of 2.7 million events per second they last about 1,600 s, far longer than any run (results/phase-2/event_rates.txt).

**Fault** (`fault_t`): `cam_timeout` and `gyro_timeout`. Each is set when its source has been silent for `SRC_TIMEOUT_CYCLES` (999,000 cycles, 9.99 ms), and forces BRAKE. That leaves 1,000 cycles of the 10 ms R9 bound for the path from the timer to `cmd_valid`; the design uses 2 (the timer starts at the edge after the last sample, and the command is registered one edge after it expires), so `cmd_valid` rises 999,002 cycles after the last sample's cycle. The timeout counts clock cycles, not `t_us`, because the heartbeat has no timestamp and the clock is the only time the design owns. A source that has not sent anything since reset times out the same way. A fault clears only on reset.

Camera liveness is the heartbeat, never event arrival: a still camera sends no events, and Phase 2 lost event messages in bursts of up to 18 ms, longer than the timeout. In the closed loop the bridge pulses the heartbeat once per lockstep step, whether or not that frame's event message arrived (decision 40), so a lost message costs events, not a brake. It does not check that Gazebo rendered the frame: the only camera loss modelled is the S7 fault, injected at the bridge. On hardware the heartbeat has to come from the camera itself (its frame or packet clock), which is a hardware-port gap.

**Configuration** (`cfg_t`): `ego_comp_en` and the detector thresholds of decisions 27 and 41, the fields of `FixedConfig` in `model/fixed_model.py` with the same names (decision 35):

| Field | Bits | Value for decision 27 | Meaning |
|---|---|---|---|
| `ego_comp_en` | 1 | 0 | rotation compensation on (Phase 6) |
| `filter_age_max` | 16 | 156 | map units; an event passes when an 8-neighbour is at most this old |
| `gate_q4_12` | 16 | 409 | unsigned Q4.12 rad/s; gate when any axis reads more |
| `gate_hold_ticks` | 8 | 25 | ticks the gate stays on after the last fast tick |
| `roi_col_min`, `roi_col_max` | 7 each | 56, 71 | corridor columns, inclusive |
| `roi_row_max` | 8 | 68 | rows `y < roi_row_max` count |
| `age_max` | 16 | 7812 | map units; older axis neighbours mean no motion |
| `tau_min`, `tau_max` | 22 signed each | 6250, 93750 | time to contact in 16 µs units, inclusive |
| `window_ticks` | 6 | 10 | 1 to 32; 0 acts as 1 and larger values as 32 |
| `count_threshold` | 21 | 40 | alarm when the corridor count reaches this |
| `lever_min` | 7 | 7 | half pixels; an axis term of an event's time to contact counts only where `\|2c - 127\| >= lever_min` on that axis (decision 41); 0 turns the check off |

## Simulation side
| Part | Job | Reads ground truth |
|---|---|---|
| Scenario runner | loads a config from `sim/scenarios/`, builds the world, injects noise and faults, starts and stops the run | yes, to set up the scene |
| Bridge (C++, ROS 2) | camera and gyro in, command out; links the verilated model | no |
| Flight adapter | turns an action into a velocity setpoint for the X3 | odometry only, standing in for an autopilot's own estimator |
| Scoring | lead time, misses, false alarms, contact | yes |

The bridge is the only place where frames change: it rotates the X3's IMU rates from body FLU into the camera optical frame (`wx = -w_body_y`, `wy = -w_body_z`, `wz = w_body_x`) and converts to Q4.12, saturating at ±8 rad/s. The mapping lives in `sim/frames.py`, which the replay loader uses and the bridge must match. Phase 2 checked the signs against image motion (`results/phase-2/gyro_signs.txt`): image shift against the predicted shift has slope 0.97 for yaw and 1.09 for pitch.

The flight adapter sends body-frame velocity and yaw rate to `/X3/gazebo/command/twist` (`gz.msgs.Twist`). It takes off to 1.5 m before the run starts.

| Action | Setpoint |
|---|---|
| CRUISE | scenario speed along the scenario heading; yaw follows the scenario's yaw profile |
| BRAKE | zero velocity, zero yaw rate |
| DODGE_LEFT / DODGE_RIGHT | half the cruise speed forward, 1.5 m/s to the chosen side, zero yaw rate |

The dodge setpoint may change in Phase 7 if it fails S2, recorded as a decision.

## Recordings
`python -m sim.record CONFIG --seed N` flies one run and writes `sim/recordings/<id>_<seed>/` (outside git): an MCAP bag, the world it ran, and `meta.json` with the run window, seeds and commits. Gazebo starts paused and runs only once the bag has subscribed to every topic.

| Topic | Type | Rate | Notes |
|---|---|---|---|
| `/mantis/camera/events` | `event_camera_plugin/msg/EventArray` | one per 2 ms frame, best-effort | events in (previous frame, this frame]; header stamp is the frame time |
| `/mantis/camera/image` | `sensor_msgs/msg/Image` | 500 Hz | mono8, 128 x 128, for viewing and checks only |
| `/mantis/imu` | `sensor_msgs/msg/Imu` | 1 kHz | body FLU, no noise |
| `/mantis/ground_truth/odometry` | `nav_msgs/msg/Odometry` | 1 kHz | ENU world; scoring only |

An `Event` is `x`, `y` (uint32), `t_ns` (int64, sim time) and `polarity` (bool, true = brighter).

`sim.recording.sensor_stream` turns a recording into what `mantis_top` receives: events with the 32-bit `t_us` clock (zero at the run start plus the scenario's `t_offset_us`), heartbeats every 2 ms, gyro samples in Q4.12 optical frame with the SPEC noise and bias, and background events, all seeded by the run seed. It also lists batches whose event message was lost. It never contains ground truth or the true gyro bias. `load_run` refuses a recording whose config or world no longer matches the code.

## Closed-loop timing (lockstep)
1. Step Gazebo by one camera period (2 ms at 500 Hz) with `WorldControl.multi_step` while it stays paused; wait for odometry at the new time (`sim/lockstep.py`).
2. The runner (`sim/closed_loop.py`) calls the bridge's `~/step` service with that time. The bridge waits until the frame's event batch and the IMU samples up to it have arrived (a batch still missing after 2 s of wall time counts as lost; its heartbeat is still sent).
3. The bridge adds the sensor models, and releases each event and gyro sample in the cycle of its timestamp (cycle 0 is the run start, 100 cycles per µs), one per cycle, then the heartbeat in the last cycle of its microsecond: the "realtime" schedule of the R3 and R5 tests (`sim/bridge/src/release_schedule.cpp`). It runs the model to that heartbeat cycle: 200,000 cycles per step.
4. The runner applies the command the model holds at that cycle, then steps again.

Gazebo does not advance while the RTL runs, so the RTL's timing does not depend on PC speed. A decision comes at most 56 cycles after its heartbeat in the dev replays, after the step's last cycle, so it is in force from the next step: the command reaches the drone up to 2 ms later than the hardware would make it, which errs on the slow side. Twist setpoints and step requests travel on different gz-transport channels with no ordering between them, so a setpoint may take effect one physics step (1 ms) late.

| Part | Where | Reads |
|---|---|---|
| Bridge | `sim/bridge` (C++, `mantis_bridge` package): verilated `mantis_top`, sensor models, release schedule, fault injection, baseline detector | event batches, IMU; never odometry |
| Runner and flight adapter | `sim/closed_loop.py`, `sim/lockstep.py`, `sim/flight_driver.py` | odometry (as an autopilot's estimate, decision 17) |
| Scoring | `sim/score_closed_loop.py` | odometry and scenario geometry |

Sensor models in the bridge: gyro white noise 0.005 rad/s and a per-run bias drawn with 0.005 rad/s from the run seed; background events at the scenario's rate per pixel; both seeded by the run seed. S7 faults are injected at the bridge input: from the fault time a stopped camera sends no events and no heartbeats, a stopped gyro no samples. The baseline detector (`--detector baseline`) runs in the bridge on mantis_top's counters (events accepted minus filtered per step, over 10 ticks, against 1.0 million per second, outside the rotation gate); it latches BRAKE through the same rule as `control_fsm`, whose own detector is then disabled by setting `count_threshold` to its maximum. It is a software stand-in, not RTL, and gets two small advantages: it decides on the counters at the heartbeat cycle, so its brake applies one step (2 ms) sooner than an RTL decision would, and its gate is the previous tick's. Both favour the baseline, so they cannot flatter the RTL in the comparison.

Each run slot has its own ROS domain and each Gazebo its own gz-transport partition, so several runs share the PC.

The drone uses Gazebo's multicopter velocity control, not a full flight stack.

## Resource budget (xc7a35t)
Two 128 x 128 maps of 16-bit timestamps plus a valid bit, one in `noise_filter` and one in `region_motion`: 2 x 16,384 words of 17 bits, 16 of the 50 36 Kb block RAMs (results/phase-3/cost.txt). Each map needs a sweeper that clears an entry once its age reaches 2^15 map units (about 1.05 s), so its 16-bit timestamp never aliases (decision 29). Two multipliers per event for the time to contact.
