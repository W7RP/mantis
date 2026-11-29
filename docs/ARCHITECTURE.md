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
| Module | Job |
|---|---|
| `mantis_pkg` | shared types and parameters |
| `event_fifo` | buffer bursts, count drops |
| `noise_filter` | drop isolated events (neighbour recently active) |
| `ego_comp` | remove image motion predicted from the gyro |
| `region_motion` | per-region statistics over a time window |
| `looming_detect` | alarm and which side is clearer |
| `control_fsm` | CRUISE, BRAKE, DODGE_LEFT, DODGE_RIGHT; source timeouts |
| `mantis_top` | wiring, configuration, counters |

The detection algorithm is chosen in Phase 3 from measurements. Do not fix it earlier. Candidates: growth of event rate per region; expansion estimated from a time surface.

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
| `cmd_valid` | out | `logic` | one cycle whenever `cmd_data.action` changes |
| `cmd_data` | out | `cmd_t` | current command, held between changes |
| `counters` | out | `counters_t` | event and alarm counters |
| `fault` | out | `fault_t` | which source has timed out |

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

**Heartbeat:** the bridge pulses `hb_valid` once per camera batch, after the batch's last event, even when the batch is empty.

**Command** (`cmd_t`, 35 bits): `action` (`action_e`) in bits 34:32 and `t_us` of the newest event that the decision used in 31:0. R5 latency is timed on decisions that change the action, since only those pulse `cmd_valid`. After reset the action is BRAKE until both a heartbeat and a gyro sample have arrived.

**Counters** (`counters_t`): `accepted`, `filtered`, `dropped` (32 bits each) and `alarms` (16 bits). All saturate at their maximum instead of wrapping. At one event per cycle, 32 bits saturate after about 43 s, so the width is checked against the R3 rate once Phase 2 measures it.

**Fault** (`fault_t`): `cam_timeout` and `gyro_timeout`. Each is set when its source has been silent for `SRC_TIMEOUT_CYCLES` (999,000 cycles, 9.99 ms), and forces BRAKE. That leaves 1,000 cycles of the 10 ms R9 bound for the path from the timer to `cmd_valid`. The timeout counts clock cycles, not `t_us`, because the heartbeat has no timestamp and the clock is the only time the design owns. A fault clears only on reset.

**Configuration** (`cfg_t`): `ego_comp_en`. Detector thresholds are added in Phase 3 once the algorithm is chosen.

## Simulation side
| Part | Job | Reads ground truth |
|---|---|---|
| Scenario runner | loads a config from `sim/scenarios/`, builds the world, injects noise and faults, starts and stops the run | yes, to set up the scene |
| Bridge (C++, ROS 2) | camera and gyro in, command out; links the verilated model | no |
| Flight adapter | turns an action into a velocity setpoint for the X3 | odometry only, standing in for an autopilot's own estimator |
| Scoring | lead time, misses, false alarms, contact | yes |

The bridge is the only place where frames change: it rotates the X3's IMU rates from body FLU into the camera optical frame (`wx = -w_body_y`, `wy = -w_body_z`, `wz = w_body_x`) and converts to Q4.12, saturating at ±8 rad/s. Phase 2 checks the signs against real camera motion.

The flight adapter sends body-frame velocity and yaw rate to `/X3/gazebo/command/twist` (`gz.msgs.Twist`). It takes off to 1.5 m before the run starts.

| Action | Setpoint |
|---|---|
| CRUISE | scenario speed along the scenario heading; yaw follows the scenario's yaw profile |
| BRAKE | zero velocity, zero yaw rate |
| DODGE_LEFT / DODGE_RIGHT | half the cruise speed forward, 1.5 m/s to the chosen side, zero yaw rate |

The dodge setpoint may change in Phase 7 if it fails S2, recorded as a decision.

## Closed-loop timing (lockstep)
1. Step Gazebo by one camera period (2 ms at 500 Hz).
2. The bridge sends that batch to the verilated model, releasing each event and gyro sample in the cycle that matches its timestamp, then pulses the heartbeat.
3. Run the matching number of clock cycles (200,000 at 100 MHz).
4. Apply the newest command, then step again.

This keeps the hardware's timing honest while allowing the simulation to run slower than real time. Gazebo renders on the CPU (llvmpipe) in WSL2, which lockstep tolerates.

The drone uses Gazebo's multicopter velocity control, not a full flight stack.

## Resource budget (xc7a35t)
A 128 x 128 map of 16-bit timestamps is 256 Kibit, about 8 of the 50 36 Kb block RAMs. Review the budget after the Phase 3 algorithm choice.
