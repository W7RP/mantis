# Architecture and interfaces

## Data path

    Gazebo camera -> event plugin -> bridge -> [ ingress FIFO
                                                -> noise filter
                                                -> rotation compensation  <- gyro
                                                -> region motion estimate
                                                -> looming detector
                                                -> control FSM ] -> command -> bridge -> drone velocity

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
| `control_fsm` | CRUISE, BRAKE, DODGE_LEFT, DODGE_RIGHT |
| `mantis_top` | wiring, configuration, counters |

The detection algorithm is chosen in Phase 3 from measurements. Do not fix it earlier. Candidates: growth of event rate per region; expansion estimated from a time surface.

## Interfaces

**Event stream** (valid/ready, 48 bits), matching `event_t` in `mantis_pkg`:

| Bits | Field |
|---|---|
| 47:16 | `t_us`, simulation time in microseconds, wraps |
| 15:9 | `y` |
| 8:2 | `x` |
| 1 | `pol`, 1 = brighter |
| 0 | reserved, 0 |

**Gyro:** `valid`, `t_us`, and three signed Q4.12 rates in rad/s (x, y, z in the camera frame; document the axis convention in Phase 2).

**Heartbeat:** one pulse per camera batch, even an empty one.

**Command:** `valid`, `action` (3 bits, `action_e`), `t_us` of the newest event used.

**Counters:** events accepted, filtered, dropped; alarms.

Ready/valid back-pressure reaches the bridge. A real sensor cannot wait, so the FIFO drops and counts when full, and the bridge must not hide this by waiting.

## Closed-loop timing (lockstep)
1. Step Gazebo by one camera period (2 ms at 500 Hz).
2. The bridge sends that batch to the verilated model, releasing each event at its timestamp.
3. Run the matching number of clock cycles (200,000 at 100 MHz).
4. Apply the newest command, then step again.

This keeps the hardware's timing honest while allowing the simulation to run slower than real time.

The bridge is a ROS 2 C++ node that links the Verilator model. The drone uses Gazebo's multicopter velocity control, not a full flight stack.

## Resource budget (xc7a35t)
A 128 x 128 map of 16-bit timestamps is 256 Kibit, about 8 of the 50 36 Kb block RAMs. Review the budget after the Phase 3 algorithm choice.
