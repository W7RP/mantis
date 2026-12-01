# Verification plan

## Layers
| Layer | Tool | Checks |
|---|---|---|
| Model | pytest | algorithm behaviour on recordings |
| Module | cocotb + Verilator | each block, with random gaps and back-pressure |
| Integration | cocotb | `mantis_top` against the Python model on the same events |
| Closed loop | Gazebo + Verilator | the scenarios below |
| Implementation | Vivado | timing, resources, warnings |

Module tests include: reset mid-stream, full FIFO, timestamp wrap, pixels on all four edges, empty batches. Add SystemVerilog assertions for stream stability and legal FSM transitions.

The fixed-point reference model must match the RTL exactly. The floating-point model may differ within a stated tolerance.

## Requirement to test
Test names are the ones the named phase must create. A requirement is met only when its test passes on the set named here.

| Req | Test that judges it | Phase | Pass line |
|---|---|---|---|
| R1 | Closed-loop scoring of S1 runs: lead time of each run against d_brake(v)/v + 0.3 s | dev in 5, held-out in 8 | >= 95% of runs, >= 20 runs |
| R2 | Closed-loop scoring of S3 and S4 runs: false actions per minute of flight | dev in 5 and 6, held-out in 8 | <= 0.5 per minute over >= 6 minutes |
| R3 | `tb/mantis_top` `test_no_drops_at_p99_rate`: replay the Phase 2 recording with the highest p99 rate | 4 | `dropped` stays 0 |
| R4 | `tb/event_fifo` `test_drops_and_counts_when_full` and `test_drop_counter_saturates`; `tb/mantis_top` `test_dropped_equals_offered_minus_accepted` | 4 | counts match exactly |
| R5 | `tb/mantis_top` `test_decision_latency_within_bound`: stimuli that raise and clear the alarm, at the R3 rate with random gaps; timed from the event or tick that completes the decision to `cmd_valid`. In Phase 4 it was timed from the heartbeat to `dec_valid` (decision 34). From Phase 5 the command latches at the first alarm, so the test replays three scenes (one raising and clearing the alarm twice, two with one approach) and times every change to BRAKE to `cmd_valid`; every decision is still timed to `dec_valid` against the same bound. The random gaps come from the uniform random event times released in real time | 4 to `dec_valid`, 5 to `cmd_valid` | max latency <= 2,000 cycles |
| R6 | `fpga/synth.tcl` on `mantis_top`, timing report | early in 4, final in 8 | WNS >= 0, no failing endpoints |
| R7 | Closed-loop S4 and S5 runs with `ego_comp_en` off and on, same seeds | dev in 6, held-out in 8 | with it on, S5 meets the R1 lead time in >= 90% of >= 20 runs, and S4 has <= 0.5 false actions per minute over >= 3.5 minutes |
| R8 | Closed-loop scoring of held-out S2 runs | dev in 7, held-out in 8 | no contact in >= 90% of >= 20 runs, 10 per side |
| R9 | `tb/control_fsm` `test_brakes_when_heartbeat_stops`, `test_brakes_when_gyro_stops`, `test_brakes_after_reset_until_sources_seen`; closed-loop S7 | 5, with `control_fsm` (decision 34) | BRAKE within 1,000,000 cycles of the last sample, in every case |

The scenario configs are checked by `pytest` (`sim/tests/`): obstacle geometry matches the scene, no clearance falls in the unused 0.5 to 0.9 m band, runs are long enough, start jitter cannot move a run into another class, and the dev set has enough runs for R1, R2 and R7. Clearances are checked with the worst-case start jitter, which is a uniform offset in a disc of radius `start_jitter_m`.

## Scenarios
| ID | Scene | Correct behaviour |
|---|---|---|
| S1 | Head-on pole | alarm in time |
| S2 | Obstacle offset left or right | alarm, dodge to the clearer side |
| S3 | Near miss | no action |
| S4 | Turning, no obstacle on the path | no action |
| S5 | Turning toward an obstacle | alarm in time |
| S6 | Low contrast or busy background | report results, including failures |
| S7 | Source stops sending | BRAKE |

Two sets with different speeds, sizes, positions, yaw profiles and seeds: **dev** (`sim/scenarios/dev/`) for tuning, **held-out** (`sim/scenarios/held-out/`) for final results only. Each config is one TOML file; its seeds list gives the repeated runs. `python -m sim.scenario_config DIR` checks a set and prints each config's expected behaviour.

"Turning" means either a sine yaw while the path stays straight, so the collision course stays well defined, or a constant-rate turn on a curved path with no obstacles. One dev S1 config starts its timestamps 3 s before the 32-bit wrap.

S6 has no pass line. Its results are reported as they come.

## Metrics
- **Lead time:** from first alarm to the impact time had the drone kept its path (from ground truth, scoring only)
- **Miss:** collision course with no alarm in time
- **False alarm:** action when not on a collision course
- **Dodge success:** passes the obstacle with no contact
- **Latency:** cycles from the event or timer tick that completes a decision to the command; also report window length, which adds delay
- **Throughput:** events per second without drops
- **Cost:** LUTs, flip-flops, block RAMs, DSPs, worst negative slack

Report run counts beside every percentage, and compare against a simple baseline (alarm on total event rate).
