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

## Scenarios
| ID | Scene | Correct behaviour |
|---|---|---|
| S1 | Head-on pole | alarm in time |
| S2 | Obstacle offset left or right | alarm, dodge to the clearer side |
| S3 | Near miss | no action |
| S4 | Turning, no obstacle | no action |
| S5 | Turning toward an obstacle | alarm in time |
| S6 | Low contrast or busy background | report results, including failures |
| S7 | Source stops sending | BRAKE |

Make two sets with different speeds, textures, positions and seeds: **dev** for tuning, **held-out** for final results only. Scenarios are config files, so every run can be repeated.

## Metrics
- **Lead time:** from first alarm to the impact time had the drone kept its path (from ground truth, scoring only)
- **Miss:** collision course with no alarm in time
- **False alarm:** action when not on a collision course
- **Dodge success:** passes the obstacle with no contact
- **Latency:** cycles from the last contributing event to the command; also report window length, which adds delay
- **Throughput:** events per second without drops
- **Cost:** LUTs, flip-flops, block RAMs, DSPs, worst negative slack

Report run counts beside every percentage, and compare against a simple baseline (alarm on total event rate).
