# Specification

## Goal
A SystemVerilog accelerator, targeting Artix-7, that uses event data to detect and dodge obstacles in a simulated drone, including while the drone is rotating.

It should show FPGA design ability applied to a realistic engineering problem, with requirements, verification and measured results.

## In scope
- Simulated 128 x 128 event camera and gyro in Gazebo
- Noise filtering, motion/looming estimation, rotation compensation
- Brake and left/right dodge decisions made in RTL
- Closed-loop simulation using the verilated RTL
- Vivado synthesis and timing
- One block also written in VHDL

## Out of scope
- Real FPGA, camera or drone
- Object classification or neural networks
- Mapping, path planning, dodging up or down

## Requirements
Values marked TBD are set in Phase 1 (or after the Phase 2 and 5 measurements) and fixed **before** the test that judges them.

| ID | Requirement | Target |
|---|---|---|
| R1 | Raise an alarm early enough to stop before impact | lead time >= measured braking time + margin (TBD) |
| R2 | Few false alarms with no collision course | TBD per minute |
| R3 | Handle the measured peak event rate | p99 rate from Phase 2, zero drops |
| R4 | Count and expose any dropped event | always |
| R5 | Bounded processing latency | TBD clock cycles |
| R6 | Meet timing on Artix-7 xc7a35t | 100 MHz, no failing paths |
| R7 | Detect obstacles while yawing | compare compensation on and off |
| R8 | Dodge without collision | TBD % of held-out runs |
| R9 | Fail safe if gyro or camera data stops | command BRAKE within TBD ms |

R9 note: a still camera produces no events, so silence on the event stream alone is not a fault. Use a heartbeat from the source.

## Known risks
| Risk | Why it matters | Response |
|---|---|---|
| A stopped drone produces almost no events | The alarm may "clear" while the obstacle is still there | Latch the alarm and dodge side while moving; never resume just because events stopped |
| Dodging tilts and moves the drone | Self-motion creates events | Build rotation compensation before dodging |
| Gyro cannot cancel translation | Sideways motion still creates flow | Document it; measure its effect |
| One camera gives no direct depth | Small near and large far objects look alike | Use rate of expansion, not size |
| The Gazebo event plugin is new and has one author | It may fail or change | Pin a commit; fallback is our own frame-to-event converter in Python |
| Gazebo rendering in WSL2 may be slow | Long runs | Check GPU use in Phase 0; closed loop runs in lockstep, so slow is acceptable |
| Simulated events lack real sensor noise | Results will look better than reality | Inject noise in tests; state the limitation |
