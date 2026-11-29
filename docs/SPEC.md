# Specification

## In one minute
MANTIS is an obstacle detector for a small drone, written in SystemVerilog for an Artix-7 FPGA. It reads a 128 x 128 event camera and a gyro, and decides every few milliseconds whether to keep flying, brake, or dodge left or right. The drone, camera and world are simulated in Gazebo, and the verilated RTL flies the drone in closed loop.

The goal is to show the whole engineering loop on one FPGA design: numbered requirements fixed before testing, a Python model, RTL that matches it bit for bit, closed-loop results on scenarios held out until the end, and Vivado timing and resources at 100 MHz.

It does not run on real hardware, does not recognise what an obstacle is, does not plan paths or build maps, and only dodges sideways. A pass means the design works in this simulator, under the sensor models below. It says nothing about a real camera.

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
- Obstacles that move

## Simulated scene
All values in SI units. World frame is ENU: the drone starts at the origin facing +x, and left is +y.

| Item | Value |
|---|---|
| Drone | Gazebo X3 (Fuel `OpenRobotics/X3 UAV/4`) with `MulticopterVelocityControl` |
| Flight | level at 1.5 m altitude, cruise speed 1.5 to 4.0 m/s, controller acceleration limit 2 m/s² |
| Camera | 128 x 128 pixels, 60° horizontal and vertical field of view, 500 Hz batches (2 ms) |
| Camera pose | on `base_link`, 0.15 m forward of its origin, level (no pitch), looking along body +x |
| Camera frame | x right, y down, z forward (optical); pixel (0, 0) is top left |
| Gyro | 1 kHz on `base_link`; white noise 0.005 rad/s, plus a constant bias per run drawn with standard deviation 0.005 rad/s from the run seed |
| Event noise | background activity at the scenario's rate per pixel, seeded |
| Pole | cylinder, 0.2 to 0.4 m across, 3 m tall |
| Box | 1.0 m wide, 0.5 m deep, 3 m tall |
| Obstacle textures | high-contrast vertical stripes; low-contrast stripes for S6 |
| Background | textured ground; textured walls 60 m from the origin; a cluttered variant for S6 |

One pixel covers about 8.2 mrad, so a 0.3 m pole is about 7 pixels wide at 5 m. At 4 m/s with a 2 m/s² limit the drone needs 4 m to stop, so with the R1 margin it must alarm about 5.2 m out.

**Collision course:** the drone's straight path at its current velocity passes within 0.5 m of an obstacle's surface. The 0.5 m covers the X3's half-width with margin.
**Near miss:** that clearance is between 0.9 and 1.5 m. No scenario places an obstacle between 0.5 and 0.9 m, so every run is clearly one or the other.

## Requirements
Each target is fixed before the test that judges it. The two that need a measurement name the phase that sets them. How each one is judged is in `docs/VERIFICATION.md`.

| ID | Requirement | Target |
|---|---|---|
| R1 | Raise an alarm early enough to stop before impact | lead time >= d_brake(v) / v + 0.3 s in at least 95% of S1 runs (at least 20 runs); d_brake(v) is the braking distance at speed v, measured in Phase 5 |
| R2 | Few false alarms with no collision course | at most 0.5 actions per minute of non-collision flight, over at least 6 minutes of S3 and S4 runs |
| R3 | Handle the measured peak event rate | p99 rate from Phase 2, zero drops |
| R4 | Count and expose any dropped event | always: the drop counter equals offered minus accepted events, until it saturates |
| R5 | Bounded processing latency | at most 2,000 clock cycles (20 µs) from the event or timer tick that completes a decision to the command, at the R3 event rate |
| R6 | Meet timing on Artix-7 xc7a35t | 100 MHz, no failing paths |
| R7 | Detect obstacles while yawing | with compensation on, S5 meets the R1 lead time in at least 90% of runs (at least 20), and S4 has at most 0.5 false actions per minute over all its runs (at least 3.5 minutes); results with compensation off are reported beside them |
| R8 | Dodge without collision | no contact in at least 90% of held-out S2 runs, at least 20 runs with 10 per side |
| R9 | Fail safe if gyro or camera data stops | command BRAKE within 10 ms (1,000,000 cycles) of the last camera heartbeat or gyro sample |

R1 uses braking distance over speed, not braking time. With constant deceleration a drone needs only half its braking time as warning, so "lead time >= braking time" would ask for twice the warning the physics needs.

R9 note: a still camera produces no events, so silence on the event stream alone is not a fault. Use a heartbeat from the source.

## Still open
| Item | Set in |
|---|---|
| R1 braking distance d_brake(v) for each scenario speed | Phase 5 |
| R3 event rate (mean, p99, peak) | Phase 2 |
| Check that the X3 fits inside the 0.5 m collision allowance | Phase 2 |
| Check gyro axis signs against camera motion | Phase 2 |
| Event plugin topic names and message type | Phase 2 |
| Detector configuration fields and thresholds | Phase 3 |
| Dodge speeds, if the Phase 1 values fail | Phase 7 |

## Known risks
| Risk | Why it matters | Response |
|---|---|---|
| A stopped drone produces almost no events | The alarm may "clear" while the obstacle is still there | Latch the alarm and dodge side while moving; never resume just because events stopped |
| Dodging tilts and moves the drone | Self-motion creates events | Build rotation compensation before dodging |
| Gyro cannot cancel translation | Sideways motion still creates flow | Document it; measure its effect |
| One camera gives no direct depth | Small near and large far objects look alike | Use rate of expansion, not size |
| The Gazebo event plugin is new and has one author | It may fail or change | Pin a commit; fallback is our own frame-to-event converter in Python |
| Gazebo renders on the CPU (llvmpipe) in WSL2 | Long runs; Phase 2 recordings may be slow | Closed loop runs in lockstep, so slow is acceptable; measure render time per step in Phase 2 |
| Simulated events lack real sensor noise | Results will look better than reality | Inject noise in tests; state the limitation |
| A small pole is only a few pixels wide at alarm range | Detection may come too late at 4 m/s | Speeds and pole sizes are spread so the dev set shows where it fails |
