# Phase 5: Brake in closed loop

## What was built
The first complete loop: Gazebo flies the X3, the verilated `mantis_top` watches its event camera and gyro, and its command flies the drone.

- `control_fsm` in RTL turns the per-tick decision into a command. It brakes after reset until a heartbeat and a gyro sample have both arrived, then cruises. An alarm latches BRAKE, and in this phase only reset leaves it. A timer per source counts cycles since its last heartbeat or gyro sample; at 999,000 cycles the fault is set and latched and the command brakes (R9). `mantis_top` now outputs `cmd_valid`, `cmd_data` and `fault`.
- A C++ ROS 2 bridge (`sim/bridge`) holds the verilated model. For each 2 ms camera frame it takes the event batch and the IMU samples, adds the gyro noise, gyro bias and background events of the SPEC, and releases each sample in the 100 MHz cycle of its timestamp, then the heartbeat: the same schedule the R3 and R5 tests use. It never sees ground truth.
- Lockstep: the runner steps a paused Gazebo by exactly one frame, waits for odometry, asks the bridge to run the RTL up to that time, and flies the command it gets back. Gazebo does not move while the RTL runs, so a slow PC changes wall time, not results.
- A braking measurement in the same lockstep set R1's braking distance before any S1 run was scored: 0.79 m at 1.38 m/s to 3.62 m at 3.68 m/s.
- Scoring is the only code that reads ground truth: lead time, misses, false actions, clearance, whether the drone stayed stopped once its events faded, and S7's time to BRAKE.
- A baseline (alarm on the total filtered event rate) runs in the bridge on the RTL's counters, for comparison.

## Why
Until now every result was open loop: the drone flew into the pole whatever the detector said. Closing the loop tests what matters, whether the drone stops in time, and it tests things open loop cannot: that the brake holds when the stopped drone stops seeing the pole, and that the source timeouts fire when a sensor dies and not when event messages are lost.

## Main trade-off
Where camera liveness comes from. The obvious signal, "events are arriving", is wrong twice over: a still camera sends no events, and Phase 2 lost event messages in bursts of up to 18 ms, longer than the 10 ms timeout. So the RTL takes liveness only from the heartbeat port, and the bridge pulses the heartbeat for every frame time it steps, even when that frame's message was lost. The cost is that the simulation cannot see a camera that silently stops rendering; only the injected S7 fault exercises the timeout, and on hardware the heartbeat must come from the camera's own frame clock.

The brake latch has the same shape: the only safe rule while there is no dodge is "never resume", which makes the drone useless after one false alarm. Phase 7 has to add a defined exit.

## What could break
- The latch has no exit. One false alarm ends the flight. In the first S1 set, two alarms came more than 3 s early and stopped the drone 5 to 7 m short of the pole, so R1 reached only 17 of 20 on dev.
- Those early alarms were not the pole looming. Each came from one pixel at the pole's top corner, 1.5 px from the centre column, firing dozens of events in a burst. The event model has no refractory period, so every event in the burst counted. Near the centre, the offset that multiplies the gradient is tiny, so sideways motion there reads as a very short time to contact. Decision 41 drops an axis term when the pixel is within 3.5 px of the centre on that axis. Within that distance a term can never stand for a time to contact long enough to matter for R1. With the cut, S1 reached 19 of 20.
- A burst can still get through on the other axis. In one replay with the cut, a single pixel's burst reached 36 of the 40 events needed, about 4 s before contact. Counting each pixel once per window would close this; it is deferred.
- The lead margin is thin at the top speed. At 3.68 m/s the detector can alarm at most about 1.44 s before contact and R1 needs 1.28 s, a window of about 0.16 s. The one remaining miss was 40 ms short there. It still stopped clear, because the 0.3 s margin was not needed. R1 sits exactly at 95%, so one more miss fails it.
- Commands take effect at the next 2 ms step, up to 2 ms later than the hardware would make them. Twist setpoints and step requests travel on separate gz-transport channels, so a setpoint can arrive late under load; step requests occasionally fail and are retried.
- The velocity controller flies about 8 % under its setpoint and needs more distance to stop than constant deceleration predicts. R1 uses the measured table; a different controller or drone needs a new measurement.
- Faults are injected in the bridge, not in Gazebo. A camera that stops rendering in the simulator would not be caught.
- The baseline is software on the RTL's counters, with a small timing advantage over the RTL.
- Each closed-loop run takes about 4 minutes of wall time alone, so the dev set gives 20 S1, 15 S3 and 10 S7 runs; percentages from 20 runs move 5 points per run.

## Interview questions
1. Why must the camera timeout be driven by a heartbeat and not by event arrival, and what does the bridge do when a frame's event message is lost?
2. Lockstep makes the simulation slower than real time. Why does that not change the RTL's timing, and where could PC load still leak into the results?
3. The brake latches until reset. What failure does that prevent, what does it cost, and what condition would you choose for leaving it once dodging exists?
