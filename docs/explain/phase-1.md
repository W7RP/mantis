# Phase 1: Specify

## What was built
No design yet. Every requirement target that needs no measurement is set, the simulated scene is defined (camera, speeds, obstacles), the `mantis_top` ports and shared types are fixed in `mantis_pkg`, and 45 scenario configs exist in two sets, dev and held-out. A small checker rejects configs whose geometry does not match their scene, and each requirement names the test that will judge it.

## Why
A target set after seeing results tends to drift toward the results. Fixing the targets, the scenarios and the held-out set now means later phases can only meet them or report that they did not.

## Main trade-off
The sensor inputs have no `ready`. That matches a real camera, which cannot be paused, and it makes dropped events visible by construction, but it means the design must keep up with any burst the FIFO cannot absorb. The alternative, back-pressure all the way to the bridge, would have let the simulation hide overload by simply waiting.

## What could break
- The X3 might not fit inside the 0.5 m collision allowance, which would make some "near misses" real contacts. Checked in Phase 2.
- A 0.2 m pole at 4 m/s may be too small to detect at 5 m. If so, S1 at that speed fails and is reported; the target is not moved.
- The gyro axis mapping in the bridge is written from the frame definitions, not yet seen against real camera motion.
- R1 depends on a braking distance that is only measured in Phase 5. If the controller's braking is poor, R1 gets harder, not easier.

## Interview questions
1. Why does the alarm need braking distance divided by speed as lead time, rather than the braking time itself?
2. Why are the sensor inputs valid-only, and what would go wrong in a lockstep simulation if they had back-pressure?
3. Why does the fail-safe timer count clock cycles instead of event timestamps?
