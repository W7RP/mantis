# Phase 3: Python model

## What was built
A Python model of the detector in `model/`, run on the 22 dev recordings from Phase 2. Three detectors share one front end: a noise filter that keeps an event only if a neighbouring pixel fired in the last 5 ms, and a rotation gate that blocks decisions while the gyro reads more than 0.1 rad/s on any axis. The baseline alarms on total event rate. Candidate A alarms when the event rate in a corridor ahead of the drone grows fast. Candidate B keeps a map of the last event time at every pixel and, for each event, reads the gradient of that map: under pure forward motion the time to contact seen by that event is the gradient dotted with the pixel's offset from the image centre. It alarms when 40 events in the corridor within 20 ms see a time to contact between 0.1 and 1.5 s.

`model.score` is the only code that reads ground truth. `model.sweep` tunes each detector on dev, `model.compare` prints the comparison, and `model.fixed_model` is the integer version of B that the RTL must match bit for bit in Phase 4.

## Why
Picking the algorithm in Python is cheap; changing it after the RTL exists is not (decision 3). A and B tie on dev: both catch every non-rotating collision run in time with no false actions. B was chosen because it alarms with more margin, because A does just as well with its growth test switched off (it really reacts to any events above the horizon, which the empty sky makes easy), and because B's per-event time to contact is what Phase 6 can correct for rotation. The price is a second map and two multipliers.

## Main trade-off
The rotation gate. Without ego-motion compensation, any rotation makes B's time-to-contact estimate meaningless, and without the gate B gives hundreds of false actions on dev. With the gate, it gives none, but it is also blind for as long as the drone yaws, so it misses every S5 run. Phase 6 compensation is meant to lift the gate.

## What could break
- Every number comes from one seed per config: 22 runs and 2.5 minutes of non-collision flight. One false action changes the rate by 0.4 per minute.
- The thresholds were tuned on the same runs they are scored on. That is what dev is for, but expect held-out results to be worse.
- The corridor is fixed in pixels. Without knowing its speed, the detector cannot turn a pixel offset into metres, so a fast near miss or a slow wide obstacle could be judged wrongly.
- The sky above the obstacles is empty in this scene, which keeps the corridor quiet. The cluttered S6 run passed, but a real background would add events there.
- Lead times use v^2 / (2 * 2 m/s^2) as the braking distance until Phase 5 measures it.
- The two block RAM maps need a sweeper that clears entries before their 16-bit timestamps alias. The model assumes it; Phase 4 must build it.

## Interview questions
1. Why does the gradient of the time surface dotted with the offset from the focus of expansion give time to contact, and what breaks it?
2. Why does the fixed-point map need a valid bit and a sweeper, when it already stores a timestamp?
3. The rate-growth detector scored the same with its growth test removed. What does that say about the scene, and how would you build a test scene that separates the two candidates?
