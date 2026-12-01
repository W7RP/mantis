# Phase 4: RTL core

## What was built
The detector from Phase 3 in SystemVerilog, from the camera port to one decision per camera heartbeat. Events enter a 512-deep FIFO that drops and counts them when full, because a sensor port cannot wait. `tick_sync` puts each heartbeat in order with the events as a tick marker, which carries the count of events taken before it so it cannot overtake one. The noise filter and the time surface each keep a 128 x 128 block RAM map of 16-bit stamps with a valid bit; one module, `pixel_age_map`, does both, with the sweeper that clears stale entries. `region_motion` turns each filtered event into a time to contact with two multipliers and counts looming events per tick; `looming_detect` sums them over 10 ticks, applies the rotation gate and decides alarm and side. `ego_comp` is a pass-through until Phase 6.

Every module has a cocotb test with random gaps and back-pressure, and the whole design is compared word for word with `model/fixed_model.py` on all 22 dev recordings: 89 million words, no mismatch. Out of context on the xc7a35t it closes 100 MHz with 0.47 ns to spare and uses 18 of 50 block RAM tiles and 2 DSPs.

## Why
The model fixes the numbers; the RTL has to reproduce them exactly, or later closed-loop results say nothing about the model that was tuned. Two rules the model only implied had to be made exact first. The tick rule says which tick an event counts in (the one whose heartbeat comes at or after its timestamp). The sweeper rule says when a stored stamp stops counting. Both are now in the model with tests, and the RTL follows them.

The control FSM and source timeouts stay in Phase 5, as PHASES.md has it. `mantis_top` exposes the decision stream and a heartbeat counter for them.

## Main trade-off
The sweeper. A 16-bit stamp wraps every 2.1 s, so an entry has to be cleared after it turns stale (1.05 s) and before it wraps. Clearing on a cycle timer would tie correctness to the clock, but replays run faster than real time and the bridge may pause. Clearing only as events arrive fails after a silence. The chosen sweeper runs on idle cycles and measures age against stream time, which tick markers keep moving through the gyro timestamp; a pass may not span more than 33 ms of stream time, and an item that would break that waits for a full forced pass. The cost: after a long silence, or when time is compressed in a test, the map stalls for 16,384 cycles. In real time that never happens.

## What could break
- Latency to the decision grows by about 11 cycles per event waiting in front of the heartbeat, because the filter reads its 8 neighbours one per cycle. The dev recordings peak at 12 cycles, but a burst of more than about 180 events just before a heartbeat would break the 2,000-cycle R5 bound. A synthetic test that stamped 320 events with one microsecond did.
- The sweeper takes stream time from gyro timestamps. A gyro clock running ahead of the camera clock would clear entries early. In simulation both come from one clock; on hardware this needs a check.
- The design assumes heartbeats arrive far apart (200,000 cycles). The marker queue holds 10; an assertion shows it never fills in the tests, but a bridge that sent heartbeats back to back while the pipeline was stalled would merge ticks.
- A forced sweep stalls a map for 16,384 cycles. In real time the background sweeper has far more idle cycles than it needs; a stream that compresses time can trigger forced passes and, if dense enough, drops.
- After reset both maps spend 16,384 cycles clearing. Events in that window wait in the FIFO and are dropped once it is full.
- Per-tick counts saturate at 65,535. Real time allows about 20,000 events per tick through the filter, but a replay that crams more into one tick would no longer match the model.
- Timing and resources are from an early out-of-context run, not a full implementation with I/O.

## Interview questions
1. Why does each map need its own notion of time for the sweeper, and why can it not simply count clock cycles?
2. An event and a heartbeat arrive in the same cycle. Which tick does the event belong to, and how does the design guarantee it gets there even though the event sits in a FIFO and the heartbeat does not? Why was tagging each event with its tick not enough?
3. The bit-exact test passes on every dev recording. What kinds of bug could it still miss?
