# Phase 4 plan

Branch `phase-4-rtl`. Goal: RTL from the ingress FIFO to the per-tick decision, bit-exact with `model/fixed_model.py` on every dev recording, plus an early Vivado run.

## Model first
The Phase 3 review left two rules open. Both go into the model, with tests, before any RTL depends on them.

- Tick rule. An event or gyro sample belongs to tick k when `hb_t[k-1] < t <= hb_t[k]`; the bound at the heartbeat is inclusive. The RTL has no heartbeat timestamp, so it uses arrival order: a sample belongs to the tick whose heartbeat pulse comes after it, or in the same cycle. The two agree because the source sends a batch's samples before its heartbeat (ARCHITECTURE, heartbeat).
- Sweeper. Each map keeps its own stream time (the newest time carried by an event or a tick marker) and sweeps entries in the background on idle cycles, clearing any whose age has reached 2^15 units. A pass may not span more than 2^10 units (33 ms) of stream time; an item that would break that waits while a full pass runs at its time. With that rule the RTL reads exactly what the model reads: an entry is valid only if its true age is under 2^15 units. A Python reference of the sweeper (`model/sweeper.py`) checks this on random streams with long silences and the 32-bit wrap.

## Modules, in order (each with `tb/<module>/`)
1. `mantis_pkg`: thresholds join `cfg_t`; internal `item_t` (event or tick marker) and `decision_t`.
2. `sync_fifo` and `event_fifo`: valid-only input, drop and count when full, saturating counters.
3. `tick_sync`: tags each event with its arrival tick, keeps one marker per heartbeat (with the gyro gate flag and gyro time), and merges markers into the event stream in order.
4. `pixel_age_map`: the 128 x 128 map with valid bits, reset clear, sweeper, and K neighbour reads per event. Used by both maps.
5. `noise_filter` (map with 8 neighbours).
6. `ego_comp`: registered pass-through with the enable bit and gyro port in place.
7. `region_motion` (map with 4 neighbours, time to contact, per-tick counts) and `looming_detect` (window sums, gate hold, alarm and side).
8. `mantis_top`: wiring, counters, tick counter, decision output.

`control_fsm` and its R9 tests stay in Phase 5 (PHASES.md); `mantis_top` exposes the per-tick decision stream and a heartbeat counter so Phase 5 can add the command path and the source timeouts.

## Gate evidence (`results/phase-4/`)
- `lint.txt`: `verilator --lint-only -Wall` on every RTL file.
- `pytest.txt` and `cocotb_<module>.txt`: all model, sim and RTL tests.
- `bitexact.txt`: per dev recording, outputs compared and mismatches.
- `vivado_*`: timing, utilisation for `mantis_top` on xc7a35t at 100 MHz.
- `review.md`: independent review and what was done with each finding.
- `gate.md`.
