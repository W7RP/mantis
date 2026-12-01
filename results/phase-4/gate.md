# Phase 4 gate

Branch `phase-4-rtl`. Ready for review; not approved. Lint, pytest and the cocotb runs were made at `6e1f21d`; Vivado at `d07e2ed`, which has the same `rtl/` and `fpga/` (the commit between them only adds `docs/explain/phase-4.md`). The R5 rerun is at `085964d`, which changes only its test stimulus. Only dev recordings were used; nothing under `sim/scenarios/held-out/` was loaded (`model.dataset.load_dev` refuses it).

Plan: [plan.md](plan.md). Independent review and what was done with each finding: [review.md](review.md).

## Gate items

- [x] **Lint clean**: [lint.txt](lint.txt). `verilator --lint-only -Wall` on the whole design under `mantis_top` and on each of the 11 RTL modules as its own top: 12 of 12 clean. Waivers: `UNUSEDPARAM` for `SRC_TIMEOUT_CYCLES` (used by `control_fsm` from Phase 5), `UNUSEDSIGNAL` on the `ego_comp` enable and gyro ports (used from Phase 6) and on unused `item_t` bits in `region_motion`; each is commented where it sits. The per-module runs add `-Wno-UNUSEDPARAM`, because package parameters for other modules look unused there; the whole-design run keeps it on (`scripts/lint.sh`).
- [x] **All tests pass**, earlier phases included.
  - pytest, model and sim: 86 passed ([pytest.txt](pytest.txt)); 68 from Phases 2 and 3, 18 new (sweeper, tick rule, config).
  - cocotb module tests, 11 runs including the Phase 0 smoke test: all pass ([cocotb_modules.txt](cocotb_modules.txt)). Each module has random gaps and back-pressure and a reset mid-stream; the FIFO tests cover full FIFO, drops and counter saturation; the map, filter and region tests cover pixels on all four edges and the 32-bit wrap; `tick_sync` and `region_motion` cover empty ticks; SVA checks stream stability in every stage and legal transitions of the map FSM.
  - `mantis_top`: 4 of 5 passed in [cocotb_mantis_top.txt](cocotb_mantis_top.txt); the R5 test failed there at 3,251 cycles and passes at 12 cycles after its stimulus was fixed ([cocotb_mantis_top_r5.txt](cocotb_mantis_top_r5.txt); see below).
- [x] **RTL matches the fixed-point model exactly on all dev recordings**: summary in [cocotb_mantis_top.txt](cocotb_mantis_top.txt) under "BIT-EXACT SUMMARY". Every event leaving the noise filter, every time to contact and looming flag in `region_motion`, every decision word and the final counters are compared with `model/fixed_model.py`. 22 of 22 recordings, 89,125,842 words compared, 0 mismatches, 0 dropped. Replays run faster than real time (random 0 to 24 idle cycles per input plus 4 cycles per µs), and a third of the heartbeats share a cycle with the input before them.

  | Recording | Events | Words compared | Mismatches |
  |---|---|---|---|
  | s1_pole20_v30_1111 | 1,330,219 | 2,887,052 | 0 |
  | s1_pole30_v20_1101 | 1,256,292 | 2,675,046 | 0 |
  | s1_pole30_v30_wrap_1131 | 1,401,435 | 3,144,119 | 0 |
  | s1_pole40_v40_1121 | 1,829,256 | 4,227,105 | 0 |
  | s2_box_left_v20_1201 | 1,586,683 | 3,543,490 | 0 |
  | s2_box_right_v30_1211 | 1,780,338 | 4,081,190 | 0 |
  | s2_pole40_left_v30_1221 | 1,628,319 | 3,827,029 | 0 |
  | s3_box_right_v20_1311 | 1,654,403 | 3,018,730 | 0 |
  | s3_pole20_right_v40_1321 | 2,032,852 | 4,564,710 | 0 |
  | s3_pole30_left_v30_1301 | 1,462,375 | 2,920,897 | 0 |
  | s4_constant_v20_1411 | 2,024,276 | 3,592,213 | 0 |
  | s4_sine_pole_aside_v30_1421 | 3,562,438 | 7,387,963 | 0 |
  | s4_sine_v20_1401 | 2,563,969 | 4,976,761 | 0 |
  | s5_sine_box_v20_1531 | 4,316,263 | 10,637,423 | 0 |
  | s5_sine_pole20_v40_1521 | 2,108,813 | 4,987,979 | 0 |
  | s5_sine_pole30_v20_1501 | 2,420,804 | 5,620,473 | 0 |
  | s5_sine_pole40_v30_1511 | 2,296,497 | 5,392,198 | 0 |
  | s6_cluttered_none_v20_1621 | 1,373,286 | 2,275,354 | 0 |
  | s6_cluttered_pole_v30_1611 | 1,541,972 | 3,392,912 | 0 |
  | s6_lowcontrast_pole_v20_1601 | 972,634 | 1,901,666 | 0 |
  | s7_camera_stop_v20_1701 | 883,017 | 1,655,777 | 0 |
  | s7_gyro_stop_v30_1711 | 1,215,725 | 2,415,755 | 0 |

- [x] **Early Vivado run, timing and resources recorded**: [vivado_mantis_top.txt](vivado_mantis_top.txt) and the copied reports. xc7a35ticsg324-1L, out of context, 100 MHz, placed and routed: setup WNS 0.473 ns, TNS 0, hold WHS 0.085 ns, no failing endpoints. 1,593 LUTs (7.7 %), 1,552 flip-flops (3.7 %), 18 of 50 block RAM tiles, 2 of 90 DSPs. Warnings and their reasons are listed in that file.

## Requirements tested in this phase

| Req | Test | Result |
|---|---|---|
| R3 | `test_no_drops_at_p99_rate`: s5_sine_box_v20_1531 replayed in real time (each input in the cycle of its `t_us` at 100 MHz) | pass: 0 of 4,316,263 dropped, and bit-exact |
| R4 | `tb/event_fifo` `test_drops_and_counts_when_full`, `test_drop_counter_saturates`; `tb/mantis_top` `test_dropped_equals_offered_minus_accepted` | pass: 977 dropped = 30,921 offered − 29,944 accepted |
| R5 | `test_decision_latency_within_bound`, heartbeat to `dec_valid` (decision 34), real time at 2.69 million events per second, alarm rising and clearing 28 times | pass after a stimulus fix: max 12 cycles. Also max 12 cycles on the R3 replay |
| R6 | early Vivado run | WNS 0.473 ns at 100 MHz (final run is Phase 8) |

## What failed or is not covered

- **R5 failed first.** In the run at `6e1f21d` the R5 test reached 3,251 cycles. Its synthetic looming square stamped each ring, up to 320 events, with the same microsecond, so they arrived back to back. The stimulus now spreads each ring over its 200 µs step (`085964d`); the pass line is unchanged. The limit is real: latency grows by about 11 cycles per event waiting in the FIFO, so a burst of more than about 180 events just before a heartbeat would break 2,000 cycles, and a full FIFO about 5,600. The dev recordings never have more than 16 events in one microsecond, and the R3 replay peaked at 12 cycles. Speeding up the noise filter (it reads 8 neighbours one per cycle) would raise that margin.
- **No control FSM, no command path, no source timeouts.** They are Phase 5 (decision 34). R5 is timed to `dec_valid`, and the R9 tests come in Phase 5.
- **The input timing contract is assumed, not enforced** (decision 37): a gyro clock running ahead of the camera clock would make the sweeper clear early. An assertion checks it in simulation. A hardware-port risk.
- **Streaming during the 164 µs map clear after reset** can drop events if a burst arrives then; it is counted. The bridge should start after the clear.
- **Per-tick counts saturate at 65,535.** Real time allows about 20,000 filtered events per tick; a replay that crammed more into a tick would stop matching the model.
- **Not tested:** the marker queue overflow path (an assertion shows it never runs); a top-level reset in the middle of a stream (covered per module); counter saturation of the 32-bit top counters (covered with a 4-bit build of `event_fifo`).
- **Vivado is out of context**: no I/O placement or I/O timing, no full-chip build, no power figure. Maps take 8.5 block RAM tiles each instead of the 8 estimated in Phase 3.
- **Two commit summaries are over 72 characters** (682b862, ec37792). Pushed, so not rewritten.

## Changes to interfaces, tests and criteria

- Interface (02b2482, `feat(rtl)!`): `cfg_t` gains the decision 27 thresholds (decision 35); `counters_t` gains `ticks`; `mantis_top` outputs `dec_valid`/`dec_data` (`decision_t`) and leaves `cmd_*` and `fault` to Phase 5 (decision 34). `ARCHITECTURE.md`, `mantis_pkg.sv` and `SPEC.md` ("Still open") changed with it.
- Model: the sweeper reference and tick rule (decisions 31, 32), the trace now keeps per-tick side counts and the gate, and `FixedConfig` refuses `window_ticks` outside 1..32. Model results are unchanged (`pytest.txt`).
- VERIFICATION.md: R5 is timed to `dec_valid` until `control_fsm` exists, and R9's tests move to Phase 5. The R5 pass line is unchanged.
- New decisions 31 to 37; 33 is superseded by 36 after the review.
