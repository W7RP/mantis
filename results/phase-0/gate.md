# Phase 0 gate

Branch `phase-0-setup`. Ready for review; not approved.

## Gate items

- [x] `make -C tb/smoke` passes in WSL. 1 test, 1 pass, Verilator 5.036, cocotb 2.1.0. Evidence: [smoke_test.txt](smoke_test.txt)
- [x] A Gazebo example world opens, and its real-time factor is noted. `shapes.sdf` on Gazebo Harmonic (gz-sim 8.15.0), real-time factor 0.998 to 1.001 over five stats messages taken 40 s after start. Evidence: [gazebo_rtf.txt](gazebo_rtf.txt)
- [x] `fpga/synth.tcl` runs on the smoke module in Vivado. Vivado 2024.2, xc7a35ticsg324-1L, out of context: 1 LUT, 8 registers, WNS +7.966 ns at 100 MHz, 0 DRC errors. Evidence: [synth_smoke_counter.txt](synth_smoke_counter.txt), [timing.rpt](timing.rpt), [utilization.rpt](utilization.rpt), [drc.rpt](drc.rpt), [methodology.rpt](methodology.rpt)

PC specs: [check_pc.txt](check_pc.txt), summarised in `STATUS.md`.

## What failed on the way

- First synthesis run failed: Vivado 2024.2 had only Zynq-7000 devices installed. Jonathan added Artix-7.
- Second run failed with Synth 8-6735 on `smoke_counter.sv`: under `` `default_nettype none ``, a bare `input logic` port has no net type. Verilator lint and the cocotb test both accepted it. Fixed in `88e0cff` by declaring inputs `input wire logic`.

## Changes to conventions

- `docs/CONVENTIONS.md`: input ports are `input wire logic`, outputs `output logic`. Recorded as decision 7 in `docs/DECISIONS.md`. No interface, test or pass criterion changed.

## Vivado warnings (none waived in constraints)

| Warning | Why it is acceptable here |
|---|---|
| TIMING-18 missing input/output delay (10 ports) | Out-of-context smoke run with no I/O constraints by design; only the internal 100 MHz paths are judged |
| CFGBVS-1 missing CFGBVS/CONFIG_VOLTAGE | Bitstream setting; the project is synthesis only and never generates a bitstream |
| Route 35-197, Route 35-198, Timing 38-242 (HD.CLK_SRC, HD.PARTPIN_LOCS) | Out-of-context placement properties; clock delay/skew from the board is not estimated |
| DRC 23-814 not all connectivity DRCs run | Expected for out-of-context designs |
| Place 30-2953, Place 46-29 timing-driven placement off | No critical paths in an 8-bit counter |
| Synth 8-7080 parallel synthesis criteria not met | Design too small; no effect on results |
| Constraints 18-8777 unable to split tiles | Not understood yet; did not affect the run. Watch for it on larger designs |

## Open problems

- Gazebo renders with `llvmpipe` (software OpenGL) in WSLg, not the RTX 4070 SUPER. Fine for this world; could slow event-camera rendering in Phase 2.
- The Gazebo GUI was launched under WSLg and the server ran at real time, but I did not take a screenshot of the window.
- The synthesis source came from the WSL clone over `\\wsl.localhost` because `phase-0-setup` is not pushed yet, so the Windows clone is still at `339e7c5`. Once the branch is pushed, rerunning from the Windows clone should give the same result.
