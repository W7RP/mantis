# Status

**Current phase:** 5 (gate approved, merged)

| Phase | Name | State | Gate approved |
|---|---|---|---|
| 0 | Setup | merged, tagged `phase-0` | |
| 1 | Specify | merged, tagged `phase-1` | |
| 2 | Get events | merged, tagged `phase-2` | |
| 3 | Python model | merged, tagged `phase-3` | |
| 4 | RTL core | merged, tagged `phase-4` | 2026-12-01 |
| 5 | Brake in closed loop | merged, tagged `phase-5` | 2026-12-02 |
| 6 | Rotation compensation | not started | |
| 7 | Dodge | not started | |
| 8 | Prove and publish | not started | |

## PC
From `results/phase-0/check_pc.txt` (2026-11-29).

- Windows 10 Pro build 19045, 31.7 GB RAM, NVIDIA GeForce RTX 4070 SUPER
- Free disk: C: 56 GB, D: 114 GB, Z: 141 GB
- WSL2: Ubuntu-24.04 (also Ubuntu and Ubuntu-22.04 present, unused here)
- Vivado 2024.2 at `C:\Xilinx\Vivado\2024.2`; Zynq-7000 and Artix-7 devices installed (Artix-7 shown by `results/phase-0/synth_smoke_counter.txt`)

## Tool versions
- Verilator 5.036, cocotb 2.1.0, Python 3.12.3 (Ubuntu package; cocotb prints 3.12.12, see gate.md) on WSL Ubuntu 24.04.5
- ROS 2 Jazzy, ros-jazzy-ros-gz 1.0.25, Gazebo Harmonic (gz-sim 8.15.0)
- Vivado 2024.2 (SW Build 5239630)
- Event camera plugin: gz_event_camera_plugin at 2652ef3 (submodule) with `sim/patches/event_camera_plugin_empty_batches.patch`
- Closed-loop bridge: ROS 2 `ament_cmake` package `sim/bridge`, built by `scripts/build_bridge.sh` with GCC from Ubuntu 24.04 and Verilator 5.036
- rosbag2 MCAP storage 0.26.11, OpenCV 4.6.0 (Ubuntu python3-opencv), Mesa 25.2.8 with the D3D12 driver for GPU rendering

## Log
(date, what changed, evidence, open problems)

2026-12-02 | 5 | gate approved by Jonathan, including decision 41; merged to main and tagged `phase-5` | results/phase-5/gate.md | as in the entry below; known open item: `tick_sync` test_reset_mid_stream_restarts_ticks_cleanly fails with cocotb seed 1796261647 because the test stimulus sends heartbeats far faster than the 200,000-cycle contract; left as is by Jonathan's decision

2026-12-02 | 5 | gate pending approval, R1 met on dev: decision 41 (`cfg_t.lever_min`, axis terms within 3.5 px of the centre dropped) approved by Jonathan and merged from `phase-5-r1-fix`. The two early alarms were single-pixel bursts at the pole top, not real time to contact. Closed loop, every dev seed with a 4 s hold: S1 19/20 hits (95%), 0 early, 0 collisions; S3 0/15 runs with a false action; S7 10/10 BRAKE within 999,002 cycles. Vivado, out of context at 100 MHz: WNS 0.428 ns (was 0.473), 1,681 LUTs (+88), 1,663 FFs (+111), 18 BRAM tiles, 2 DSPs. Tests rerun: pytest, lint, bridge gtests and bit-exact on 22 recordings pass; one `tick_sync` cocotb test fails with random seed 1796261647 (unchanged since Phase 4, see gate) | results/phase-5/gate.md (R1 with decision 41) | no slack: one more S1 miss fails R1, and the 3.68 m/s config has about a 0.16 s window (1121 was 40 ms short); a single-pixel burst can still count through the far axis (1105 reached 36 of 40 about 4.1 s early); deferred: widening that window, counting a burst once; demo video predates decision 41 (seed 1101 brakes identically with it); `tick_sync` reset test stimulus can overfill the marker queue with some seeds, fix needs a decision

2026-12-01 | 5 | gate pending, R1 open: pushed for review with R1 not met on dev (S1 RTL 17/20, 85% against 95%; 0 collisions). Two misses are early alarms (4.49 s and 3.49 s lead, outside decision 30's 3 s window; stopped about 7 m and 5 m short), one is a narrow shortfall (1.26 s against 1.28 s at 3.68 m/s, stopped 1.03 m clear). No criterion or scenario changed | results/phase-5/gate.md (Open issue: R1 not met on dev) | next session: replay the two early-alarm runs; if the pole triggered them, propose a decision 30 window change for approval, otherwise fix the false triggers in the detector; the 1.26 s case is a shortfall either way

2026-12-01 | 5 | `control_fsm` (start-up brake, alarm latches BRAKE until reset, source timeouts) wired into `mantis_top` with `cmd_*` and `fault` (decision 38); C++ ROS 2 bridge around the verilated `mantis_top`; lockstep runner; braking measured and R1's d_brake(v) set (0.79 m at 1.38 m/s to 3.62 m at 3.68 m/s, margin 0.3 s, decision 39); scoring; baseline in the bridge; demo video. Closed loop, every dev seed with a 4 s hold: S1 17/20 hits (85%, R1 needs 95%), 0/20 collisions, 20/20 stayed stopped after events faded; S3 0 false actions in 2.33 min of cruising; S7 10/10 BRAKE within 999,002 cycles. Baseline: S1 0/20, 20 collisions. All tests pass; R5 to `cmd_valid` max 13 cycles | results/phase-5/gate.md | R1 not met on dev (two alarms earlier than 3 s, one 0.02 s short); the brake latch has no exit until Phase 7; heartbeat in simulation comes from the step clock (decision 40); setpoint timing can slip under load; no Vivado run this phase

2026-12-01 | 4 | gate approved by Jonathan, including decisions 34 and 35; merged to main and tagged `phase-4` | results/phase-4/gate.md | as in the entry below

2026-11-30 | 4 | RTL from the camera port to the per-tick decision (`event_fifo`, `tick_sync`, `pixel_age_map` with the sweeper, `noise_filter`, `ego_comp` pass-through, `region_motion`, `looming_detect`, `mantis_top`), each with cocotb tests; sweeper and tick rule added to the model first (decisions 31 to 37). Bit-exact with the fixed model on all 22 dev recordings (89.1 million words, 0 mismatches). R3, R4, R5 (to `dec_valid`) pass. Vivado, xc7a35t out of context at 100 MHz: WNS 0.473 ns, TNS 0, 1,593 LUTs, 1,552 FFs, 18 BRAM tiles, 2 DSPs | results/phase-4/gate.md | control FSM, command path and source timeouts are Phase 5; R5 latency grows about 11 cycles per queued event, so a burst of more than about 180 events right before a heartbeat would break 2,000 cycles; gyro and camera clocks are assumed in step (decision 37); Vivado run is out of context

2026-11-30 | 3 | Python model in `model/`: baseline, rate-growth and time-surface TTC detectors, fixed-point model of the TTC detector, sweep, comparison and cost scripts; TTC chosen (decisions 27 to 30) | results/phase-3/gate.md | S5 missed by every detector until Phase 6 lifts the rotation gate; one seed per config, 2.5 min of non-collision flight; lead times use an assumed braking distance; maps need a sweeper in Phase 4

2026-11-29 | 2 | event plugin pinned and patched; recorder, replay loader, viewer and checks; 24 recordings; yaw sines slowed and walls moved to 60 m; R3 set | results/phase-2/gate.md | event batches lost only after contact, in bursts up to 18 ms (longer than the camera timeout); rates from one seed per config
2026-11-29 | 1 | targets set for R1, R2, R5, R7, R8, R9; scene defined; top-level interfaces fixed; 45 scenario configs with a checker | results/phase-1/gate.md | R1 braking distance and R3 rate wait for Phases 5 and 2; X3 size and gyro signs unchecked until Phase 2
2026-11-29 | 0 | tools installed; smoke test, Gazebo and Vivado synthesis pass; inputs now `input wire logic` | results/phase-0/gate.md | Gazebo uses software rendering (llvmpipe) in WSLg
2026-11-29 | 0 | phase-0-setup branch, PC specs recorded, WSL clone created | results/phase-0/check_pc.txt | Artix-7 devices missing in Vivado; setup_sim.sh and ros-gz need sudo
