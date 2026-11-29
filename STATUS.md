# Status

**Current phase:** 0 (gate ready for review)

| Phase | Name | State | Gate approved |
|---|---|---|---|
| 0 | Setup | gate ready for review | |
| 1 | Specify | not started | |
| 2 | Get events | not started | |
| 3 | Python model | not started | |
| 4 | RTL core | not started | |
| 5 | Brake in closed loop | not started | |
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

## Log
(date, what changed, evidence, open problems)

2026-11-29 | 0 | tools installed; smoke test, Gazebo and Vivado synthesis pass; inputs now `input wire logic` | results/phase-0/gate.md | Gazebo uses software rendering (llvmpipe) in WSLg
2026-11-29 | 0 | phase-0-setup branch, PC specs recorded, WSL clone created | results/phase-0/check_pc.txt | Artix-7 devices missing in Vivado; setup_sim.sh and ros-gz need sudo
