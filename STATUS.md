# Status

**Current phase:** 0 (in progress)

| Phase | Name | State | Gate approved |
|---|---|---|---|
| 0 | Setup | in progress | |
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
- Vivado 2024.2 at `C:\Xilinx\Vivado\2024.2`; only Zynq-7000 devices installed, Artix-7 still to add

## Log
(date, what changed, evidence, open problems)

2026-11-29 | 0 | phase-0-setup branch, PC specs recorded, WSL clone created | results/phase-0/check_pc.txt | Artix-7 devices missing in Vivado; setup_sim.sh and ros-gz need sudo
