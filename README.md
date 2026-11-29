# MANTIS

Event-driven collision detection and avoidance, written in SystemVerilog, targeting Artix-7, tested in closed loop with a simulated drone.

**Status:** scaffold only. See `STATUS.md`.
**Scope of claims:** simulated and synthesised. Never run on FPGA or flight hardware.

## How to work through it

1. Unzip, then run `scripts/check_pc.ps1` in PowerShell and keep the output. If Windows blocks the script, read it and paste its contents into PowerShell.
3. For each phase, paste:


4. Check the gate yourself (each one lists what to look at) before starting the next phase.
5. Read `docs/explain/phase-N.md` and answer its questions. This is what prepares you for interviews.

## Where things run

| Tool | Runs in |
|---|---|
| Vivado | Windows |
| Gazebo Harmonic, ROS 2 Jazzy, Verilator, cocotb | WSL2, Ubuntu 24.04 |

Use Git to move code between them: develop in a clone inside the WSL home folder (builds under `/mnt/c` are slow), and keep a second clone on Windows for Vivado.

## Layout

    STATUS.md      current phase and log
    docs/          SPEC, ARCHITECTURE, VERIFICATION, PHASES, DECISIONS, CONVENTIONS, explain/
    model/         Python reference model (the algorithm is settled here first)
    rtl/           SystemVerilog
    tb/            cocotb tests
    sim/           Gazebo worlds, ROS 2 bridge, recordings
    fpga/          Vivado scripts and constraints
    vhdl/          one standalone block in VHDL (Phase 8)
    scripts/       setup and checks
    results/       evidence for every reported number, by phase



