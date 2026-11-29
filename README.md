# MANTIS

An FPGA design that spots obstacles from an event camera and makes a simulated drone brake or dodge. Written in SystemVerilog for an Artix-7 (xc7a35t) and tested in closed loop with Gazebo.

Status: Phase 1 (specification) under review; no RTL yet. See `STATUS.md`. Goals and non-goals in one minute: the top of `docs/SPEC.md`.

Everything here runs in simulation or synthesis only. It has never run on an FPGA or a real drone.

## Tools

| Tool | Runs in |
|---|---|
| Vivado 2024.2 | Windows |
| Verilator 5.036, cocotb 2.1, ROS 2 Jazzy, Gazebo Harmonic | WSL2, Ubuntu 24.04 |

Work in a clone inside WSL (builds under `/mnt/c` are slow) and keep a second clone on Windows for Vivado. Move code between them through GitHub.

## Quick start

In WSL:

    bash scripts/setup_sim.sh
    source .venv/bin/activate
    make -C tb/smoke
    pytest

On Windows, from the repo root:

    vivado -mode batch -source fpga/synth.tcl -tclargs smoke_counter rtl/smoke/smoke_counter.sv

## Layout

    docs/      spec, architecture, verification plan, phases, decisions
    model/     Python reference model
    rtl/       SystemVerilog
    tb/        cocotb tests
    sim/       Gazebo worlds and the ROS 2 bridge
    fpga/      Vivado scripts and constraints
    vhdl/      one block rewritten in VHDL
    scripts/   setup and checks
    results/   evidence for every reported number, by phase
