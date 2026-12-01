# MANTIS

An FPGA design that spots obstacles from an event camera and makes a simulated drone brake or dodge. Written in SystemVerilog for an Artix-7 (xc7a35t) and tested in closed loop with Gazebo.

Status: Phase 4 (RTL core) under review: the detector in RTL, bit-exact with the Python model on the dev recordings; no command path yet. See `STATUS.md`. Goals and non-goals in one minute: the top of `docs/SPEC.md`.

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

RTL lint and tests (the `mantis_top` tests need the recordings and `source scripts/sim_env.sh`):

    scripts/lint.sh
    scripts/test_rtl.sh

Event recordings (Phase 2), in WSL:

    git submodule update --init
    bash scripts/build_event_plugin.sh
    source scripts/sim_env.sh
    python -m sim.record sim/scenarios/dev/s1_pole30_v20.toml --seed 1101
    python -m sim.event_viewer sim/recordings/s1_pole30_v20_1101 --out build/s1.mp4

`scripts/record_all.sh` records every dev and calibration run. Gazebo renders on the GPU through WSL's D3D12 driver; set `MANTIS_GPU=0` to use the CPU.

On Windows, from the repo root:

    vivado -mode batch -source fpga/synth.tcl -tclargs smoke_counter rtl/smoke/smoke_counter.sv
    vivado -mode batch -source fpga/synth.tcl -tclargs mantis_top fpga/mantis_top.f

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
