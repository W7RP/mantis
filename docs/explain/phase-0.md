# Phase 0: Setup

## What was built
No design yet. The toolchain: Ubuntu 24.04 in WSL2 with Verilator 5.036 (built from source) and cocotb 2.1.0, ROS 2 Jazzy with Gazebo Harmonic through ros-gz, and Vivado 2024.2 on Windows with Artix-7 devices. A one-module counter proves each tool runs end to end.

## Why
Every later gate depends on these tools. Finding a broken install now costs minutes; finding it in Phase 4 costs a day.

## Main trade-off
Two clones of one repo, one in WSL for simulation and one on Windows for Vivado, kept in step only through GitHub. This avoids running Vivado on a Linux path through a network share, at the cost of a push before every Vivado run.

## What could break
- Verilator and Vivado disagree on the language. They already did: Verilator accepted a bare `input logic` under `` `default_nettype none ``, Vivado rejected it. Lint passing does not prove synthesis passes.
- Gazebo uses software rendering in WSLg, which may be too slow for the event camera plugin.
- The ROS and Gazebo apt packages are not pinned, so a later `apt upgrade` can change them under the project.

## Interview questions
1. Why does `` `default_nettype none `` make `input logic clk` an error in one tool and not another, and what does `wire` change?
2. What does an out-of-context synthesis run tell you about timing, and what does it leave out?
3. What does a real-time factor of 1.0 mean, and why would a lockstep co-simulation not need it?
