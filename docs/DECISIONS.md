# Decisions

| # | Decision | Alternatives | Reason |
|---|---|---|---|
| 1 | SystemVerilog, with one standalone VHDL block | all VHDL | FPGA/ASIC aim; keeps VHDL visible |
| 2 | Target xc7a35t (Arty A7-35T), synthesis only | larger part | modest, common part; no hardware owned |
| 3 | Settle the algorithm in Python before RTL | design in RTL | cheaper to compare options |
| 4 | Rotation compensation before dodging | dodge first | dodging itself causes self-motion |
| 5 | Lockstep co-simulation with Verilator | real-time | keeps timing honest on a PC |
| 6 | Gazebo velocity control, no flight stack | PX4 or ArduPilot | keeps focus on the accelerator |
| 7 | Input ports are `input wire logic` | `input var logic`; drop `` `default_nettype none `` | Vivado 2024.2 rejects bare `input logic` under `default_nettype none` (Synth 8-6735, see results/phase-0/synth_smoke_counter.txt); `wire` keeps the implicit-net check and is the form both Verilator and Vivado accept; `var` would also enforce a single driver but is less common in tool examples |
