# Decisions

| # | Decision | Alternatives | Reason |
|---|---|---|---|
| 1 | SystemVerilog, with one standalone VHDL block | all VHDL | FPGA/ASIC aim; keeps VHDL visible |
| 2 | Target xc7a35t (Arty A7-35T), synthesis only | larger part | modest, common part; no hardware owned |
| 3 | Settle the algorithm in Python before RTL | design in RTL | cheaper to compare options |
| 4 | Rotation compensation before dodging | dodge first | dodging itself causes self-motion |
| 5 | Lockstep co-simulation with Verilator | real-time | keeps timing honest on a PC |
| 6 | Gazebo velocity control, no flight stack | PX4 or ArduPilot | keeps focus on the accelerator |
