# MANTIS

The goal of this project was to figure out how to speed up reaction times in autonomous systems. I had no clue what event cameras were before this, so I built an FPGA obstacle detector in SystemVerilog (Artix-7) that reads event camera data and tells a simulated drone to brake or dodge in Gazebo and Verilator.

I spent a lot of time getting the RTL core to match the Python fixed point model bit for bit. It had zero mismatches across all 22 dev recordings (89.1 million words) and runs at 100 megahertz using 1,593 LUTs and 1,552 flip flops.

Bottlenecks include bursty scenes since latency grows about 11 clock cycles per queued event, so more than around 180 events right before a tick blows past the 2,000 cycle budget. Simulation and synthesis only, never ran on a real FPGA or drone.
