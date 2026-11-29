# Phases

Each phase has a gate. Do not start the next one until you have checked it.

## Phase 0: Setup
**Build**
- Record the output of `scripts/check_pc.ps1` in `STATUS.md`: RAM, free disk, GPU, Vivado version.
- Install WSL2 with Ubuntu 24.04 (`wsl --install -d Ubuntu-24.04`).
- In WSL run `bash scripts/setup_sim.sh` for Verilator and cocotb.
- Install ROS 2 Jazzy from the official guide (https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html), then `ros-jazzy-ros-gz`.
- Create the `phase-0-setup` branch (repo is already initialized; never commit directly to `main`).

**Gate**
- [ ] `make -C tb/smoke` passes in WSL
- [ ] A Gazebo example world opens, and you note its real-time factor
- [ ] `fpga/synth.tcl` runs on the smoke module in Vivado

If Vivado asks for a licence or the part is missing, see AMD's current licensing page. Versions from 2026.1 need a free annual Basic licence.

## Phase 1: Specify
**Build:** replace TBDs that need no measurement; write scenario config files; define the camera pose, drone speed range and obstacle sizes; fix the interfaces.

**Gate**
- [ ] Every requirement has a test that will judge it
- [ ] Remaining TBDs name the phase that will set them
- [ ] You can explain the goal and non-goals in one minute

## Phase 2: Get events
**Build**
- Add https://github.com/Aachal-Sharma/gz_event_camera_plugin (Apache-2.0, keep its licence). Scaffold was checked against commit `2652ef3`; pin it.
- Record scenarios with events, gyro and ground truth; write a replay loader and an event viewer.
- The plugin publishes best-effort, so test for lost messages rather than assuming none.

**Gate**
- [ ] A video shows events over the camera view for approach and for pure rotation
- [ ] Replaying a recording gives identical data every time
- [ ] Mean, p99 and peak event rates are written down; R3 is set

**Fallback:** if the plugin cannot be made to work, convert rendered frames to events in Python.

## Phase 3: Python model
**Build:** baseline detector, then at least two candidates; floating point first, then fixed point; estimate memory and operations per event.

**Gate**
- [ ] Comparison table on dev scenarios, including the baseline
- [ ] Chosen algorithm recorded in `DECISIONS.md`
- [ ] Fixed-point model results reported against floating point

## Phase 4: RTL core
**Build:** package, FIFO, filter, pass-through `ego_comp`, region motion, detector, top. One module at a time, test with each.

**Gate**
- [ ] Lint clean; all tests pass
- [ ] RTL matches the fixed-point model exactly on all dev recordings
- [ ] Early Vivado run: timing and resources recorded

## Phase 5: Brake in closed loop
**Build:** control FSM (cruise and brake), bridge node, lockstep, scoring. Measure braking distance to set R1.

**Gate**
- [ ] Demo video: drone stops before a pole
- [ ] It stays stopped after events fade
- [ ] S1, S3, S7 results over repeated runs

This is the first complete demo.

## Phase 6: Rotation compensation
**Build:** model it first (yaw, then roll and pitch), then RTL with an enable bit.

**Gate**
- [ ] S4 and S5 results with compensation off and on, same seeds
- [ ] Added resources and latency reported
- [ ] A small or negative gain is reported as such

## Phase 7: Dodge
**Build:** side selection latched while still moving; dodge states; return to cruise only on a defined condition.

**Gate**
- [ ] Demo video: drone passes an obstacle on either side
- [ ] S2 results; both sides tested
- [ ] FSM transition tests and assertions pass

## Phase 8: Prove and publish
**Build:** freeze the design; run held-out scenarios once; final Vivado reports; rewrite one block (suggested: `control_fsm`) in VHDL under `vhdl/` and run the same tests with GHDL; README with diagram, video, results and limitations.

**Gate**
- [ ] Every requirement marked met or not met, with evidence
- [ ] A fresh clone reproduces the tests from written steps
- [ ] You can answer the questions in `docs/explain/` without help
