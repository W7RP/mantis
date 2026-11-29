# Conventions

How code, history and documents are kept in this repo.

## Git

### Repository
- The remote is `origin` = `https://github.com/W7RP/mantis.git`. There are no pull requests: review and merging happen locally (see Gate review).
- The working clone lives in the WSL home folder. The Windows clone, used only for Vivado, is cloned from `origin` and updated with `git pull`. Code moves between them only through `origin`, never by copying files.
- The Windows clone never commits source. If Vivado work changes `fpga/`, make the change in the WSL clone, push, and pull it on Windows.
- `.gitattributes` keeps line endings stable across the two clones: `* text=auto eol=lf`, with `*.ps1` and `*.bat` as `eol=crlf`.
- `.gitignore` covers at least: `build/`, `.venv/`, `sim_build/`, `results.xml`, `__pycache__/`, `*.vcd`, `*.fst`, `.Xil/`, `vivado*.jou`, `vivado*.log`, `*.str`, and recordings under `sim/recordings/`.
- Never commit generated output, licences, tool installs or recordings. Large binaries (recordings, videos) live outside git; the repo keeps a manifest of them (see Evidence).

### Branches
- `main` always passes every test and lint. Nothing is committed directly to `main`.
- One branch per phase: `phase-N-short-name` (e.g. `phase-4-rtl-core`). Short-lived topic branches off it are fine: `phase-4/event-fifo`.
- Work between phases (tooling, docs, conventions) goes on a short `chore/short-name` branch that the user merges into `main` with `--no-ff`.
- A phase branch is merged into `main` only after the user has approved its gate. Merge with `--no-ff` so each phase stays visible in history, then tag the merge `phase-N`.
- Phase branches may be pushed to `origin` as a backup and for the Windows clone.
- Never force-push, never rewrite history that has been pushed, and never delete a tag.

### Gate review (instead of pull requests)
- When a phase's gate evidence is ready, write `results/phase-N/gate.md`: each gate item with a link to its evidence file, everything that failed or was skipped, and any change to an interface, test or pass criterion. Commit it on the phase branch.
- The user reviews `gate.md` and `git log main..phase-N-short-name`, then merges with `--no-ff`, tags `phase-N`, and pushes: `git push origin main phase-N`. Only the user merges into `main` and pushes it.

### Commits
- Small and self-contained: one module with its test, one doc change, one script fix. Each commit on a phase branch should build and lint.
- Messages follow [Conventional Commits 1.0](https://www.conventionalcommits.org/en/v1.0.0/): `type(scope): summary`.
  - Types: `feat`, `fix`, `test`, `docs`, `refactor`, `perf`, `build`, `chore`, `ci`, `style`, `revert`.
  - Scope: the module (`event_fifo`, `control_fsm`) or the area (`rtl`, `tb`, `model`, `sim`, `bridge`, `fpga`, `vhdl`, `scripts`). Omit it when nothing fits.
  - Summary: lower case, imperative, at most 72 characters for the whole line, no trailing full stop.
  - An interface change adds `!` after the scope and a `BREAKING CHANGE:` footer saying what changed.
  - Examples: `feat(event_fifo): drop and count events when full`, `test(noise_filter): cover pixels on all four edges`, `docs(decisions): record phase 3 algorithm choice`, `feat(rtl)!: widen event_t timestamp to 40 bits`.
- Body (when needed): why, not what. If the commit records a result, name the evidence file.
- A commit that changes an interface touches `docs/ARCHITECTURE.md`, `rtl/common/mantis_pkg.sv` and every affected test together.

## Code

### Comments
- Keep comments minimal. Code says what it does; comments say why, when that is not obvious.
- Comment: a non-obvious reason or constraint, units and Qm.n formats, wrap or saturate behaviour, lint waivers, and workarounds with a link to the cause.
- Do not write: comments that restate the code, file banners or author/date headers, change logs, section dividers, or commented-out code.
- Python docstrings only on public functions whose behaviour isn't clear from the name and type hints, one line where possible.
- A module's latency and throughput belong in the module table in `docs/ARCHITECTURE.md`, not in a header comment.

### General
- File name matches the module, entity or main class it holds. One module per file.
- Paths are relative to the repo root. No absolute or user-specific paths.
- Every random source takes an explicit seed, and the seed is logged with the result.
- Pin every tool and package version (`requirements.txt`, `setup_sim.sh`, the plugin commit). Record the versions in use in `STATUS.md` when they change.

### SystemVerilog (`rtl/`)
- One 100 MHz clock with a synchronous active-high reset.
- `always_ff` with non-blocking assignments; `always_comb` with blocking assignments.
- Streams use valid/ready. A transfer happens only when both are high.
- No `initial` blocks, delays or `real` types in synthesisable code.
- Fixed point is documented as Qm.n at every signal that uses it.
- `verilator --lint-only -Wall` passes. Any waiver has a comment saying why.
- Shared types live in `rtl/common/mantis_pkg.sv`.
- Files start with `` `default_nettype none `` and end with `` `default_nettype wire ``.
- Names: `snake_case` for modules, signals and instances; `UPPER_SNAKE` for parameters and localparams; typedefs end in `_t`, enums in `_e`. Register outputs end in `_q` and their next values in `_d`. Instances are `u_<module>`.
- Ports are ANSI-style, in this order: `clk`, `rst`, then one group per interface, inputs before outputs within a group. Inputs are `input wire logic` and outputs `output logic`: under `` `default_nettype none `` a bare `input logic` has no net type, which Vivado 2024.2 rejects (Synth 8-6735).
- Stream ports are named `<name>_valid`, `<name>_ready`, `<name>_data`. Data is held stable while valid is high and ready is low.
- State machines use an enum state, a single `always_ff` for `state_q`, and an `always_comb` for `state_d` and outputs. Use `unique case` with a `default`.
- Every `always_comb` assigns defaults at the top so nothing latches.
- Literals have explicit widths (`8'd1`, not `1`). No implicit truncation or extension: cast or slice on purpose.
- Reset every control register (valids, states, counters). A pure data register may skip reset, with a short comment saying why it is safe.
- A counter's declaration notes whether it wraps or saturates, and its width covers the worst case named in `SPEC.md`.
- Block RAM is inferred from coding style, not instantiated. No vendor primitives in `rtl/`.
- Assertions sit inside `` `ifndef SYNTHESIS `` and are named (`a_fifo_no_overflow: assert property ...`).

### VHDL (`vhdl/`)
- VHDL-2008, `ieee.numeric_std` only (never `std_logic_arith` or `std_logic_unsigned`).
- Same entity name, port names, widths and behaviour as the SystemVerilog block it mirrors, so the same cocotb tests run on both.
- Clocked processes use `rising_edge(clk)` with synchronous active-high reset.

### Python (`model/`, `tb/`, `sim/`)
- PEP 8, type hints on public functions, no work at import time.
- Fixed-point helpers live in one module and are used by both the model and the testbenches, so the bit-exact comparison uses one definition.
- pytest and cocotb test names describe the behaviour checked: `test_drops_and_counts_when_full`.
- Each RTL module has `tb/<module>/` with its own `Makefile` and `test_<module>.py`. Shared drivers and monitors live in `tb/common/`.
- Testbenches drive random valid gaps and ready back-pressure by default, with the seed taken from cocotb's `RANDOM_SEED` and printed.

### C++ (ROS 2 bridge, `sim/`)
- ROS 2 package layout with `ament_cmake`. Builds clean with `-Wall -Wextra`.
- The bridge never reads ground truth; only scoring code does.

### Tcl and XDC (`fpga/`)
- Tcl runs in batch mode from the repo root, takes its inputs as `-tclargs`, and writes only under `build/`.
- A constraint gets a short comment only when its reason isn't obvious. Constraints for the design live in `fpga/`; nothing is set from the Vivado GUI.
- Never waive a timing or DRC warning silently: list it in the phase's evidence with the reason.

### Shell and PowerShell (`scripts/`)
- Bash scripts use `#!/usr/bin/env bash` and `set -euo pipefail`.
- `check_pc.ps1` stays read-only.

## Project records

### Evidence
- Every reported number has an evidence file under `results/phase-N/`, named for what it shows (`smoke_test.txt`, `timing_mantis_top.rpt`).
- Each evidence file starts with the command, the git commit hash, the date and the tool versions, followed by the unedited output.
- Vivado reports are copied from `build/` into `results/` when they are evidence.
- Recordings and videos are listed in `results/manifest.md` with file name, SHA-256, scenario config, seed and plugin commit, so they can be regenerated or checked.

### STATUS.md
- Updated at the end of every working session, not only at the end of a phase.
- Log entries use: `YYYY-MM-DD | phase | what changed | evidence path | open problems`, newest first.
- Only the user fills the "Gate approved" column, with the date.

### DECISIONS.md
- Append-only. A decision is never edited; a new row says `supersedes #n`, and the old row gets `(superseded by #m)`.
- The Reason column names the evidence file when the decision came from a measurement.
- Setting a TBD from `SPEC.md` is a decision: record it here and update `SPEC.md` in the same commit.

### Scenarios
- Scenario configs live in `sim/scenarios/dev/` and `sim/scenarios/held-out/`. No tuning script, notebook or test loads `held-out/` before Phase 8.

### Other docs
- `ARCHITECTURE.md` and `mantis_pkg.sv` are changed together, or not at all.
- `docs/explain/phase-N.md` is written at the end of each phase.
