import os
import time
from dataclasses import replace
from pathlib import Path

import numpy as np
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge
from replay import (
    ACT_BRAKE,
    expected,
    expected_commands,
    mismatches,
    read_output,
    schedule,
    unpack_counters,
    write_stimulus,
)
from stream_model import cfg_word
from tbutil import make_rng

import cocotb
from model.dataset import dev_recordings, load_dev
from model.fixed_model import FixedConfig
from model.params import FRONT_END, TTC
from model.tests.synthetic import looming_square, make_inputs

CFG = FixedConfig.from_float(FRONT_END, TTC)
STIM_DIR = Path(os.environ["STIM_DIR"])
MAP_CLEAR_CYCLES = 128 * 128
DRAIN_CYCLES = 300_000
R5_MAX_CYCLES = 2000
R3_RECORDING = "s5_sine_box_v20_1531"


async def setup(dut):
    # mantis_top_tb makes its own 100 MHz clock.
    dut.cfg.value = cfg_word(CFG)
    dut.start.value = 0
    dut.run_id.value = 0
    dut.drain_cycles.value = DRAIN_CYCLES


async def replay(dut, inp, mode, run_id, rng, wait_for_clear=True, **pace):
    """Reset, play one stimulus file through mantis_top and read what came out."""
    kind, index, gaps = schedule(inp, mode, rng, **pace)
    stim = STIM_DIR / f"stim_{run_id}.bin"
    write_stimulus(stim, inp, kind, index, gaps)
    await FallingEdge(dut.clk)
    dut.rst.value = 1
    await ClockCycles(dut.clk, 2)
    await FallingEdge(dut.clk)
    dut.rst.value = 0
    # Both maps clear themselves after reset before taking the first item.
    if wait_for_clear:
        await ClockCycles(dut.clk, MAP_CLEAR_CYCLES + 100)
    await FallingEdge(dut.clk)
    dut.run_id.value = run_id
    dut.start.value = 1
    await FallingEdge(dut.clk)
    dut.start.value = 0
    await RisingEdge(dut.done)
    out = read_output(STIM_DIR / f"out_{run_id}.txt")
    stim.unlink()
    offered = int(np.sum(kind == 0))
    return out, offered


def compare(name, inp, out, offered):
    want = expected(inp, CFG)
    c = unpack_counters(out.counters)
    rows = {
        "kept": mismatches(out.kept, list(want.kept)),
        "tau": mismatches(out.tau, list(want.tau)),
        "looming": mismatches(out.looming, list(want.looming)),
        "decisions": mismatches(out.decisions, want.decisions),
    }
    counters_want = {"accepted": offered, "filtered": want.filtered, "dropped": 0,
                     "alarms": min(want.alarm_rises, 0xFFFF), "ticks": want.ticks}
    rows["counters"] = (1, int(c != counters_want))
    got_cmds = [cmd[:2] + cmd[3:] for cmd in out.commands]
    want_cmds = expected_commands(want.decisions)
    rows["commands"] = mismatches(got_cmds, want_cmds)
    rows["fault"] = (1, int(out.fault != 0))
    compared = sum(v[0] for v in rows.values())
    bad = sum(v[1] for v in rows.values())
    brake = [cmd[2] for cmd in out.commands if cmd[0] == ACT_BRAKE]
    line = (f"{name:32s} events {offered:8d} dropped {c['dropped']:6d} | kept {rows['kept'][0]:8d} "
            f"tau {rows['tau'][0]:8d} decisions {rows['decisions'][0]:5d} alarm ticks {want.alarm_ticks:4d} | "
            f"compared {compared:9d} mismatches {bad:d} | max latency {max(out.latency, default=0):5d} cycles"
            f" | brake {'-' if not brake else f'{brake[0]} cycles'}")
    detail = {k: v for k, v in rows.items() if v[1]}
    if c != counters_want:
        detail["counters got/want"] = (c, counters_want)
    if rows["commands"][1]:
        detail["commands got/want"] = (got_cmds, want_cmds)
    if out.fault:
        detail["fault"] = out.fault
    return compared, bad, c["dropped"], line, detail


@cocotb.test()
async def test_matches_fixed_model_on_all_dev_recordings(dut):
    rng = np.random.default_rng(make_rng(dut).getrandbits(32))
    await setup(dut)
    lines, total_compared, total_bad, total_dropped = [], 0, 0, 0
    recordings = dev_recordings()
    assert len(recordings) == 22
    only = os.environ.get("RECORDINGS")
    if only:
        # For quick local checks only; the gate run replays all 22.
        recordings = [p for p in recordings if p.name in only.split(",")]
        assert recordings, f"RECORDINGS={only} matches no dev recording"
    for run_id, path in enumerate(recordings):
        t0 = time.time()
        inp, _ = load_dev(path)
        out, offered = await replay(dut, inp, "compressed", run_id, rng)
        compared, bad, dropped, line, detail = compare(path.name, inp, out, offered)
        lines.append(line)
        dut._log.info("%s | %.0f s, %d cycles", line, time.time() - t0, out.cycles)
        if detail:
            dut._log.error("%s: %s", path.name, detail)
        total_compared += compared
        total_bad += bad
        total_dropped += dropped
    scope = "ALL" if len(recordings) == 22 else f"PARTIAL {len(recordings)}/22"
    summary = "\n".join(lines + [f"TOTAL ({scope}) recordings {len(recordings)} compared {total_compared} "
                                 f"mismatches {total_bad} dropped {total_dropped}"])
    print("\nBIT-EXACT SUMMARY\n" + summary, flush=True)
    assert total_bad == 0
    assert total_dropped == 0


@cocotb.test()
async def test_no_drops_at_p99_rate(dut):
    """R3: replay the busiest dev recording in real time; dropped stays 0."""
    rng = np.random.default_rng(make_rng(dut).getrandbits(32))
    await setup(dut)
    path = next(p for p in dev_recordings() if p.name == R3_RECORDING)
    inp, _ = load_dev(path)
    out, offered = await replay(dut, inp, "realtime", 100, rng)
    compared, bad, dropped, line, detail = compare(path.name + " (real time)", inp, out, offered)
    print("\nR3 REAL-TIME REPLAY\n" + line, flush=True)
    assert dropped == 0
    assert bad == 0, detail
    assert max(out.latency) <= R5_MAX_CYCLES


@cocotb.test()
async def test_dropped_equals_offered_minus_accepted(dut):
    """R4: release each batch's events back to back so the FIFO overflows."""
    rng = np.random.default_rng(make_rng(dut).getrandbits(32))
    await setup(dut)
    path = next(p for p in dev_recordings() if p.name == R3_RECORDING)
    inp, _ = load_dev(path)
    part = first_us(inp, 100_000)
    hb = part.hb_rel_us
    out, offered = await replay(dut, part, "burst", 101, rng)
    c = unpack_counters(out.counters)
    print(f"\nR4 BURST offered {offered} accepted {c['accepted']} dropped {c['dropped']}", flush=True)
    assert c["dropped"] > 0
    assert c["dropped"] == offered - c["accepted"]
    assert c["ticks"] == hb.size
    assert len(out.decisions) == hb.size


@cocotb.test()
async def test_counts_hold_when_streaming_starts_during_the_map_clear(dut):
    """The busiest recording's first 60 ms, in real time, starting right after
    reset while both maps are still clearing (16,384 cycles)."""
    rng = np.random.default_rng(make_rng(dut).getrandbits(32))
    await setup(dut)
    path = next(p for p in dev_recordings() if p.name == R3_RECORDING)
    inp, _ = load_dev(path)
    part = first_us(inp, 60_000)
    out, offered = await replay(dut, part, "realtime", 103, rng, wait_for_clear=False)
    c = unpack_counters(out.counters)
    print(f"\nSTART DURING CLEAR offered {offered} accepted {c['accepted']} dropped {c['dropped']} "
          f"decisions {len(out.decisions)}", flush=True)
    assert c["accepted"] + c["dropped"] == offered
    assert c["ticks"] == part.hb_rel_us.size
    assert len(out.decisions) == part.hb_rel_us.size


def first_us(inp, end_us):
    keep = inp.t_rel_us < end_us
    hb = inp.hb_rel_us < end_us
    g = ((inp.gyro_t_us.astype(np.int64) - inp.t0_us) % 2**32) < end_us
    return replace(inp, t_us=inp.t_us[keep], x=inp.x[keep], y=inp.y[keep], pol=inp.pol[keep],
                   hb_t_us=inp.hb_t_us[hb], gyro_t_us=inp.gyro_t_us[g], gyro_q4_12=inp.gyro_q4_12[g])


def r5_scene(rng: np.random.Generator, approaches: int = 2):
    """Looming approaches with a quiet gap after each, over isolated background
    events at the R3 rate. Background pixels sit on a 3-pixel lattice, so none
    is another's neighbour and the noise filter removes them: the load hits the
    FIFO and the filter while the corridor sees only the approaches."""
    t1, x1, y1 = looming_square(tau_s=0.8, start_half_px=4.0)
    # looming_square stamps a whole ring (up to 320 events) with one time, a
    # burst no camera makes; spread each ring over its 200 us step. With the
    # rings unspread, latency reached 3,251 cycles (results/phase-4/cocotb_mantis_top.txt).
    t1 = t1 + rng.integers(0, 200, t1.size)
    span = int(t1.max()) + 400_000
    t = np.concatenate([t1 + k * span for k in range(approaches)])
    x = np.tile(x1, approaches)
    y = np.tile(y1, approaches)
    duration = approaches * span
    n_bg = int(2.69e6 * duration / 1e6)
    lattice = np.arange(0, 128, 3)
    bt = rng.integers(0, duration, n_bg)
    bx = rng.choice(lattice, n_bg)
    by = rng.choice(lattice, n_bg)
    order = np.argsort(np.r_[t, bt], kind="stable")
    return make_inputs(np.r_[t, bt][order], np.r_[x, bx][order], np.r_[y, by][order],
                       duration_us=duration)


R5_REPLAYS = 3


@cocotb.test()
async def test_decision_latency_within_bound(dut):
    """R5: heartbeat to cmd_valid, at the R3 rate. The first replay raises and
    clears the alarm twice, and every decision is also timed to dec_valid as in
    Phase 4. The command latches at the first alarm (decision 38), so each
    replay gives one timed change to BRAKE; the later replays have one approach
    each over fresh background."""
    rng = np.random.default_rng(make_rng(dut).getrandbits(32))
    await setup(dut)
    brake_latency = []
    for k in range(R5_REPLAYS):
        inp = r5_scene(rng, approaches=2 if k == 0 else 1)
        out, offered = await replay(dut, inp, "realtime", 110 + k, rng)
        compared, bad, dropped, line, detail = compare(f"r5 synthetic {k} (real time)", inp, out, offered)
        alarm = np.array([(w >> 98) & 1 for w in out.decisions])
        rises = int(np.sum(alarm[1:] & ~alarm[:-1]))
        falls = int(np.sum(~alarm[1:].astype(bool) & alarm[:-1].astype(bool)))
        rate = offered / (inp.hb_rel_us[-1] / 1e6)
        brake = [cmd[2] for cmd in out.commands if cmd[0] == ACT_BRAKE]
        print(f"\nR5 LATENCY replay {k} events/s {rate:.3g} alarm rises {rises} clears {falls} "
              f"decisions {len(out.latency)} max heartbeat to dec_valid {max(out.latency)} cycles, "
              f"heartbeat to cmd_valid (BRAKE) {brake} cycles\n{line}", flush=True)
        if k == 0:
            assert rises >= 2 and falls >= 2
        assert len(brake) == 1, out.commands
        assert dropped == 0
        assert bad == 0, detail
        assert max(out.latency) <= R5_MAX_CYCLES
        brake_latency += brake
    print(f"\nR5 SUMMARY heartbeat to cmd_valid over {len(brake_latency)} command changes: "
          f"max {max(brake_latency)} cycles (bound {R5_MAX_CYCLES})", flush=True)
    assert max(brake_latency) <= R5_MAX_CYCLES
