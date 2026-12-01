from cocotb.triggers import FallingEdge, ReadOnly
from tbutil import Sink, Source, make_rng, pack_gyro, run, start

import cocotb

IDLE = {"in_valid": 0, "in_data": 0, "out_ready": 0, "ego_comp_en": 0, "gyro_valid": 0, "gyro_data": 0}


class Gyro:
    def __init__(self, dut, rng):
        self.dut, self.rng = dut, rng

    def drive(self):
        self.dut.gyro_valid.value = int(self.rng.random() < 0.1)
        self.dut.gyro_data.value = pack_gyro(self.rng.getrandbits(32), *(self.rng.randint(-32768, 32767)
                                                                         for _ in range(3)))

    def observe(self):
        pass


async def pass_through(dut, rng, n=2000):
    words = [rng.getrandbits(51) for _ in range(n)]
    src = Source(dut.in_valid, dut.in_data, dut.in_ready, 0.7, rng)
    src.extend(words)
    sink = Sink(dut.out_valid, dut.out_data, dut.out_ready, 0.5, rng)
    await run(dut, [src, sink, Gyro(dut, rng)], 20 * n, until=lambda: len(sink.got) == n)
    assert sink.got == words


@cocotb.test()
async def test_passes_items_unchanged_with_compensation_off_and_on(dut):
    rng = make_rng(dut)
    await start(dut, IDLE)
    await pass_through(dut, rng)
    await FallingEdge(dut.clk)
    dut.ego_comp_en.value = 1
    await pass_through(dut, rng)


@cocotb.test()
async def test_reset_mid_stream_empties_the_register(dut):
    rng = make_rng(dut)
    await start(dut, IDLE)
    src = Source(dut.in_valid, dut.in_data, dut.in_ready, 1.0, rng)
    src.extend(range(1, 20))
    await run(dut, [src], 3)
    await FallingEdge(dut.clk)
    dut.rst.value = 1
    await FallingEdge(dut.clk)
    dut.rst.value = 0
    dut.in_valid.value = 0
    await ReadOnly()
    assert int(dut.out_valid.value) == 0
    await pass_through(dut, rng, n=200)
