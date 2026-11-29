import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge


@cocotb.test()
async def counts_only_when_enabled(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    dut.rst.value = 1
    dut.en.value = 0
    await FallingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.rst.value = 0

    dut.en.value = 1
    for _ in range(5):
        await FallingEdge(dut.clk)
    assert int(dut.count_q.value) == 5

    dut.en.value = 0
    for _ in range(3):
        await FallingEdge(dut.clk)
    assert int(dut.count_q.value) == 5
