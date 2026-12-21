"""UART RX tests for cocotb 2.x. Run from UART/test/uart_rx.

    make
    make COCOTB_TEST_FILTER=test_bad_parity
    make UART_OS13_SELECT=1 UART_FIFO_POLICY=drop

UART_OS13_SELECT defaults to 0. Set UART_FIFO_POLICY to drop or hold to
enable the FIFO-full test. Otherwise that test is skipped.
"""

import os

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, Timer


OS13_SELECT = int(os.getenv("UART_OS13_SELECT", "1"))
FIFO_POLICY = os.getenv("UART_FIFO_POLICY", "hold")
TICK_DIV = 4  # One single-cycle bclk_tick_i pulse every four clk_i cycles.
MODES = (13, 16)


class UartRxTB:
    def __init__(self, dut):
        self.dut = dut
        self.width = len(dut.rx2f_data_o)
        self.mask = (1 << self.width) - 1
        self.cycle = 0
        self.clear_events()

    def clear_events(self):
        self.words = []
        self.pulses = {"parity_error_o": [], "framing_error_o": [], "overrun_o": []}
        self.busy_cycles = 0
        self.blocked = []

    async def start(self):
        d = self.dut
        d.rst_i.value = 1
        d.rx_en.value = 0
        d.rx_bit_i.value = 1
        d.bclk_tick_i.value = 0
        d.f2rx_ready_i.value = 1
        d.os_sl_i.value = OS13_SELECT
        d.parity_en_i.value = 0
        d.parity_odd_i.value = 0
        self.clock = Clock(d.clk_i, 10, unit="ns")
        self.clock.start()
        for _ in range(5):
            await FallingEdge(d.clk_i)
        d.rst_i.value = 0
        await self.drive(1, 8)
        self.check([])

    async def configure(self, osr, parity="none", *, enabled=True, phase=0):
        assert osr in MODES and parity in ("none", "even", "odd")
        self.bit_cycles = osr * TICK_DIV
        self.parity = parity
        d = self.dut
        d.os_sl_i.value = OS13_SELECT if osr == 13 else 1 - OS13_SELECT
        d.parity_en_i.value = int(parity != "none")
        d.parity_odd_i.value = int(parity == "odd")
        d.rx_en.value = int(enabled)
        d._log.info("%dx, parity=%s, enabled=%s, phase=%d", osr, parity, enabled, phase)
        await self.drive(1, self.bit_cycles + (phase - self.cycle) % TICK_DIV)
        self.check([])

    async def drive(self, level, cycles):
        """Enter and return on a falling edge. Keep ticks running even in idle."""
        d = self.dut
        d.rx_bit_i.value = level
        for _ in range(cycles):
            d.bclk_tick_i.value = int(self.cycle % TICK_DIV == 0)
            # Sample settled signals before the upcoming rising edge. This
            # records exactly what the FIFO will accept, including short pulses.
            await Timer(2, unit="ns")
            self.sample()
            await FallingEdge(d.clk_i)
            self.cycle += 1

    def sample(self):
        d = self.dut
        self.busy_cycles += int(d.rx_busy_o.value)
        for name, times in self.pulses.items():
            if int(getattr(d, name).value):
                if name != "overrun_o" and times:
                    assert times[-1] != self.cycle - 1, (
                        f"{name} lasted more than one clk_i cycle at {self.cycle}"
                    )
                times.append(self.cycle)
        if int(d.rx2f_valid_o.value):
            data = int(d.rx2f_data_o.value)
            if int(d.f2rx_ready_i.value):
                self.words.append(data)
            else:
                self.blocked.append((self.cycle, data))

    def check(self, expected, *, pe=0, fe=0, overrun=False):
        """Check the entire interval, including unwanted or duplicate writes."""
        context = f"cycle {self.cycle}, events={self.pulses}"
        assert self.words == expected, (
            f"FIFO expected {list(map(hex, expected))}, got {list(map(hex, self.words))}, {context}"
        )
        assert len(self.pulses["parity_error_o"]) == pe, f"Expected {pe} parity pulse(s), {context}"
        assert len(self.pulses["framing_error_o"]) == fe, f"Expected {fe} framing pulse(s), {context}"
        assert bool(self.pulses["overrun_o"]) == overrun, f"Expected overrun={overrun}, {context}"
        assert not int(self.dut.rx_busy_o.value), f"RX still busy at idle, {context}"
        self.clear_events()

    async def frame(self, word, *, bad_parity=False, bad_stop=False, noisy=False):
        """Drive one START, WIDTH data bits, optional parity, and one STOP."""
        assert 0 <= word <= self.mask
        assert not bad_parity or self.parity != "none"
        n = self.bit_cycles
        await self.drive(0, n)
        # A previous frame can finish its FIFO write during this START.
        before = len(self.words)
        busy_before = self.busy_cycles
        for i in range(self.width):
            bit = (word >> i) & 1
            if noisy:
                # Only the middle half carries the intended value. A receiver
                # sampling near either boundary should reconstruct a wrong word.
                await self.drive(1 - bit, n // 4)
                await self.drive(bit, n // 2)
                await self.drive(1 - bit, n // 4)
            else:
                await self.drive(bit, n)
        if int(self.dut.rx_en.value):
            assert self.busy_cycles > busy_before, "rx_busy_o never asserted during data"
        if self.parity != "none":
            parity_bit = (word.bit_count() & 1) ^ int(self.parity == "odd")
            await self.drive(parity_bit ^ int(bad_parity), n)
        # Allow one tick of quantization around the midpoint, including 13x.
        early = n // 2 - TICK_DIV
        await self.drive(int(not bad_stop), early)
        assert len(self.words) == before, f"FIFO accepted data before STOP validation at {self.cycle}"
        await self.drive(int(not bad_stop), n - early)

    async def idle(self, bits=2):
        await self.drive(1, bits * self.bit_cycles)


async def setup(dut):
    tb = UartRxTB(dut)
    await tb.start()
    return tb


@cocotb.test()
async def test_valid_frames(dut):
    """Cover both parity values, bit order, extreme values and all modes."""
    tb = await setup(dut)
    for osr in MODES:
        for parity in ("none", "even", "odd"):
            await tb.configure(osr, parity)
            for phase, word in enumerate((0, tb.mask, 1, tb.mask ^ 1, 0x96 & tb.mask)):
                await tb.drive(1, (phase - tb.cycle) % TICK_DIV)
                await tb.frame(word)
                await tb.idle()
                tb.check([word])


@cocotb.test()
async def test_back_to_back(dut):
    tb = await setup(dut)
    words = [x & tb.mask for x in (0x81, 0x32, 0x55, 0x00, 0xFE)]
    for osr in MODES:
        for parity in ("none", "even", "odd"):
            await tb.configure(osr, parity, phase=3)
            for word in words:
                await tb.frame(word)  # No extra idle time after STOP.
            await tb.idle()
            tb.check(words)


@cocotb.test()
async def test_false_start(dut):
    tb = await setup(dut)
    for osr in MODES:
        await tb.configure(osr)
        await tb.drive(0, tb.bit_cycles // 4)
        await tb.idle(tb.width + 3)  # Long enough to expose a phantom all-ones word.
        tb.check([])
        await tb.frame(1)
        await tb.idle()
        tb.check([1])


@cocotb.test()
async def test_mid_bit_sampling(dut):
    tb = await setup(dut)
    for osr in MODES:
        for phase in range(TICK_DIV):
            await tb.configure(osr, phase=phase)
            word = 0x53 & tb.mask
            await tb.frame(word, noisy=True)
            await tb.idle()
            tb.check([word])


@cocotb.test()
async def test_bad_parity(dut):
    tb = await setup(dut)
    for osr in MODES:
        for parity in ("even", "odd"):
            await tb.configure(osr, parity)
            for word in (0, 1):
                await tb.frame(word, bad_parity=True)
                await tb.idle()
                tb.check([], pe=1)
                await tb.frame(word)
                await tb.idle()
                tb.check([word])


@cocotb.test()
async def test_bad_stop(dut):
    tb = await setup(dut)
    for osr in MODES:
        for parity in ("none", "even", "odd"):
            await tb.configure(osr, parity)
            await tb.frame(tb.mask, bad_stop=True)
            await tb.idle()
            tb.check([], fe=1)
            await tb.frame(0)
            await tb.idle()
            tb.check([0])


@cocotb.test()
async def test_both_errors(dut):
    tb = await setup(dut)
    for osr in MODES:
        await tb.configure(osr, "odd")
        await tb.frame(1, bad_parity=True, bad_stop=True)
        await tb.idle()
        tb.check([], pe=1, fe=1)


@cocotb.test()
async def test_requires_falling_edge(dut):
    """A line already low when RX is enabled has no new START edge."""
    tb = await setup(dut)
    for osr in MODES:
        await tb.configure(osr, enabled=False)
        await tb.drive(0, tb.bit_cycles)
        dut.rx_en.value = 1
        await tb.drive(0, (tb.width + 3) * tb.bit_cycles)
        await tb.idle()
        assert tb.busy_cycles == 0, "Accepted a static low level as a START edge"
        tb.check([])
        await tb.frame(0)
        await tb.idle()
        tb.check([0])


@cocotb.test()
async def test_rx_disabled(dut):
    tb = await setup(dut)
    for osr in MODES:
        await tb.configure(osr, enabled=False)
        await tb.frame(tb.mask)
        await tb.frame(0, bad_stop=True)
        await tb.idle()
        assert tb.busy_cycles == 0, "Disabled RX became busy"
        tb.check([])
        await tb.configure(osr)
        await tb.frame(1)
        await tb.idle()
        tb.check([1])


@cocotb.test(skip=FIFO_POLICY == "unspecified")
async def test_fifo_full(dut):
    """Opt in to drop + overrun or ready/valid hold, according to the RTL."""
    assert FIFO_POLICY in ("drop", "hold")
    tb = await setup(dut)
    await tb.configure(16)
    dut.f2rx_ready_i.value = 0
    await tb.frame(tb.mask)
    await tb.idle()
    if FIFO_POLICY == "hold":
        assert tb.blocked, "Expected valid while waiting for ready"
        start = tb.blocked[0][0]
        assert tb.blocked == [(t, tb.mask) for t in range(start, tb.cycle)], (
            "Valid dropped or data changed before ready"
        )
    dut.f2rx_ready_i.value = 1
    await tb.idle()
    tb.check([] if FIFO_POLICY == "drop" else [tb.mask], overrun=FIFO_POLICY == "drop")
