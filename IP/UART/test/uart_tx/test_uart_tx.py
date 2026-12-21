"""UART TX tests for cocotb 2.x and Python 3.10+. Run in UART/test/uart_tx.

    make
    make COCOTB_TEST_FILTER=test_back_to_back

Interface assumptions
* Active-high reset aborts the current frame and returns TX to idle.
* There is no FIFO ready port. For an isolated transfer the FIFO presents
  valid data until busy asserts, then it may immediately change the data.
* Busy covers START through the full STOP bit. With a queued word, START
  must begin on the edge ending STOP, with busy high and no idle cycle.
* After the observed START edge, count 13 or 16 subsequent tick pulses
  per bit. Configuration stays fixed throughout each frame.
"""

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge


MODES = (13, 16)
PARITIES = ("none", "even", "odd")


def expected_frame(word, width, parity):
    """Return (field, level) pairs in serial order, independent of the RTL."""
    data = [(word >> i) & 1 for i in range(width)]
    bits = [("START", 0)]
    bits.extend((f"D{i}", value) for i, value in enumerate(data))
    if parity != "none":
        # With the parity bit included, the total number of ones is even/odd.
        bits.append(("PARITY", (sum(data) + int(parity == "odd")) % 2))
    bits.append(("STOP", 1))
    return bits


class UartTxTB:
    def __init__(self, dut):
        self.dut = dut
        self.width = len(dut.f2tx_data_i)
        self.mask = (1 << self.width) - 1
        self.cycle = 0
        self.ticks = 0
        self.div = 4  # System clocks per one-cycle bclk_tick_i pulse.
        self.osr = 16
        self.parity = "none"

    @property
    def bit_cycles(self):
        return self.osr * self.div

    async def step(self, pause=False):
        """Drive before the rising edge, then sample the settled outputs."""
        tick = not pause and self.cycle % self.div == 0
        self.dut.bclk_tick_i.value = int(tick)
        await FallingEdge(self.dut.clk_i)
        self.cycle += 1
        self.ticks += int(tick)
        self.tx = int(self.dut.tx_bit_o.value)
        self.busy = int(self.dut.tx_busy_o.value)

    def check_idle(self):
        assert (self.tx, self.busy) == (1, 0), (
            f"Cycle {self.cycle}: expected idle, tx={self.tx}, busy={self.busy}"
        )

    async def idle(self, cycles):
        for _ in range(cycles):
            await self.step()
            self.check_idle()

    async def reset(self):
        d = self.dut
        d.rst_i.value = 1
        d.tx_en.value = 0
        d.f2tx_valid_i.value = 0
        d.f2tx_data_i.value = 0
        d.os_sl_i.value = 0
        d.parity_en_i.value = 0
        d.parity_odd_i.value = 0
        self.osr, self.parity = 16, "none"
        for _ in range(4):
            await self.step(pause=True)
            self.check_idle()
        d.rst_i.value = 0
        await self.idle(4)

    async def configure(self, osr, parity="none", *, enabled=True, phase=0):
        assert osr in MODES and parity in PARITIES
        self.check_idle()
        self.osr, self.parity = osr, parity
        d = self.dut
        d.os_sl_i.value = int(osr == 13)
        d.parity_en_i.value = int(parity != "none")
        d.parity_odd_i.value = int(parity == "odd")
        d.tx_en.value = int(enabled)
        d._log.info("%dx, parity=%s, clocks/tick=%d, phase=%d", osr, parity, self.div, phase)
        await self.idle(self.div + (phase - self.cycle) % self.div)

    async def wait_start(self, word, *, release_on_busy=False, change_bus=False):
        """A queued frame may have started on the previous STOP boundary."""
        accepted = False
        for _ in range(2 * self.bit_cycles + 1):
            if release_on_busy and self.busy and not accepted:
                accepted = True
                self.dut.f2tx_valid_i.value = 0
                if change_bus:
                    self.dut.f2tx_data_i.value = word ^ self.mask
            if not self.tx:
                assert self.busy, f"START with busy low at cycle {self.cycle}"
                return
            if accepted:
                assert self.busy, "Busy dropped before START"
            await self.step()
        raise AssertionError(f"No START for {word:#x} within two bit periods, busy={self.busy}")

    async def check_frame(self, word, *, pause_ticks=False, offer_at_stop=None):
        """Compare every clock, including clocks between oversampling ticks."""
        bits = expected_frame(word, self.width, self.parity)
        start = self.ticks
        total = len(bits) * self.osr
        # Pause partway through START, a data bit, and STOP. Each pause
        # exceeds one normal bit period, but must consume zero ticks.
        pauses = {self.osr // 2, self.osr + 2, total - 2} if pause_ticks else set()
        remaining = 0
        while self.ticks - start < total:
            elapsed = self.ticks - start
            index, offset = divmod(elapsed, self.osr)
            field, expected = bits[index]
            if offer_at_stop is not None and field == "STOP":
                # Present the next word at the start of STOP and keep it valid.
                self.dut.f2tx_data_i.value = offer_at_stop
                self.dut.f2tx_valid_i.value = 1
                offer_at_stop = None
            if self.tx != expected or not self.busy:
                raise AssertionError(
                    f"Cycle {self.cycle}, {self.osr}x, parity={self.parity}, "
                    f"word={word:#x}, {field} tick {offset}/{self.osr}: "
                    f"expected tx={expected}, busy=1, got tx={self.tx}, busy={self.busy}"
                )
            if elapsed in pauses:
                pauses.remove(elapsed)
                remaining = self.bit_cycles + self.div
            await self.step(pause=remaining > 0)
            remaining = max(0, remaining - 1)

    async def finish(self):
        # Allow a short return-to-idle latency. Catch retriggering or a stuck TX.
        for _ in range(self.bit_cycles):
            assert self.tx == 1, f"Unexpected START after final STOP at cycle {self.cycle}"
            if not self.busy:
                break
            await self.step()
        self.check_idle()
        await self.idle(self.bit_cycles + 1)

    async def send(self, *words, change_bus=False, pause_ticks=False, queue_at_stop=False):
        """Queue the next word at START or STOP and require a gapless burst."""
        assert words and all(0 <= word <= self.mask for word in words)
        self.check_idle()
        d = self.dut
        d.f2tx_data_i.value = words[0]
        d.f2tx_valid_i.value = 1
        await self.wait_start(words[0], release_on_busy=len(words) == 1, change_bus=change_bus)
        for i, word in enumerate(words):
            following = words[i + 1] if i + 1 < len(words) else None
            if following is None or queue_at_stop:
                d.f2tx_valid_i.value = 0
            else:
                d.f2tx_data_i.value = following
            await self.check_frame(
                word, pause_ticks=pause_ticks,
                offer_at_stop=following if queue_at_stop else None,
            )
            # check_frame returns on the tick that ends STOP. Waiting for
            # another edge here would hide a one-system-clock idle gap.
            if following is not None:
                assert (self.tx, self.busy) == (0, 1), (
                    f"Cycle {self.cycle}, {self.osr}x, parity={self.parity}, "
                    f"{word:#x} -> {following:#x}: expected START on STOP completion "
                    f"with tx_bit_o=0, tx_busy_o=1, got {self.tx}, {self.busy}"
                )
        await self.finish()


async def setup(dut):
    tb = UartTxTB(dut)
    tb.clock = Clock(dut.clk_i, 10, unit="ns")
    tb.clock.start(start_high=False)
    await tb.reset()
    return tb


@cocotb.test()
async def test_reset_and_idle(dut):
    tb = await setup(dut)
    for osr in MODES:
        await tb.configure(osr)
        for data in (tb.mask, 0, 0xA5 & tb.mask):
            dut.f2tx_data_i.value = data  # No valid, so no frame.
            await tb.idle(2 * tb.bit_cycles)


@cocotb.test()
async def test_tx_disabled(dut):
    tb = await setup(dut)
    for osr in MODES:
        await tb.configure(osr, enabled=False)
        dut.f2tx_data_i.value = tb.mask
        dut.f2tx_valid_i.value = 1
        await tb.idle((tb.width + 3) * tb.bit_cycles)
        dut.tx_en.value = 1
        await tb.send(tb.mask)  # Valid was already high when enabled.


@cocotb.test()
async def test_lsb_first(dut):
    tb = await setup(dut)
    for osr in MODES:
        await tb.configure(osr)
        for word in (0, tb.mask, 1, 1 << (tb.width - 1), 0x96 & tb.mask):
            await tb.send(word)


@cocotb.test()
async def test_parity(dut):
    tb = await setup(dut)
    for osr in MODES:
        for parity in ("even", "odd"):
            await tb.configure(osr, parity)
            for word in (0, 1, tb.mask, 0x35 & tb.mask):
                await tb.send(word)


@cocotb.test()
async def test_parity_disabled(dut):
    tb = await setup(dut)
    for osr in MODES:
        await tb.configure(osr, "none")
        dut.parity_odd_i.value = 1
        await tb.send(1)  # A spurious odd-parity bit here would be LOW.


@cocotb.test()
async def test_bit_timing(dut):
    """Alternating levels expose early and late shifts at bit boundaries."""
    tb = await setup(dut)
    alternating = sum(1 << i for i in range(0, tb.width, 2))
    for osr in MODES:
        for div in (3, 4, 7):
            tb.div = div
            for phase in range(div):
                await tb.configure(osr, phase=phase)
                await tb.send(alternating)


@cocotb.test()
async def test_paused_ticks(dut):
    tb = await setup(dut)
    for osr in MODES:
        await tb.configure(osr, "odd")
        await tb.send(0x55 & tb.mask, pause_ticks=True)


@cocotb.test()
async def test_fifo_data_latched(dut):
    """Invert the FIFO bus and withdraw valid as soon as busy is observed."""
    tb = await setup(dut)
    for osr in MODES:
        await tb.configure(osr, "even")
        await tb.send(0x93 & tb.mask, change_bus=True)


@cocotb.test()
async def test_fifo_stream(dut):
    """Continuous valid with distinct words and no idle cycles."""
    tb = await setup(dut)
    for osr in MODES:
        for parity in PARITIES:
            await tb.configure(osr, parity)
            await tb.send(tb.mask, 0, 0x53 & tb.mask, 0xAC & tb.mask)


@cocotb.test()
async def test_back_to_back(dut):
    """Check exact STOP-to-START timing with early and late FIFO arrivals."""
    tb = await setup(dut)
    for osr in MODES:
        for parity in PARITIES:
            for late in (False, True):
                await tb.configure(osr, parity)
                dut._log.info("Next FIFO word presented at %s", "STOP" if late else "START")
                await tb.send(0, tb.mask, 0, queue_at_stop=late)


@cocotb.test()
async def test_reset_mid_frame(dut):
    tb = await setup(dut)
    for osr in MODES:
        await tb.configure(osr, "odd")
        dut.f2tx_data_i.value = 0
        dut.f2tx_valid_i.value = 1
        await tb.wait_start(0, release_on_busy=True)
        for _ in range(tb.bit_cycles + tb.bit_cycles // 2):
            await tb.step()
        assert tb.busy and not tb.tx, "Expected to be sending D0 before reset"
        await tb.reset()
        await tb.configure(osr)
        await tb.idle((tb.width + 3) * tb.bit_cycles)
        await tb.send(tb.mask)


@cocotb.test()
async def test_random_frames(dut):
    """Reproducible payloads and configuration changes between frames."""
    tb = await setup(dut)
    rng = random.Random(0x5458)
    for _ in range(32):
        await tb.configure(rng.choice(MODES), rng.choice(PARITIES), phase=rng.randrange(tb.div))
        await tb.send(rng.getrandbits(tb.width))