"""Black-box, self-checking cocotb regression for the uart_tx port list.

Use your existing Makefile with the module name test_uart_tx (no .py).
    make COCOTB_TEST_MODULES=test_uart_tx      # cocotb 2.x
    make MODULE=test_uart_tx                   # cocotb 1.x

The test owns clk_i (10 ns period). No clock generator or DUT internals needed.
DATA_WIDTH is taken from data_i. Run each elaborated width separately.

Optional environment variables
    UART_TX_TICKS_PER_BIT=1  First eligible tick accepts and starts a frame.
                             N subsequent asserted ticks advance one bit.
                             Set N only if the port carries oversampling ticks.
    UART_TX_LATENCY=1        Tick sampled at edge k -> pin updated after k+1.
                             0 means the pin updates just after edge k itself.
    UART_TX_STRICT_READY=0   1 also enforces the ready equation when valid=0.
    UART_TX_SEED=0x5EED      Local random seed, independent of test order.
    UART_TX_RANDOM_FRAMES=256  Number of randomized frame attempts.
    UART_TX_ALL_PAIRS=0      1 adds all values 0..min(255, mask) to the pair
                             sweep. At width 8 this runs 65,536 transitions
                             per mode. Allow extra time and waveform space.

Example long run, using GNU Make with cocotb 2.x
    make COCOTB_TEST_MODULES=test_uart_tx UART_TX_ALL_PAIRS=1 UART_TX_RANDOM_FRAMES=4096

Timing contract
    An asserted tick counts once per rising clock edge, even on adjacent edges.
    Ready is checked before the edge. The pin is checked both before the edge
    and after sequential logic settles, including every cycle between ticks.
    Reset is sampled active low. It cancels pending offers and the output
    pipeline. The pin must be high after a reset edge. No asynchronous reset
    response or particular ready value during reset is required.
    Parity settings change only between transmissions. tx_en may fall during
    a frame and stays low through its end in disable tests. Valid and data
    remain stable through backpressure until acceptance or reset.
"""

import os
import random

import cocotb
from cocotb.triggers import ReadOnly, Timer


TICKS = int(os.getenv("UART_TX_TICKS_PER_BIT", "1"))
LATENCY = int(os.getenv("UART_TX_LATENCY", "1"))
STRICT_READY = int(os.getenv("UART_TX_STRICT_READY", "0"))
ALL_PAIRS = int(os.getenv("UART_TX_ALL_PAIRS", "0"))
SEED = int(os.getenv("UART_TX_SEED", "0x5EED"), 0)
RANDOM_FRAMES = int(os.getenv("UART_TX_RANDOM_FRAMES", "256"))
if TICKS < 1 or RANDOM_FRAMES < 1:
    raise ValueError("UART_TX_TICKS_PER_BIT and UART_TX_RANDOM_FRAMES must be positive")
if any(v not in (0, 1) for v in (LATENCY, STRICT_READY, ALL_PAIRS)):
    raise ValueError("UART_TX_LATENCY, UART_TX_STRICT_READY and UART_TX_ALL_PAIRS must be 0 or 1")

# (parity_en_i, parity_odd_i). Check both odd-select values with parity off.
OFF, OFF_ODD, EVEN, ODD = (0, 0), (0, 1), (1, 0), (1, 1)
MODES = (OFF, OFF_ODD, EVEN, ODD)
IDLE = (1, "IDLE")


def frame(word, width, mode):
    """Return one expected (level, field name) per UART bit, LSB first."""
    data = [(word >> i) & 1 for i in range(width)]
    bits = [(0, "START")]
    bits.extend((b, f"DATA[{i}]") for i, b in enumerate(data))
    if mode[0]:
        bits.append(((sum(data) + mode[1]) % 2, "PARITY"))
    bits.append((1, "STOP"))
    return bits


class TxBench:
    """One deterministic clock driver and an independent tick-based scoreboard."""

    def __init__(self, dut):
        self.dut = dut
        self.width = len(dut.data_i)
        self.mask = (1 << self.width) - 1
        self.alt = sum(1 << i for i in range(0, self.width, 2))
        self.mode = OFF
        self.cycle = self.accepted = self.completed = self.aborted = self.b2b = 0
        self.bits = []
        self.age = 0  # asserted ticks elapsed since the handshake
        self.pending = None
        self.visible = self.raw = IDLE
        self.case = "initial reset"
        dut._log.info(
            "width=%d ticks/bit=%d output delay=%d strict ready=%d seed=%#x",
            self.width, TICKS, LATENCY, STRICT_READY, SEED,
        )

    @property
    def duration(self):
        """Tick distance from acceptance to the end of STOP."""
        return (self.width + 2 + self.mode[0]) * TICKS

    @property
    def remaining(self):
        return len(self.bits) * TICKS - self.age

    def fail(self, reason):
        raise AssertionError(
            f"{self.case}, cycle {self.cycle}, frame #{self.accepted}: {reason}\n"
            f"  {self.inputs}, parity_en/odd={self.mode}, "
            f"ticks_left={self.remaining}, output_delay={LATENCY}"
        )

    def check_line(self, when):
        level, field = self.visible
        observed = str(self.dut.tx_bit_o.value)
        if observed != str(level):
            self.fail(f"tx_bit_o {when} edge = {observed}, expected {level} ({field})")

    def advance_model(self, tick, word, enabled, reset):
        if reset:
            self.aborted += int(bool(self.bits))
            self.bits = []
            self.age = 0
            self.pending = None
            self.raw = self.visible = IDLE
            return False

        # Determine legality from expected timing alone. A faulty ready signal
        # cannot move the reference model forward or silently stretch a frame.
        ending = bool(self.bits) and self.remaining == 1 and tick
        eligible = bool(enabled and tick and (not self.bits or ending))
        ready = str(self.dut.tx_ready_o.value)
        if ready not in ("0", "1"):
            self.fail(f"unresolved tx_ready_o={ready} before edge")
        if (word is not None or STRICT_READY) and int(ready) != int(eligible):
            self.fail(
                f"tx_ready_o before edge = {ready}, expected {int(eligible)} "
                f"while sending {self.raw[1]}"
            )
        take = word is not None and ready == "1"
        self.pending = None if take else word

        if ending:
            self.completed += 1
            self.age = 0
            self.bits = []
        elif self.bits and tick:
            self.age += 1

        if take:
            self.accepted += 1
            self.b2b += int(ending)
            self.bits = frame(word, self.width, self.mode)
            self.active_word = word
            self.active_mode = self.mode

        previous = self.raw
        if self.bits:
            level, field = self.bits[self.age // TICKS]
            self.raw = level, f"{field} of {self.active_word:#x}"
        else:
            self.raw = IDLE
        # The latency pipeline runs on *system clocks*, including tick=0.
        self.visible = previous if LATENCY else self.raw
        return take

    async def step(self, tick=0, word=None, *, en=1, reset=False, noise=0):
        """Drive one full system clock. word=None drives valid=0 and data=noise."""
        if not reset:
            if self.pending is not None and word != self.pending:
                raise AssertionError("Test source withdrew or changed a stalled offer")
            if self.bits and self.active_mode != self.mode:
                raise AssertionError("Test changed parity configuration in a frame")
        data = noise if word is None else word
        if not 0 <= data <= self.mask:
            raise ValueError(f"{data} does not fit data_i[{self.width - 1}:0]")
        self.cycle += 1
        self.inputs = (
            f"rst_n={int(not reset)} en={en} tick={tick} "
            f"valid={int(word is not None)} data={data:#x}"
        )
        d = self.dut
        d.clk_i.value = 0
        d.rst_ni.value = int(not reset)
        d.tx_en.value = en
        d.bclk_tick_i.value = tick
        d.valid_i.value = int(word is not None)
        d.data_i.value = data
        d.parity_en_i.value, d.parity_odd_i.value = self.mode
        await Timer(5, "ns")

        # No other clock driver runs. The inputs have settled for half a cycle.
        if not reset:
            self.check_line("before")
        taken = self.advance_model(tick, word, en, reset)
        d.clk_i.value = 1
        await ReadOnly()
        self.check_line("after")
        await Timer(5, "ns")  # leave ReadOnly before the next write
        return taken

    async def ticks(self, count, gap=1, **pins):
        """Issue count ticks, each separated from the last by gap system clocks."""
        for _ in range(count):
            for _ in range(gap - 1):
                await self.step(0, **pins)
            await self.step(1, **pins)

    async def finish(self, gap=2, en=1, noise=0):
        """Drain exactly the expected remaining ticks, then flush output latency."""
        await self.ticks(self.remaining, gap, en=en, noise=noise)
        await self.step(en=en, noise=noise)

    async def stream(self, words, gap):
        """Keep valid high. Replace a word only just after it was accepted."""
        start, chained = self.accepted, self.b2b
        for i, word in enumerate(words):
            await self.ticks(self.duration if i else 1, gap, word=word)
        await self.finish(gap)
        assert self.accepted - start == len(words)
        assert self.b2b - chained == len(words) - 1

    def done(self):
        assert not self.bits and self.pending is None
        assert self.visible == IDLE and self.raw == IDLE
        assert self.accepted == self.completed + self.aborted
        self.dut._log.info(
            "%d clocks checked, %d accepted, %d completed, %d aborted, %d back-to-back",
            self.cycle, self.accepted, self.completed, self.aborted, self.b2b,
        )


async def setup_tx(dut):
    tb = TxBench(dut)
    for tick in (0, 1, 0):
        await tb.step(tick, reset=True, en=0)
    return tb


@cocotb.test()
async def test_idle_and_invalid_bus_activity(dut):
    """No frames from invalid data, tick activity, enable changes or idle config writes."""
    tb = await setup_tx(dut)
    for tb.mode in MODES:
        tb.case = "idle, valid low"
        for i in range(2 * tb.duration + 16):
            await tb.step(int(i % 3 != 0), en=int(i % 7 != 0), noise=(i * 13) & tb.mask)
    assert tb.accepted == 0
    tb.done()


@cocotb.test()
async def test_disabled_then_wait_for_tick(dut):
    """Hold an offer through disabled ticks, enable without a tick, then accept once."""
    tb = await setup_tx(dut)
    tb.case = "disabled with valid held"
    await tb.ticks(2 * tb.duration, gap=2, en=0, word=tb.alt)
    for _ in range(127):
        await tb.step(word=tb.alt)
    await tb.step(1, tb.alt)
    await tb.finish(noise=tb.mask ^ tb.alt)
    await tb.ticks(tb.duration + 1, noise=tb.alt)
    assert tb.accepted == tb.completed == 1
    tb.done()


@cocotb.test()
async def test_isolated_frames_and_parity(dut):
    """Fixed-rate isolated frames, extreme words and mode changes while idle."""
    tb = await setup_tx(dut)
    words = (0, tb.mask, 1, 1 << (tb.width - 1), tb.alt, tb.mask ^ tb.alt, 0x96 & tb.mask)
    for word in words:
        for tb.mode in MODES:
            tb.case = f"isolated {word:#x}"
            await tb.step(1, word)
            await tb.finish(gap=5)
            await tb.ticks(2, gap=3)
    assert tb.completed == len(words) * len(MODES)
    tb.done()


@cocotb.test()
async def test_walking_ones_and_zeros(dut):
    """Expose reversed, skipped, stuck, duplicated or truncated data positions."""
    tb = await setup_tx(dut)
    for tb.mode in (OFF, EVEN, ODD):
        for i in range(tb.width):
            tb.case = f"walking bit {i}"
            await tb.stream([1 << i, tb.mask ^ (1 << i)], gap=3)
    tb.done()


@cocotb.test()
async def test_accepted_data_is_latched(dut):
    """Poison the bus immediately, every bit, and during parity with valid low."""
    tb = await setup_tx(dut)
    for tb.mode in MODES:
        for word in (0, tb.mask, tb.alt, 1):
            tb.case = f"changing invalid data after accepting {word:#x}"
            await tb.step(1, word)
            for i in range(tb.duration):
                await tb.step(noise=word ^ tb.mask)
                await tb.step(noise=word ^ (1 << (i % tb.width)))
                # Invert every data bit. Flip just one bit when entering parity
                # so the reduction XOR changes even for an even data width.
                parity_edge = (i + 1) == (tb.width + 1) * TICKS and tb.mode[0]
                await tb.step(1, noise=word ^ (1 if parity_edge else tb.mask))
            await tb.step(noise=word ^ 1)
    tb.done()


@cocotb.test()
async def test_tick_pauses_in_every_field(dut):
    """Freeze START, every data bit, PARITY and STOP with a second word waiting."""
    tb = await setup_tx(dut)
    for tb.mode in (OFF, EVEN, ODD):
        tb.case = "baud clock paused with valid held"
        await tb.step(1, tb.alt)
        for field in range(tb.width + 2 + tb.mode[0]):
            await tb.ticks(TICKS - 1, gap=2, word=tb.mask ^ tb.alt)
            for _ in range(257 if field == 0 else 31):
                await tb.step(word=tb.mask ^ tb.alt)
            await tb.step(1, tb.mask ^ tb.alt)
        await tb.finish()
    assert tb.b2b == 3 and tb.completed == 6
    tb.done()


@cocotb.test()
async def test_continuous_valid_maximum_rate(dut):
    """Every clock is a tick. Identical and complementary adjacent words must all send."""
    tb = await setup_tx(dut)
    words = [0, 0, tb.mask, tb.mask, tb.alt, tb.mask ^ tb.alt, 1, 0] * 8
    for tb.mode in MODES:
        tb.case = "continuous valid, consecutive ticks"
        await tb.stream(words, gap=1)
    tb.done()


@cocotb.test()
async def test_back_to_back_word_pairs(dut):
    """Cover every ordered pair in a directed alphabet, including self-transitions."""
    tb = await setup_tx(dut)
    msb = 1 << (tb.width - 1)
    values = {0, 1, tb.mask, tb.mask ^ 1, msb, msb - 1, tb.alt, tb.mask ^ tb.alt}
    if ALL_PAIRS:
        values.update(range(min(tb.mask, 255) + 1))
    alphabet = sorted(values)
    # A cyclic sequence covering each ordered pair exactly once. Repeating
    # the first value at the end tests the closing transition on the wire.
    words = []
    for i, current in enumerate(alphabet):
        words.append(current)
        for other in alphabet[i + 1:]:
            words.extend((current, other))
    words.append(alphabet[0])
    pairs = len(alphabet) ** 2
    assert len(words) - 1 == len(set(zip(words, words[1:]))) == pairs
    dut._log.info("Testing %d ordered pairs per mode", pairs)
    for tb.mode in MODES:
        tb.case = "back-to-back ordered pairs"
        await tb.stream(words, gap=1)
    assert tb.b2b == pairs * len(MODES)
    tb.done()


@cocotb.test()
async def test_valid_around_stop_boundary(dut):
    """Offer early, exactly at STOP completion, or one or more clocks late."""
    tb = await setup_tx(dut)
    gap = 4
    for tb.mode in MODES:
        end = tb.duration * gap
        for offset in (-TICKS * gap, -1, 0, 1, gap):
            tb.case = f"valid at STOP end {offset:+d} system clocks"
            old_count = tb.b2b
            await tb.step(1, 0)
            for cycle in range(1, end + (gap if offset > 0 else 0) + 1):
                offer = tb.mask if cycle >= end + offset else None
                await tb.step(int(cycle % gap == 0), offer)
            assert tb.b2b - old_count == int(offset <= 0)
            await tb.finish(gap)
    tb.done()


@cocotb.test()
async def test_disable_in_each_field(dut):
    """Finish the current frame. Reject a waiting word until enabled again."""
    tb = await setup_tx(dut)
    for tb.mode in (OFF, EVEN, ODD):
        for first in range(0, tb.duration, TICKS):
            # Drop enable between ticks, or on the tick that ends this field.
            for on_tick in (False, True):
                age = first + (TICKS - 1 if on_tick else 0)
                tb.case = f"disable after {age} ticks, on_tick={on_tick}"
                await tb.step(1, tb.alt)
                await tb.ticks(age, gap=2, word=tb.mask ^ tb.alt)
                if not on_tick:
                    await tb.step(en=0, word=tb.mask ^ tb.alt)
                await tb.ticks(tb.remaining + 3, en=0, word=tb.mask ^ tb.alt)
                if not on_tick:
                    await tb.step(word=tb.mask ^ tb.alt)
                await tb.step(1, tb.mask ^ tb.alt)
                await tb.finish()
    assert tb.b2b == 0
    tb.done()


@cocotb.test()
async def test_reset_in_each_field(dut):
    """A one-clock reset on or between ticks flushes a frame and any delayed bit."""
    tb = await setup_tx(dut)
    for tb.mode in (OFF, EVEN, ODD):
        for age in range(0, tb.duration, TICKS):
            for tick in (0, 1):
                tb.case = f"reset in field {age // TICKS}, reset tick={tick}"
                await tb.step(1, tb.mask ^ tb.alt)
                await tb.ticks(age, gap=2, word=tb.alt)
                await tb.step(word=tb.alt)  # let the interrupted bit reach the pin
                await tb.step(tick, tb.alt, reset=True)
                await tb.ticks(tb.duration + 1, noise=tb.mask)
                await tb.step(1, tb.alt)
                await tb.finish(gap=1)
    assert tb.aborted == tb.completed
    tb.done()


@cocotb.test()
async def test_reset_priority_and_immediate_restart(dut):
    """Reset beats a pending START or final STOP handshake. Restart on release."""
    tb = await setup_tx(dut)
    for tb.mode in MODES:
        for age in (0, tb.duration - 1):
            for en in (0, 1):
                tb.case = f"reset after {age} ticks, en={en}, no recovery gap"
                await tb.step(1, 0)
                await tb.ticks(age, word=tb.mask)
                await tb.step(1, tb.mask, reset=True, en=en)
                await tb.step(1, tb.mask)
                await tb.finish(gap=1)
    assert tb.aborted == tb.completed == 4 * len(MODES)
    tb.done()


@cocotb.test()
async def test_reset_during_disabled_frame(dut):
    """Reset overrides finish-on-disable. No stale bit or buffered word may resume."""
    tb = await setup_tx(dut)
    for tb.mode in MODES:
        tb.case = "reset during disabled frame"
        await tb.step(1, 0)
        await tb.ticks(TICKS, gap=3, en=0, word=tb.mask)
        for tick in (0, 1, 1, 0):
            await tb.step(tick, en=0, reset=True)
        await tb.ticks(tb.duration + 1, en=0)
        await tb.ticks(tb.duration + 1, en=1)
        await tb.step(1, tb.alt)
        await tb.finish()
    assert tb.completed == tb.aborted == len(MODES)
    tb.done()


@cocotb.test()
async def test_payload_sweep(dut):
    """All values through 10 bits, otherwise 1024 reproducible full-width samples."""
    tb = await setup_tx(dut)
    rng = random.Random(SEED ^ 0xDA7A)
    if tb.width <= 10:
        words = range(1 << tb.width)
        kind = "exhaustive"
    else:
        words = [rng.getrandbits(tb.width) for _ in range(1024)]
        kind = "sampled"
    dut._log.info("%s payload sweep: %d words x %d modes", kind, len(words), len(MODES))
    for tb.mode in MODES:
        tb.case = f"{kind} payload sweep"
        await tb.stream(words, gap=2)
    tb.done()


@cocotb.test()
async def test_randomized_traffic(dut):
    """Seeded bursts, arbitrary tick spacing, stalls, reset/disable and recovery."""
    tb = await setup_tx(dut)
    rng = random.Random(SEED)
    for trial in range(RANDOM_FRAMES):
        tb.case = f"seed={SEED:#x}, trial={trial}"
        if not tb.bits:
            tb.mode = rng.choice(MODES)
            for _ in range(rng.randrange(7)):
                await tb.step(rng.randrange(2), noise=rng.getrandbits(tb.width))
            await tb.step(1, rng.getrandbits(tb.width))

        # Each iteration processes one frame. A chained acceptance supplies
        # the next iteration's starting frame with no idle gap.
        action = rng.choice(("send", "chain", "chain", "disable", "reset"))
        point = rng.randrange(tb.duration)
        offer_at = rng.randrange(tb.duration)
        next_word = rng.getrandbits(tb.width)
        for age in range(tb.duration):
            offer = next_word if action == "chain" and age >= offer_at else None
            enabled = int(action != "disable" or age < point)
            for _ in range(rng.choice((0, 0, 1, 2, 3, 5, 11))):
                await tb.step(word=offer, en=enabled, noise=rng.getrandbits(tb.width))
            if action == "reset" and age == point:
                await tb.step(rng.randrange(2), reset=True, en=rng.randrange(2))
                break
            await tb.step(1, offer, en=enabled, noise=rng.getrandbits(tb.width))
        if not tb.bits:
            await tb.step(en=int(action != "disable"))
    await tb.finish()
    assert tb.completed + tb.aborted >= RANDOM_FRAMES
    tb.done()