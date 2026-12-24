"""Black-box cocotb regression for the uart_rx ports in the supplied spec.

Use your existing Makefile with top uart_rx and test module test_uart_rx.
No hierarchy access, package import, receiver-state model, or TX DUT is needed.
DATA_WIDTH is inferred from rx_data_o. One START and one STOP are used.

Environment (all optional)
    UART_RX_OS_MAP=pkg      0 -> 13x, 1 -> 16x, matching uart_pkg.os_decode
                   spec     0 -> 16x, 1 -> 13x, matching the written requirement
    UART_RX_HALF_13=auto    allow 6 or 7, consistent within each test
                    6|7     require one particular rounding convention
    UART_RX_SEED=0x5EED     base seed for reproducible random stimuli
    UART_RX_RANDOM=128      random frames (positive integer)
    UART_RX_EXHAUSTIVE=1    sweep every value at widths <= 8 (0 for a quick run)
    UART_RX_CHECK_PARITY_STAGE=0
        Set to 1 if parity_error_o must be externally visible starting on
        the parity sample itself. Otherwise check the flag at valid_o, plus
        low throughout parity-disabled operation. Data outside valid_o and
        flags outside their specified intervals are deliberately don't-care.

Timing contract
    C0 is the first clk_i rising edge with the new raw RX level. With two
    flops, synchronous logic can use that value on C2. When os_tick_i is
    already running we allow counting C2 itself or beginning after C2.
    Each test requires a consistent convention per oversampling rate.
    In directed timing tests, the first tick is C3 or later, so neither
    the synchronizer nor the coincident-edge convention adds a tick.
    Tick 1 is the first counted enable. The STOP sample occurs on tick
    (1 + width + parity_enable) * OSR + half, where half is 8 at 16x.
    If STOP is sampled at rising edge C, check valid_o=1, rx_data_o and
    both error flags in ReadOnly after that SAME edge, once the registered
    outputs have updated. At C+1 valid_o must be 0 even if os_tick_i is 0.
    Reset or disable on C suppresses the report and clears all outputs.
    Reset is checked at rising edges. No asynchronous reset response time
    is assumed. The digital tests cannot prove metastability immunity.
"""

import os
import random
from collections import deque
from itertools import accumulate, product

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge, Timer


OS_MAP = os.getenv("UART_RX_OS_MAP", "pkg").lower()
HALF_13 = os.getenv("UART_RX_HALF_13", "auto").lower()
SEED = int(os.getenv("UART_RX_SEED", "0x5EED"), 0)
RANDOM_COUNT = int(os.getenv("UART_RX_RANDOM", "128"))
EXHAUSTIVE = os.getenv("UART_RX_EXHAUSTIVE", "1")
CHECK_PARITY_STAGE = os.getenv("UART_RX_CHECK_PARITY_STAGE", "0")
if OS_MAP not in ("pkg", "spec") or HALF_13 not in ("auto", "6", "7"):
    raise ValueError("Use UART_RX_OS_MAP=pkg|spec and UART_RX_HALF_13=auto|6|7")
if RANDOM_COUNT < 1 or EXHAUSTIVE not in ("0", "1") or CHECK_PARITY_STAGE not in ("0", "1"):
    raise ValueError("UART_RX_RANDOM must be positive and boolean options must be 0 or 1")

OS_PIN = {13: 0, 16: 1} if OS_MAP == "pkg" else {13: 1, 16: 0}
RATES = (16, 13)
# The fourth mode makes sure the odd selector has no effect when disabled.
MODES = {"N": (0, 0), "E": (1, 0), "O": (1, 1), "N1": (0, 1)}


def bits_lsb(word, width):
    return [(word >> i) & 1 for i in range(width)]


def parity_bit(word, odd):
    return (bin(word).count("1") & 1) ^ odd


class RxBench:
    """Drive transmitter waveforms and check reports on every system clock."""

    def __init__(self, dut):
        self.dut = dut
        self.width = len(dut.rx_data_o)
        self.mask = (1 << self.width) - 1
        self.alt = sum(1 << i for i in range(0, self.width, 2))
        self.cycle = self.frames = self.reports = 0
        self.last_report = None
        self.case = "initial reset"
        self.where = ""
        self.recent = deque(maxlen=10)
        halves_13 = (6, 7) if HALF_13 == "auto" else (int(HALF_13),)
        # (midpoint tick, number of initial system clocks before counting)
        self.timing = {16: set(product((8,), (2, 3))),
                       13: set(product(halves_13, (2, 3)))}
        self.configure(16, "N")

    def configure(self, rate, mode):
        # Configuration is driven with the next input, only between frames.
        self.n, self.mode = rate, mode
        self.pen, self.odd = MODES[mode]
        self.stop = (1 + self.width + self.pen) * rate  # ticks before STOP
        self.length = self.stop + rate

    @property
    def half(self):
        options = {half for half, _ in self.timing[self.n]}
        assert len(options) == 1, "Use a clean anchored frame before midpoint probes"
        return next(iter(options))

    def drive(self, rx, tick, en, rst_n):
        d = self.dut
        d.rst_ni.value = rst_n
        d.rx_en.value = en
        d.os_tick_i.value = tick
        d.os_i.value = OS_PIN[self.n]
        d.parity_en_i.value = self.pen
        d.parity_odd_i.value = self.odd
        d.rx_bit_i.value = rx

    @classmethod
    async def start(cls, dut):
        tb = cls(dut)
        dut._log.info(
            "RX width=%d, os_i=%s (%s), half_13=%s, seed=%#x, valid_o at STOP edge",
            tb.width, OS_PIN, OS_MAP, HALF_13, SEED,
        )
        tb.drive(1, 0, 0, 0)
        cocotb.start_soon(Clock(dut.clk_i, 10, "ns").start(start_high=False))
        await tb.hold(1, 4, tick=0, en=0, rst_n=0)
        await tb.arm()
        return tb

    def fail(self, why):
        outputs = ", ".join(
            f"{name}={getattr(self.dut, name).value}"
            for name in ("valid_o", "rx_data_o", "parity_error_o", "framing_error_o")
        )
        raise AssertionError(
            f"{self.case} | cycle={self.cycle}, frame={self.frames}, reports={self.reports}, "
            f"width={self.width}, parity_en/odd={self.pen}/{self.odd}, "
            f"{self.n}x (os_i={OS_PIN[self.n]}, {OS_MAP}), "
            f"seed={SEED:#x}\n{self.where}\n{why}\n"
            f"observed after rising edge: {outputs}\n"
            f"previous report (cycle, data, PE, FE): {self.last_report}\n"
            f"recent (cycle, rst_n, en, tick, rx): {list(self.recent)}"
        )

    def read(self, name):
        value = getattr(self.dut, name).value
        if not getattr(value, "is_resolvable", True):
            self.fail(f"{name} contains X/Z: {value}")
        try:
            return int(value)
        except (ValueError, TypeError, OverflowError):
            self.fail(f"{name} contains X/Z or cannot be read: {value}")

    def check(self, name, expected):
        actual = self.read(name)
        if actual != expected:
            self.fail(f"{name}={actual:#x}, expected {expected:#x}")

    async def step(self, rx, tick=1, *, en=1, rst_n=1, due=None, phase=0, parity_now=None):
        """One observed clock. A report is forbidden unless due is supplied."""
        d = self.dut
        await FallingEdge(d.clk_i)
        if phase:
            # Vary RX setup time without putting a transition on a clock edge.
            await Timer(phase, "ns")
        self.drive(rx, tick, en, rst_n)
        await RisingEdge(d.clk_i)
        await ReadOnly()
        self.cycle += 1
        self.recent.append((self.cycle, rst_n, en, tick, rx))
        if not (rst_n and en):
            for name in ("valid_o", "rx_data_o", "parity_error_o", "framing_error_o"):
                self.check(name, 0)
            return False
        if not self.pen:
            self.check("parity_error_o", 0)
        elif parity_now is not None:
            self.check("parity_error_o", parity_now)
        valid = self.read("valid_o")
        if not valid:
            return False
        if self.last_report is not None and self.last_report[0] == self.cycle - 1:
            self.fail("valid_o stayed HIGH for a second system clock")
        if not tick:
            self.fail("valid_o asserted with os_tick_i=0, outside a STOP sample")
        if due is None:
            self.fail("Unexpected valid_o=1 outside the allowed STOP sample")
        data, pe, fe = due
        self.check("rx_data_o", data)
        self.check("parity_error_o", int(pe))
        self.check("framing_error_o", int(fe))
        self.reports += 1
        self.last_report = (self.cycle, data, int(pe), int(fe))
        return True

    async def hold(self, rx, cycles, tick=1, *, en=1, rst_n=1):
        self.where = f"holding RX={rx} for {cycles} clocks, no report expected"
        for _ in range(cycles):
            await self.step(rx, tick, en=en, rst_n=rst_n)

    async def arm(self):
        await self.hold(1, 6, tick=0)
        await self.hold(1, 2)

    async def drain(self):
        # A spurious queued reception must have enough time to complete.
        await self.hold(1, self.length + self.n + 5)

    def waveform(self, data, pe=False, fe=False):
        """Return the UART wire level for each enable, with intentional errors."""
        assert 0 <= data <= self.mask and (not pe or self.pen)
        symbols = [0] + bits_lsb(data, self.width)
        if self.pen:
            symbols.append(parity_bit(data, self.odd) ^ int(pe))
        symbols.append(1 ^ int(fe))
        return [level for level in symbols for _ in range(self.n)]

    async def frame(self, data, *, pe=False, fe=False, gap=1, phase=0):
        """Ordinary or corrupted frame. gap is clocks/tick or a function of tick k."""
        await self.play(self.waveform(data, pe, fe), (data, pe, fe), gap=gap, phase=phase)

    async def anchor(self, rate, mode):
        """Supply a known frame with a fully synchronized START before tick 1."""
        self.configure(rate, mode)
        await self.arm()
        await self.frame(self.alt, gap=lambda k: 5 if k == 1 else 1)

    async def play(self, wave, expected, *, gap=1, phase=0, pulse=None, tail=0):
        """Score one frame from the TX schedule alone, with bounded deadlines.

        wave[k-1] is driven for gap(k) clocks, the last of which has tick=1.
        pulse=(k,lead) inverts just one raw clock, lead clocks before tick k.
        tail moves each wire transition after START this many clocks later.
        expected=None means no transaction is allowed anywhere in the wave.
        """
        assert len(wave) == self.length and 0 <= phase < 5
        gaps = [gap(k) for k in range(1, self.length + 1)] if callable(gap) else [gap] * self.length
        assert min(gaps) >= 1
        assert 0 <= tail < min(gaps[1:])
        if pulse is not None:
            assert 0 <= pulse[1] < gaps[pulse[0] - 1]
        self.frames += 1
        # Tick positions relative to first raw low, expressed in 1-based clocks.
        # Only the first three enables could possibly occur by C2.
        tick_clocks = list(accumulate(gaps))
        first = tick_clocks[:3]
        sample_ticks = {
            (h, limit): self.stop + h + sum(c <= limit for c in first)
            for h, limit in self.timing[self.n]
        }
        # k is one-based. The report is visible after the edge carrying
        # STOP tick k. ReadOnly in step() already waits for register updates.
        stops = set(sample_ticks.values())
        last = max(stops)
        assert last <= self.length
        deadlines = sorted(self.cycle + tick_clocks[k - 1] for k in stops)
        seen = False
        info = (f"expected={expected}, STOP ticks={sorted(stops)}, "
                f"valid_o cycles={deadlines}, phase={phase}ns")
        stage = None
        if (CHECK_PARITY_STAGE == "1" and self.pen and expected is not None
                and len(stops) == 1):
            stage = next(iter(stops)) - self.n

        for k, (rx, clocks) in enumerate(zip(wave, gaps), 1):
            self.where = f"tick={k}/{self.length}, {info}"
            for lead in range(clocks - 1, -1, -1):
                raw = wave[k - 2] if k > 1 and lead >= clocks - tail else rx
                tick = int(lead == 0)
                due = expected if tick and k in stops and not seen else None
                parity_now = expected[1] if tick and k == stage else None
                if await self.step(raw ^ int(pulse == (k, lead)), tick=tick,
                                   due=due, phase=phase, parity_now=parity_now):
                    seen = True
                    # Preserve the same sampling convention across frames.
                    self.timing[self.n] = {
                        p for p, sample in sample_ticks.items() if sample == k
                    }
                if tick and k == last and expected is not None and not seen:
                    self.fail("Missing valid_o on the STOP sampling edge")
        if tail:
            await self.hold(wave[-1], tail, tick=0)

    async def prefix(self, wave, count, *, final_report=None):
        """Drive count enables. Only the final tick may have a requested report."""
        assert 1 <= count <= len(wave) or (count == 0 and final_report is None)
        for k in range(count):
            self.where = f"before prefix tick {k + 1}/{count}, no report expected"
            for _ in range(3):
                await self.step(wave[k], tick=0)
            due = final_report if k + 1 == count else None
            self.where = f"prefix tick {k + 1}/{count}, expected={due}"
            seen = await self.step(wave[k], tick=1, due=due)
            if due is not None and not seen:
                self.fail("Missing valid_o on the STOP sampling edge")


@cocotb.test()
async def test_reset_idle_and_low_on_release(dut):
    """High during reset cannot qualify a falling edge on release."""
    tb = await RxBench.start(dut)
    for n in RATES:
        tb.configure(n, "O")
        for during_reset in (0, 1):
            tb.case = f"reset RX={during_reset}, release with RX=0"
            await tb.hold(during_reset, 8, rst_n=0)
            await tb.hold(0, 2 * tb.length)
            await tb.arm()
            await tb.drain()
            await tb.frame(tb.mask, gap=2)
            await tb.drain()


@cocotb.test()
async def test_disable_ignores_traffic_and_requires_new_high(dut):
    """Ignore complete frames, stale highs and a LOW already present at enable."""
    tb = await RxBench.start(dut)
    for n in RATES:
        tb.configure(n, "E")
        tb.case = "disable after nonzero data and both errors"
        await tb.frame(tb.alt, pe=True, fe=True)
        for rx in tb.waveform(tb.mask) + tb.waveform(tb.alt, pe=True, fe=True):
            await tb.step(rx, en=0)
        for disabled_level in (1, 0):
            tb.case = f"RX={disabled_level} while disabled, LOW at enable"
            await tb.hold(disabled_level, 8, tick=0, en=0)
            await tb.hold(0, 2 * tb.length)
            await tb.arm()
            await tb.frame(tb.mask ^ tb.alt)
            await tb.drain()


@cocotb.test()
async def test_one_high_clock_rearms_without_ticks(dut):
    """The synchronizer must see a one-clock HIGH even between enables."""
    tb = await RxBench.start(dut)
    for n in RATES:
        tb.configure(n, "N")
        for cause in ("reset", "disable", "framing"):
            tb.case = f"single HIGH clock after {cause}, no tick during HIGH"
            if cause == "framing":
                await tb.frame(0, fe=True)
            else:
                await tb.hold(0, 6, en=int(cause != "disable"), rst_n=int(cause != "reset"))
            await tb.hold(0, tb.length + 2)
            await tb.step(1, tick=0)
            await tb.frame(tb.alt, gap=lambda k: 6 if k == 1 else 1)
            await tb.drain()


@cocotb.test()
async def test_data_patterns_and_bit_order(dut):
    """Walking 1/0, rail values, alternating data and asymmetric patterns."""
    tb = await RxBench.start(dut)
    words = [0, tb.mask, tb.alt, tb.mask ^ tb.alt, 0x96 & tb.mask, 0xD3 & tb.mask]
    for i in range(tb.width):
        words.extend((1 << i, tb.mask ^ (1 << i)))
    for n in RATES:
        for mode in MODES:
            tb.configure(n, mode)
            for data in dict.fromkeys(words):
                tb.case = f"pattern {data:#x}, LSB first"
                await tb.frame(data, gap=lambda k: 4 if k == 1 else 1)
            await tb.drain()


@cocotb.test()
async def test_error_matrix_and_clean_successors(dut):
    """Exercise all legal parity/framing combinations, then demand clean flags."""
    tb = await RxBench.start(dut)
    for n in RATES:
        for mode in MODES:
            tb.configure(n, mode)
            for data in (0, 1, tb.mask, tb.alt):
                for pe in range(tb.pen + 1):
                    for fe in (0, 1):
                        tb.case = f"error matrix word={data:#x} parity={pe} framing={fe}"
                        await tb.frame(data, pe=pe, fe=fe, gap=lambda k: 5 if k == 1 else 1)
                        if fe:
                            # No new START is legal until a HIGH has been observed.
                            await tb.hold(0, 2 * n)
                            await tb.hold(1, 4)
                        tb.case += " -> clean successor"
                        await tb.frame(tb.mask ^ data)
            await tb.drain()


@cocotb.test()
async def test_continuous_break_is_one_report(dut):
    """A sustained LOW is one bad frame, even when held for many more frames."""
    tb = await RxBench.start(dut)
    for n in RATES:
        for mode in MODES:
            tb.configure(n, mode)
            tb.case = "break from idle, uninterrupted LOW"
            # All-zero data and a physically LOW parity bit violate odd parity.
            await tb.frame(0, pe=tb.pen and tb.odd, fe=True)
            tb.case = "break held LOW after first framing error, no repeat allowed"
            await tb.hold(0, 5 * tb.length + 3)
            tb.case = "HIGH after break, no extra report allowed"
            await tb.hold(1, 4)
            tb.case = "first clean frame after break, both flags must clear"
            await tb.frame(tb.mask)
            await tb.drain()


@cocotb.test()
async def test_back_to_back_at_max_tick_rate(dut):
    """Tick every system clock. The STOP bit can be the only HIGH in a frame."""
    tb = await RxBench.start(dut)
    for n in RATES:
        for mode in MODES:
            tb.configure(n, mode)
            for i in range(32):
                data = (0, 0, tb.mask, tb.alt, 1, tb.mask ^ tb.alt, 0, tb.mask)[i % 8]
                pe = bool(tb.pen and i % 5 == 3)
                tb.case = f"continuous stream index={i}, word={data:#x}, PE={int(pe)}"
                if tb.pen and i % 5 == 4:
                    tb.case += " (first clean frame after parity error)"
                await tb.frame(data, pe=pe)
            await tb.drain()


@cocotb.test()
async def test_configuration_changes_on_frame_boundaries(dut):
    """Switch oversampling, parity polarity and parity enable with no idle bit."""
    tb = await RxBench.start(dut)
    sequence = [(13, "E"), (16, "N1"), (13, "O"), (16, "E"),
                (16, "O"), (13, "N"), (16, "N1"), (13, "E")]
    for i, (n, mode) in enumerate(sequence * 4):
        tb.case = f"configuration boundary index={i} -> {n}x {mode}"
        tb.configure(n, mode)
        await tb.frame((0x39 + 0x57 * i) & tb.mask, pe=bool(tb.pen and i % 3 == 0),
                       gap=lambda k: 4 if k == 1 else 1)
    await tb.drain()


@cocotb.test(skip=EXHAUSTIVE == "0")
async def test_payload_sweep(dut):
    """Exhaustive through 8 bits. For wider buses slide a byte across the word."""
    tb = await RxBench.start(dut)
    for n in RATES:
        for mode in ("N", "E", "O"):
            tb.configure(n, mode)
            for i in range(1 << min(tb.width, 8)):
                shift = i % max(1, tb.width - 7)
                data = (i << shift) & tb.mask
                tb.case = f"payload sweep index={i}, word={data:#x}"
                await tb.frame(data)
            await tb.drain()
    dut._log.info("Payload sweep checked %d reports", tb.reports)



@cocotb.test()
async def test_false_start_threshold_and_immediate_retry(dut):
    """Reject every shorter LOW, including one ending just before the sample."""
    tb = await RxBench.start(dut)
    for n in RATES:
        tb.case = "establish exact START/STOP phase"
        await tb.anchor(n, "O")
        h = tb.half
        for low_ticks in range(1, h):
            tb.case = f"false START, LOW for {low_ticks} ticks, midpoint={h}"
            wave = [0] * low_ticks + [1] * (tb.length - low_ticks)
            await tb.play(wave, None, gap=4)
            await tb.drain()

        tb.case = "one system-clock LOW glitch with no enables"
        await tb.step(0, tick=0)
        await tb.hold(1, 6, tick=0)
        await tb.drain()

        tb.case = "HIGH exactly at false START sample, next falling edge immediately"
        await tb.prefix([0] * (h - 1) + [1], h)
        await tb.frame(tb.alt, gap=4)
        await tb.drain()

        tb.case = "START still LOW on sample, HIGH from next tick"
        wave = tb.waveform(tb.mask)
        wave[h:n] = [1] * (n - h)
        await tb.play(wave, (tb.mask, 0, 0), gap=4)
        await tb.drain()


@cocotb.test()
async def test_data_midpoint_single_tick_inversions(dut):
    """Move a single inverted sample across every data bit in both directions."""
    tb = await RxBench.start(dut)
    for n in RATES:
        for mode in ("N", "E", "O"):
            tb.case = "anchor data midpoint"
            await tb.anchor(n, mode)
            for bit in range(tb.width):
                for delta, data in product((-1, 0, 1), (tb.alt, tb.mask ^ tb.alt)):
                    sample = (bit + 1) * n + tb.half
                    k = sample + delta
                    wave = tb.waveform(data)
                    wave[k - 1] ^= 1
                    # Parity on the wire is STILL that of the unmodified word.
                    flipped = delta == 0
                    received = data ^ ((1 << bit) if flipped else 0)
                    tb.case = f"DATA[{bit}] inversion at midpoint{delta:+d}, sent={data:#x}"
                    await tb.play(wave, (received, tb.pen and flipped, 0),
                                  gap=lambda j: 4 if j in (1, k, k + 1) else 1)
            await tb.drain()


@cocotb.test()
async def test_parity_and_stop_midpoint_inversions(dut):
    """Distinguish midpoint sampling from checking the start/end of a bit."""
    tb = await RxBench.start(dut)
    for n in RATES:
        for mode in MODES:
            tb.case = "anchor control-bit midpoint"
            await tb.anchor(n, mode)
            fields = [("STOP", tb.stop)]
            if tb.pen:
                fields.append(("PARITY", tb.stop - n))
            for name, start in fields:
                for delta in (-1, 0, 1):
                    for data in (0, 1):
                        tb.case = f"{name} inversion at midpoint{delta:+d}, data={data}"
                        wave = tb.waveform(data)
                        wave[start + tb.half + delta - 1] ^= 1
                        pe = name == "PARITY" and delta == 0
                        fe = name == "STOP" and delta == 0
                        await tb.play(wave, (data, pe, fe), gap=4)
                        # A late dip in STOP can initiate a false START.
                        await tb.hold(1, 2 * n)
            await tb.drain()


@cocotb.test()
async def test_two_flop_observable_delay(dut):
    """With a settled START, probe which raw clock feeds the DATA[0] sample."""
    tb = await RxBench.start(dut)
    for n in RATES:
        tb.case = "anchor synchronizer timing"
        await tb.anchor(n, "E")
        sample = n + tb.half
        for lead in (4, 3, 2, 1, 0):
            tb.case = f"one-clock raw pulse {lead} clocks before DATA[0] sample"
            # At C a clocked observer of FF2 sees raw RX from C-2.
            hit = int(lead == 2)
            await tb.play(tb.waveform(0), (hit, hit, 0), pulse=(sample, lead),
                          gap=lambda k: 6 if k in (1, sample) else 1, phase=4)
        await tb.drain()


@cocotb.test()
async def test_valid_on_stop_sample(dut):
    """Require one pulse on STOP, then LOW with or without further ticks."""
    tb = await RxBench.start(dut)
    for n in RATES:
        for mode in ("N", "E", "O"):
            tb.case = "establish STOP sample timing"
            await tb.anchor(n, mode)
            for pe, fe, tick1, tick2 in product(range(tb.pen + 1), (0, 1), (0, 1), (0, 1)):
                tb.case = f"STOP pulse, PE={pe}, FE={fe}, ticks after STOP={tick1},{tick2}"
                data = tb.alt if tick1 else tb.mask
                wave = tb.waveform(data, pe=pe, fe=fe)
                # All earlier clocks are checked LOW, including the three
                # clocks immediately before the STOP sample at edge C.
                await tb.prefix(wave, tb.stop + tb.half, final_report=(data, pe, fe))
                tb.where = "C+1, valid_o must clear even if os_tick_i is LOW"
                await tb.step(wave[-1], tick=tick1)
                tb.where = "C+2, duplicate report forbidden"
                await tb.step(wave[-1], tick=tick2)
                await tb.hold(wave[-1], n)
                await tb.arm()
            await tb.drain()


@cocotb.test()
async def test_stalled_ticks_and_single_clock_valid(dut):
    """Freeze immediately before and after each sample, including the report."""
    tb = await RxBench.start(dut)
    for n in RATES:
        for mode in ("N", "O"):
            tb.case = "anchor stalls"
            await tb.anchor(n, mode)
            samples = set(range(tb.half, tb.length + 1, n))

            def gap(k):
                if k == 1 or k in (tb.stop + tb.half, tb.stop + tb.half + 1):
                    return 2 * tb.length + 7
                return n + 5 if k in samples or k - 1 in samples else 1

            tb.case = "long pauses around every sample, including after valid_o"
            await tb.frame(tb.alt, pe=bool(tb.pen), fe=True, gap=gap)
            await tb.hold(0, tb.length, tick=0)
            await tb.arm()
            await tb.frame(tb.mask, gap=gap)
            await tb.drain()


@cocotb.test()
async def test_rx_phase_sweep(dut):
    """Vary the first tick relative to the synchronized falling edge."""
    tb = await RxBench.start(dut)
    for n in RATES:
        tb.case = "anchor phase sweep"
        await tb.anchor(n, "E")
        for period in (1, 2, 3, 5, 9):
            for first in range(1, period + 1):
                for phase in (0, 1, 4):
                    tb.case = f"period={period} clocks, first={first}, setup={5-phase}ns"
                    # Keep a constant system-clock bit length, independent of
                    # where the first enable falls within a tick period.
                    await tb.play(tb.waveform(tb.alt), (tb.alt, 0, 0),
                                  gap=lambda k: first if k == 1 else period,
                                  phase=phase, tail=period - first)
                    # Ensure a new phase starts from an unambiguous HIGH.
                    await tb.hold(1, 5, tick=0)
        await tb.drain()



async def abort_sweep(dut, reset):
    tb = await RxBench.start(dut)
    control = "rst_ni" if reset else "rx_en"
    inactive = dict(rst_n=int(not reset), en=int(reset))
    for n in RATES:
        tb.case = f"anchor {control} sweep"
        await tb.anchor(n, "O")
        h = tb.half
        # Corrupt parity deliberately. An abort in STOP must clear a pending PE.
        wave = tb.waveform(tb.alt, pe=True, fe=True)
        targets = {1, h - 1, h, h + 1, n, n + 1, tb.stop, tb.stop + 1}
        targets.update(range(n + h, tb.stop + h + 1, n))
        targets.update((tb.stop - n + h + 1, tb.stop + h - 1))
        for k in sorted(targets):
            tb.case = f"{control}=0 for one clock in place of enable {k}"
            await tb.prefix(wave, k - 1)
            rx = wave[k - 1]
            await tb.hold(rx, 3, tick=0)
            await tb.step(rx, tick=1, **inactive)
            # If a partially received word survives, it will complete here.
            await tb.hold(rx, tb.length + n)
            await tb.arm()
            await tb.frame(tb.mask ^ tb.alt, gap=lambda j: 4 if j == 1 else 1)

        tb.case = f"{control}=0 without a tick after parity error"
        await tb.prefix(wave, tb.stop)
        await tb.step(wave[tb.stop - 1], tick=0, **inactive)
        await tb.hold(wave[tb.stop - 1], tb.length + n)
        await tb.arm()

        # The target sweep above suppresses the report when inactive on C.
        # If deactivated at C+1 the report must already have occurred on C.
        for tick in (0, 1):
            tb.case = f"{control}=0 one clock after STOP report, tick={tick}"
            await tb.prefix(wave, tb.stop + h, final_report=(tb.alt, 1, 1))
            tb.where = "C+1, deactivation must clear all outputs"
            await tb.step(0, tick=tick, **inactive)
            await tb.hold(0, tb.length + n)
            await tb.arm()

        tb.case = f"clean recovery after {control} sweep"
        await tb.frame(tb.mask)
        await tb.drain()


@cocotb.test()
async def test_abort_by_reset(dut):
    """Reset on START, every data sample, parity, STOP and output boundaries."""
    await abort_sweep(dut, reset=True)


@cocotb.test()
async def test_abort_by_disable(dut):
    """Disable on the same boundaries, with and without a coincident tick."""
    await abort_sweep(dut, reset=False)


@cocotb.test()
async def test_abort_while_start_is_synchronizing(dut):
    """A HIGH observed before deactivation cannot arm the next reception."""
    tb = await RxBench.start(dut)
    for n in RATES:
        tb.configure(n, "N")
        for control in ("reset", "disable"):
            for lead in (-1, 0, 1, 2, 3):
                tb.case = f"fall {lead} clocks before one-cycle {control}"
                await tb.arm()
                if lead > 0:
                    await tb.hold(0, lead)
                await tb.step(int(lead < 0), tick=0, rst_n=int(control != "reset"),
                              en=int(control != "disable"))
                # The pin is LOW from the first active edge onward. No HIGH
                # from the previous synchronizer history may start a word.
                await tb.hold(0, 2 * tb.length)
                await tb.arm()
                await tb.frame(tb.alt)
        await tb.drain()


@cocotb.test()
async def test_line_noise_during_midpoint_stalls(dut):
    """Only a synchronized sample on the right enable may affect a frame."""
    tb = await RxBench.start(dut)
    for n in RATES:
        for mode in ("N", "E", "O"):
            tb.case = "anchor paused-line test"
            await tb.anchor(n, mode)
            tb.case = "opposite value and chatter during paused DATA, PARITY and STOP"
            wave = tb.waveform(tb.alt)
            sample_tick = tb.stop + tb.half
            for k, rx in enumerate(wave, 1):
                if k == 1:
                    await tb.hold(0, 4, tick=0)
                elif k > n and (k - tb.half) % n == 0:
                    for _ in range(3):
                        await tb.hold(1 - rx, n + 2, tick=0)
                        await tb.hold(rx, 4, tick=0)
                tb.where = f"noisy line, tick={k}, STOP and valid_o due at tick {sample_tick}"
                due = (tb.alt, 0, 0) if k == sample_tick else None
                observed = await tb.step(rx, due=due)
                if due is not None and not observed:
                    tb.fail("Missing valid_o after activity between enables")
            await tb.drain()


@cocotb.test()
async def test_randomized_stream_with_tick_gaps(dut):
    """Seeded mixed-mode traffic, distorted edges, bad frames and long stalls."""
    tb = await RxBench.start(dut)
    rng = random.Random(SEED)
    for n in RATES:
        tb.case = "anchor random stream"
        await tb.anchor(n, "N")
    for i in range(RANDOM_COUNT):
        n = rng.choice(RATES)
        mode = rng.choice(tuple(MODES))
        tb.configure(n, mode)
        data = rng.getrandbits(tb.width)
        pe = bool(tb.pen and rng.randrange(3) == 0)
        fe = rng.randrange(5) == 0
        wave = tb.waveform(data, pe, fe)
        # Shift internal boundaries by up to one enable. Each midpoint
        # remains stable through the entire two-clock synchronization delay.
        for boundary in range(n, tb.length, n):
            shift = rng.choice((-1, 0, 1))
            if shift < 0:
                wave[boundary - 1] = wave[boundary]
            elif shift > 0:
                wave[boundary] = wave[boundary - 1]
        gaps = [rng.choice((1, 1, 1, 2, 3, 5, 9)) for _ in wave]
        gaps[0] = rng.randrange(4, 10)
        if i % 7 == 0:
            gaps[rng.randrange(1, len(gaps))] = rng.randrange(50, 201)
        tb.case = f"random index={i}, word={data:#x}, PE={pe}, FE={fe}"
        await tb.play(wave, (data, pe, fe), gap=lambda k: gaps[k - 1],
                      phase=rng.randrange(5))
        if fe:
            await tb.hold(0, rng.randrange(0, tb.length + 1))
            await tb.hold(1, rng.randrange(4, 2 * n + 1))
        elif rng.randrange(4) == 0:
            await tb.hold(1, rng.randrange(1, 2 * n + 1))
    await tb.drain()
    dut._log.info("Random stream passed: %d frames, seed=%#x", RANDOM_COUNT, SEED)

