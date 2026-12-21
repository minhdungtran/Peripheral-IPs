"""Pin-only I2S TX conformance suite for cocotb 2.x and Python 3.10+.

One rising-edge stereo transfer per sampled falling WS transition. Data changes
on falling BCLK, starting one period after WS. No internal HDL signals, RX,
FIFO, or implementation-provided functions are used.
"""
import os
import random
from itertools import product

import cocotb
from cocotb.triggers import Timer


# Only the numeric width codes depend on the package encoding.
WIDTH_CODE = {16: 0, 24: 1, 32: 2}
FORMATS = [(w, slot) for w in WIDTH_CODE for slot in (16, 24, 32) if w <= slot]
SEED = int(os.getenv("I2S_SEED", "0x125B17"), 0)
FRAMES = int(os.getenv("I2S_FRAMES", "128"))
if FRAMES < 1:
    raise ValueError("I2S_FRAMES must be positive")

Pair = tuple[int, int]


def serialized(pair: Pair, width: int, slot: int) -> str:
    """Golden wire image. Start at the MSB of the low W bits of each input."""
    mask = (1 << width) - 1
    return "".join(format(x & mask, f"0{width}b").ljust(slot, "0") for x in pair)


def random_pair(rng: random.Random, width: int) -> Pair:
    return rng.getrandbits(width), rng.getrandbits(width)


def limits(w: int) -> list[Pair]:
    hi = 1 << (w - 1)
    mask = (hi << 1) - 1
    a = mask // 3
    return [
        (hi | 1, hi - 2), (0, 0), (mask, mask), (0, mask), (mask, 0),
        (hi, hi - 1), (hi - 1, hi), (1, mask - 1), (mask - 1, 1),
        (a, a ^ mask), (a ^ mask, a), (mask, 1), (mask, 1),
    ]


def failure_bit(t, source, width, slot):
    if source is None:
        return "idle"
    at, pair = source
    index = t - at - 1
    channel, pos = divmod(index, slot)
    label = "LR"[channel] if 0 <= channel < 2 else "?"
    bit = f"bit[{width-1-pos}]" if pos < width else f"padding[{pos-width}]"
    words = "underflow" if pair is None else f"L={pair[0]:#x} R={pair[1]:#x}"
    return f"loaded@{at} {words} {label}.{bit}"


class TxBench:
    """The source and reference timeline advance independently of DUT outputs."""

    def __init__(self, dut):
        self.d = dut
        self.bus = len(dut.ld_i)
        if self.bus < max(WIDTH_CODE) or len(dut.rd_i) != self.bus:
            raise ValueError("Expected equal left/right ports supporting 32-bit samples")
        self.mask = (1 << self.bus) - 1
        self.edges = self.accepted = self.empty = self.checked_bits = 0
        self.cases = 0
        self.last_sd = None
        self.last_active = False
        self.last_width = 16
        self.rng = random.Random(SEED)
        self.context = None
        for pin in (dut.rst_ni, dut.tx_en_i, dut.valid_i, dut.ld_i, dut.rd_i, dut.ws_i):
            pin.value = 0
        dut.data_width_i.value = WIDTH_CODE[16]
        dut.clk_i.value = 0
        dut.bclk_fall_en_i.value = 1
        dut.bclk_rise_en_i.value = 0
        dut._log.info("I2S_SEED=%#x I2S_FRAMES=%d", SEED, FRAMES)

    def check(self, sig, wanted, name, when):
        # A four-state simulator must also fail on unknown or high-impedance bits.
        observed = str(sig.value)
        if observed == str(int(wanted)):
            return
        label, t, w, slot, ws, rst, en, pair, src, late = self.context
        desc = failure_bit(t, src, w, slot)
        raise AssertionError(
            f"{name} {when}: expected {int(wanted)}, got {observed} | "
            f"{label} width={w} slot={slot} BCLK={self.edges} t={t} "
            f"WS={ws} rst_n={rst} en={en} valid={int(pair is not None)} "
            f"offer={pair} late_setup={int(late)} | {desc} | seed={SEED:#x}"
        )

    def drive(self, pair):
        d = self.d
        d.valid_i.value = int(pair is not None)
        # Drive nonzero, changing data when invalid to expose unqualified loads.
        left, right = pair if pair is not None else random_pair(self.rng, self.bus)
        d.ld_i.value = left & self.mask
        d.rd_i.value = right & self.mask

    async def tick(self, *, label, t, width, slot, ws, pair, en, rst,
                   ready, synced, bit, source=None, late=False):
        """One BCLK period, starting 2 ns after the preceding rising edge.

        0 ns: falling BCLK. 1 ns: WS supplied with a small clock-to-out delay.
        3 ns: optional late input. 4 ns: check ready. 5 ns: rising transfer.
        7 ns: check settled outputs. The next fall occurs at 10 ns.
        """
        d = self.d
        self.edges += 1
        self.context = (label, t, width, slot, ws, rst, en, pair, source, late)
        active = bool(en and rst)
        d.rst_ni.value = rst
        d.tx_en_i.value = en
        d.data_width_i.value = WIDTH_CODE[width]
        if not late:
            self.drive(pair)
        await Timer(3, unit="ns")
        if active and self.last_active:
            self.check(d.sd_o, self.last_sd, "sd_o", "before falling BCLK (early change)")
        d.clk_i.value = 1
        await Timer(1, unit="ns")
        if rst:
            self.check(d.sd_o, bit, "sd_o", "after falling BCLK")
        d.clk_i.value = 0
        d.bclk_fall_en_i.value = 0
        d.bclk_rise_en_i.value = 1
        d.ws_i.value = ws
        await Timer(2, unit="ns")
        if late:
            self.drive(pair)
        await Timer(1, unit="ns")
        if rst:
            self.check(d.sd_o, bit, "sd_o", "before rising BCLK")
            # This is the value seen by a synchronous FIFO. Reading ready
            # after the edge would lose a correct pulse that has just cleared.
            self.check(d.ready_o, ready, "ready_o", "before rising BCLK")
        await Timer(1, unit="ns")
        d.clk_i.value = 1
        await Timer(2, unit="ns")
        self.check(d.sync_o, synced, "sync_o", "after rising BCLK")
        self.check(d.sd_o, bit, "sd_o", "after rising BCLK")
        d.clk_i.value = 0
        d.bclk_rise_en_i.value = 0
        d.bclk_fall_en_i.value = 1
        if source is not None:
            self.checked_bits += 1
        self.last_sd, self.last_active, self.last_width = bit, active, width
        if ready:
            if pair is None:
                self.empty += 1
            else:
                self.accepted += 1

    async def prepare(self, width, slot, label, reset):
        # First leave the old configuration while disabled. Change the
        # configuration in a separate disabled cycle, before re-enabling.
        if self.edges:
            await self.tick(label=label, t=-3, width=self.last_width, slot=slot,
                            ws=0, pair=None, en=0, rst=1, ready=0, synced=0, bit=0)
        if reset:
            for t in (-2, -1):
                await self.tick(label=label, t=t, width=width, slot=slot, ws=0,
                                pair=None, en=0, rst=0, ready=0, synced=0, bit=0)
        await self.tick(label=label, t=-1, width=width, slot=slot, ws=0,
                        pair=None, en=0, rst=1, ready=0, synced=0, bit=0)

    async def run(self, w, s, offers, frames, label, *, start=None, cut=None,
                  late=(), reset=True, prefix_ws=None):
        """Source schedule keyed by rising-edge index, relative to first WS fall.

        An offer remains stable until its scheduled handshake. An interval
        cut=(kind, first, length) interrupts the stream without pausing WS.
        Waveforms end AFTER checking the last right LSB at t=frames*period.
        """
        assert (w, s) in FORMATS and frames >= 1
        period = 2 * s
        start = 1 - period if start is None else start
        assert start < 0 and start % period != 0
        assert all(start <= at < frames * period for at in offers)
        late = set(late)
        assert late.issubset(offers)
        if cut:
            kind, at, duration = cut
            assert duration >= 1 and kind in ("reset", "disable")
            assert (at + duration) % period != 0, "Avoid ambiguous simultaneous enable and WS fall"
        else:
            kind, at, duration = "", 0, 0
        await self.prepare(w, s, label, reset)
        self.cases += 1
        held = None
        sent = 0
        source = None
        wire = ""
        synced = False
        for t in range(start, frames * period + 1):
            ws = (t // s) & 1
            if prefix_ws is not None and t < 0:
                ws = prefix_ws(t)
            interrupted = at <= t < at + duration
            rst = int(not (interrupted and kind == "reset"))
            en = int(not (interrupted and kind == "disable"))
            if t in offers:
                assert held is None, f"Invalid source schedule, stalled data replaced at {t}"
                held = offers[t]
            if not (rst and en):
                source = None
                synced = False
            # These decisions follow the generated WS timeline, not DUT ready.
            load = bool(rst and en and t >= 0 and t % period == 0)
            if load:
                synced = True
            # The current falling edge transmits the OLD frame's final bit
            # even when the upcoming rising edge accepts a new stereo pair.
            bit = int(wire[t - source[0] - 1]) if source is not None else 0
            await self.tick(label=label, t=t, width=w, slot=s, ws=ws, pair=held,
                            en=en, rst=rst, ready=load, synced=synced,
                            bit=bit, source=source, late=t in late)
            if load:
                source = (t, held)
                wire = serialized(held if held is not None else (0, 0), w, s)
                if held is not None:
                    sent += 1
                held = None
        assert sent == len(offers), f"Invalid stimulus, {len(offers)-sent} offers left"

    async def continuous(self, w, s, pairs, label, *, reset=True):
        # Offer the next frame immediately after acceptance, with valid held
        # high across all words. The very last frame runs with valid low.
        p = 2 * s
        offers = {(-1 if i == 0 else (i-1)*p + 1): v for i, v in enumerate(pairs)}
        await self.run(w, s, offers, len(pairs), label, reset=reset)

    def summary(self):
        self.d._log.info(
            "%d scenarios, %d rising edges, %d transfers, %d empty deadlines "
            "(includes final boundary), %d serial positions checked",
            self.cases, self.edges, self.accepted, self.empty, self.checked_bits,
        )


@cocotb.test()
async def test_first_frame_and_channel_order(dut):
    """First left MSB, different channels, right LSB on WS fall, then silence."""
    tb = TxBench(dut)
    for w, s in FORMATS:
        pair = ((1 << (w - 1)) | 0x210, 0x4081)
        await tb.run(w, s, {-1: pair}, 2, "first frame")
    tb.summary()


@cocotb.test()
async def test_signed_extremes_back_to_back(dut):
    """Zero, -1, min/max, alternating bits, repeated pairs and no idle clocks."""
    tb = TxBench(dut)
    for w, s in FORMATS:
        await tb.continuous(w, s, limits(w), "extremes")
    tb.summary()


@cocotb.test()
async def test_all_boundary_bits(dut):
    """All 16 L/R endpoint combinations, including both WS transitions."""
    tb = TxBench(dut)
    for w, s in FORMATS:
        pairs = [(lm << (w-1) | 0x2420 | ll, rm << (w-1) | 0x1a02 | rl)
                 for lm, ll, rm, rl in product((0, 1), repeat=4)]
        await tb.continuous(w, s, pairs, "endpoint combinations")
    tb.summary()


@cocotb.test()
async def test_walking_bits(dut):
    """One-hot and one-cold patterns at every bit of both channels."""
    tb = TxBench(dut)
    for w in WIDTH_CODE:
        mask = (1 << w) - 1
        pairs = []
        for i in range(w):
            b = 1 << i
            pairs.extend([(b, 0), (0, b), (mask ^ b, mask), (mask, mask ^ b)])
        await tb.continuous(w, w, pairs, "walking bits")
    tb.summary()


@cocotb.test()
async def test_right_alignment_and_zero_padding(dut):
    """Change unused upper bits independently. All trailing positions stay zero."""
    tb = TxBench(dut)
    for w, s in FORMATS:
        low = (1 << w) - 1
        high = tb.mask ^ low
        pairs = []
        for left, right in [(0, 1), (low, low), (1 << (w-1), low-2), (0, 0)]:
            for a, b in ((0, high), (high, 0), (high, high), (0, 0)):
                pairs.append((left | a, right | b))
        await tb.continuous(w, s, pairs, "right alignment and fill")
    tb.summary()


@cocotb.test()
async def test_wait_for_genuine_ws_fall(dut):
    """WS low at enable is insufficient. Neither initial high nor WS rise loads."""
    tb = TxBench(dut)
    for w in WIDTH_CODE:
        for initial in (0, 1):
            start = -5*w + 1
            await tb.run(w, w, {start: (tb.mask, 1)}, 1,
                         f"waiting with initial WS={initial}", start=start,
                         prefix_ws=lambda t: int(initial or t >= -2*w))
    tb.summary()


@cocotb.test()
async def test_enable_phase_sweep(dut):
    """Enable at every noncoincident position in both channels and padding."""
    tb = TxBench(dut)
    for w, s in FORMATS:
        for lead in range(1, 2*s):
            await tb.run(w, s, {-lead: (tb.mask ^ 2, 0x421)}, 1,
                         f"enabled {lead} edges before first WS fall", start=-lead)
    tb.summary()


@cocotb.test()
async def test_exact_deadline_and_late_arrival(dut):
    """Late setup on the exact deadline must work. One edge late waits a frame."""
    tb = TxBench(dut)
    for w, s in FORMATS:
        p = 2 * s
        a, b, c = (tb.mask, 1), (1, tb.mask), (tb.mask ^ 1, tb.mask ^ 2)
        # First load at t=0. Miss p, hold b until 2p, present c exactly at 3p.
        await tb.run(w, s, {0: a, p+1: b, 3*p: c}, 5, "deadline",
                     late=(0, p+1, 3*p))
    tb.summary()


@cocotb.test()
async def test_valid_arrival_phase_sweep(dut):
    """Sweep arrival from one clock after an empty deadline to the next load."""
    tb = TxBench(dut)
    for w, s in FORMATS:
        p = 2 * s
        # Alternate missing and accepting a deadline. An arrival in either
        # slot must never replace half of the silent stereo pair.
        offers = {(2*i)*p + i+1: (tb.mask ^ (i << 1), 2*i+1) for i in range(p)}
        await tb.run(w, s, offers, 2*p, "arrival sweep", late=offers.keys())
    tb.summary()


@cocotb.test()
async def test_underflow_and_recovery(dut):
    """Starve from startup, refill, starve after audio, resume without WS drift."""
    tb = TxBench(dut)
    for w, s in FORMATS:
        p = 2*s
        offers = {3*p-1: (tb.mask, tb.mask), 4*p: (1, 0),
                  9*p-s: (0x1234, 0x5679), 9*p+1: (tb.mask, 7)}
        await tb.run(w, s, offers, 12, "underflow and refill")
    tb.summary()


@cocotb.test()
async def test_stalled_frame_and_atomic_capture(dut):
    """Replace both inputs immediately after each accepted pair, including R."""
    tb = TxBench(dut)
    for w, s in FORMATS:
        p = 2*s
        offers = {0: (1, tb.mask), 1: (tb.mask, 0),
                  p+1: (0, 0x5555), 2*p+1: (0xaaaa, 1)}
        await tb.run(w, s, offers, 5, "atomic capture")
    tb.summary()


async def interrupt_sweep(dut, kind):
    tb = TxBench(dut)
    for w, s in FORMATS:
        p = 2*s
        for phase in range(p):
            first = p + phase
            length = 2 if phase == p-1 else 1
            # Never withdraw a stalled word. No new offer is pending at reset.
            # The replacement is held through resynchronization.
            offers = {-1: (tb.mask, tb.mask)}
            if phase:
                offers[p] = (tb.mask ^ 1, tb.mask)
            resume = first + length
            recovery = (resume // p + 1) * p
            offers[resume] = (0x4001, tb.mask ^ 0x2a)
            await tb.run(w, s, offers, recovery//p + 1,
                         f"{kind} phase={phase} length={length}",
                         cut=(kind, first, length))
        # Keep clock and WS running over several whole interrupted frames.
        offers = {0: (tb.mask, 1), 4*p+3: (1, tb.mask)}
        await tb.run(w, s, offers, 6, f"long {kind}", cut=(kind, p+3, 3*p))
    tb.summary()


@cocotb.test()
async def test_disable_and_resynchronize(dut):
    """Disable in each data, padding, transition or load position and restart."""
    await interrupt_sweep(dut, "disable")


@cocotb.test()
async def test_reset_and_resynchronize(dut):
    """Assert active-low reset at every phase, with TX enabled."""
    await interrupt_sweep(dut, "reset")


@cocotb.test()
async def test_queued_input_while_disabled(dut):
    """A waiting producer sees no handshake until the first eligible WS fall."""
    tb = TxBench(dut)
    for w, s in FORMATS:
        p = 2*s
        await tb.run(w, s, {0: (tb.mask, 1), 1: (1, tb.mask)}, 4,
                     "held during disable", cut=("disable", 3, 2*p))
    tb.summary()


@cocotb.test()
async def test_reconfigure_while_disabled(dut):
    """Every ordered pair of formats without a global reset in between."""
    tb = TxBench(dut)
    for old, new in product(FORMATS, repeat=2):
        for w, s in (old, new):
            await tb.continuous(w, s, [(0x80000001, 0x807fff), (tb.mask, 0)],
                                f"format {old}->{new}", reset=tb.cases == 0)
    tb.summary()


@cocotb.test()
async def test_random_continuous(dut):
    """Full-rate random frames in each format, no ready/valid bubbles."""
    tb = TxBench(dut)
    for w, s in FORMATS:
        rng = random.Random(SEED ^ (w << 8) ^ s)
        pairs = [random_pair(rng, tb.bus) for _ in range(FRAMES)]
        await tb.continuous(w, s, pairs, "random full-rate")
    tb.summary()


@cocotb.test()
async def test_random_valid_gaps(dut):
    """Reproducible stalls, missed loads, in-slot arrivals and late setup."""
    tb = TxBench(dut)
    for w, s in FORMATS:
        rng = random.Random(SEED ^ (s << 12) ^ w)
        p = 2*s
        offers, late = {}, []
        for f in range(FRAMES):
            if rng.randrange(4) == 0:
                continue
            t = f*p - rng.randrange(p)
            offers[t] = random_pair(rng, tb.bus)
            if rng.randrange(2):
                late.append(t)
        await tb.run(w, s, offers, FRAMES + 1, "random gaps", late=late)
    tb.summary()
