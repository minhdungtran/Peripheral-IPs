"""Black-box cocotb tests for i2s_tx. Set the test module to test_i2s_tx.

All timing is in clk_i cycles. WS low selects left. Change WS with a falling
BCLK enable, launch SD there and sample it on the next rising BCLK enable.
The first bit cell after a WS change still carries the preceding slot's tail.

F0: WS goes high to low, sync_o asserts, SD still carries the old right tail.
R0: ready_o is high going into this clk_i edge, accept the entire stereo pair.
F1: launch the left MSB. Each interval may contain arbitrary clk_i gaps.
The first low WS after enable is not an edge. A sampled high must precede it.

The default sweep covers W through 65 BCLK periods per channel, and a
separate stress case goes to 1025. I2S_MAX_SLOT limits both tests. Slot
length is set only by WS spacing. I2S_TX_SEED and I2S_TX_FRAMES control
the randomized test. The tests do not require pytest or any DUT internals.
"""

import os
import random
from collections import deque

import cocotb
from cocotb.triggers import Timer


WIDTH_CODES = {16: 0b00, 24: 0b01, 32: 0b10}
LONG_SLOT = int(os.getenv("I2S_MAX_SLOT", "1025"), 0)
MAX_SLOT = min(LONG_SLOT, 65)
SEED = int(os.getenv("I2S_TX_SEED", "0x1257a"), 0)
FRAMES = int(os.getenv("I2S_TX_FRAMES", "256"), 0)

FALL, GAP, RISE = -1, 0, 1
# Pin tuples are (valid, left, right). Deliberately drive nonzero invalid data.
EMPTY = (0, -1, -1)
ONES = (1, -1, -1)
MARK = (1, 0xD365A7C1, 0x629A58BE)


def configurations(dut):
    """Validate the selected sweep before driving any truncated port values."""
    lane = len(dut.ld_i)
    if lane != len(dut.rd_i):
        raise ValueError("ld_i and rd_i must have equal width")
    if len(dut.data_width_i) != 2:
        raise ValueError("data_width_i must match the two-bit i2s_width_t")
    result = {w: code for w, code in WIDTH_CODES.items() if w <= lane}
    if not result or MAX_SLOT < max(result):
        raise ValueError("Ports and I2S_MAX_SLOT must accommodate the data widths")
    dut._log.info("widths=%s lane=%d sweep_to=%d stress_slot=%d",
                  result, lane, MAX_SLOT, LONG_SLOT)
    return result


def wire_bits(left, right, width, slot):
    """Serialize a stereo transaction as two MSB-first, zero-padded strings."""
    mask = (1 << width) - 1
    for value in (left, right):
        word = format(value & mask, f"0{width}b")
        yield from map(int, word.ljust(slot, "0"))


class Tx:
    """Drive the public pins and compare them against a queue of wire bits."""

    def __init__(self, dut):
        self.dut = dut
        self.codes = configurations(dut)
        self.mask = (1 << len(dut.ld_i)) - 1
        self.cycle = 0
        self.ws = 1
        self.pins = EMPTY
        self.bits = deque()
        self.frame_id = 0
        self.context = "initialization"
        self.clear()

    def clear(self):
        self.bits.clear()
        self.sync = self.sd = self.pending = 0
        self.prev_ws = None
        self.position = "before sync"
        self.payload = None

    def check(self, name, expected, phase):
        value = getattr(self.dut, name).value
        # A scalar X/Z must fail even if the simulator's conversion to int
        # is configured to resolve unknowns to zero.
        if str(value) != str(expected):
            valid, left, right = self.pins
            raise AssertionError(
                f"{name} expected {expected}, got {value} ({phase}) | {self.context} "
                f"clk={self.cycle} bclk={self.event} ws={self.ws} "
                f"rst_n={self.rst_n} en={self.en} width={self.width} "
                f"code={self.codes[self.width]} slot={self.slot} "
                f"valid={valid} ld=0x{left & self.mask:x} rd=0x{right & self.mask:x} "
                f"wire={self.position} captured={self.payload} seed={SEED:#x}"
            )

    async def tick(self, edge=GAP, ws=None, *, en=1, rst_n=1):
        """One complete system clock. Sample ready before the active edge.

        A manually driven clock gives the inputs a half cycle to settle and
        avoids reading a combinational ready after the DUT consumes the offer.
        There are no concurrent drivers or unbounded waits for DUT responses.
        """
        d = self.dut
        self.cycle += 1
        self.en, self.rst_n = en, rst_n
        self.event = {FALL: "fall", GAP: "gap", RISE: "rise"}[edge]
        if ws is not None:
            self.ws = ws
        valid, left, right = self.pins
        d.clk_i.value = 0
        d.rst_ni.value = rst_n
        d.tx_en_i.value = en
        d.data_width_i.value = self.codes[self.width]
        d.bclk_fall_en_i.value = int(edge == FALL)
        d.bclk_rise_en_i.value = int(edge == RISE)
        d.ws_i.value = self.ws
        d.valid_i.value = valid
        d.ld_i.value = left & self.mask
        d.rd_i.value = right & self.mask

        active = en and rst_n
        start = bool(active and edge == FALL and self.prev_ws == 1 and not self.ws)
        take = int(active and edge == RISE and self.pending)
        await Timer(5, "ns")
        self.check("ready_o", take, "before clk rising")
        if active:
            phase = "receiver sample" if edge == RISE else "before clk rising"
            self.check("sd_o", self.sd, phase)

        d.clk_i.value = 1
        if not active:
            self.clear()
        else:
            if edge == FALL:
                self.prev_ws = self.ws
                # Consume the old bit BEFORE accepting a new frame. For S=W,
                # this is the previous right LSB on the very same WS fall.
                if self.bits:
                    offset = 2 * self.slot - len(self.bits)
                    channel, index = divmod(offset, self.slot)
                    self.position = f"frame {self.frame_id} {'LR'[channel]}[{index}]"
                    self.sd = self.bits.popleft()
                elif self.sync:
                    raise AssertionError("Stimulus error: exhausted frame before WS fall")
                if start:
                    if self.bits:
                        raise AssertionError("Stimulus error: early frame boundary")
                    self.sync = 1
                self.pending = int(start)
            if take:
                self.pending = 0
                self.frame_id += 1
                if not valid:
                    left = right = 0
                self.payload = (f"L={left & self.mask:#x},R={right & self.mask:#x}"
                                if valid else "underflow")
                self.bits.extend(wire_bits(left, right, self.width, self.slot))

        await Timer(5, "ns")
        self.check("sync_o", self.sync, "after clk rising")
        self.check("sd_o", self.sd, "after clk rising")
        if not take:
            self.check("ready_o", 0, "after clk rising")

    async def idle(self, cycles):
        for _ in range(cycles):
            await self.tick()

    async def bit(self, ws, *, after=None, gaps=None):
        """One falling/rising BCLK pair with independently variable spacing."""
        await self.tick(FALL, ws)
        if gaps:
            await self.idle(gaps())
        await self.tick(RISE)
        if after is not None:
            self.pins = after
        if gaps:
            await self.idle(gaps())

    async def setup(self, width, slot, *, ws=1, prime=True):
        """Start in reset. Optionally join a stream in its right slot."""
        assert width <= slot <= LONG_SLOT
        self.width, self.slot = width, slot
        self.pins = ONES
        await self.tick(ws=ws, rst_n=0, en=0)
        await self.tick(ws=ws, rst_n=0)
        await self.tick(ws=ws)
        if prime:
            await self.bit(1)

    async def frame(self, pins, *, after=None, gaps=None):
        """Drive two whole slots. The next WS fall checks the final right bit."""
        self.pins = pins
        await self.bit(0, after=after, gaps=gaps)
        for index in range(1, 2 * self.slot):
            await self.bit(int(index >= self.slot), gaps=gaps)

    async def finish(self):
        """Flush the last right bit into an empty next frame, then disable."""
        self.pins = EMPTY
        await self.bit(0)
        await self.tick(en=0)


@cocotb.test()
async def test_reset_and_first_sync(dut):
    """Boot at either WS level. No unqualified start or early serial data."""
    b = Tx(dut)
    for width in b.codes:
        for ws in (0, 1):
            b.context = f"boot with WS={ws}"
            await b.setup(width, width, ws=ws, prime=False)
            await b.idle(9)
            for _ in range(width):
                await b.bit(ws)
            if not ws:
                await b.bit(1)
            await b.frame(ONES, after=EMPTY)
            await b.frame(MARK)
            await b.finish()


@cocotb.test()
async def test_inactive_ws_history(dut):
    """A high sampled only while disabled or reset cannot qualify the first low."""
    b = Tx(dut)
    for width in b.codes:
        for control in ({"en": 0}, {"rst_n": 0}, {"en": 0, "rst_n": 0}):
            b.context = f"release {control} on low WS"
            await b.setup(width, width, ws=0, prime=False)
            for _ in range(width):
                await b.tick(FALL, 1, **control)
                await b.tick(RISE, **control)
            # First active falling enable sees low. Require a *new* high-low.
            for _ in range(width):
                await b.bit(0)
            for _ in range(width):
                await b.bit(1)
            await b.frame(MARK, after=EMPTY)
            await b.finish()


@cocotb.test()
async def test_patterns_and_signed_extremes(dut):
    """Check zeros, ones, sign bits, extrema, checkerboards and stereo order."""
    b = Tx(dut)
    for width in b.codes:
        sign = 1 << (width - 1)
        alt = sum(1 << i for i in range(0, width, 2))
        pairs = [(0, 0), (-1, -1), (-1, 0), (0, -1), (-sign, sign - 1),
                 (sign - 1, -sign), (1, -2), (-2, 1), (alt, ~alt), (~alt, alt)]
        for slot in sorted({width, MAX_SLOT}):
            await b.setup(width, slot)
            for i, (left, right) in enumerate(pairs):
                b.context = f"pattern {i}"
                await b.frame((1, left, right), after=EMPTY)
            await b.finish()


@cocotb.test()
async def test_walking_bits(dut):
    """Exercise each data position in each channel, including both LSBs."""
    b = Tx(dut)
    for width in b.codes:
        await b.setup(width, width)
        for index in range(width):
            bit = 1 << index
            b.context = f"walking one {index}"
            await b.frame((1, bit, 0))
            await b.frame((1, 0, bit))
            b.context = f"walking zero {index}"
            await b.frame((1, ~bit, ~bit))
        await b.finish()


@cocotb.test()
async def test_right_alignment_and_ignored_bits(dut):
    """Keep payload constant, invert every unused bit, then drive upper bits only."""
    b = Tx(dut)
    for width in b.codes:
        mask = (1 << width) - 1
        upper = b.mask ^ mask
        left, right = MARK[1] & mask, MARK[2] & mask
        await b.setup(width, width)
        b.context = "upper-bit independence"
        for hi_l, hi_r in [(0, 0), (upper, 0), (0, upper), (upper, upper)]:
            await b.frame((1, hi_l | left, hi_r | right))
        await b.frame((1, upper, upper))
        await b.finish()


@cocotb.test()
async def test_all_slot_lengths_and_padding(dut):
    """Sweep all lengths from W to 65 or the lower configured test limit."""
    b = Tx(dut)
    for width in b.codes:
        for slot in range(width, MAX_SLOT + 1):
            b.context = f"padding {slot - width} bits"
            await b.setup(width, slot)
            await b.frame(ONES)
            await b.frame((1, 1, 1))
            await b.finish()


@cocotb.test()
async def test_long_padding_and_restart(dut):
    """Force long runs of zeros past power-of-two boundaries, then restart."""
    b = Tx(dut)
    for width in b.codes:
        b.context = "long padding, no data repetition"
        await b.setup(width, LONG_SLOT)
        await b.frame(ONES, after=MARK)
        await b.frame(MARK, after=EMPTY)
        await b.finish()


@cocotb.test()
async def test_continuous_valid_maximum_rate(dut):
    """Back-to-back BCLK events, valid held high, new offer after every transfer."""
    b = Tx(dut)
    for width in b.codes:
        for slot in sorted({width, MAX_SLOT}):
            await b.setup(width, slot)
            words = [(1, i * 0x9E3779B1, ~(i * 0x85EBCA77)) for i in range(65)]
            for i in range(len(words) - 1):
                b.context = f"back-to-back frame {i}"
                await b.frame(words[i], after=words[i + 1])
            await b.frame(words[-1], after=EMPTY)
            await b.finish()


@cocotb.test()
async def test_underflow_and_recovery(dut):
    """First-frame underflow, single holes, long silence and immediate recovery."""
    b = Tx(dut)
    for width in b.codes:
        for slot in sorted({width, MAX_SLOT}):
            await b.setup(width, slot)
            for i, offer in enumerate([EMPTY, MARK, EMPTY, ONES] + [EMPTY] * 16
                                      + [MARK, EMPTY, MARK, ONES]):
                b.context = f"underflow sequence {i}"
                await b.frame(offer, after=ONES if not offer[0] else EMPTY)
            await b.finish()


@cocotb.test()
async def test_valid_around_ready(dut):
    """Offer for one clk_i only. Only offset zero may affect the frame."""
    b = Tx(dut)
    for width in b.codes:
        await b.setup(width, width)
        for offset in (-3, -2, -1, 0, 1, 2, 3):
            b.context = f"valid pulse at R0{offset:+d}"
            # Place the pulse on F0, in a gap, on R0 or after R0.
            for delta in range(-3, 4):
                b.pins = MARK if delta == offset else EMPTY
                edge = {-3: FALL, 0: RISE}.get(delta, GAP)
                await b.tick(edge, 0)
            b.pins = EMPTY
            for i in range(1, 2 * width):
                await b.bit(int(i >= width))
        await b.finish()


@cocotb.test()
async def test_stereo_latched_together(dut):
    """Poison both inputs after R0, especially at the left-to-right change."""
    b = Tx(dut)
    rng = random.Random(SEED ^ 0xABA)
    for width in b.codes:
        await b.setup(width, MAX_SLOT)
        for pair in (MARK, ONES, (1, 0, 0), EMPTY):
            b.context = f"change both lanes after capture {pair}"
            b.pins = EMPTY
            await b.tick(FALL, 0)
            await b.idle(5)
            b.pins = pair
            await b.tick(RISE)
            for i in range(1, 2 * b.slot):
                b.pins = (1, rng.getrandbits(32), rng.getrandbits(32))
                await b.tick(FALL, int(i >= b.slot))
                b.pins = (1, ~pair[1], ~pair[2])
                await b.tick(RISE)
        await b.finish()


@cocotb.test()
async def test_paused_bclk_holds_outputs(dut):
    """Pause before the capture, after it, during both payloads and in padding."""
    b = Tx(dut)
    for width in b.codes:
        await b.setup(width, MAX_SLOT)
        b.context = "clock-enable gaps"
        b.pins = ONES
        stops = {0, 1, width, width + 1, b.slot, b.slot + 1,
                 b.slot + width, 2 * b.slot - 1}
        for i in range(2 * b.slot):
            await b.tick(FALL, int(i >= b.slot))
            if i in stops:
                await b.idle(257 if i == 0 else 31)
            await b.tick(RISE)
            b.pins = EMPTY
            if i in stops:
                await b.idle(127 if i == 1 else 17)
        await b.frame(MARK)
        await b.finish()


async def interrupt_frame(dut, reset):
    """Abort on either enable, or between enables, then prove clean restart."""
    b = Tx(dut)
    action = "reset" if reset else "disable"
    control = {"rst_n": 0} if reset else {"en": 0}
    for width in b.codes:
        for slot in sorted({width, MAX_SLOT}):
            # Cell 0 carries the old right tail, cell S the left tail.
            # Cells W and S+W are the LSBs. S+W may be the next frame start.
            targets = {0, 1, width // 2, width, slot - 1, slot, slot + 1,
                       slot + width // 2, slot + width, 2 * slot - 1, 2 * slot}
            for cell in sorted(targets):
                for phase in (FALL, GAP, RISE):
                    b.context = f"{action} at cell {cell}, phase {phase}"
                    await b.setup(width, slot)
                    b.pins = ONES
                    for i in range(cell):
                        await b.bit(int(i >= slot))
                    ws = int(slot <= cell < 2 * slot)
                    if phase == FALL:
                        await b.tick(FALL, ws, **control)
                        await b.tick(RISE, **control)
                    else:
                        await b.tick(FALL, ws)
                        await b.tick(phase, **control)
                        if phase == GAP:
                            await b.tick(RISE, **control)

                    # Ignore a complete high-to-low transition while inactive.
                    for level in (1, 0):
                        await b.tick(FALL, level, **control)
                        await b.tick(RISE, **control)
                    await b.bit(0)
                    await b.bit(0)
                    await b.bit(1)
                    await b.frame(MARK, after=EMPTY)
                    await b.finish()


@cocotb.test()
async def test_disable_in_each_field(dut):
    """Disable wins over a simultaneous transfer or serial bit launch."""
    await interrupt_frame(dut, reset=False)


@cocotb.test()
async def test_reset_in_each_field(dut):
    """Active-low reset clears synchronized state, data and pending transfers."""
    await interrupt_frame(dut, reset=True)


@cocotb.test()
async def test_single_cycle_abort_and_reconfiguration(dut):
    """One-cycle abort, immediate re-enable, repeated width changes while off."""
    b = Tx(dut)
    widths = list(b.codes)
    await b.setup(widths[0], widths[0])
    for i, width in enumerate(widths + widths[::-1]):
        b.context = f"one-cycle abort {i}"
        b.pins = ONES
        await b.bit(0)
        await b.bit(0)
        # Each abort lasts exactly one clk_i period.
        en, rst_n = ((0, 1), (1, 0), (0, 0))[i % 3]
        await b.tick(en=en, rst_n=rst_n)
        if not en:
            b.width = width
            b.slot = width if i % 2 else MAX_SLOT
        await b.bit(0)
        await b.bit(1)
        await b.frame(MARK, after=EMPTY)
    await b.finish()


@cocotb.test()
async def test_randomized_stream(dut):
    """Repeatable, independent data, valid, slot, width and BCLK gap choices."""
    b = Tx(dut)
    rng = random.Random(SEED)
    if FRAMES <= 0:
        raise ValueError("I2S_TX_FRAMES must be positive")
    dut._log.info("seed=%#x frames=%d", SEED, FRAMES)

    def gaps():
        return rng.choice((0, 0, 0, 0, 1, 1, 2, 3, 7))

    def offer():
        return (int(rng.randrange(4) != 0), rng.getrandbits(len(dut.ld_i)),
                rng.getrandbits(len(dut.rd_i)))

    counts = {w: [0, 0] for w in b.codes}
    done = 0
    while done < FRAMES:
        for width in b.codes:
            if done == FRAMES:
                break
            slot = rng.randint(width, MAX_SLOT)
            await b.setup(width, slot)
            pins = offer()
            for _ in range(min(8, FRAMES - done)):
                b.context = f"random frame {done}"
                following = offer()
                await b.frame(pins, after=following, gaps=gaps)
                counts[width][pins[0]] += 1
                pins = following
                done += 1
            await b.finish()
    dut._log.info("Random frames per width [underflow, valid] = %s", counts)
