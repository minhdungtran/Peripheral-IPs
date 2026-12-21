"""Black-box I2S receiver regression for cocotb 2.x.

Only the ports in i2s_rx are used. Frame values are known before serialization.
The scoreboard schedules transfers from the source timeline, never DUT outputs.
Run with the supplied Makefile or COCOTB_TEST_MODULES=test_i2s_rx.
"""

import os
import random
from itertools import product

import cocotb
from cocotb.triggers import ReadOnly, Timer


# Adjust these three codes if i2s_pkg uses a different enum encoding.
WIDTH_CODE = {16: 0b00, 24: 0b01, 32: 0b10}
SEED = int(os.getenv("I2S_SEED", "0x125B17"), 0)
RANDOM_FRAMES = int(os.getenv("I2S_FRAMES", "256"))
if RANDOM_FRAMES < 1:
    raise ValueError("I2S_FRAMES must be positive")


def random_frames(width, count, seed):
    rng = random.Random(seed)
    return [(rng.getrandbits(width), rng.getrandbits(width)) for _ in range(count)]


def extremes(width):
    """Raw two's-complement bit patterns, including min, max and -1."""
    sign = 1 << (width - 1)
    mask = 2 * sign - 1
    a = mask // 3
    return [
        (0, 0), (mask, mask), (0, mask), (mask, 0),
        (sign, sign - 1), (sign - 1, sign), (1, mask - 1),
        (sign | 1, sign - 2), (a, a ^ mask), (a ^ mask, a),
        (sign | 1, sign | 1), (sign | 1, sign | 1),
    ]


def wire(t, frames, width, slot, pad):
    """Return WS and SD at rising edge t. Edge 0 announces frame 0.

    WS looks ahead by one bit. SD still belongs to the preceding slot at
    *both* transitions. At t=0 the previous right bit is a sentinel.
    """
    ws = (t // slot) & 1
    frame, pos = divmod(t - 1, 2 * slot)
    channel, bit = divmod(pos, slot)
    if frame < 0:
        sd = 1
    elif bit >= width:
        sd = pad
    else:
        word = frames[frame][channel] if frame < len(frames) else 0
        sd = (word >> (width - 1 - bit)) & 1
    return ws, sd


class Bench:
    def __init__(self, dut):
        self.dut = dut
        self.cycle = 0
        self.frames_checked = 0
        self.context = "initialization"
        assert len(dut.ld_o) == len(dut.rd_o) >= max(WIDTH_CODE), (
            "Expected equal left/right ports supporting 32-bit samples. "
            "Check CFG.MAX_DATA_WIDTH and WIDTH_CODE."
        )
        dut.bclk_rise_en_i.value = 1
        dut.clk_i.value = 0
        dut.rst_ni.value = 0
        dut.rx_en_i.value = 0
        dut.ws_i.value = 0
        dut.sd_i.value = 0
        dut.data_width_i.value = WIDTH_CODE[16]
        dut._log.info("I2S_SEED=%#x, I2S_FRAMES=%d", SEED, RANDOM_FRAMES)

    def check(self, signal, expected, bits, label):
        # Inspect exactly the specified bits. Unknowns there must fail.
        raw = str(signal.value).lower()[-bits:]
        wanted = format(expected, f"0{bits}b")
        if raw != wanted:
            actual = f"0x{int(raw, 2):0{(bits + 3)//4}x}" if set(raw) <= {"0", "1"} else raw
            raise AssertionError(
                f"{self.context} | {label} expected 0x{expected:0{(bits + 3)//4}x}, "
                f"got {actual} | seed={SEED:#x}"
            )

    def check_transfer(self, width, expected, phase):
        self.check(self.dut.valid_o, int(expected is not None), 1, f"valid_o ({phase})")
        if expected is not None:
            left, right = expected
            self.check(self.dut.ld_o, left, width, f"ld_o ({phase})")
            self.check(self.dut.rd_o, right, width, f"rd_o ({phase})")

    async def tick(self, width, ws, sd, *, en=1, rst=1, sync=None,
                   expected=None, location="", edge_probe=False):
        """Drive on BCLK low. Observe once all rising-edge updates settle."""
        d = self.dut
        self.cycle += 1
        self.context = (f"cycle={self.cycle} width={width} {location} "
                        f"rst_n={rst} en={en} WS={ws} SD={sd}")
        d.rst_ni.value = rst
        d.rx_en_i.value = en
        d.data_width_i.value = WIDTH_CODE[width]
        d.ws_i.value = ws
        d.sd_i.value = sd
        await Timer(5, unit="ns")
        d.clk_i.value = 1
        await ReadOnly()
        if rst:
            self.check_transfer(width, expected, "after rising edge")
            if sync is not None:
                self.check(d.sync_o, sync, 1, "synced")
            if expected is not None:
                self.frames_checked += 1
        if edge_probe:
            # Place the opposite value around falling BCLK, well away from
            # either rising edge. A falling-edge sampler sees the wrong bit.
            await Timer(3, unit="ns")
            d.sd_i.value = 1 - sd
            await Timer(2, unit="ns")
        else:
            await Timer(5, unit="ns")
        d.clk_i.value = 0
        await Timer(1, unit="ns")
        if rst:
            self.check_transfer(width, expected, "after falling edge")

    async def reset(self, width, ws=0):
        for bit in (1, 0):
            await self.tick(width, ws, bit, en=0, rst=0, location="reset")
        await self.tick(width, ws, 1, en=0, location="disabled after reset")

    async def stream(self, width, frames, *, slot=None, start=1,
                     cut=None, reset=True, pad=0, edge_probe=False, label=""):
        """Drive one continuous stream. Frame 0 is an incomplete lead-in.

        start is the first enabled edge. cut=(kind, first, length) injects
        a reset or disable interval. No enable edge coincides with WS falling.
        The final two extra clocks detect a late or stretched valid pulse.
        """
        slot = width if slot is None else slot
        period = 2 * slot
        assert 1 <= start < period and width <= slot and len(frames) >= 2
        if reset:
            await self.reset(width)
        if cut:
            kind, first, length = cut
            assert kind in ("reset", "disable") and length > 0
            assert (first + length) % period != 0
        else:
            kind, first, length = "", -1, 0

        # The right LSB of frame f is at f*period + slot + width.
        # A complete, uninterrupted frame is due exactly one rising edge later.
        due = {}
        for f, pair in enumerate(frames):
            boundary = f * period
            valid_edge = boundary + slot + width + 1
            interrupted = first <= valid_edge and first + length > boundary
            if boundary > start and not interrupted:
                due[valid_edge] = pair
        assert due, "Scenario must include at least one intact recovery frame"
        last = (len(frames) - 1) * period + slot + width + 3
        before = self.frames_checked
        waiting = True
        for t in range(last + 1):
            ws, sd = wire(t, frames, width, slot, pad)
            interrupted = first <= t < first + length
            rst = int(not (interrupted and kind == "reset"))
            en = int(t >= start and not (interrupted and kind == "disable"))
            sync = None
            if not rst or not en:
                waiting = True
            elif waiting:
                # Only first assertion is specified. Pulse and held outputs
                # are both accepted once a true falling WS edge was seen.
                sync = int(t % period == 0)
                waiting = not sync
            await self.tick(
                width, ws, sd, rst=rst, en=en, sync=sync, expected=due.get(t),
                edge_probe=edge_probe,
                location=(f"{label} slot={slot} t={t} frame={(t-1)//period} "
                          f"position={(t-1)%period+1}/{period} start={start} cut={cut}"),
            )
        assert self.frames_checked - before == len(due)

    def summary(self):
        self.dut._log.info("Checked %d bclk_rise_en_i edges and %d complete stereo frames",
                           self.cycle, self.frames_checked)


@cocotb.test()
async def test_extremes_and_continuous_frames(dut):
    """Zero, all ones, signed limits, asymmetric and repeated stereo pairs."""
    tb = Bench(dut)
    for w in WIDTH_CODE:
        await tb.stream(w, [(1, 0)] + extremes(w), label="extremes")
    tb.summary()


@cocotb.test()
async def test_every_msb_lsb_combination(dut):
    """All 16 L/R MSB and LSB combinations. Catch WS-boundary bit loss."""
    tb = Bench(dut)
    for w in WIDTH_CODE:
        hi = 1 << (w - 1)
        pairs = [(0, hi)]
        for lm, ll, rm, rl in product((0, 1), repeat=4):
            pairs.append((lm * hi | 0x2a0 | ll, rm * hi | 0x154 | rl))
        await tb.stream(w, pairs, label="boundary bits")
    tb.summary()


@cocotb.test()
async def test_walking_bits(dut):
    """Walk a single one and a single zero through every bit of both channels."""
    tb = Bench(dut)
    for w in WIDTH_CODE:
        mask = (1 << w) - 1
        pairs = [(0, mask)]
        for i in range(w):
            bit = 1 << i
            pairs.extend([(bit, 0), (0, bit), (mask ^ bit, mask), (mask, mask ^ bit)])
        await tb.stream(w, pairs, label="walking bits")
    tb.summary()


@cocotb.test()
async def test_rising_edge_sampling(dut):
    """SD differs around falling edges. Only the rising-edge value counts."""
    tb = Bench(dut)
    for w in WIDTH_CODE:
        await tb.stream(w, random_frames(w, 10, SEED + w), edge_probe=True,
                        label="rising-edge sample")
    tb.summary()


@cocotb.test()
async def test_enabled_during_reset(dut):
    """Release reset with RX already high, starting in either WS state."""
    tb = Bench(dut)
    for w in WIDTH_CODE:
        for initial in (0, 1):
            for t in range(3):
                await tb.tick(w, initial, t & 1, rst=0, location="enabled in reset")
            # Start partway through a slot, with no transition at release.
            pairs = random_frames(w, 4, SEED + initial + w)
            for t in range(initial * w + 1, 8 * w + 4):
                ws, sd = wire(t, pairs, w, w, 0)
                frame, phase = divmod(t - 1, 2 * w)
                sync = int(t == 2 * w) if t <= 2 * w else None
                expected = pairs[frame - 1] if frame >= 2 and phase == 0 else None
                await tb.tick(w, ws, sd, sync=sync, expected=expected,
                              location=f"reset release WS={initial} t={t}")
    tb.summary()


@cocotb.test()
async def test_no_false_sync(dut):
    """Constant WS and a rising WS transition cannot start reception."""
    tb = Bench(dut)
    for w in WIDTH_CODE:
        for initial in (0, 1):
            await tb.reset(w, initial)
            for t in range(5 * w):
                ws = int(initial or t >= 2 * w)
                await tb.tick(w, ws, t & 1, sync=0, location=f"no falling WS t={t}")
            # A real falling transition must work even after the long wait.
            pairs = extremes(w)[:4]
            for t in range(2 * w * len(pairs) + 4):
                ws, sd = wire(t, pairs, w, w, 0)
                f, phase = divmod(t - 1, 2 * w)
                expected = pairs[f - 1] if f > 0 and phase == 0 else None
                await tb.tick(w, ws, sd, sync=1 if t == 0 else None,
                              expected=expected, location=f"after wait t={t}")
    tb.summary()


@cocotb.test()
async def test_enable_phase_sweep(dut):
    """Start at each unambiguous phase of either channel. Drop the lead-in."""
    tb = Bench(dut)
    for w in WIDTH_CODE:
        for start in range(1, 2 * w):
            pairs = random_frames(w, 3, SEED + 100 * w + start)
            await tb.stream(w, pairs, start=start, label="enable phase")
    tb.summary()


async def interrupt_sweep(dut, kind):
    tb = Bench(dut)
    for w in WIDTH_CODE:
        period = 2 * w
        for phase in range(period):
            # Interrupt each bit position including both LSBs. Extend by
            # one edge only when release would coincide with WS falling.
            first = 2 * period + phase
            length = 2 if phase == period - 1 else 1
            pairs = random_frames(w, 6, SEED + w * 1000 + phase)
            await tb.stream(w, pairs, cut=(kind, first, length),
                            label=f"{kind} sweep phase={phase}")
        # Ignore several complete frames and resume partway into a channel.
        await tb.stream(w, random_frames(w, 8, SEED - w),
                        cut=(kind, 2 * period + 3, 3 * period), label=f"long {kind}")
    tb.summary()


@cocotb.test()
async def test_disable_and_resynchronize(dut):
    """A disabled interval cancels partial data, including at the frame boundary."""
    await interrupt_sweep(dut, "disable")


@cocotb.test()
async def test_reset_and_resynchronize(dut):
    """Assert active-low reset during streaming, with enable still high."""
    await interrupt_sweep(dut, "reset")


@cocotb.test()
async def test_reconfigure_while_disabled(dut):
    """Every directed width transition without a global reset."""
    tb = Bench(dut)
    widths = list(WIDTH_CODE)
    await tb.reset(widths[0])
    for old, new in product(widths, repeat=2):
        for w in (old, new):
            await tb.tick(w, 0, 1, en=0, location="configure while disabled")
            await tb.stream(w, [(0, 1)] + extremes(w)[2:6], reset=False,
                            label=f"width transition {old}->{new}")
            await tb.tick(w, 0, 0, en=0, location="disable before width change")
    tb.summary()


@cocotb.test()
async def test_random_continuous(dut):
    """Long gapless streams with replayable, independent left/right samples."""
    tb = Bench(dut)
    for w in WIDTH_CODE:
        frames = random_frames(w, RANDOM_FRAMES + 1, SEED ^ w)
        await tb.stream(w, frames, label="random stream")
    tb.summary()


@cocotb.test(skip=os.getenv("I2S_PADDED", "0") != "1")
async def test_optional_padded_slots(dut):
    """Optional assumption: ignore trailing bits, pulse one edge after right LSB."""
    tb = Bench(dut)
    for w, slot in ((16, 24), (16, 32), (24, 32)):
        for pad in (0, 1):
            await tb.stream(w, [(0, 0)] + extremes(w), slot=slot, pad=pad,
                            label=f"padding={pad}")
    tb.summary()
