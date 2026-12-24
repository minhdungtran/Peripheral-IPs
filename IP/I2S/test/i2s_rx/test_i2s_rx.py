"""Black-box I2S RX regression for cocotb 2.x. Use the existing Makefile.

    make COCOTB_TEST_MODULES=test_i2s_rx
    I2S_SEED=0x789 I2S_FRAMES=1024 make COCOTB_TEST_MODULES=test_i2s_rx

The source knows each pair before serialization. At clk_i edge N the RX
samples the right LSB. After that same edge, valid_o is HIGH with both
complete words. A ready FIFO samples them at N+1 before valid_o clears,
even when BCLK has stopped. The RX has no ready input. A local sink checks
the FIFO-facing signals only. The actual FIFO requires an integration test.

While RX is enabled, sync_o immediately reflects a fall from the last
sampled WS, even between BCLK strobes. Only a sampled fall establishes
persistent sync. The following BCLK event captures the left MSB.
An unsampled low excursion must not start a frame or leave sync latched.
Check WIDTH_CODE against i2s_pkg. I2S_MAX_SLOT can limit the stress slots
if the integration specifies a maximum (default 65, minimum 32).

Assumptions: reset clears all outputs by the next clk_i rising edge.
Disable clears sync and valid and discards any incomplete frame, even in a gap.
Idle data need not be stable or zero. No malformed slots or live config
changes are required. The exact release/WS coincidence is tested separately.
"""

import os
import random
from itertools import product

import cocotb
from cocotb.triggers import ReadOnly, Timer


WIDTH_CODE = {16: 0b00, 24: 0b01, 32: 0b10}
SEED = int(os.getenv("I2S_SEED", "0x125B17"), 0)
RANDOM_FRAMES = int(os.getenv("I2S_FRAMES", "256"))
MAX_SLOT = int(os.getenv("I2S_MAX_SLOT", "65"))
if RANDOM_FRAMES < 1 or MAX_SLOT < 32:
    raise ValueError("Require I2S_FRAMES >= 1 and I2S_MAX_SLOT >= 32")


def random_frames(w, count, seed):
    rng = random.Random(seed)
    return [(rng.getrandbits(w), rng.getrandbits(w)) for _ in range(count)]


def extremes(w):
    sign = 1 << (w - 1)
    mask = 2 * sign - 1
    a = mask // 3
    return [
        (0, 0), (mask, mask), (0, mask), (mask, 0),
        (sign, sign - 1), (sign - 1, sign), (1, mask - 1),
        (sign | 1, sign - 2), (a, a ^ mask), (a ^ mask, a),
        (sign | 1, sign | 1), (sign | 1, sign | 1),
    ]


def extended(word, w, bits):
    signed = word - (1 << w) if word & (1 << (w - 1)) else word
    return signed & ((1 << bits) - 1)


def wire(t, pairs, w, slot, pad):
    """Event 0 announces the first left word. Its MSB is at event 1.

    At both WS transitions, SD still belongs to the previous slot.
    Negative times send an incomplete lead-in, with a sentinel at t=0.
    """
    ws = (t // slot) & 1
    frame, offset = divmod(t - 1, 2 * slot)
    channel, bit = divmod(offset, slot)
    if frame < 0:
        sd = int(t % 3 == 0)
    elif bit >= w:
        sd = pad if pad in (0, 1) else (bit ^ channel ^ frame) & 1
    else:
        word = pairs[frame][channel] if frame < len(pairs) else 0
        sd = (word >> (w - 1 - bit)) & 1
    return ws, sd


class Bench:
    def __init__(self, dut):
        self.dut = dut
        self.bits = len(dut.ld_o)
        assert self.bits == len(dut.rd_o) and self.bits >= max(WIDTH_CODE)
        for name in ("synced", "sync_o"):
            if hasattr(dut, name):
                self.sync = getattr(dut, name)
                break
        else:
            raise AssertionError("Expected the RX sync port 'synced' or 'sync_o'")
        self.cycles = self.events = self.checked = 0
        self.previous = None
        self.sampled_ws = 0
        self.fifo_captures = []
        self.case = "initialization"
        dut.clk_i.value = 0
        dut._log.info("seed=%#x frames=%d max_slot=%d sync=%s output_bits=%d",
                      SEED, RANDOM_FRAMES, MAX_SLOT, name, self.bits)

    def check(self, signal, expected, bits, label):
        raw = str(signal.value).lower()
        if raw != format(expected, f"0{bits}b"):
            got = hex(int(raw, 2)) if raw and set(raw) <= {"0", "1"} else raw
            raise AssertionError(
                f"{self.case} | {self.where} | {label}: expected {expected:#x}, "
                f"got {got} | seed={SEED:#x}"
            )

    def observe(self, sync, pair, phase, reset=False):
        self.check(self.dut.valid_o, int(pair is not None), 1, "valid_o " + phase)
        self.check(self.sync, sync, 1, "sync " + phase)
        if reset or pair is not None:
            left, right = (0, 0) if reset else pair
            self.check(self.dut.ld_o, left, self.bits, "ld_o " + phase)
            self.check(self.dut.rd_o, right, self.bits, "rd_o " + phase)

    async def tick(self, w, ws, sd, *, ce=1, en=1, rst_n=1, sync=0,
                   right_lsb=None, fifo_ready=False, probe=False, tag=""):
        """One clk_i cycle. right_lsb is the source pair completed THIS edge.

        Check that pair immediately after this edge and again just before
        the next one. fifo_ready only controls the local test sink.
        """
        d = self.dut
        self.cycles += 1
        self.events += ce
        self.where = (f"cycle={self.cycles} {tag} w={w} rst_n={rst_n} "
                      f"en={en} ce={ce} ws={ws} sd={sd}")
        pair = None
        if right_lsb is not None:
            assert en and rst_n and ce and sync
            pair = tuple(extended(x, w, self.bits) for x in right_lsb)
        d.rst_ni.value = rst_n
        d.rx_en_i.value = en
        d.data_width_i.value = WIDTH_CODE[w]
        d.bclk_rise_en_i.value = ce
        d.ws_i.value = ws
        d.sd_i.value = sd
        await Timer(4, unit="ns")
        # WS detection is combinational. Data and valid still belong to the
        # previous cycle until clk_i rises. Only release-on-fall has two
        # possible initial histories, and the choice must hold across the edge.
        if sync is None:
            raw = str(self.sync.value)
            assert raw in ("0", "1"), f"{self.case} {self.where}: sync={raw}"
            sync = int(raw)
        # sync is the persistent state predicted by the source timeline.
        # A low WS during a gap can temporarily raise the pin while the
        # last sampled WS stays high. Never feed this back into frame timing.
        gap_fall = en and rst_n and not ce and self.sampled_ws and not ws
        visible_sync = int(sync or gap_fall)
        if en and rst_n:
            self.observe(visible_sync, self.previous, "before rising")
        # A synchronous sink samples the old bus values before the rising
        # edge updates the RX registers. Use the actual pins for both words.
        if rst_n and fifo_ready and str(d.valid_o.value) == "1":
            self.fifo_captures.append((self.cycles, int(str(d.ld_o.value), 2),
                                       int(str(d.rd_o.value), 2)))
        d.clk_i.value = 1
        await ReadOnly()
        self.observe(visible_sync, pair, "after rising", reset=not rst_n)
        if not rst_n or not en:
            self.sampled_ws = 0
        elif ce:
            self.sampled_ws = ws
        if probe:
            await Timer(3, unit="ns")
            d.sd_i.value = 1 - sd
            # Only perturb WS after persistent synchronization.
            if sync:
                d.ws_i.value = 1 - ws
            await Timer(2, unit="ns")
        else:
            await Timer(5, unit="ns")
        d.clk_i.value = 0
        await Timer(1, unit="ns")
        self.observe(visible_sync, pair, "after falling", reset=not rst_n)
        self.previous = pair if en and rst_n else None
        self.checked += int(pair is not None)
        return sync

    async def reset(self, w, ws=0, en=0):
        self.case = "reset"
        for ce in (0, 1):
            await self.tick(w, ws, 1 - ce, en=en, rst_n=0, ce=ce)
        if not en:
            await self.tick(w, ws, 1, en=0)

    async def stream(self, w, pairs, *, slot=None, pad=0, lead=None,
                     cut=None, gap_cut=None, gaps=0, probe=False,
                     reset=True, label="stream"):
        """Send an incomplete lead-in followed by known stereo frames.

        lead is the number of enabled events before t=0. A cut is
        (kind, first_event, count). A gap_cut is (kind, next_event) and
        acts for just one system clock with CE low before next_event.
        gaps is a constant or a function of event number, evaluated before
        each event. No regular scenario releases reset/enable on WS falling.
        """
        slot = w if slot is None else slot
        p = 2 * slot
        lead = p - 1 if lead is None else lead
        assert w <= slot and pairs and 1 <= lead < p
        assert not (cut and gap_cut)
        if cut:
            kind, first, length = cut
            assert length > 0 and (first + length) % p != 0
        if gap_cut:
            kind, resume = gap_cut
            assert resume % p != 0
        if cut or gap_cut:
            assert kind in ("disable", "reset")
        if reset:
            await self.reset(w, ws=0)
        self.case = f"{label} slot={slot} lead={lead} cut={cut} gap_cut={gap_cut}"
        # A right LSB at t = boundary + slot + w asserts valid immediately
        # after that sample edge. A tight slot also starts the next frame.
        lsb_offset = slot + w
        completions = {}
        locked = 0
        before = self.checked
        last = (len(pairs) - 1) * p + lsb_offset + 3
        for t in range(1 - p if reset else -lead, last + 1):
            ws, sd = wire(t, pairs, w, slot, pad)
            tag = f"t={t} frame={t // p} phase={t % p}/{p}"
            en = int(t >= -lead)
            rst_n = 1
            if cut and first <= t < first + length:
                en, rst_n = int(kind != "disable"), int(kind != "reset")
            if not en or not rst_n:
                locked = 0
                completions.clear()
            if gap_cut and t == resume:
                locked = 0
                completions.clear()
                await self.tick(w, 1 - ws, 1 - sd, ce=0, en=int(kind != "disable"),
                                rst_n=int(kind != "reset"), tag=tag + " gap cut")
            count = gaps(t) if callable(gaps) else gaps
            for i in range(count):
                # WS can change sync_o, but no serial bit is consumed here.
                await self.tick(w, ws ^ ((count - i) & 1), 1 - sd, ce=0,
                                en=en, rst_n=rst_n, sync=locked, tag=f"{tag} gap={i}")
            if en and rst_n and t % p == 0:
                locked = 1
                if 0 <= t // p < len(pairs):
                    completions[t + lsb_offset] = pairs[t // p]
            await self.tick(w, ws, sd, en=en, rst_n=rst_n, sync=locked,
                            right_lsb=completions.pop(t, None), probe=probe, tag=tag)
        assert not completions
        assert self.checked > before, f"{self.case}: no recovery frame"
        if not (cut or gap_cut):
            assert self.checked - before == len(pairs)

    def summary(self):
        self.dut._log.info("Checked %d clk_i cycles, %d strobes, %d stereo pairs",
                           self.cycles, self.events, self.checked)


@cocotb.test()
async def test_extremes_and_continuous_frames(dut):
    """Signed limits, -1, zero, opposite signs and repeated pairs at full rate."""
    tb = Bench(dut)
    for w in WIDTH_CODE:
        await tb.stream(w, extremes(w), label="sign extension")
    tb.summary()


@cocotb.test()
async def test_every_msb_lsb_combination(dut):
    """All 16 assignments to the first and last bits of each stereo pair."""
    tb = Bench(dut)
    for w in WIDTH_CODE:
        hi = 1 << (w - 1)
        pairs = [(lm * hi | 0x2a0 | ll, rm * hi | 0x154 | rl)
                 for lm, ll, rm, rl in product((0, 1), repeat=4)]
        await tb.stream(w, pairs, label="boundary bits")
    tb.summary()


@cocotb.test()
async def test_walking_bits(dut):
    """Move a single one and a single zero through every bit of both channels."""
    tb = Bench(dut)
    for w in WIDTH_CODE:
        mask = (1 << w) - 1
        pairs = []
        for i in range(w):
            bit = 1 << i
            pairs.extend([(bit, 0), (0, bit), (mask ^ bit, mask), (mask, mask ^ bit)])
        await tb.stream(w, pairs, label="walking bits")
    tb.summary()


@cocotb.test()
async def test_rising_edge_sampling(dut):
    """Invert WS and SD around falling clk_i edges between sample events."""
    tb = Bench(dut)
    for w in WIDTH_CODE:
        await tb.stream(w, random_frames(w, 10, SEED + w), probe=True,
                        label="edge sensitivity")
    tb.summary()


@cocotb.test()
async def test_padded_slots(dut):
    """Check all typical widths, one pad bit, odd lengths and long padding."""
    tb = Bench(dut)
    for w in WIDTH_CODE:
        for slot in sorted({w + 1, 24, 31, 32, 33, 48, 63, 64, MAX_SLOT}):
            if w < slot <= MAX_SLOT:
                for pad in (0, 1, "alternating"):
                    await tb.stream(w, extremes(w), slot=slot, pad=pad,
                                    label=f"padding={pad}")
    tb.summary()


@cocotb.test()
async def test_gapped_bclk_and_valid_width(dut):
    """Valid clears at the first clk_i edge of a 257-cycle BCLK pause."""
    tb = Bench(dut)
    for w in WIDTH_CODE:
        for slot in sorted({w, 32, MAX_SLOT}):
            p = 2 * slot
            after_lsb = slot + w + 1
            pauses = {0: 7, 1: 9, slot: 17, slot + 1: 3, slot + w: 13,
                      after_lsb: 257, after_lsb + 1: 129, p + after_lsb: 31}
            await tb.stream(w, extremes(w)[3:7], slot=slot, pad="alternating",
                            gaps=lambda t: pauses.get(t, 0), label="pause")
            await tb.stream(w, extremes(w)[3:7], slot=slot, pad=1,
                            gaps=2, label="one BCLK event per three clocks")
    tb.summary()


@cocotb.test()
async def test_valid_and_fifo_capture_with_bclk_stopped(dut):
    """Verify the registered pulse and the exact pre-edge FIFO sample.

    With BCLK stopped after each right LSB, accept frames 0 and 2. Frame 1
    has ready high at pulse assertion but low at capture. No retry is legal.
    """
    tb = Bench(dut)
    for w in WIDTH_CODE:
        for slot in sorted({w, 32}):
            await tb.reset(w, ws=1)
            tb.case = f"FIFO timing w={w} slot={slot}"
            await tb.tick(w, 1, 0, tag="sample high WS")
            # The accepted pairs differ only in the final right-channel bit.
            # A stale shift register or a missing last bit must fail.
            sign = 1 << (w - 1)
            pairs = [(sign, sign | 1), (sign - 1, 1), (sign, sign)]
            lsbs = {2 * slot * i + slot + w: i for i in range(len(pairs))}
            tb.fifo_captures.clear()
            expected = []
            for t in range(max(lsbs) + 1):
                ws, sd = wire(t, pairs, w, slot, "alternating")
                i = lsbs.get(t)
                await tb.tick(w, ws, sd, sync=1, fifo_ready=(i != 0), tag=f"t={t}",
                              right_lsb=pairs[i] if i is not None else None)
                if i is None:
                    continue
                n = tb.cycles
                if i != 1:
                    left, right = (extended(x, w, tb.bits) for x in pairs[i])
                    expected.append((n + 1, left, right))
                # Ready changes between assertion and capture on frames 0/1.
                for delay, ready in enumerate((i != 1, True, True), 1):
                    await tb.tick(w, ws, 1 - sd, ce=0, sync=1, fifo_ready=ready,
                                  tag=f"frame={i} LSB+{delay} ready={int(ready)}")
                assert tb.fifo_captures == expected, (
                    f"{tb.case} frame={i} expected (edge, left, right) {expected}, "
                    f"got {tb.fifo_captures}"
                )
    tb.summary()


@cocotb.test()
async def test_immediate_falling_ws_sync(dut):
    """Detect the fall before clk_i rises and skip its SD bit in both polarities."""
    tb = Bench(dut)
    for w in WIDTH_CODE:
        for msb in (0, 1):
            await tb.reset(w)
            tb.case = f"immediate sync, left MSB={msb}"
            await tb.tick(w, 0, 0, tag="initial low")
            await tb.tick(w, 1, 1, tag="rising WS cannot sync")
            await tb.tick(w, 1, 0, tag="sampled high")
            await tb.tick(w, 0, 1 - msb, sync=1, tag="falling WS, ignore SD")
            for gap in range(5):
                await tb.tick(w, 0, 1 - msb, ce=0, sync=1, tag=f"hold {gap}")
            pair = ((msb << (w - 1)) | 0x123, 0x4567)
            for t in range(1, 2 * w + 3):
                ws, sd = wire(t, [pair], w, w, 0)
                await tb.tick(w, ws, sd, sync=1, tag=f"t={t}",
                              right_lsb=pair if t == 2 * w else None)
            await tb.tick(w, 0, 0, ce=0, en=0, tag="clear on disable")
    tb.summary()


@cocotb.test()
async def test_no_false_sync(dut):
    """Unsampled WS falls may raise sync_o but must not start reception."""
    tb = Bench(dut)
    for w in WIDTH_CODE:
        for initial in (0, 1):
            await tb.reset(w, initial)
            tb.case = f"waiting for WS fall, initial={initial}"
            if initial:
                # Establish enabled history before injecting a low excursion.
                await tb.tick(w, 1, 0, tag="sample initial high")
            for t in range(5 * w):
                ws = int(initial or t >= 2 * w)
                await tb.tick(w, 1 - ws, t & 1, ce=0, tag=f"noise {t}")
                await tb.tick(w, ws, t & 1, tag=f"wait {t}")
            await tb.stream(w, extremes(w)[2:5], reset=False, lead=1, label="late sync")
    tb.summary()


@cocotb.test()
async def test_ws_fall_between_strobes(dut):
    """Check temporary sync, withdrawal, then a sustained fall and first frame."""
    tb = Bench(dut)
    for w in WIDTH_CODE:
        await tb.reset(w, ws=1)
        tb.case = f"WS between strobes w={w}"
        await tb.tick(w, 1, 0, tag="sample high")
        for duration in (1, 5):
            for i in range(duration):
                await tb.tick(w, 0, i & 1, ce=0, tag=f"temporary high sync {i}")
            await tb.tick(w, 1, 1, ce=0, tag="withdraw fall before strobe")
            await tb.tick(w, 1, 0, tag="still waiting for sampled fall")
        for i in range(3):
            await tb.tick(w, 0, 1, ce=0, tag="WS falls ahead of strobe")
        await tb.tick(w, 0, 1, sync=1, tag="sample fall, ignore SD")
        pair = (0x1235, (1 << (w - 1)) | 3)
        for t in range(1, 2 * w + 3):
            ws, sd = wire(t, [pair], w, w, 0)
            await tb.tick(w, ws, sd, ce=0, sync=1, tag=f"setup t={t}")
            await tb.tick(w, ws, sd, sync=1, tag=f"sample t={t}",
                          right_lsb=pair if t == 2 * w else None)
        await tb.tick(w, 0, 0, en=0, ce=0, tag="disable")
    tb.summary()


@cocotb.test()
async def test_enabled_during_reset(dut):
    """Release reset with RX already high, starting in either WS state."""
    tb = Bench(dut)
    for w in WIDTH_CODE:
        for initial in (0, 1):
            await tb.reset(w, initial, en=1)
            lead = w - 1 if initial else 2 * w - 1
            await tb.stream(w, extremes(w)[2:6], reset=False, lead=lead,
                            label=f"enabled at reset release WS={initial}")
    tb.summary()


@cocotb.test()
async def test_enable_phase_sweep(dut):
    """Enable at every non-falling phase. No partial lead-in may escape."""
    tb = Bench(dut)
    for w in WIDTH_CODE:
        for lead in range(1, 2 * w):
            pairs = random_frames(w, 2, SEED + 100 * w + lead)
            await tb.stream(w, pairs, lead=lead, label="enable phase")
    tb.summary()


@cocotb.test()
async def test_release_on_ws_fall(dut):
    """First active event is low after WS was high only while inactive.

    The spec does not say whether WS history survives inactivity. Accept
    immediate sync or waiting for the next observed fall, then enforce
    the ENTIRE corresponding schedule, including the first frame's data.
    """
    tb = Bench(dut)
    for w in WIDTH_CODE:
        p = 2 * w
        pairs = extremes(w)[3:6]
        for kind in ("disable", "reset"):
            await tb.reset(w, ws=1, en=int(kind == "reset"))
            tb.case = f"WS falling at {kind} release"
            immediate = await tb.tick(w, 0, 1, sync=None, tag="t=0")
            dut._log.info("%s w=%d immediate_sync=%d", tb.case, w, immediate)
            completions = {p * (f + 1): pair for f, pair in enumerate(pairs)
                           if f or immediate}
            for t in range(1, len(pairs) * p + 4):
                ws, sd = wire(t, pairs, w, w, 0)
                await tb.tick(w, ws, sd, sync=int(immediate or t >= p),
                              right_lsb=completions.get(t), tag=f"t={t}")
    tb.summary()


async def interrupt_sweep(dut, kind):
    tb = Bench(dut)
    for w in WIDTH_CODE:
        for slot in sorted({w, 32}):
            p = 2 * slot
            for phase in range(p):
                length = 2 if phase == p - 1 else 1
                pairs = random_frames(w, 4, SEED + slot * 1000 + phase)
                await tb.stream(w, pairs, slot=slot, pad="alternating",
                                cut=(kind, p + phase, length), label=f"phase={phase}")
            await tb.stream(w, random_frames(w, 7, SEED - w), slot=slot,
                            cut=(kind, p + 3, 3 * p), label=f"long {kind}")
    tb.summary()


@cocotb.test()
async def test_disable_and_resynchronize(dut):
    """Disable at every phase, including right LSB, valid and padding."""
    await interrupt_sweep(dut, "disable")


@cocotb.test()
async def test_reset_and_resynchronize(dut):
    """Reset with RX high at every phase and check the first recovered pair."""
    await interrupt_sweep(dut, "reset")


@cocotb.test()
async def test_abort_without_bclk(dut):
    """A one-clk_i reset or disable entirely between strobes must take effect."""
    tb = Bench(dut)
    for w in WIDTH_CODE:
        for slot in sorted({w, 32}):
            p = 2 * slot
            lsb = slot + w
            for kind in ("disable", "reset"):
                for t in sorted({1, w, slot + 1, lsb, lsb + 1, lsb + 2}):
                    if t % p == 0:
                        continue  # avoid ambiguous release exactly at falling WS
                    await tb.stream(w, extremes(w)[4:8], slot=slot, pad=1,
                                    gap_cut=(kind, t), label="CE=0 abort")
    tb.summary()


@cocotb.test()
async def test_reconfigure_while_disabled(dut):
    """All nine directed width transitions, without resetting between them."""
    tb = Bench(dut)
    await tb.reset(16)
    for old, new in product(WIDTH_CODE, repeat=2):
        for w in (old, new):
            await tb.tick(w, 0, 1, en=0, ce=0, tag="configure while disabled")
            await tb.stream(w, extremes(w)[2:6], reset=False, slot=32,
                            label=f"config {old}->{new}")
            await tb.tick(w, 0, 0, en=0, ce=0, tag="disable before change")
    tb.summary()


@cocotb.test()
async def test_reconfigure_with_pending_frame(dut):
    """Disable after a valid pair, change width and check for stale replays."""
    tb = Bench(dut)
    for old, new in product(WIDTH_CODE, repeat=2):
        if old == new:
            continue
        for also_reset in (0, 1):
            await tb.reset(old, ws=1)
            tb.case = f"after valid {old}->{new} simultaneous_reset={also_reset}"
            # Deliver both frames, then stop BCLK while the second is valid.
            pairs = extremes(old)[4:6]
            await tb.tick(old, 1, 0, tag="sample high WS")
            completions = {2 * old: pairs[0], 4 * old: pairs[1]}
            for t in range(4 * old + 1):
                ws, sd = wire(t, pairs, old, old, 0)
                await tb.tick(old, ws, sd, sync=1, tag=f"t={t}",
                              right_lsb=completions.get(t))
            # No sampled BCLK between the final bit and reconfiguration.
            await tb.tick(old, 0, 1, ce=0, en=0, rst_n=1 - also_reset)
            await tb.tick(new, 0, 0, ce=0, en=0)
            for i in range(5):
                await tb.tick(new, i & 1, i & 1, ce=0, tag="rearmed without BCLK")
            await tb.stream(new, extremes(new)[6:9], reset=False,
                            label=f"after valid {old}->{new} reset={also_reset}")
    tb.summary()


@cocotb.test()
async def test_random_continuous(dut):
    """Reproducible, independent left/right data at maximum event rate."""
    tb = Bench(dut)
    for w in WIDTH_CODE:
        await tb.stream(w, random_frames(w, RANDOM_FRAMES, SEED ^ w), label="random")
    tb.summary()


@cocotb.test()
async def test_random_strobes_and_padding(dut):
    """Mix consecutive strobes, variable pauses and changing padding data."""
    tb = Bench(dut)
    for w in WIDTH_CODE:
        rng = random.Random(SEED + 700 * w)
        for slot in sorted({w, 32, MAX_SLOT}):
            pairs = random_frames(w, max(8, RANDOM_FRAMES // 8), SEED ^ (w * 256 + slot))
            await tb.stream(w, pairs, slot=slot, pad="alternating", probe=True,
                            gaps=lambda t: rng.choice((0, 0, 0, 1, 2, 3, 7)),
                            label="jitter")
    tb.summary()
