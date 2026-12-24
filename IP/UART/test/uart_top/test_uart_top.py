"""Port-only UART integration regression for cocotb 2.x.

Use your existing Makefile with COCOTB_TOPLEVEL=uart_top and
COCOTB_TEST_MODULES=test_uart_top. No other testbench files are required.

Interface
  tx_data_i carries W data bits. rx_data_o is the packed W+2 bit FIFO head
  {data, parity_error, framing_error}. Its low two bits never go on the wire.
  FIFO status uses rx_empty_o, rx_full_o, tx_empty_o and tx_full_o.

Protocol used here
  * Handshakes use settled pre-edge values. FIFO levels, serial output and
    status are checked again after nonblocking assignments have settled.
  * One LOW START, DATA_WIDTH bits LSB first, optional parity, one HIGH STOP.
    A bad STOP and/or parity bit still produces one tagged RX FIFO entry.
  * The first OS enable is the edge that enables a nonzero divisor. The
    first baud enable is the Nth OS enable. Reloading always happens with
    both directions idle and the divisor at zero for at least one edge.
  * TX takes a word on a baud tick and drives START one clock later.
    A queued successor starts without an extra idle bit. Disabling TX
    aborts the loaded or active word and drives idle HIGH immediately
    after the disabling edge. Disabling RX aborts the partial frame.
    Neither action flushes queued entries or disables the opposite path.
  * RX samples use a two-flop input synchronizer. Counting can include
    the detection edge or start on the next edge. The FIFO may accept a
    word on the STOP sample or one clock later. Follow a consistent choice
    per rate. Sample combinational overrun with the settled FIFO inputs
    before the write edge, or registered overrun after the same edge.
    Combinational mode checks synchronous events, not subcycle glitches.
  * Flush wins over queued data. No new TX offer is made during TX flush.
    A read from a full RX FIFO on the write edge can permit replacement
    or drop the new entry with overrun, according to the FIFO contract.

Optional environment settings, with defaults
  UART_TOP_DEPTH=auto        measure with TX disabled, cross-check RX
  UART_TOP_OS_MAP=pkg        0=13x, 1=16x. Use spec for the inverse mapping
  UART_TOP_HALF_13=auto      or 6 or 7
  UART_TOP_RX_LATENCY=auto   or 0 or 1 clocks from STOP sample to FIFO
  UART_TOP_TX_DELAY=1        or 0 or auto for other TX output pipelines
  UART_TOP_EXTRA_IDLE_BITS=0 maximum additional idle bits before launch
  UART_TOP_FULL_POLICY=auto  or replace or drop for full RX + same-edge pop
  UART_TOP_OVERRUN=comb      or registered for a registered status output
  UART_TOP_SEED=0x5EED       reproducible stimulus, accepts hex or decimal
  UART_TOP_RANDOM=64         mixed frames, in addition to directed tests
  UART_TOP_LONG=0            1 adds a full frame at the maximum divisor
                             (about 10 million clocks at 16-bit divisor)
"""

import os
import random
from collections import deque
from itertools import product
from typing import NamedTuple

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge, Timer


def setting(name, default, choices):
    value = os.getenv("UART_TOP_" + name, default).lower()
    if value not in choices:
        raise ValueError(f"UART_TOP_{name} must be one of {choices}")
    return value


def choices(name, values, default="auto"):
    v = setting(name, default, ["auto"] + [str(x) for x in values])
    return values if v == "auto" else (int(v),)


DEPTH = os.getenv("UART_TOP_DEPTH", "auto").lower()
OS_MAP = setting("OS_MAP", "pkg", ("pkg", "spec"))
OS_PIN = {13: 0, 16: 1} if OS_MAP == "pkg" else {13: 1, 16: 0}
HALVES = {13: choices("HALF_13", (6, 7)), 16: (8,)}
RX_LATENCY = choices("RX_LATENCY", (0, 1))
TX_DELAY = choices("TX_DELAY", (0, 1), "1")
EXTRA = int(os.getenv("UART_TOP_EXTRA_IDLE_BITS", "0"))
FULL_POLICY = setting("FULL_POLICY", "auto", ("auto", "replace", "drop"))
OVERRUN = setting("OVERRUN", "comb", ("comb", "registered"))
SEED = int(os.getenv("UART_TOP_SEED", "0x5EED"), 0)
RANDOM_COUNT = int(os.getenv("UART_TOP_RANDOM", "64"))
LONG = setting("LONG", "0", ("0", "1")) == "1"
if EXTRA < 0 or RANDOM_COUNT < 1:
    raise ValueError("Use a nonnegative idle allowance and positive random count")

MODES = {"N": (0, 0), "N1": (0, 1), "E": (1, 0), "O": (1, 1)}


class Word(NamedTuple):
    data: int
    pe: int = 0
    fe: int = 0


def serial(word, width, pen, odd):
    assert 0 <= word.data < (1 << width) and (pen or not word.pe)
    bits = [0] + [(word.data >> i) & 1 for i in range(width)]
    if pen:
        bits.append((sum(bits) & 1) ^ odd ^ int(word.pe))
    return bits + [1 ^ int(word.fe)]


class Bench:
    def __init__(self, dut):
        self.d = dut
        self.w = len(dut.tx_data_i)
        packed_width = len(dut.rx_data_o)
        if self.w < 1 or packed_width != self.w + 2:
            raise AssertionError(
                f"tx_data_i={self.w} bits, rx_data_o={packed_width} bits. "
                f"Expected {self.w + 2} RX bits packed as {{data, parity_error, framing_error}}"
            )
        dut._log.info("TX width %d, RX data [%d:2], parity_error [1], framing_error [0]",
                      self.w, packed_width - 1)
        self.mask = (1 << self.w) - 1
        self.alt = sum(1 << i for i in range(0, self.w, 2))
        self.maxdiv = (1 << len(dut.divisor_i)) - 1
        self.depth = None
        self.n, self.mode, self.div = 16, "N", 0
        self.txen = self.rxen = False
        self.epoch = None
        self.c = 0
        self.case = "initialization"
        self.history = deque(maxlen=8)
        self.rng = random.Random(SEED)
        self.tx_delays = set(TX_DELAY)
        self.rx_policies = {n: set(product((2, 3), HALVES[n], RX_LATENCY))
                            for n in (13, 16)}
        self.full_policy = FULL_POLICY
        self.sent = self.accepted = self.received = self.consumed = self.drops = 0
        self.source = deque()
        self.tq, self.rq = deque(), deque()
        self.pending = self.active = self.deadline = self.incoming = None
        self.line = 1
        self.loop = False
        self.last_start = self.last_end = self.last_push = None
        self.last_drop = self.last_read = self.last_sent = None
        self.aborted = 0
        self.last_rx = None
        self.prev_drive = {}

    @property
    def bit(self):
        return self.n * self.div

    @property
    def frame_time(self):
        return (self.w + 2 + MODES[self.mode][0]) * self.bit

    def word(self, i):
        return (self.alt + i * 0x9D) & self.mask

    def wire(self, word):
        return serial(word, self.w, *MODES[self.mode])

    def fail(self, reason):
        event = None
        if self.incoming:
            event = (self.incoming["word"], sorted(set(self.incoming["cycles"].values())))
        signals = ("tx_bit_o", "tx_ready_o", "tx_level_o", "rx_valid_o",
                   "rx_level_o", "rx_data_o", "rx_empty_o", "rx_full_o",
                   "rx_overrun_o")
        observed = " ".join(f"{name}={getattr(self.d, name).value}" for name in signals)
        raise AssertionError(
            f"{self.case} | cycle={self.c}, seed={SEED:#x}, width={self.w}, "
            f"depth={self.depth}, {self.n}x, div={self.div}, mode={self.mode}, "
            f"tx_en={int(self.txen)}, rx_en={int(self.rxen)}\n{reason}\n"
            f"observed: {observed}\n"
            f"TX queue={list(self.tq)[:10]}, loaded={self.pending}, active={self.active}, "
            f"last TX={self.last_sent}\nRX queue={list(self.rq)[:8]}, "
            f"incoming (word, write cycles)={event}, last RX={self.last_rx}\n"
            f"recent (cycle, RX, offer, tx_ready, rx_ready, tx_flush, rx_flush): "
            f"{list(self.history)}"
        )

    def require(self, ok, reason):
        if not ok:
            self.fail(reason)

    def read(self, name):
        v = getattr(self.d, name).value
        if not getattr(v, "is_resolvable", True):
            self.fail(f"{name} contains X/Z: {v}")
        try:
            return int(v)
        except (ValueError, TypeError, OverflowError):
            self.fail(f"{name} cannot be read: {v}")

    def check(self, name, expected):
        value = self.read(name)
        if value != expected:
            self.fail(f"{name}={value}, expected {expected}")

    def rx_word(self):
        # Read the entire FIFO head once, so data and flags always stay together.
        packed = self.read("rx_data_o")
        return Word(data=packed >> 2, pe=(packed >> 1) & 1, fe=packed & 1)

    def drive(self, rst, rx, offer, ready, tf, rf):
        pe, odd = MODES[self.mode]
        pins = dict(rst_ni=int(not rst), rx_bit_i=rx, tx_valid_i=int(offer is not None),
                    rx_ready_i=int(ready), tx_en_i=int(self.txen), rx_en_i=int(self.rxen),
                    parity_en_i=pe, parity_odd_i=odd, divisor_i=self.div, os_i=OS_PIN[self.n],
                    tx_flush_i=int(tf), rx_flush_i=int(rf))
        for name, value in pins.items():
            if self.prev_drive.get(name) != value:
                getattr(self.d, name).value = value
                self.prev_drive[name] = value
        # Poison the data bus when valid is LOW to catch live-data sampling.
        data = offer if offer is not None else (self.c ^ self.alt) & self.mask
        if self.prev_drive.get("data") != data:
            self.d.tx_data_i.value = data
            self.prev_drive["data"] = data

    @classmethod
    async def start(cls, dut):
        b = cls(dut)
        b.drive(True, 1, None, False, False, False)
        cocotb.start_soon(Clock(dut.clk_i, 10, "ns").start(start_high=False))
        await b.reset()
        b.case = "measure FIFO capacity with both directions and baud clock disabled"
        level_width = len(dut.tx_level_o)
        assert len(dut.rx_level_o) == level_width
        limit = (1 << level_width) - 1
        while not b.read("tx_full_o"):
            b.require(len(b.tq) < limit, "TX full flag did not assert within level range")
            await b.step(offer=b.word(len(b.tq)))
        b.depth = len(b.tq)
        b.require(b.depth > 0 and b.depth.bit_length() == level_width,
                  "Measured depth disagrees with $clog2(FIFO_DEPTH + 1)")
        if DEPTH != "auto":
            b.require(b.depth == int(DEPTH, 0), f"Expected FIFO depth {DEPTH}")
        await b.step(tf=True)
        await b.step()
        dut._log.info("UART top width=%d, depth=%d, os_i=%s, TX pin delay=%s, seed=%#x",
                      b.w, b.depth, OS_PIN, TX_DELAY, SEED)
        return b

    def inspect_head(self, cycle):
        # A fall-through RX FIFO can expose an incoming word before it is stored.
        valid = self.read("rx_valid_o")
        if self.rq:
            self.require(valid, "Queued RX word lost valid, including during backpressure")
            expected = self.rq[0]
        elif valid:
            e = self.incoming
            self.require(e and cycle in e["cycles"].values(),
                         "RX valid asserted without a queued or arriving word")
            expected = e["word"]
        else:
            return 0
        got = self.rx_word()
        self.require(got == expected, f"RX head {got}, expected {expected}")
        return valid

    def check_status(self, rf=False, tf=False):
        for side, q in (("tx", self.tq), ("rx", self.rq)):
            self.check(side + "_level_o", len(q))
            if self.depth is not None:
                self.require(len(q) <= self.depth, f"{side} FIFO exceeded capacity")
                self.check(side + "_full_o", int(len(q) == self.depth))
            if side == "rx" and not q and self.read("rx_valid_o"):
                continue  # fall-through, checked against the arriving word below
            self.check(side + "_empty_o", int(not q))
        if not rf:
            self.inspect_head(self.c + 1)
        if not tf and not self.read("tx_full_o"):
            self.check("tx_ready_o", 1)

    def plan_rx(self, word, start, discard=False):
        assert self.rxen and self.div and self.epoch is not None and not self.incoming
        pen, _ = MODES[self.mode]
        cycles = {}
        for policy in self.rx_policies[self.n]:
            sync, half, lag = policy
            earliest = start + sync
            first = earliest + (self.epoch - earliest) % self.div
            stop = first + ((1 + self.w + pen) * self.n + half - 1) * self.div
            cycles[policy] = stop + lag
        self.incoming = dict(word=word, cycles=cycles, discard=discard)

    def collision(self, outcome):
        if self.full_policy == "auto":
            self.full_policy = outcome
            self.d._log.info("Observed full RX FIFO + pop policy: %s", outcome)
        self.require(self.full_policy == outcome,
                     f"Full FIFO + pop used {outcome}, expected {self.full_policy}")

    def rx_edge(self, pop, rf, over):
        e, c = self.incoming, self.c
        old = len(self.rq)
        full = old == self.depth
        if over:
            self.require(self.last_drop != c - 1, "Overrun stretched past one clock")
            self.require(not rf and e and not e["discard"],
                         f"Unexpected {OVERRUN} overrun, flush={int(rf)}")
        if rf:
            self.rq.clear()
            self.check("rx_level_o", 0)
            if e and e["discard"] and c in e["cycles"].values():
                self.incoming = None
            return
        if pop:
            self.consumed += 1
            self.last_read = self.rq.popleft() if self.rq else e["word"]
        push = self.read("rx_level_o") - old + pop
        self.require(push in (0, 1), "RX level changed without a legal read/write")
        if push:
            self.require(e and not e["discard"] and c in e["cycles"].values(),
                         "Unexpected, early, late or flushed RX write")
            self.require(not over, "RX write and overrun for the same frame")
            if full:
                self.require(pop, "Full RX FIFO overwrote an unread entry")
                self.collision("replace")
            if old or not pop:
                self.rq.append(e["word"])
            self.rx_policies[self.n] = {p for p, when in e["cycles"].items() if when == c}
            self.received += 1
            self.last_push, self.last_rx = c, e["word"]
            self.incoming = None
        elif e:
            when = set(e["cycles"].values())
            if over:
                self.require(full and c in when, "Overrun outside a full-FIFO completion")
                if pop:
                    self.collision("drop")
                self.rx_policies[self.n] = {p for p, t in e["cycles"].items() if t == c}
                self.drops += 1
                self.last_drop = c
                self.incoming = None
            elif c >= max(when):
                self.fail(f"Missing {OVERRUN} RX overrun" if full else "Missing RX FIFO write")

    def tx_edge(self, take, offer, tf):
        c, b = self.c, self.bit
        queued_before = bool(self.tq)
        self.line = self.read("tx_bit_o")
        if self.active and c == self.active[1]:
            self.last_end = c
            self.last_sent = self.active[2]
            self.sent += 1
            self.active = None
        if not self.txen:
            # Only words already taken by the serializer are discarded.
            # Still score software writes, FIFO levels and flush below.
            self.aborted += int(self.active is not None) + int(self.pending is not None)
            self.active = self.pending = self.deadline = None
            self.require(self.line == 1, "TX disable must return the pin HIGH on this edge")
        if tf:
            self.tq.clear()
            self.check("tx_level_o", 0)
            if self.pending is None:
                self.deadline = None
        else:
            if take:
                self.tq.append(offer)
                self.accepted += 1
            pop = len(self.tq) - self.read("tx_level_o")
            self.require(pop in (0, 1), "TX level changed without a legal handshake")
            if pop:
                self.require(self.txen and b, "TX consumed a word while disabled or stopped")
                self.require(self.pending is None and (not self.active or c + 1 == self.active[1]),
                             "TX removed another word before the current frame finished")
                self.pending = self.tq.popleft()
        if b:
            phase = (c - self.epoch - (self.n - 1) * self.div) % b
            if (phase == 0 and (self.pending is not None or (self.txen and queued_before and not tf))
                    and self.deadline is None and
                    (not self.active or c + max(self.tx_delays) >= self.active[1])):
                self.deadline = c + EXTRA * b + max(self.tx_delays)
        if not self.active and self.line == 0:
            self.require(b and self.pending is not None, "TX START without a FIFO word")
            self.require(phase in self.tx_delays, f"TX START off baud grid, phase={phase}")
            self.tx_delays = {phase}
            data = self.pending
            self.pending = self.deadline = None
            self.last_start = c
            self.active = (c, c + self.frame_time, data, self.wire(Word(data)))
            if self.loop:
                self.plan_rx(Word(data), c + 1)
        if self.active:
            start, end, data, bits = self.active
            index = (c - start) // b
            if self.line != bits[index]:
                self.fail(f"TX {data:#x} symbol {index}, clock {(c-start)%b}: "
                          f"tx_bit_o={self.line}, expected {bits[index]}")
        if self.deadline is not None:
            self.require(c < self.deadline, "Queued TX word missed its launch deadline")

    async def step(self, rx=1, *, offer=None, ready=False, tf=False, rf=False,
                   rst=False, phase=0):
        """One clk_i cycle. Offers are accepted only from pre-edge ready."""
        assert not (tf and (offer is not None or self.source))
        auto = bool(self.source)
        if auto:
            assert offer is None
            offer = self.source[0]
        if self.loop:
            rx = self.line
        await FallingEdge(self.d.clk_i)
        if phase:
            await Timer(phase, "ns")
        self.drive(rst, rx, offer, ready, tf, rf)
        await ReadOnly()
        self.c += 1
        take = pop = False
        # A combinational indication can change when this transaction's
        # ready or flush settles. The previous post-edge value was provisional.
        over = None
        if not rst:
            if OVERRUN == "comb":
                over = self.read("rx_overrun_o")
            tr = self.read("tx_ready_o")
            self.history.append((self.c, rx, offer, tr, int(ready), int(tf), int(rf)))
            if not tf:
                self.check("tx_level_o", len(self.tq))
                if not self.read("tx_full_o"):
                    self.require(tr, "TX FIFO refused a write with space available")
                elif not self.txen or not self.div:
                    self.require(not tr, "Full stalled TX FIFO asserted ready")
                take = bool(offer is not None and tr)
            if not rf:
                self.check("rx_level_o", len(self.rq))
                pop = bool(self.inspect_head(self.c) and ready)
        await RisingEdge(self.d.clk_i)
        await ReadOnly()
        if rst:
            self.tq.clear()
            self.rq.clear()
            self.source.clear()
            self.active = self.pending = self.deadline = self.incoming = None
            self.last_start = self.last_end = self.last_push = self.last_drop = None
            self.epoch = None
            self.line = 1
            for name in ("tx_bit_o", "tx_empty_o", "rx_empty_o"):
                self.check(name, 1)
            for name in ("rx_valid_o", "rx_overrun_o", "tx_level_o",
                         "rx_level_o", "rx_full_o", "tx_full_o"):
                self.check(name, 0)
            return False
        if not self.div:
            self.epoch = None
        elif self.epoch is None:
            self.epoch = self.c
        if take and auto:
            self.source.popleft()
        if OVERRUN == "registered":
            over = self.read("rx_overrun_o")
        self.rx_edge(int(pop), rf, over)
        self.tx_edge(take, offer, tf)
        self.check_status(rf, tf)
        return take

    async def hold(self, clocks, rx=1, **pins):
        for _ in range(clocks):
            await self.step(rx, **pins)

    async def reset(self, rx=1):
        self.loop = False
        for _ in range(3):
            await self.step(rx, rst=True)
        self.txen = self.rxen = False
        self.div = 0
        await self.hold(3, rx)

    async def setup(self, n=16, div=1, mode="N", *, tx=False, rx=False):
        """Firmware sequence. Preserve any queued entries, including RX tags."""
        assert n in (13, 16) and mode in MODES and 0 <= div <= self.maxdiv
        assert not self.active and self.pending is None and not self.incoming
        self.txen = self.rxen = False
        await self.step()
        self.require(self.line == 1, "TX pin must be HIGH before reconfiguration")
        self.div = 0
        await self.step()
        self.n, self.mode = n, mode
        await self.hold(2)
        self.div, self.txen, self.rxen = div, tx, rx
        await self.step()
        if rx:
            await self.hold(6)  # let HIGH propagate through the synchronizer

    async def enqueue(self, values):
        """Drive valid until accepted, holding the offered data stable."""
        assert not self.source
        for value in values:
            assert 0 <= value <= self.mask
            for _ in range(2 * self.frame_time + 2 * self.bit + 12):
                if await self.step(offer=value):
                    break
            else:
                self.fail(f"Timeout enqueueing TX word {value:#x}")

    async def drain(self):
        count = len(self.rq)
        before = self.consumed
        await self.hold(count, ready=True)
        self.require(not self.rq and self.consumed == before + count,
                     "RX FIFO did not drain one word per ready clock")
        await self.step(ready=True)  # ready held at empty must do nothing

    async def launch(self):
        if self.active:
            return self.last_start
        for _ in range((2 + EXTRA) * self.bit + 8):
            await self.step()
            if self.active:
                return self.last_start
        self.fail("No TX START was observed")

    async def finish(self, ready=False):
        """Wait for every enabled queued word, then guard against retransmission."""
        count = len(self.tq) + len(self.source) + 2
        bound = count * (self.frame_time + (EXTRA + 1) * self.bit + 8)
        for _ in range(bound):
            if (not self.active and self.pending is None
                    and not self.source and not (self.txen and self.tq)):
                break
            await self.step(ready=ready)
        else:
            self.fail("TX drain timeout, missing transmission or stalled FIFO")
        await self.hold(self.bit + 4, ready=ready)
        self.require(not self.active and self.pending is None and self.line,
                     "TX did not return to idle HIGH")

    async def align(self):
        """Start the next raw START on a fixed OS phase for collision tests."""
        assert self.div and self.epoch is not None
        await self.hold((self.epoch - self.c - 1) % self.div)

    async def send(self, word, *, actions=None, ready=False, phase=0, jitter=False,
                   discard=False, ignored=False):
        """Independent external UART peer. Offset zero is the first raw LOW.
        actions maps clock offsets to input/enable overrides. ignored means
        the test intentionally disables or aborts this reception.
        """
        assert self.bit and not self.loop and not self.incoming and 0 <= phase < 5
        bits = self.wire(word)
        start = self.c + 1
        if not ignored:
            self.plan_rx(word, start, discard)
        actions = actions or {}
        assert all(0 <= k < self.frame_time for k in actions)
        boundaries = [i * self.bit for i in range(len(bits) + 1)]
        if jitter:
            for i in range(1, len(bits)):
                boundaries[i] += self.rng.choice((-1, 0, 1))
        symbol = 0
        for offset in range(self.frame_time):
            if offset == boundaries[symbol + 1]:
                symbol += 1
            kwargs = dict(actions.get(offset, {}))
            self.rxen = kwargs.pop("rxen", self.rxen)
            self.txen = kwargs.pop("txen", self.txen)
            kwargs.setdefault("ready", ready)
            await self.step(bits[symbol], phase=phase, **kwargs)
        self.require(self.incoming is None, "Frame finished without the expected RX event")
        if self.last_push is not None and self.last_push >= start:
            return self.last_push - start
        return None

    async def recover(self):
        await self.hold(max(4, self.bit))


@cocotb.test()
async def test_reset_idle_and_stopped_clock(dut):
    """No serial progress at divisor zero, even with enabled, queued TX."""
    b = await Bench.start(dut)
    b.case = "both ends enabled at divisor zero"
    await b.setup(div=0, tx=True, rx=True)
    words = [b.word(i) for i in range(b.depth)]
    await b.enqueue(words)
    for bit in (1, 0, 1, 0, 1):
        await b.hold(3 * 16 * (b.w + 3), bit, ready=True)
    b.require(list(b.tq) == words and b.sent == 0, "TX progressed at divisor zero")
    b.case = "restart with original queue"
    await b.setup(13, 1, "O", tx=True)
    await b.finish()
    b.require(b.sent == len(words), "Lost queued data while clock was disabled")


@cocotb.test()
async def test_tx_full_hold_and_wrap(dut):
    """Fill with TX disabled, stall an extra offer, then replace and wrap."""
    b = await Bench.start(dut)
    b.case = "full TX FIFO and stable blocked producer"
    await b.setup(16, 1, "E")
    words = [b.word(i) for i in range(3 * b.depth + 5)]
    await b.enqueue(words[:b.depth])
    b.source.extend(words[b.depth:])
    await b.hold(2 * b.frame_time)
    b.require(list(b.tq) == words[:b.depth], "Disabled TX consumed a word")
    b.txen = True
    await b.finish()
    b.require(b.sent == len(words), "TX wrap lost or duplicated data")


@cocotb.test()
async def test_tx_bit_timing_and_parity(dut):
    """Check every serial clock of walking bits, rail values and odd divisors."""
    b = await Bench.start(dut)
    values = list(dict.fromkeys([0, b.mask, b.alt, b.mask ^ b.alt, 0x96 & b.mask]
                                + [1 << i for i in range(b.w)]))
    for n, mode in product((13, 16), MODES):
        div = min(b.maxdiv, {"N": 1, "E": 2, "O": 3, "N1": 5}[mode])
        b.case = f"TX symbols at {n}x, parity={mode}"
        await b.setup(n, div, mode)
        await b.enqueue(values[:1])
        b.source.extend(values[1:])
        before = b.sent
        b.txen = True
        await b.finish()
        b.require(b.sent - before == len(values), "Wrong serial frame count")


@cocotb.test()
async def test_tx_disable_in_each_field(dut):
    """Abort in each symbol, preserve queued data, then restart with a fresh START."""
    b = await Bench.start(dut)
    await b.setup(13, 1, "E")
    for field in range(b.w + 3):
        b.case = f"disable during symbol {field}, preserve queue"
        b.txen = False
        # All zero data and even parity give LOW throughout START, data
        # and parity, so failure to abort is immediately visible.
        await b.enqueue([0])
        before, aborted = b.sent, b.aborted
        b.txen = True
        await b.launch()
        await b.hold(field * b.bit + b.bit // 2 - 1)
        if field < b.w + 2:
            await b.enqueue([b.mask])
        b.txen = False
        if field == b.w + 2:
            await b.enqueue([b.mask])
        else:
            await b.step()
        await b.finish()
        await b.hold(b.frame_time)
        b.require(b.sent == before and b.aborted == aborted + 1 and list(b.tq) == [b.mask],
                  "TX disable must discard only the current word")
        b.txen = True
        await b.finish()
        b.require(b.sent == before + 1 and b.last_sent == b.mask,
                  "Resume did not transmit exactly one saved word")


@cocotb.test()
async def test_tx_disable_at_load_boundary(dut):
    """Distinguish a word still in the FIFO from one accepted on a baud edge."""
    b = await Bench.start(dut)
    for n in (13, 16):
        for after in (False, True):
            b.case = f"disable {'one clock after' if after else 'on'} first baud tick"
            await b.setup(n, 1, "N")
            await b.enqueue([0])
            before = b.sent
            b.txen = True
            first = b.epoch + (n - 1) * b.div
            await b.hold(first - b.c - 1)
            b.require(list(b.tq) == [0], "TX popped before a baud tick")
            if after:
                await b.step()
                b.require(not b.tq, "TX missed the baud-edge handshake")
            b.txen = False
            await b.step()
            b.require(list(b.tq) == ([] if after else [0]), "Incorrect FIFO state at abort")
            if after:
                await b.enqueue([b.mask])
            b.txen = True
            await b.finish()
            b.require(b.sent == before + 1 and b.last_sent == (b.mask if after else 0),
                      "Wrong word after disable at the baud boundary")


@cocotb.test()
async def test_tx_flush_in_flight(dut):
    """Flush queued data while the serializer is shifting, including STOP."""
    b = await Bench.start(dut)
    await b.setup(16, 1, "E")
    for field in (0, 1, b.w, b.w + 1, b.w + 2):
        b.case = f"TX flush in symbol {field}"
        b.txen = False
        await b.enqueue([b.mask])
        before = b.sent
        b.txen = True
        await b.launch()
        await b.enqueue([0])
        await b.hold(field * b.bit + 1)
        await b.step(tf=True)
        b.require(not b.tq and b.active, "TX flush interrupted active frame")
        await b.enqueue([b.alt])
        await b.finish()
        b.require(b.sent == before + 2 and b.last_sent == b.alt,
                  "TX flush replayed dropped data or lost post-flush data")
    b.txen = False
    await b.enqueue([b.word(i) for i in range(b.depth)])
    await b.hold(3, tf=True)
    b.txen = True
    await b.hold(b.frame_time)


@cocotb.test()
async def test_rx_error_tags_and_stalled_head(dut):
    """Queue mixed good and bad frames. Check each head on every stalled clock."""
    b = await Bench.start(dut)
    for n, mode in product((16, 13), MODES):
        b.case = "receive all error combinations and retain metadata in FIFO"
        await b.setup(n, min(2, b.maxdiv), mode, rx=True)
        pen, _ = MODES[mode]
        for i, (pe, fe) in enumerate(product(range(pen + 1), (0, 1))):
            for entry in (Word(b.word(i), pe, fe), Word(b.word(i) ^ b.mask)):
                if len(b.rq) == b.depth:
                    await b.step(ready=True)
                b.case = f"receive {entry} under software backpressure"
                await b.send(entry, phase=i % 5)
                if entry.fe:
                    await b.recover()
                await b.hold(7)
        b.rxen = False
        await b.hold(2 * b.bit)
        await b.drain()


@cocotb.test()
async def test_rx_overrun_drops_newest_and_recovers(dut):
    """An overrun preserves the entire older queue and lasts one clock."""
    b = await Bench.start(dut)
    for n in (13, 16):
        b.case = "fill RX to exact capacity"
        await b.setup(n, 1, "E", rx=True)
        keep = [Word(b.word(i), i % 2, 0) for i in range(b.depth)]
        for word in keep:
            await b.send(word)
        b.require(list(b.rq) == keep and b.read("rx_full_o"), "RX not full")
        for i in range(4):
            b.case = f"discard incoming frame {i} on full FIFO"
            prior = b.drops
            await b.send(Word(b.word(i + b.depth), i & 1, i >> 1))
            await b.recover()
            b.require(b.drops == prior + 1 and list(b.rq) == keep,
                      "Overrun must discard only the newest frame")
        b.case = "free one slot and wrap RX write pointer"
        await b.step(ready=True)
        await b.send(Word(b.alt))
        await b.drain()


@cocotb.test()
async def test_full_rx_read_at_commit(dut):
    """Sweep one clock before, on and after a blocked RX write."""
    b = await Bench.start(dut)
    for n in (16, 13):
        b.case = "locate RX write edge with fixed asynchronous phase"
        await b.setup(n, min(3, b.maxdiv), "O", rx=True)
        await b.align()
        commit = await b.send(Word(0))
        assert commit is not None
        await b.drain()
        for delta in (-1, 0, 1, 0):
            b.case = f"full FIFO, consume head at RX commit {delta:+d} clocks"
            for j in range(b.depth):
                await b.send(Word(b.word(j)))
            await b.align()
            before = b.drops
            await b.send(Word(b.mask, 1), actions={commit + delta: dict(ready=True)})
            b.require(b.last_read == Word(b.word(0)), "Full collision returned wrong head")
            if delta < 0:
                b.require(b.drops == before and len(b.rq) == b.depth,
                          "A slot freed before commit must accept the new frame")
            elif delta > 0:
                b.require(b.drops == before + 1 and len(b.rq) == b.depth - 1,
                          "A late read cannot rescue a dropped frame")
            else:
                b.require((len(b.rq), b.drops - before) in ((b.depth, 0), (b.depth - 1, 1)),
                          "Same-edge read/write accounting mismatch")
                b.collision("drop" if b.drops > before else "replace")
            await b.drain()


@cocotb.test()
async def test_rx_flush_boundary_and_overrun_priority(dut):
    """Flush one clock around a known commit, including full-FIFO collisions."""
    b = await Bench.start(dut)
    for n in (13, 16):
        b.case = "measure RX acceptance offset on an empty FIFO"
        await b.setup(n, min(3, b.maxdiv), "E", rx=True)
        await b.align()
        commit = await b.send(Word(b.mask))
        assert commit is not None
        await b.drain()
        for delta in (-1, 0, 1):
            b.case = f"RX flush {delta:+d} clocks from write"
            # For a flush AFTER commit leave room for the incoming word.
            for j in range(b.depth - int(delta > 0)):
                await b.send(Word(b.word(j)))
            await b.align()
            before = b.drops
            new = Word(b.alt, 1)
            await b.send(new, actions={commit + delta: dict(rf=True)}, discard=delta == 0)
            b.require(b.drops == before, "Flush generated a spurious overrun")
            expected = [new] if delta < 0 else []
            b.require(list(b.rq) == expected, "Incorrect RX flush boundary priority")
            await b.drain()
        b.case = "flush entire completion window while FIFO full"
        for j in range(b.depth):
            await b.send(Word(b.word(j)))
        await b.align()
        await b.send(Word(0), actions={i: dict(rf=True) for i in range(commit-2, commit+3)},
                     discard=True)
        await b.send(Word(b.mask))
        await b.drain()


@cocotb.test()
async def test_rx_abort_and_preserve_queue(dut):
    """Disable in each field. Never publish an aborted word or lose older tags."""
    b = await Bench.start(dut)
    for n in (16, 13):
        await b.setup(n, 1, "O", rx=True)
        for field in (0, 1, b.w, b.w + 1, b.w + 2):
            b.case = f"disable RX early in symbol {field} and read while disabled"
            await b.send(Word(b.alt, 1))
            cut = field * b.bit + b.bit // 4
            await b.send(Word(b.mask, 1, 1), actions={cut: dict(rxen=False)}, ignored=True)
            b.require(list(b.rq) == [Word(b.alt, 1)], "Disable corrupted queued word")
            await b.send(Word(b.mask), ignored=True)
            await b.drain()
            # HIGH only while disabled, LOW throughout the new enabled interval.
            await b.hold(6)
            b.rxen = True
            await b.hold(b.frame_time + b.bit, 0)
            await b.step(1)
            await b.send(Word(0))
            await b.drain()


@cocotb.test()
async def test_rx_false_start_break_and_rearm(dut):
    """Check false START rejection, one report per break and fresh-HIGH recovery."""
    b = await Bench.start(dut)
    for n, mode in product((13, 16), ("N", "O")):
        b.case = "short pulses during idle"
        await b.setup(n, min(2, b.maxdiv), mode, rx=True)
        for width in (1, max(2, b.bit // 4)):
            await b.hold(width, 0)
            await b.hold(b.frame_time + b.bit)
        b.case = "continuous LOW, no repeated RX writes or overruns"
        await b.send(Word(0, int(mode == "O"), 1))
        await b.hold(3 * b.frame_time, 0)
        await b.step(0, ready=True)
        await b.step(1)
        b.case = "one HIGH system clock followed by a clean frame"
        await b.send(Word(b.mask))
        await b.drain()


@cocotb.test()
async def test_rx_phase_sweep_and_ready(dut):
    """External START at every OS phase with subcycle offsets and ready held HIGH."""
    b = await Bench.start(dut)
    for n in (13, 16):
        for div in sorted({min(x, b.maxdiv) for x in (1, 2, 5)}):
            await b.setup(n, div, "E", rx=True)
            for offset, phase in product(range(div), (0, 2, 4)):
                b.case = f"RX phase offset={offset}, setup={5-phase}ns"
                await b.align()
                await b.hold(offset)
                before = b.consumed
                word = Word(b.word(offset + phase), phase == 2)
                await b.send(word, phase=phase, ready=True)
                b.require(b.consumed == before + 1 and b.last_read == word,
                          "Always-ready consumer missed a frame or saw a duplicate")
            await b.hold(b.frame_time, ready=True)


@cocotb.test()
async def test_full_duplex_independent_streams(dut):
    """Different bytes in opposite directions, unequal phase, RX stalls, no idle."""
    b = await Bench.start(dut)
    for n, mode in product((16, 13), ("N", "E", "O")):
        b.case = "full-duplex streaming"
        await b.setup(n, min(2, b.maxdiv), mode, tx=True, rx=True)
        count = 2 * b.depth + 7
        first_tx, first_rx = b.sent, b.consumed
        b.source.extend(b.word(i) for i in range(count))
        await b.launch()
        await b.hold(b.bit // 3)
        for i in range(count):
            b.case = f"independent full-duplex pair {i}"
            incoming = Word(b.mask ^ b.word(i), int(mode != "N" and i % 4 == 2))
            # Read at most once in the first few clocks of each frame.
            await b.send(incoming, actions={i % 5: dict(ready=True)}, phase=i % 5)
        await b.drain()
        await b.finish()
        b.require((b.sent - first_tx, b.consumed - first_rx) == (count, count),
                  "Full-duplex transaction count mismatch")


@cocotb.test()
async def test_port_loopback_payload_sweep(dut):
    """Return each TX pin sample to RX. Sweep all 256 bytes on an 8-bit bus."""
    b = await Bench.start(dut)
    size = 1 << min(8, b.w)
    profiles = list(product((16, 13), ("N", "E", "O")))
    for idx, (n, mode) in enumerate(profiles):
        group = [((i << (i % max(1, b.w - 7))) & b.mask)
                 for i in range(idx, size, len(profiles))]
        if not group:
            group = [b.word(idx)]
        b.case = f"wire loopback block {idx}, {len(group)} words"
        await b.setup(n, 1, mode, tx=True, rx=True)
        b.loop = True
        sent, read = b.sent, b.consumed
        b.source.extend(group)
        await b.finish(ready=True)
        b.loop = False
        b.require(b.sent - sent == b.consumed - read == len(group),
                  "Loopback lost, repeated or dropped a word")
        b.require(not b.rq and not b.incoming, "Loopback did not drain")


@cocotb.test()
async def test_flush_isolation_during_full_duplex(dut):
    """Individually and jointly flush FIFOs during simultaneous RX and TX."""
    b = await Bench.start(dut)
    await b.setup(16, 1, "O", rx=True)
    for tf, rf in ((True, False), (False, True), (True, True)):
        b.case = f"simultaneous activity with TX flush={tf}, RX flush={rf}"
        b.txen = False
        if b.depth > 1 or rf:
            await b.send(Word(b.mask, 1))
        await b.enqueue([b.alt])
        b.txen = True
        before = b.sent
        await b.launch()
        await b.enqueue([0])
        event = b.bit + 3
        await b.send(Word(b.alt ^ b.mask), actions={event: dict(tf=tf, rf=rf)})
        b.require(b.rq[-1] == Word(b.alt ^ b.mask), "Flush aborted the live RX frame")
        await b.finish()
        b.require(b.sent - before == 2 - int(tf), "TX flush affected the wrong word")
        await b.drain()


@cocotb.test()
async def test_rx_flush_through_all_fields(dut):
    """Discard unread entries without interrupting START, data, parity or early STOP."""
    b = await Bench.start(dut)
    await b.setup(13, min(b.maxdiv, 2), "E", rx=True)
    for field in (0, 1, b.w, b.w + 1, b.w + 2):
        b.case = f"RX flush inside live symbol {field}"
        await b.send(Word(0, 1))
        await b.send(Word(b.mask), actions={field * b.bit + b.bit // 4: dict(rf=True)})
        b.require(list(b.rq) == [Word(b.mask)], "RX flush lost active data or retained old data")
        await b.drain()
    await b.send(Word(0))
    b.rxen = False
    await b.hold(3, rf=True)
    await b.hold(b.bit, ready=True)


@cocotb.test()
async def test_safe_reconfiguration_preserves_data(dut):
    """Reconfigure only while safely stopped. Queued TX uses the new format."""
    b = await Bench.start(dut)
    configs = [(16, 1, "E"), (13, min(3, b.maxdiv), "N1"),
               (16, min(2, b.maxdiv), "O"), (13, 1, "N")]
    for before, after in zip(configs, configs[1:] + configs[:1]):
        b.case = f"preserve both queues through {before} -> {after}"
        await b.setup(*before, rx=True)
        old = Word(b.alt, MODES[b.mode][0], 1)
        await b.send(old)
        await b.recover()
        await b.enqueue([b.mask])
        b.txen = True
        await b.launch()
        await b.enqueue([b.alt ^ b.mask])
        b.txen = b.rxen = False
        await b.step()  # Abort now, without waiting for the old STOP boundary.
        b.require(list(b.tq) == [b.alt ^ b.mask] and list(b.rq) == [old],
                  "A queue changed during shutdown")
        await b.setup(*after, tx=True, rx=True)
        await b.step(ready=True)
        b.require(b.last_read == old, "Old RX tags were reinterpreted under new parity")
        await b.send(Word(b.mask))
        await b.finish()
        await b.drain()


@cocotb.test()
async def test_reset_during_duplex_with_backlog(dut):
    """Reset active serializers with both queues occupied and RX held LOW."""
    b = await Bench.start(dut)
    for field in (0, b.w, b.w + 1, b.w + 2):
        b.case = f"reset with queued data during TX symbol {field}"
        await b.setup(16, 1, "E", rx=True)
        await b.send(Word(b.alt, 1))
        await b.enqueue([0])
        b.txen = True
        await b.launch()
        await b.step(0, offer=b.mask)
        await b.hold(field * b.bit + 1, 0)
        await b.reset(rx=0)
        await b.setup(13, 1, "N", tx=True, rx=True)
        await b.hold(b.frame_time + b.bit)
        await b.enqueue([b.alt])
        await b.send(Word(b.mask))
        await b.finish()
        await b.drain()


@cocotb.test()
async def test_divisor_extremes(dut):
    """Exercise odd/even divisors and guard against truncating the upper bits."""
    b = await Bench.start(dut)
    for div in sorted({min(x, b.maxdiv) for x in (1, 3, 7, 8, 17)}):
        b.case = f"divisor {div}, simultaneous independent frames"
        await b.setup(13, div, "N", tx=True, rx=True)
        await b.enqueue([b.alt])
        await b.send(Word(b.mask ^ b.alt))
        await b.finish()
        await b.drain()
    high_bit = (b.maxdiv + 1) // 2
    for div in sorted({high_bit, high_bit | 1, b.maxdiv}):
        b.case = f"upper divisor bits, div={div}"
        await b.setup(16, div, "N")
        await b.enqueue([0])
        b.txen = True
        # A reset is legal at any time. Avoid millions of clocks in smoke runs.
        first_baud = b.epoch + (b.n - 1) * div
        await b.hold(min(8192, first_baud - b.c - 1))
        b.require(b.last_start is None or b.last_start < b.epoch, "Premature TX START")
        await b.reset()


@cocotb.test(skip=not LONG)
async def test_long_maximum_divisor(dut):
    """Optional extended check of the complete maximum-divisor frame."""
    b = await Bench.start(dut)
    b.case = "maximum-divisor loopback"
    await b.setup(16, b.maxdiv, "N", tx=True, rx=True)
    b.loop = True
    b.source.append(b.alt)
    await b.finish(ready=True)
    b.require(b.last_read == Word(b.alt) and b.sent == b.consumed == 1,
              "Maximum-divisor loopback failed")


@cocotb.test()
async def test_randomized_duplex_stress(dut):
    """Repeatable independent traffic with errors, small edge jitter and stalls."""
    b = await Bench.start(dut)
    rng = b.rng
    for base in range(0, RANDOM_COUNT, 16):
        count = min(16, RANDOM_COUNT - base)
        n = rng.choice((13, 16))
        mode = rng.choice(tuple(MODES))
        b.case = f"random block {base}"
        await b.setup(n, min(b.maxdiv, rng.choice((1, 2, 3))), mode, tx=True, rx=True)
        before_tx, before_rx, before_drop = b.sent, b.consumed, b.drops
        b.source.extend(rng.getrandbits(b.w) for _ in range(count))
        await b.hold(rng.randrange(b.bit))
        for i in range(count):
            word = Word(rng.getrandbits(b.w), MODES[mode][0] and rng.randrange(4) == 0,
                        rng.randrange(6) == 0)
            b.case = f"random frame {base + i}, {word}"
            actions = {}
            if rng.randrange(3):
                # Multiple consecutive reads exercise empty and simultaneous traffic.
                first = rng.randrange(b.frame_time - 4)
                actions = {first + j: dict(ready=True) for j in range(rng.randrange(1, 5))}
            await b.send(word, actions=actions, phase=rng.randrange(5), jitter=True)
            if word.fe:
                await b.hold(rng.randrange(b.bit + 1), 0)
                await b.hold(rng.randrange(4, b.bit + 1))
            elif rng.randrange(4) == 0:
                await b.hold(rng.randrange(2 * b.bit))
        await b.finish()
        await b.drain()
        b.require(b.sent - before_tx == count, "TX count mismatch in random block")
        b.require(b.consumed - before_rx + b.drops - before_drop == count,
                  "RX accepted plus dropped count disagrees with transmitted frames")
    dut._log.info("seed=%#x TX=%d RX reads=%d overruns=%d", SEED, b.sent, b.consumed, b.drops)


@cocotb.test()
async def test_simultaneous_fifo_access_with_clock_stopped(dut):
    """Read old RX tags and enqueue new TX data on the same edges at divisor zero."""
    b = await Bench.start(dut)
    b.case = "fill RX with alternating parity results"
    await b.setup(13, 1, "E", rx=True)
    words = [b.word(i) for i in range(b.depth)]
    for i, data in enumerate(words):
        await b.send(Word(data, i & 1))
    b.case = "both directions disabled, simultaneous software accesses"
    await b.setup(16, 0, "N")
    for data in words:
        accepted = await b.step(offer=data ^ b.mask, ready=True)
        b.require(accepted and b.last_read.data == data, "Simultaneous FIFO access failed")
    b.require(not b.rq and len(b.tq) == b.depth, "Inactive FIFO count mismatch")
    await b.hold(10, ready=True)
    b.case = "restart prefilled TX, check first baud phase after clock restart"
    await b.setup(16, min(3, b.maxdiv), "N", tx=True)
    await b.finish()
    b.require(b.sent == len(words), "TX word lost across clock start")


@cocotb.test()
async def test_independent_direction_enables(dut):
    """Change one enable while the other serializer is in the middle of a frame."""
    b = await Bench.start(dut)
    for n in (13, 16):
        b.case = "disable TX during simultaneous live RX, then resume queued word"
        await b.setup(n, 1, "E", rx=True)
        await b.enqueue([b.alt])
        before = b.sent
        b.txen = True
        await b.launch()
        await b.enqueue([b.mask])
        await b.send(Word(b.mask, 1), actions={b.bit: dict(txen=False)})
        await b.finish()
        b.require(b.sent == before and list(b.tq) == [b.mask],
                  "TX disable failed to preserve the second word")
        await b.drain()
        b.case = "abort RX while TX must finish unchanged"
        b.txen = True
        await b.launch()
        await b.send(Word(0), actions={b.bit: dict(rxen=False)}, ignored=True)
        await b.finish()
        b.require(b.sent == before + 1 and not b.rq, "RX disable affected the wrong direction")
        b.rxen = True
        await b.hold(6)
        b.case = "one-clock TX disable and re-enable within a frame"
        await b.enqueue([0])
        await b.launch()
        await b.send(Word(b.alt), actions={3: dict(txen=False), 4: dict(txen=True)})
        await b.finish()
        b.require(b.sent == before + 1, "An aborted TX word was replayed after re-enable")
        await b.drain()
