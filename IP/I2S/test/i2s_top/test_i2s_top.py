"""Pin-only i2s_top integration regression for cocotb 2.x and Python 3.10+.

Run make in test/i2s_top. No hierarchy, package handles or RTL model required.
Assumptions beyond the port list:
  * FIFO order is {right, left}. TX uses the low sample bits of each lane.
    RX sign-extends each sample independently to the full lane width.
  * FIFO access is independent of the serial enables. Unblocked FIFOs can
    transfer once per system clock. Flush clears only queued entries on a
    system edge. Reset clears both FIFOs and error flags.
  * Enable during the right slot arms the next complete left/right frame.
    WS low selects left. The first MSB follows the WS change by one bit.
  * Divider settings 2 and 5 are legal. The larger one makes BCLK slower.
    Error indications may be pulses or sticky. Sync outputs are observed
    without assuming a pulse width or a level convention.

Use I2S_LEFT_HIGH=1 for {left, right} or I2S_RX_SIGN_EXTEND=0 for unsigned RX.
Override the width encodings with I2S_WIDTH_CODES=0,1,2 if needed.
Set I2S_FIFO_DEPTH to check a known depth. Otherwise measure TX capacity.
"""
import os
import random
from collections import deque

import cocotb
from cocotb.triggers import Timer


WIDTH_CODE = dict(zip((16, 24, 32),
                      (int(s, 0) for s in os.getenv("I2S_WIDTH_CODES", "0,1,2").split(",")),
                      strict=True))
LEFT_HIGH = bool(int(os.getenv("I2S_LEFT_HIGH", "0")))
RX_SIGN_EXTEND = bool(int(os.getenv("I2S_RX_SIGN_EXTEND", "1")))
EXPECTED_DEPTH = int(os.getenv("I2S_FIFO_DEPTH", "0"))
SEED = int(os.getenv("I2S_SEED", "0x12A50"), 0)
FORMATS = [(w, slot) for w in WIDTH_CODE for slot in WIDTH_CODE if w <= slot]


def read(pin):
    value = pin.value
    assert value.is_resolvable, f"{pin._name} contains X/Z: {value}"
    return int(value)


class Bench:
    def __init__(self, dut):
        self.d = dut
        self.lane = len(dut.tx_data_i) // 2
        assert len(dut.rx_data_o) == len(dut.tx_data_i) == 2 * self.lane
        assert self.lane >= 32, "All six formats require MAX_DATA_WIDTH >= 32"
        assert len(dut.rx_level_o) == len(dut.tx_level_o)
        self.depth = EXPECTED_DEPTH
        self.half = Timer(5, unit="ns")
        self.cycle = 0

    def check(self, ok, message):
        if not ok:
            raise AssertionError(
                f"clk_i cycle {self.cycle}, {self.width}/{self.slot}, "
                f"div={self.div}, frame={self.frames}, bit={self.pos}: {message}"
            )

    def pack(self, left, right):
        high, low = (left, right) if LEFT_HIGH else (right, left)
        return (high << self.lane) | low

    def expected_rx(self, frame):
        """Expand only the active bits in each lane. Keep TX and SD unchanged."""
        sample_mask = (1 << self.width) - 1
        sign_bit = 1 << (self.width - 1)
        upper_mask = ((1 << self.lane) - 1) ^ sample_mask
        result = 0
        for shift in (0, self.lane):
            sample = (frame >> shift) & sample_mask
            if RX_SIGN_EXTEND and (sample & sign_bit):
                sample |= upper_mask
            result |= sample << shift
        return result

    def pattern(self, i, inbound=False):
        # Distinct channel tags catch swaps. Separate streams catch internal echo.
        m = (1 << self.width) - 1
        if not inbound and i < 5:
            return (self.pack(1 << (self.width - 1), 1), self.pack(0, m),
                    self.pack(m, 0), self.pack(m, m), 0)[i]
        tag = 0xD53F8941 if inbound else 0x5E713CB2
        return self.pack((tag + i * 0x932B) & m, (~tag ^ (i * 0x1B75)) & m)

    def bit(self, word, p):
        channel, offset = divmod(p, self.slot)
        if offset >= self.width:
            return 1  # Nonzero input padding must stay out of RX samples.
        base = self.lane if (channel == 0) == LEFT_HIGH else 0
        return (word >> (base + self.width - 1 - offset)) & 1

    def queue(self, count):
        for _ in range(count):
            self.source.append(self.pattern(self.next_id))
            self.next_id += 1

    def configure(self, width, slot, div):
        assert not self.run and (width, slot) in FORMATS
        self.width, self.slot, self.div = width, slot, div
        self.d.data_width_i.value = WIDTH_CODE[width]
        self.d.slot_width_i.value = WIDTH_CODE[slot]
        self.d.clk_div_i.value = div
        self.limit = 16 * slot * (div + 2)

    def levels(self):
        d = self.d
        tx, rx = read(d.tx_level_o), read(d.rx_level_o)
        for label, n, empty, full in (
            ("TX", tx, d.tx_fifo_empty_o, d.tx_fifo_full_o),
            ("RX", rx, d.rx_fifo_empty_o, d.rx_fifo_full_o),
        ):
            self.check(read(empty) == (n == 0), f"{label} empty at level {n}")
            if self.depth:
                self.check(n <= self.depth, f"{label} level {n} exceeds depth {self.depth}")
                self.check(read(full) == (n == self.depth), f"{label} full flag at level {n}")
            else:
                self.check(n or not read(full), f"{label} full while empty")
        return tx, rx

    def flags(self):
        d = self.d
        self.underflow |= read(d.tx_underflow_o)
        self.overflow |= read(d.rx_overflow_o)
        self.tx_sync |= read(d.tx_sync_o)
        self.rx_sync |= read(d.rx_sync_o)
        self.check(self.allow_underflow or not self.underflow, "unexpected TX underflow")
        self.check(self.allow_overflow or not self.overflow, "unexpected RX overflow")

    async def reset(self, width=16, slot=16, div=2):
        d = self.d
        d.clk_i.value = d.rst_ni.value = 0
        self.run = self.tx = self.rx = self.loop = False
        self.configure(width, slot, div)
        self.source, self.txq, self.rxq = deque(), deque(), deque()
        self.next_id = self.accepted = self.received = self.checked = 0
        self.frames = self.right_edges = self.stalls = 0
        self.pos = self.tx_frame = self.rx_frame = self.held = None
        self.underflow = self.overflow = self.tx_sync = self.rx_sync = 0
        self.allow_underflow = self.allow_overflow = False
        d.clk_en_i.value = d.tx_en_i.value = d.rx_en_i.value = 0
        d.tx_fifo_flush_i.value = d.rx_fifo_flush_i.value = 0
        d.tx_valid_i.value = d.tx_data_i.value = d.rx_ready_i.value = d.sd_i.value = 0
        for _ in range(3):
            await self.half
            d.clk_i.value = 1
            await self.half
            d.clk_i.value = 0
        self.bclk = read(d.bclk_o)
        self.check(self.levels() == (0, 0) and not read(d.rx_valid_o), "reset left data")
        self.flags()
        d.rst_ni.value = 1
        await self.tick()
        self.check(self.levels() == (0, 0), "reset release changed occupancy")

    async def discover(self):
        await self.reset()
        # The level bus can encode this many entries at most. Bound even bad RTL.
        bound = min(65536, (1 << len(self.d.tx_level_o)) - 1)
        for n in range(1, bound + 1):
            self.queue(1)
            await self.tick()
            self.check(not self.source and self.levels() == (n, 0),
                       f"TX preload failed at entry {n} with serial clocks off")
            if read(self.d.tx_fifo_full_o):
                self.depth = n
                break
        else:
            raise AssertionError("TX never reported full. Check FIFO level width and depth")
        self.check(self.depth.bit_length() == len(self.d.tx_level_o), "FIFO_LEVEL_W mismatch")
        self.d._log.info("FIFO depth %d, lane %d, left_high=%s, rx_sign_extend=%s, width codes %s",
                         self.depth, self.lane, LEFT_HIGH, RX_SIGN_EXTEND, WIDTH_CODE)

    def sample(self):
        """One BCLK rising edge. The WS transition still carries the old slot's LSB."""
        d = self.d
        ws = read(d.ws_o)
        self.right_edges = self.right_edges + 1 if ws else 0
        if self.pos is None:
            if not (self.tx or self.rx) or ws:
                return
        else:
            p = self.pos
            next_p = (p + 1) % (2 * self.slot)
            self.check(ws == int(next_p >= self.slot), f"WS={ws}, wrong slot boundary")
            if self.tx_frame is not None and p % self.slot < self.width:
                want = self.bit(self.tx_frame, p)
                got = read(d.sd_o)
                self.check(got == want, f"SD out={got}, expected {want} for {self.tx_frame:#x}")
            if self.rx_frame is not None and p == self.slot + self.width - 1:
                self.rxq.append(self.expected_rx(self.rx_frame))
            self.pos = next_p
            if next_p:
                return
            self.frames += 1
            self.checked += int(self.tx_frame is not None)

        # The next rising edge carries the left MSB. Start only after priming
        # with WS high, so startup half-slots never enter either scoreboard.
        self.pos = 0
        self.tx_frame = self.txq.popleft() if self.tx and self.txq else None
        self.rx_frame = self.pattern(self.frames, inbound=True) if self.rx else None
        if self.loop:
            self.check(self.tx_frame is not None, "loopback ran out of TX frames")
            self.rx_frame = self.tx_frame

    def serial(self):
        new = read(self.d.bclk_o)
        if self.run and new != self.bclk:
            if new:
                self.sample()
            elif self.pos is not None and self.rx_frame is not None:
                # Model a second I2S device or connect the external pins.
                self.d.sd_i.value = (read(self.d.sd_o) if self.loop
                                     else self.bit(self.rx_frame, self.pos))
        self.bclk = new

    async def tick(self, ready=False, flush_tx=False, flush_rx=False):
        """Drive on clk_i low, sample both handshakes BEFORE the active edge."""
        d = self.d
        self.cycle += 1
        d.clk_en_i.value, d.tx_en_i.value, d.rx_en_i.value = self.run, self.tx, self.rx
        d.tx_fifo_flush_i.value, d.rx_fifo_flush_i.value = flush_tx, flush_rx
        d.rx_ready_i.value = ready
        d.tx_valid_i.value = bool(self.source)
        d.tx_data_i.value = self.source[0] if self.source else 0
        await self.half

        tx0, rx0 = self.levels()
        self.flags()
        push = bool(self.source) and bool(read(d.tx_ready_o))
        valid = bool(read(d.rx_valid_o))
        data = read(d.rx_data_o) if valid else None
        pop = valid and ready
        if self.held is not None and not flush_rx:
            self.check(data == self.held, f"stalled RX changed from {self.held:#x} to {data}")
        self.held = data if valid and not ready and not flush_rx else None
        self.stalls += int(bool(self.source) and not push)
        if push:
            self.txq.append(self.source.popleft())
            self.accepted += 1

        d.clk_i.value = 1
        await self.half
        self.serial()
        self.flags()
        tx1, rx1 = self.levels()
        if flush_tx:
            self.check(tx1 == 0, "TX flush did not empty FIFO")
            self.txq.clear()
        else:
            taken = tx0 + int(push) - tx1
            self.check(taken in (0, 1) and (self.tx or not taken),
                       f"TX level {tx0}->{tx1}, push={push}, tx_en={self.tx}")
        if flush_rx:
            self.check(rx1 == 0 and not read(d.rx_valid_o), "RX flush left valid data")
            self.rxq.clear()
        else:
            if valid:
                self.check(bool(self.rxq), f"RX produced unsolicited data {data:#x}")
                self.check(data == self.rxq[0], f"RX got {data:#x}, expected {self.rxq[0]:#x}")
                if pop:
                    self.rxq.popleft()
                    self.received += 1
            added = rx1 + int(pop) - rx0
            self.check(added in (0, 1) and (self.rx or not added),
                       f"RX level {rx0}->{rx1}, pop={pop}, rx_en={self.rx}")
            self.check(rx1 <= len(self.rxq), "RX FIFO gained an incomplete or duplicate frame")
        d.clk_i.value = 0
        return push, pop

    async def wait(self, condition, what, *, ready=False, limit=None):
        for _ in range(self.limit if limit is None else limit):
            if condition():
                return
            await self.tick(ready)
        self.check(condition(), f"timeout waiting for {what}, levels={self.levels()}")

    async def start(self, tx=True, rx=True, loop=False):
        self.run = True
        self.right_edges = 0
        await self.wait(lambda: self.right_edges >= 3, "clock-only right slot")
        self.tx, self.rx, self.loop = tx, rx, loop
        await self.wait(lambda: self.pos == 0, "first left boundary")

    async def preload(self, n):
        self.queue(n)
        await self.wait(lambda: not self.source, "TX preload", limit=n + 8)

    async def advance(self, count, ready=False, offset=0):
        target = self.frames + count
        await self.wait(lambda: self.frames == target and self.pos == offset,
                        f"frame {target}, offset {offset}", ready=ready,
                        limit=(count + 1) * self.limit)

    async def quiet(self, count=32):
        await self.tick()
        state = self.bclk, read(self.d.ws_o), self.levels()
        for _ in range(count):
            await self.tick()
            self.check((self.bclk, read(self.d.ws_o), self.levels()) == state,
                       "clocks or occupancy changed with clk_en_i low")

    async def duplex(self, count, loop=False):
        await self.preload(min(count, self.depth))
        self.queue(count + 2)  # Keep a following frame available at the last WS edge.
        await self.start(loop=loop)
        tx0, rx0 = self.checked, self.received
        await self.advance(count, ready=True, offset=4)
        self.check(self.checked - tx0 == count, "missing transmitted frames")
        self.check(self.received - rx0 == count, "missing received frames")
        self.d._log.info("%d duplex frames, %d/%d, loop=%s, sync observed TX=%d RX=%d",
                         count, self.width, self.slot, loop, self.tx_sync, self.rx_sync)


async def setup(dut, width=16, slot=16, div=2):
    b = Bench(dut)
    await b.discover()
    await b.reset(width, slot, div)
    return b


@cocotb.test()
async def test_tx_full_stall_then_drain(dut):
    """Fill at one frame per system clock. Hold one more offer through full."""
    b = Bench(dut)
    await b.discover()
    b.queue(1)
    await b.quiet()
    b.check(b.stalls >= 32 and len(b.source) == 1, "full TX accepted a blocked word")
    await b.start(tx=True, rx=False)
    await b.advance(b.depth)
    b.check(b.accepted == b.depth + 1, "blocked TX word was never accepted")
    b.allow_underflow = True  # Next WS boundary can request another frame.
    await b.advance(1, offset=3)
    b.check(b.checked == b.depth + 1 and not b.txq, "TX drain lost a frame")
    b.check(b.levels() == (0, 0) and not read(dut.rx_valid_o), "RX active or TX not empty")


@cocotb.test()
async def test_rx_full_and_back_to_back_reads(dut):
    """Drain a full RX while pushing a TX frame on every system clock."""
    b = await setup(dut, 24, 32)
    await b.start(tx=False, rx=True)
    await b.advance(b.depth, offset=4)
    b.check(b.levels() == (0, b.depth), "did not reach RX full")
    b.run = b.rx = False
    await b.quiet()
    b.queue(b.depth)
    for i in range(b.depth):
        push, pop = await b.tick(ready=True)
        b.check(push and pop, f"missing concurrent handshakes at word {i}")
    for _ in range(8):
        _, pop = await b.tick(ready=True)
        b.check(not pop, "RX duplicated the last word")
    b.check(b.levels() == (b.depth, 0) and not b.rxq, "incorrect burst drain")
    b.pos = b.rx_frame = None
    b.queue(2)
    await b.start(tx=True, rx=False)
    await b.advance(b.depth)
    b.check(b.checked == b.depth, "TX backlog was corrupted by concurrent reads")


@cocotb.test()
async def test_rx_joins_live_tx(dut):
    """Arm RX partway through TX. Release a full RX queue without flushing."""
    b = await setup(dut, 24, 32)
    await b.preload(b.depth)
    b.queue(12)
    await b.start(tx=True, rx=False)
    await b.advance(2, offset=b.slot + 3)
    b.check(not read(dut.rx_valid_o), "RX produced frames while disabled")
    b.rx = True
    await b.advance(b.depth + 1, offset=4)
    b.check(b.levels()[1] == b.depth, "RX did not fill after enable")
    await b.advance(3, ready=True, offset=5)
    b.check(b.received == b.depth + 3 and b.checked == b.depth + 6,
            "a frame was lost while releasing backpressure")


@cocotb.test()
async def test_independent_duplex_all_formats(dut):
    """Route unrelated input and output streams through all six legal formats."""
    b = Bench(dut)
    await b.discover()
    for width, slot in FORMATS:
        await b.reset(width, slot)
        await b.duplex(8)


@cocotb.test()
async def test_external_loopback(dut):
    """Verify both RX sign bits on narrow samples and wrap the FIFOs at full width."""
    b = await setup(dut, 32, 32)
    await b.duplex(2 * b.depth + 7, loop=True)
    for width, slot in ((16, 16), (24, 32)):
        await b.reset(width, slot)
        await b.duplex(6, loop=True)


@cocotb.test()
async def test_randomized_wraparound(dut):
    """Random TX offer gaps and RX burst lengths over multiple FIFO wraps."""
    rng = random.Random(SEED)
    b = await setup(dut, 16, 24)
    dut._log.info("I2S_SEED=%#x", SEED)
    await b.preload(b.depth)
    b.queue(1)
    await b.start()
    count = 4 * b.depth + 17
    threshold, draining, stalled_rx = b.depth, False, 0
    for _ in range((count + 1) * b.limit):
        if b.frames >= count:
            break
        if not b.source and rng.randrange(5) == 0:
            b.queue(rng.randint(1, 4))
        level = read(dut.rx_level_o)
        if level >= threshold:
            draining = True
        if draining and level == 0:
            draining, threshold = False, rng.randint(1, b.depth)
        ready = draining and rng.randrange(4) != 0
        # Always leave time to free space before another complete sample arrives.
        if level == b.depth and b.slot <= b.pos < b.slot + b.width - 1:
            ready = True
        if not stalled_rx:
            ready = False  # Guarantee at least one held word even with depth one.
        await b.tick(ready)
        stalled_rx += int(b.held is not None)
    b.check(b.frames == count and b.checked == count, "TX timeout or missing frame")
    await b.wait(lambda: b.received == count, "final RX drain", ready=True)
    b.check(b.stalls and stalled_rx, "did not exercise stalls on both interfaces")
    b.check(not b.rxq and b.levels()[1] == 0, "RX residual data after wraparound")


@cocotb.test()
async def test_flush_isolation_and_enable(dut):
    """Flush TX while RX is live, join mid-stream, then flush RX during TX."""
    b = await setup(dut, 24, 24)
    await b.preload(b.depth)
    await b.start(tx=False, rx=True)
    await b.advance(1, offset=4)
    await b.tick(flush_tx=True)
    b.check(b.levels() == (0, 1), "TX flush disturbed RX")
    await b.preload(1)
    b.queue(6)
    await b.wait(lambda: b.pos == b.slot + 3, "right slot for TX enable", ready=True)
    b.check(b.received == 1, "RX word was lost on TX flush")
    b.tx = True
    await b.advance(1, offset=5)
    b.check(b.levels()[1] == 1, "no queued RX word before flush")
    await b.tick(flush_rx=True)
    await b.advance(3, ready=True, offset=5)
    b.check(b.checked == 3 and b.received == 4, "flush corrupted subsequent streams")


@cocotb.test()
async def test_simultaneous_flush(dut):
    """Clear two nonempty queues together and prove old entries cannot reappear."""
    b = await setup(dut)
    await b.preload(b.depth)
    await b.start(tx=False, rx=True)
    await b.advance(1, offset=4)
    b.rx = b.run = False
    await b.quiet()
    b.check(b.levels() == (b.depth, 1), "expected two nonempty queues")
    await b.tick(flush_tx=True, flush_rx=True)
    await b.quiet()
    b.pos = b.rx_frame = None
    b.next_id += 100
    await b.duplex(5)


@cocotb.test()
async def test_tx_underflow_rx_continues(dut):
    """Run TX empty, keep receiving, then supply new TX frames without reset."""
    b = await setup(dut, 16, 32)
    b.allow_underflow = True
    await b.start()
    await b.advance(3, ready=True, offset=5)
    b.check(b.underflow and b.received == 3, "missing TX underflow or RX stopped")
    b.queue(6)
    await b.advance(4, ready=True, offset=5)
    b.check(b.checked == 3 and b.received == 7, "TX did not recover at a frame boundary")


@cocotb.test()
async def test_rx_overflow_tx_continues(dut):
    """Block RX past full. Check the held head and uninterrupted serial TX."""
    b = await setup(dut)
    await b.preload(b.depth)
    b.queue(10)
    await b.start()
    await b.advance(b.depth, offset=5)
    b.check(b.levels()[1] == b.depth, "RX did not fill")
    b.allow_overflow = True
    await b.advance(2, offset=5)
    b.check(b.overflow and b.levels()[1] == b.depth, "missing overflow or bad level")
    # Discard backlog without assuming which non-head entries survived overflow.
    await b.tick(flush_rx=True)
    await b.advance(3, ready=True, offset=5)
    b.check(b.checked == b.depth + 5 and b.received == 3, "duplex recovery failed")


@cocotb.test()
async def test_both_errors_then_reset(dut):
    """Starve TX and block RX together. Both indications must survive independently."""
    b = await setup(dut)
    b.allow_underflow = True
    await b.start()
    await b.advance(b.depth, offset=4)
    b.allow_overflow = True
    await b.advance(2, offset=4)
    b.check(b.underflow and b.overflow, "missing error indication during duplex starvation")
    await b.reset()
    await b.duplex(4)


@cocotb.test()
async def test_reset_in_flight(dut):
    """Interrupt a right sample with valid RX data and a stalled TX producer."""
    b = await setup(dut, 32, 32)
    await b.preload(b.depth)
    b.queue(8)
    await b.start()
    await b.advance(1, offset=b.slot + 7)
    b.check(b.held is not None and b.source, "reset did not hit pending transfers")
    await b.reset(16, 24)
    b.next_id = 90
    await b.duplex(6)


@cocotb.test()
async def test_clock_gate_and_reconfigure(dut):
    """Stop shared clocks mid-frame, change format and divider only while off."""
    b = await setup(dut, 16, 16, 2)
    await b.start(tx=False, rx=True)
    start = b.cycle
    await b.advance(3, ready=True)
    first = (b.cycle - start) / (3 * 2 * b.slot)
    b.check(b.received >= 2, "RX stalled before clock stop")
    await b.advance(0, ready=True, offset=6)
    b.run = False
    await b.quiet()
    b.rx = False
    b.pos = b.rx_frame = None
    await b.tick()
    b.configure(24, 32, 5)
    await b.quiet()
    await b.preload(1)
    b.queue(8)
    await b.start()
    start = b.cycle
    await b.advance(3, ready=True)
    second = (b.cycle - start) / (3 * 2 * b.slot)
    b.check(second > first, f"larger divider did not slow BCLK ({first} -> {second})")
    await b.advance(0, ready=True, offset=6)
    b.check(b.checked == 3 and b.received == 6, "reconfiguration lost or leaked a frame")
