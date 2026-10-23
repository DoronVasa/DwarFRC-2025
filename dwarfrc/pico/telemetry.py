"""
Telemetry snapshots and event logs.

Two independent streams so that log volume can never affect telemetry
rate. Logs are queued with a token bucket and drop-oldest overflow: a
burst of errors degrades logging, not the 10Hz state view.

A snapshot is built, encoded and sent cooperatively: one provider at a
time, yielding to the other tasks between them (ARCHITECTURE.md section
25). Built in one go it held the control loop and the receive task for
~23 ms ten times a second - input lag. The message is the same one.

Logging runs regardless of enabled state, per the project requirement.
"""

try:
    import asyncio
except ImportError:
    import uasyncio as asyncio

import gc

import constants
from clock import now_ms, ticks_us, us_since
from comms import protocol


class Telemetry:
    def __init__(self):
        self.link = None                  # set after Link is constructed
        self.providers = []               # callables -> dict, merged into snapshot
        self.trace_providers = []         # callables -> dict, for the trace message
        self.state_providers = []
        self._queue = []
        self._tokens = constants.LOG_MAX_PER_SEC
        self._last_refill = now_ms()
        self.seq = 0
        self.dropped_logs = 0
        self.last_bytes = 0               # size of the previous snapshot on the wire
        self.last_us = 0                  # time spent building + encoding + sending it
        self.last_block_us = 0            # ...the longest of those steps (the loop held)
        self.trace_seq = 0
        self.trace_bytes = 0
        self.trace_us = 0
        self.trace_block_us = 0
        self._min_level = constants.LOG_LEVELS.index(constants.LOG_MIN_LEVEL)

    def attach(self, link):
        self.link = link

    def add_provider(self, fn):
        """Register a callable returning a dict merged into each snapshot."""
        self.providers.append(fn)

    def add_trace_provider(self, fn):
        """Register a callable returning a dict merged into each trace
        message (latency diagnostics, constants.TRACE_ENABLED)."""
        self.trace_providers.append(fn)

    def add_state_provider(self, fn):
        """Register a callable returning a dict merged into snapshot["state"]."""
        self.state_providers.append(fn)

    # ------------------------------------------------------------- logs
    def log(self, level, text):
        try:
            if constants.LOG_LEVELS.index(level) < self._min_level:
                return
        except ValueError:
            level = "INFO"

        if constants.LOG_TO_CONSOLE:
            print("[%8d] %-5s %s" % (now_ms(), level, text))

        if len(self._queue) >= constants.LOG_QUEUE_MAX:
            self._queue.pop(0)
            self.dropped_logs += 1
        self._queue.append(protocol.make_log(now_ms(), level, text))

    def _refill(self, t):
        elapsed = t - self._last_refill
        if elapsed >= 1000:
            self._tokens = constants.LOG_MAX_PER_SEC
            self._last_refill = t

    async def task_logs(self):
        while True:
            t = now_ms()
            self._refill(t)
            while self._queue and self._tokens > 0:
                if self.link is None or not self.link.send_to_pc(self._queue[0]):
                    break
                self._queue.pop(0)
                self._tokens -= 1
            await asyncio.sleep_ms(20)

    # -------------------------------------------------------- snapshots
    @staticmethod
    def _call(fn, values):
        try:
            values.update(fn())
        except Exception as e:
            values["provider_error"] = str(e)

    def _state(self):
        state = {}
        for fn in self.state_providers:
            self._call(fn, state)
        return state

    def _state_step(self):
        return {"state": self._state()}

    def _trace_head(self):
        return {"bytes": self.trace_bytes, "us": self.trace_us,
                "block_us": self.trace_block_us}

    def _head(self):
        # gc.mem_free() is MicroPython-only; guarding it keeps the whole
        # telemetry path runnable under CPython for host-side tests.
        mem_free = getattr(gc, "mem_free", None)
        return {
            "free_mem": mem_free() if mem_free else None,
            # The previous message's: a 2 KB+ datagram is fragmented in two.
            "tel_bytes": self.last_bytes,
            "tel_us": self.last_us,
            "tel_block_us": self.last_block_us,
            "logs_queued": len(self._queue),
            "logs_dropped": self.dropped_logs,
        }

    def snapshot(self):
        """The whole message as a dict, in one go - for tests and the REPL.
        The task sends the same keys cooperatively."""
        self.seq += 1
        values = self._head()
        for fn in self.providers:
            self._call(fn, values)
        return protocol.make_telemetry(self.seq, now_ms(), self._state(), values)

    def trace_snapshot(self):
        self.trace_seq += 1
        values = self._trace_head()
        for fn in self.trace_providers:
            self._call(fn, values)
        return protocol.make_trace(self.trace_seq, now_ms(), values)

    async def _send_in_steps(self, steps, kind, seq):
        """Encode each step's dict on its own and yield between them, so
        the longest time the loop is held is one provider, not the whole
        message. type, seq and t_ms go last: t_ms is when it was sent.
        Returns (sent, bytes, busy_us, longest_step_us)."""
        parts = []
        busy = block = 0
        for step in steps:
            start = ticks_us()
            values = {}
            self._call(step, values)
            parts.append(protocol.fields(values))
            took = us_since(start)
            busy += took
            block = max(block, took)
            await asyncio.sleep_ms(0)
        start = ticks_us()
        parts.append(protocol.fields({"type": kind, "seq": seq, "t_ms": now_ms()}))
        data = protocol.join_fields(parts)
        sent = self.link.send_bytes_to_pc(data)
        took = us_since(start)
        return sent, len(data), busy + took, max(block, took)

    async def send_snapshot(self):
        self.seq += 1
        steps = [self._state_step, self._head] + self.providers
        sent, size, busy, block = await self._send_in_steps(
            steps, protocol.MSG_TELEMETRY, self.seq)
        if sent:
            self.last_bytes = size
        self.last_us, self.last_block_us = busy, block

    async def send_trace(self):
        self.trace_seq += 1
        steps = [self._trace_head] + self.trace_providers
        sent, size, busy, block = await self._send_in_steps(
            steps, protocol.MSG_TRACE, self.trace_seq)
        if sent:
            self.trace_bytes = size
        self.trace_us, self.trace_block_us = busy, block

    async def task_telemetry(self):
        period = constants.TELEMETRY_PERIOD_MS
        next_ms = now_ms()
        while True:
            if self.link is not None:
                await self.send_snapshot()
                if constants.TRACE_ENABLED and self.trace_providers:
                    await self.send_trace()
            # Paced by the clock: sending now spans a few yields, and a
            # plain sleep after it would stretch the period by that much.
            next_ms += period
            wait = next_ms - now_ms()
            if wait < 0:
                next_ms = now_ms()
                wait = 0
            await asyncio.sleep_ms(wait)
