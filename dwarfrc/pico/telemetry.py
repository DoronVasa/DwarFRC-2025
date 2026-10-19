"""
Telemetry snapshots and event logs.

Two independent streams so that log volume can never affect telemetry
rate. Logs are queued with a token bucket and drop-oldest overflow: a
burst of errors degrades logging, not the 10Hz state view.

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
        self.last_us = 0                  # time to build + encode + send it
        self.trace_seq = 0
        self.trace_bytes = 0
        self.trace_us = 0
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
    def snapshot(self):
        self.seq += 1
        state = {}
        for fn in self.state_providers:
            try:
                state.update(fn())
            except Exception as e:
                state["provider_error"] = str(e)
        # gc.mem_free() is MicroPython-only; guarding it keeps the whole
        # telemetry path runnable under CPython for host-side tests.
        mem_free = getattr(gc, "mem_free", None)
        values = {
            "free_mem": mem_free() if mem_free else None,
            # The previous message's: a 2 KB+ datagram is fragmented in two.
            "tel_bytes": self.last_bytes,
            "tel_us": self.last_us,
            "logs_queued": len(self._queue),
            "logs_dropped": self.dropped_logs,
        }
        for fn in self.providers:
            try:
                values.update(fn())
            except Exception as e:
                values["provider_error"] = str(e)
        return protocol.make_telemetry(self.seq, now_ms(), state, values)

    def trace_snapshot(self):
        self.trace_seq += 1
        values = {"bytes": self.trace_bytes, "us": self.trace_us}
        for fn in self.trace_providers:
            try:
                values.update(fn())
            except Exception as e:
                values["provider_error"] = str(e)
        return protocol.make_trace(self.trace_seq, now_ms(), values)

    async def task_telemetry(self):
        while True:
            if self.link is not None:
                start = ticks_us()
                if self.link.send_to_pc(self.snapshot()):
                    self.last_bytes = self.link.last_tx_bytes
                self.last_us = us_since(start)
                if constants.TRACE_ENABLED and self.trace_providers:
                    start = ticks_us()
                    if self.link.send_to_pc(self.trace_snapshot()):
                        self.trace_bytes = self.link.last_tx_bytes
                    self.trace_us = us_since(start)
            await asyncio.sleep_ms(constants.TELEMETRY_PERIOD_MS)
