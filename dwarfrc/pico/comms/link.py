"""
WiFi + UDP link.

Owns: the WLAN interface - the robot's own network (WIFI_MODE "ap", the
default) or a network it joins (the phone hotspot, "sta") - the control
socket, the discovery beacon, and the outbound telemetry/log path.

Does NOT own: any decision about motors. On receipt of a control frame it
updates the shared ControlState and nothing else. That restriction is the
whole point of the file boundary - see control_state.py.
"""

try:
    import asyncio
except ImportError:  # MicroPython < 1.21
    import uasyncio as asyncio

import network
import socket

# MicroPython's scheduler parks a task on a socket until it is readable -
# what its own streams do (asyncio/stream.py). CPython (host tests) has no
# such module, and the receive task polls there instead.
try:
    from asyncio import core as _aio_core
except ImportError:
    try:
        from uasyncio import core as _aio_core
    except ImportError:
        _aio_core = None
_IO_QUEUE = getattr(_aio_core, "_io_queue", None)


def _readable(sock):
    """Await this to sleep until sock has a datagram (MicroPython only)."""
    yield _IO_QUEUE.queue_read(sock)

import constants
from clock import now_ms
from comms import protocol


def _broadcast_addr(ip, netmask):
    """Derive the subnet broadcast address, e.g. 192.168.43.5/255.255.255.0
    -> 192.168.43.255. Hotspot subnets vary, so this is computed, never
    assumed to be x.x.x.255."""
    try:
        ip_parts = [int(p) for p in ip.split(".")]
        mask_parts = [int(p) for p in netmask.split(".")]
        return ".".join(
            str((ip_parts[i] & mask_parts[i]) | (~mask_parts[i] & 0xFF))
            for i in range(4)
        )
    except Exception:
        return "255.255.255.255"


class Link:
    def __init__(self, state, telemetry):
        self.state = state
        self.telemetry = telemetry        # for logging; telemetry calls back in
        self.wlan = None
        self.sock = None
        self.ip = None
        self.broadcast_ip = None
        self.connected = False
        self.beacon_seq = 0
        self.tx_errors = 0
        self.last_tx_bytes = 0
        self._connect_attempts = 0
        # Set by main.py: rung when a drain leaves a fresh control frame in
        # ControlState, so the control tick runs now (main.TickPacer).
        self.notify = None
        # Latency diagnostics (constants TRACE_*): one row per control
        # frame read, and how evenly this task got to run.
        self.rx_trace = []
        self.rx_trace_dropped = 0
        self.rx_poll_gap_max_ms = 0
        self.rx_burst_max = 0
        self._last_poll_ms = None

    # ------------------------------------------------------------- wifi
    def _log(self, level, msg):
        if self.telemetry:
            self.telemetry.log(level, msg)

    async def _connect_once(self):
        wlan = self.wlan
        if wlan.isconnected():
            return True

        self._log("INFO", "wifi connecting to %s" % constants.WIFI_SSID)
        try:
            wlan.disconnect()
        except Exception:
            pass
        wlan.connect(constants.WIFI_SSID, constants.WIFI_PASSWORD)

        waited = 0
        while waited < constants.WIFI_CONNECT_TIMEOUT_MS:
            if wlan.isconnected():
                return True
            # status() < 0 means a terminal failure (bad password, no AP)
            try:
                if wlan.status() < 0:
                    self._log("ERROR", "wifi failed, status=%d" % wlan.status())
                    return False
            except Exception:
                pass
            await asyncio.sleep_ms(constants.WIFI_POLL_MS)
            waited += constants.WIFI_POLL_MS

        self._log("WARN", "wifi connect timed out")
        return False

    def _open_socket(self):
        if self.sock:
            try:
                self.sock.close()
            except Exception:
                pass
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        s.bind(("0.0.0.0", constants.CONTROL_PORT))
        s.setblocking(False)
        self.sock = s

    def _on_connected(self):
        cfg = self.wlan.ifconfig()
        self.ip, netmask = cfg[0], cfg[1]
        self.broadcast_ip = _broadcast_addr(self.ip, netmask)
        self._open_socket()
        self.connected = True
        self._log("INFO", "wifi up ip=%s bcast=%s" % (self.ip, self.broadcast_ip))

    def _power_save_off(self):
        if not constants.WIFI_POWER_SAVE:
            try:
                self.wlan.config(pm=0xA11140)  # CYW43 PM_NONE
            except Exception:
                pass

    # ------------------------------------------------- the robot's own network
    def _ap_up(self):
        try:
            return bool(self.wlan.active()) and self.wlan.ifconfig()[0] not in ("", "0.0.0.0")
        except Exception:
            return False

    def _ap_start(self):
        wlan = self.wlan
        try:
            wlan.config(essid=constants.AP_SSID, password=constants.AP_PASSWORD,
                        channel=constants.AP_CHANNEL)
        except Exception:
            # Older firmware names them ssid and key.
            wlan.config(ssid=constants.AP_SSID, key=constants.AP_PASSWORD,
                        channel=constants.AP_CHANNEL)
        wlan.active(True)
        self._power_save_off()

    async def _task_access_point(self):
        """WIFI_MODE "ap": the robot is the network and the PC joins it -
        one hop through the air instead of two, and no phone in between
        (ARCHITECTURE.md section 25). Brought up, then supervised: if it
        ever goes down it is brought up again."""
        self.wlan = network.WLAN(network.AP_IF)
        password = constants.AP_PASSWORD or ""
        if len(password) < 8:
            # WPA2 needs 8+ characters. Not starting at all is louder than
            # an open network anyone nearby could drive the robot on.
            while True:
                self._log("ERROR", "own network not started: set AP_PASSWORD (8+ "
                                   "characters) in secrets.py - docs/SETUP.md section 2")
                await asyncio.sleep_ms(constants.WIFI_BACKOFF_MS[-1])
        backoff = constants.WIFI_BACKOFF_MS
        while True:
            if self.connected:
                if not self._ap_up():
                    self.connected = False
                    self._log("WARN", "own network went down - restarting it")
                    continue
                await asyncio.sleep_ms(constants.WIFI_POLL_MS * 4)
                continue
            try:
                self._ap_start()
            except Exception as e:
                self._log("ERROR", "own network failed to start: %r" % e)
            waited = 0
            while not self._ap_up() and waited < constants.WIFI_CONNECT_TIMEOUT_MS:
                await asyncio.sleep_ms(constants.WIFI_POLL_MS)
                waited += constants.WIFI_POLL_MS
            if self._ap_up():
                self._on_connected()
                self._connect_attempts = 0
                self._log("INFO", "own network \"%s\" up on channel %d - join it from the PC"
                          % (constants.AP_SSID, constants.AP_CHANNEL))
            else:
                delay = backoff[min(self._connect_attempts, len(backoff) - 1)]
                self._connect_attempts += 1
                self._log("WARN", "own network did not come up - retry in %dms" % delay)
                try:
                    self.wlan.active(False)
                except Exception:
                    pass
                await asyncio.sleep_ms(delay)

    # ---------------------------------------------------- a joined network
    async def task_wifi(self):
        """Bring the network up, then supervise it, forever."""
        if constants.WIFI_MODE == "ap":
            await self._task_access_point()
            return
        await self._task_station()

    async def _task_station(self):
        """WIFI_MODE "sta": join WIFI_SSID (the phone hotspot). Connect,
        then supervise. Retries with backoff, forever."""
        self.wlan = network.WLAN(network.STA_IF)
        self.wlan.active(True)
        try:
            self.wlan.config(hostname=constants.WIFI_HOSTNAME)
        except Exception:
            pass
        self._power_save_off()

        backoff = constants.WIFI_BACKOFF_MS
        while True:
            if self.wlan.isconnected():
                if not self.connected:
                    self._on_connected()
                    self._connect_attempts = 0
                await asyncio.sleep_ms(constants.WIFI_POLL_MS * 4)
                continue

            if self.connected:
                self.connected = False
                # Note: no special-casing needed here. No frames arrive
                # during an outage, so the watchdog is already zeroing
                # outputs by the time this line runs.
                self._log("WARN", "wifi lost")

            ok = await self._connect_once()
            if ok:
                self._on_connected()
                self._connect_attempts = 0
            else:
                idx = min(self._connect_attempts, len(backoff) - 1)
                delay = backoff[idx]
                self._connect_attempts += 1
                self._log("INFO", "wifi retry in %dms" % delay)
                await asyncio.sleep_ms(delay)

    # --------------------------------------------------------- receive
    async def _idle(self):
        """Wait for the next datagram: asleep on the socket, so a frame is
        read the moment it lands - or, without that, a short poll."""
        if constants.RX_WAIT_ON_SOCKET and _IO_QUEUE is not None:
            await _readable(self.sock)
        else:
            await asyncio.sleep_ms(constants.RX_POLL_MS)

    async def task_receive(self):
        """Drain the control socket. Never blocks the loop."""
        while True:
            if self.sock is None:
                await asyncio.sleep_ms(50)
                continue
            t_poll = now_ms()
            if self._last_poll_ms is not None:
                gap = t_poll - self._last_poll_ms
                if gap > self.rx_poll_gap_max_ms:
                    self.rx_poll_gap_max_ms = gap
            self._last_poll_ms = t_poll
            drained = 0
            while drained < 16:  # bound the drain so one burst can't starve the loop
                try:
                    data, addr = self.sock.recvfrom(512)
                except OSError:
                    break          # EAGAIN: nothing queued
                except Exception:
                    break
                if not data:
                    break
                drained += 1
                t = now_ms()
                for msg in protocol.decode(data):
                    ctl = protocol.validate_control(msg)
                    if ctl is None:
                        self.state.frames_invalid += 1
                        continue
                    # The PC's telemetry address is learned from the source
                    # of its control frames - no PC-side beacon needed.
                    accepted = self.state.apply(ctl, t, (addr[0], constants.TELEMETRY_PORT))
                    self._trace_rx(t, ctl, accepted, drained)
            if drained > self.rx_burst_max:
                self.rx_burst_max = drained
            if self.state.fresh and self.notify is not None:
                self.notify()
            await self._idle()

    # ------------------------------------------------------ diagnostics
    RX_COLS = ("t_ms", "seq", "pc_t_ms", "accepted", "burst_n", "late_ms")

    def _trace_rx(self, t, ctl, accepted, n):
        """One row per control frame read: when, which, the PC's send time,
        whether it was used, its place in this drain (2+ = it queued behind
        another - it waited for this task) and how much later than the best
        case it came (over FRAME_MAX_LATE_MS: dropped)."""
        if not constants.TRACE_ENABLED:
            return
        if len(self.rx_trace) >= constants.TRACE_RX_ROWS:
            self.rx_trace.pop(0)
            self.rx_trace_dropped += 1
        late = self.state.last_late_ms
        self.rx_trace.append([t, ctl["seq"], int(ctl["pc_t_ms"]), 1 if accepted else 0, n,
                              None if late is None else round(late)])

    def wifi_pm(self):
        try:
            return self.wlan.config("pm")
        except Exception:
            return None

    def diagnostics(self):
        """Receive-side timing since the last trace message; resets as it
        reads."""
        data = {
            "rx_poll_gap_max_ms": self.rx_poll_gap_max_ms,
            "rx_burst_max": self.rx_burst_max,
            "rx_dropped": self.rx_trace_dropped,
            "wifi_pm": self.wifi_pm(),
            "wifi_rssi": self.rssi(),
            "rx": {"cols": self.RX_COLS, "rows": self.rx_trace},
        }
        self.rx_trace = []
        self.rx_poll_gap_max_ms = 0
        self.rx_burst_max = 0
        return data

    # ------------------------------------------------------------ send
    def _sendto(self, msg, addr):
        if self.sock is None or addr is None:
            return False
        try:
            return self._send_bytes(protocol.encode(msg), addr)
        except Exception:
            self.tx_errors += 1
            return False

    def _send_bytes(self, data, addr):
        if self.sock is None or addr is None:
            return False
        try:
            self.sock.sendto(data, addr)
            self.last_tx_bytes = len(data)
            return True
        except Exception:
            self.tx_errors += 1
            return False

    def send_to_pc(self, msg):
        return self._sendto(msg, self.state.pc_addr)

    def send_bytes_to_pc(self, data):
        """An already-encoded message (telemetry.py builds it in pieces)."""
        return self._send_bytes(data, self.state.pc_addr)

    async def task_beacon(self):
        """Broadcast presence so the PC never needs a hardcoded IP."""
        while True:
            if self.connected and self.broadcast_ip:
                self.beacon_seq += 1
                msg = protocol.make_beacon(self.ip, now_ms(), self.beacon_seq)
                self._sendto(msg, (self.broadcast_ip, constants.DISCOVERY_PORT))
            await asyncio.sleep_ms(constants.BEACON_PERIOD_MS)

    # ----------------------------------------------------------- status
    def clients(self):
        """How many devices have joined the robot's own network (None when
        it joined one instead)."""
        if constants.WIFI_MODE != "ap":
            return None
        try:
            return len(self.wlan.status("stations"))
        except Exception:
            return None

    def rssi(self):
        """Signal strength of the joined network; None on the robot's own
        network, where the PC is the one to ask."""
        if constants.WIFI_MODE == "ap":
            return None
        try:
            return self.wlan.status("rssi")
        except Exception:
            return None
