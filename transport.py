import asyncio
import concurrent.futures
import glob
import importlib
import logging
import os
import queue
import socket
import sys
import threading
import time
from typing import Optional

import serial  # pyserial

from .util import get_logger

logger = get_logger()

_BLE_BACKEND = os.environ.get('FUGU_BLE_BACKEND', 'bleak')
if _BLE_BACKEND == 'bluek':
    importlib.import_module('bluek.shadow')
elif _BLE_BACKEND == 'bumble':
    importlib.import_module('bumble_bleak.shadow')
elif _BLE_BACKEND != 'bleak':
    raise ValueError('unknown FUGU_BLE_BACKEND %r' % _BLE_BACKEND)


class Transport(object):

    def open(self):
        raise NotImplementedError()

    def is_alive(self) -> bool:
        """Whether the link is still usable. Transports that cannot tell say True — only a
        definite NO may be reported, so a transport without liveness never fakes a hang-up."""
        return True

    def read(self) -> bytes:
        raise NotImplementedError()

    def write(self, data: bytes):
        raise NotImplementedError()

    def close(self):
        raise NotImplementedError()


class SerialTransport(Transport):

    def __init__(self, port, baud=115200, timeout: Optional[float] = None):
        self.port = port
        self.baud = baud
        self.timeout = timeout
        self.ser: Optional[serial.Serial] = None

    def open(self):
        if self.ser and self.ser.is_open:
            return
        port = self.port
        if '*' in port:
            port = glob.glob(port)[0]
        logger.info(f'opening serial port {port} @ {self.baud}')
        # keep pyserial's default DTR/RTS=1: clearing them before open resets an ESP32-S3 on
        # USB-Serial-JTAG on every open (measured on macOS); the default does not
        self.ser = serial.Serial(port, baudrate=self.baud, timeout=self.timeout)

    def is_alive(self) -> bool:
        return self.ser is not None and self.ser.is_open

    def close(self):
        if self.ser is not None:
            self.ser.close()

    def write(self, data: bytes):
        self.ser.write(data)

    def read(self) -> Optional[bytes]:
        if self.ser.is_open and self.ser.readable():
            return self.ser.readline()
        return None


class SocketTransport(Transport):
    DEFAULT_PORT = 23  # telnet

    def __init__(self, ip, port=DEFAULT_PORT, timeout=4, is_telnet=True):
        self.addr = (ip, port)
        self.timeout = timeout
        self.sock = None
        self.is_telnet = is_telnet
        self.t_last_comm = time.time()
        self._why = "not connected"
        self._rx = False

    def open(self):
        # fresh socket every time so open() can be used to reconnect after a drop
        self.close()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.settimeout(self.timeout)
        # TCP keepalive so we notice silently-dead peers (e.g. ESP32 reboot mid-OTA without
        # a clean FIN) within ~10 s instead of waiting on the default ~2 h.
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
        for _name, _val in (('TCP_KEEPIDLE', 3), ('TCP_KEEPALIVE', 3),
                            ('TCP_KEEPINTVL', 2), ('TCP_KEEPCNT', 3)):
            _opt = getattr(socket, _name, None)
            if _opt is not None:
                try:
                    self.sock.setsockopt(socket.IPPROTO_TCP, _opt, _val)
                except OSError:
                    pass
        logger.debug('connecting to %s:%u', *self.addr)
        self.sock.connect(self.addr)
        self._why, self._rx = "closed", False
        self.t_last_comm = time.time()
        logger.debug('connected to %s:%u', *self.addr)

    def close(self):
        self.t_last_comm = 0
        if self.sock is not None:
            try:
                self.sock.shutdown(socket.SHUT_RDWR)  # wake a recv() blocked in the reader thread
            except OSError:
                pass
            self.sock.close()
            self.sock = None

    def _closed(self):
        return ConnectionError(f"{self.addr[0]}:{self.addr[1]}: {self._why}")

    def read(self):
        s = self.sock
        if s is None:
            raise self._closed()
        try:
            r = s.recv(1024)
            if not r:
                self._why = "peer hung up" + ("" if self._rx else " before sending anything"
                                              + (" (telnet serves one client at a time)" if self.is_telnet else ""))
                # recv()==b'' on a connected stream socket is EOF (peer sent FIN).
                # Tear down so callers stop polling and the reader thread exits.
                self.close()
                return b''
            self._rx = True
            self.t_last_comm = time.time()
            if time.time() - self.t_last_comm > 1:
                # check conn health
                if self.is_telnet:
                    self.write(bytes([255, 241]))  # send telnet NOP to probe conn TODO Are you there 246 ?
            return r
        except socket.timeout:
            # recv() hit the socket-level timeout, not a disconnect — return empty so the read
            # loop just keeps polling. Long-running commands (notably `ota <url>` during the
            # HTTP connect window before any progress logs flow) can go silent for > self.timeout
            # seconds; without this, the reader thread dies and Console.command() waits forever
            # for an OK marker that's still queued on the device.
            return b''
        except (BrokenPipeError, ConnectionResetError, OSError) as e:
            # keepalive failure surfaces as ETIMEDOUT here; treat any of these as disconnect
            logger.debug("socket read failed (%s): %s — closing", type(e).__name__, e)
            self.close()
            raise

    def write(self, data):
        s = self.sock
        if s is None:
            raise self._closed()
        i = s.send(data)
        if i > 0:
            self.t_last_comm = time.time()
        return i

    def check_connection(self) -> bool:
        if self.sock is None:
            return False
        if time.time() - self.t_last_comm < 4:
            return True

        try:
            # peek without blocking and without consuming the buffer
            data = self.sock.recv(16, socket.MSG_DONTWAIT | socket.MSG_PEEK)
            if len(data) == 0:
                # peer closed cleanly (FIN). recv() returning 0 on a stream socket = EOF.
                self.close()
                return False
        except ConnectionResetError as e:
            logger.debug("check_connection: ConnectionResetError: %s", e)
            self.close()
            return False  # socket was closed for some other reason
        except BlockingIOError:
            return True  # socket is open and reading from it would block
        except OSError as e:
            logger.debug("check_connection: OSError: %s", e)
            self.close()
            return False  # 'Bad file descriptor' or keepalive ETIMEDOUT
        except Exception as e:
            logger.warning("check_connection: unexpected %s: %s", type(e).__name__, e)
            return True
        return True


class TlsPskTransport(SocketTransport):
    """SocketTransport over TLS 1.2 with a pre-shared key (the firmware's `tlscon` service,
    TLS-PSK-WITH-AES-128-GCM-SHA256). `key` is the raw key (bytes) or its hex string. Python >= 3.13."""
    DEFAULT_PORT = 992

    def __init__(self, ip, identity, key, port=DEFAULT_PORT, timeout=4):
        super().__init__(ip, port=port, timeout=timeout, is_telnet=False)
        self.identity = identity
        self.key = bytes.fromhex(key) if isinstance(key, str) else bytes(key)

    def open(self):
        import ssl
        ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
        if not hasattr(ctx, "set_psk_client_callback"):
            raise RuntimeError("TLS-PSK needs Python >= 3.13")
        ctx.check_hostname = False
        ctx.verify_mode = ssl.CERT_NONE
        ctx.maximum_version = ssl.TLSVersion.TLSv1_2
        ctx.set_ciphers("PSK-AES128-GCM-SHA256")
        ctx.set_psk_client_callback(lambda _hint: (self.identity, self.key))
        super().open()
        self.sock = ctx.wrap_socket(self.sock)

    def check_connection(self) -> bool:
        return self.sock is not None  # MSG_PEEK/MSG_DONTWAIT are not allowed on an SSLSocket


class BleTransport(Transport):
    """Nordic UART Service (NUS) link to the firmware's BleConsoleService.

    Bridges bleak's asyncio API to the synchronous Transport interface: a private event loop runs
    in a background thread, notifications are pushed into a byte queue, and read() hands back one
    decoded line at a time (ANSI kept raw, like the serial/socket transports). Requires `bleak`.
    """

    NUS_SERVICE = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
    RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"  # write  (host -> device)
    TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"  # notify (device -> host)
    TELE_UUID = "6e400005-b5a3-f393-e0a9-e50e24dcca9e"  # notify (binary telemetry records)
    ATT_CHUNK = 20  # conservative pre-MTU-negotiation ATT payload

    @staticmethod
    def is_tele_adv(mfr_data):
        """WITH_BLE_ADV broadcast (company 0xFFFF, record magic 0xF7). It replaces the whole
        adv payload, so the NUS UUID is absent while it runs — treat it as a fugu marker."""
        return (mfr_data.get(0xFFFF) or b"")[:1] == b"\xf7"

    # Retry hard, and don't bother stretching the per-attempt timeout. On a host whose BT radio is
    # contended (a Pi's on-board controller shares silicon and antenna with wlan0), the peripheral
    # never receives the CONNECT_IND: the controller still reports LE Connection Complete: Success,
    # then the link dies ~75 ms later with 0x3e "Connection Failed to be Established", and
    # bluetoothd sits out ~5 s before it tries again. That fixed backoff — not radio time — is what
    # makes a connect take 5-17 s. So a 30 s attempt times out as readily as a 10 s one; only
    # re-issuing helps. `adapter` (below) is the actual cure.
    def __init__(self, name="fugu", address=None, scan_timeout=10.0, connect_retries=5,
                 connect_timeout=12.0, read_timeout=0.3, tele_cb=None, adapter=None,
                 pair=False):
        self.name = name
        self.address = address
        # BlueZ adapter (hci0/hci1…), $BLE_ADAPTER by default. A Pi's on-board controller shares
        # silicon and antenna with wlan0, and loses the coexistence arbitration: measured 20/30
        # connects at 3.2 s median vs 30/30 at 0.4 s on a separate dongle. Only forwarded when
        # set — the CoreBluetooth/WinRT backends reject the kwarg.
        # Accepts "hciN" or the adapter's MAC — prefer the MAC: the kernel index follows probe
        # order and moves (hci1 became hci0 here the moment the on-board radio was disabled),
        # the address doesn't. Resolved in _connect(), which has the event loop.
        self.adapter = adapter if adapter is not None else os.environ.get("BLE_ADAPTER")
        self.pair = pair
        self._adapter_kw = {}
        self.scan_timeout = scan_timeout
        self.connect_retries = connect_retries
        self.connect_timeout = connect_timeout
        self.read_timeout = read_timeout
        self.tele_cb = tele_cb  # raw-bytes callback for the TELE char (bypasses line assembly)
        self._rx: "queue.Queue[bytes]" = queue.Queue()
        self._buf = b''
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._thread: Optional[threading.Thread] = None
        self._client = None

    def _submit(self, coro, timeout=30.0):
        # Bounded: a GATT op can stall forever (e.g. BlueZ on-demand pairing for an encrypted
        # char never completing headlessly) — fail fast instead of hanging the caller.
        future = asyncio.run_coroutine_threadsafe(coro, self._loop)
        try:
            return future.result(timeout)
        except concurrent.futures.TimeoutError:
            future.cancel()
            raise

    # Process-wide: BlueZ races on concurrent scans/connects ("Operation already in progress"),
    # so every BleTransport open (incl. Console.reconnect) serializes here. Callers doing their
    # own BleakScanner scans should hold it too.
    connect_serialize = threading.Lock()

    def open(self):
        if self._client is not None:
            return
        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self._loop.run_forever, daemon=True)
        self._thread.start()
        try:
            with BleTransport.connect_serialize:
                # scan (scan_timeout) + connect_retries attempts can far exceed the per-op default
                self._submit(self._connect(),
                             timeout=self.scan_timeout
                                     + self.connect_retries * (self.connect_timeout + 5.0)
                                     + 15.0)  # _discovery_hint() rescans on the final failure
        except BaseException:
            self.close()  # stop/join the orphaned loop+thread; a timed-out _connect must not leak them
            raise

    async def _resolve_adapter(self):
        """Turn self.adapter into the {"adapter": "hciN"} kwarg bleak wants.

        "hciN" and empty pass straight through; anything containing ':' is treated as an adapter
        MAC and looked up over BlueZ's D-Bus ObjectManager. A MAC that matches no present adapter
        raises — silently falling back to the default adapter would quietly restore the very
        contention the caller asked to avoid, and look like it worked.
        """
        spec = self.adapter
        if not spec or ":" not in spec:
            self._adapter_kw = {"adapter": spec} if spec else {}
            return
        try:
            from dbus_fast.aio import MessageBus
            from dbus_fast.constants import BusType
        except ImportError as e:
            raise RuntimeError(
                f"adapter={spec!r} looks like a MAC, but adapter selection by address needs "
                "BlueZ/D-Bus (Linux only). Drop the option, or pass an 'hciN' name.") from e
        want = spec.lower()
        bus = await MessageBus(bus_type=BusType.SYSTEM).connect()
        try:
            intro = await bus.introspect("org.bluez", "/")
            mgr = bus.get_proxy_object("org.bluez", "/", intro) \
                .get_interface("org.freedesktop.DBus.ObjectManager")
            found = {}
            for path, ifaces in (await mgr.call_get_managed_objects()).items():
                ad = ifaces.get("org.bluez.Adapter1")
                if ad and "Address" in ad:
                    found[ad["Address"].value.lower()] = path.rsplit("/", 1)[-1]
        finally:
            bus.disconnect()
        if want not in found:
            raise RuntimeError(
                f"no BlueZ adapter with address {spec} (present: "
                + ", ".join(f"{h}={m}" for m, h in sorted(found.items())) + ")")
        self._adapter_kw = {"adapter": found[want]}
        logger.debug("adapter %s -> %s", spec, found[want])

    async def _find_device(self):
        from bleak import BleakScanner
        if self.address:
            return await BleakScanner.find_device_by_address(self.address, timeout=self.scan_timeout,
                                                            **self._adapter_kw)
        name = (self.name or "").lower()

        def match(d, adv):
            has_nus = self.NUS_SERVICE in (s.lower() for s in (adv.service_uuids or []))
            # The firmware carries the NUS UUID in the scan response, which macOS surfaces only
            # sporadically; when a name filter is given, trust it (NUS is verified at connect).
            if name:
                return name in (d.name or "").lower()
            return has_nus

        return await BleakScanner.find_device_by_filter(match, timeout=self.scan_timeout,
                                                       **self._adapter_kw)

    async def _discovery_hint(self):
        """`--name`/`--address` missed, or the connect failed: say what IS in range.

        A bare "not found" can't distinguish "nothing is advertising" from "your filter is wrong"
        from "it is there but won't accept a connection" — three different fixes. Never raises:
        this only ever decorates an error that is already on its way out.
        """
        try:
            from bleak import BleakScanner
            found = await BleakScanner.discover(timeout=min(self.scan_timeout, 8.0), return_adv=True,
                                                **self._adapter_kw)
        except Exception as e:
            return f" (discovery failed: {e})"
        seen = []
        for d, adv in found.values():
            nm = d.name or ""
            if "fugu" in nm.lower() or self.NUS_SERVICE in (s.lower() for s in (adv.service_uuids or [])) \
                    or self.is_tele_adv(adv.manufacturer_data):
                seen.append(f"{nm or '?'} [{d.address}] rssi {adv.rssi}")
        if not seen:
            return " (no fugu/NUS devices advertising at all)"
        return " — advertising now: " + ", ".join(sorted(seen))

    async def _connect(self):
        from bleak import BleakClient
        await self._resolve_adapter()
        dev = await self._find_device()
        if dev is None:
            what = f"name~{self.name!r}" if not self.address else f"address {self.address}"
            raise RuntimeError(f"no device matched {what} (is it advertising? `svc on ble`)"
                               + await self._discovery_hint())
        logger.info("connecting to %s [%s]", dev.name, dev.address)
        # A stale macOS LE bond ("Peer removed pairing information", the peer lost its keys) fails
        # every attempt: retries and `blueutil --unpair` do not clear it, only System Settings ->
        # Bluetooth -> Forget This Device does. Retries cover transient connect failures.
        last = None
        client = None
        for attempt in range(1, self.connect_retries + 1):
            if attempt > 1:
                # BlueZ prunes the device from its object manager shortly after the scan ends (and
                # after a failed connect), and bleak then raises "device 'dev_XX_..' not found"
                # without ever going on air — so the retries burn instantly and prove nothing.
                # Re-scan so each attempt has a live D-Bus object; keep the old dev if the re-scan
                # comes up empty, so the reported error stays the connect failure, not "not found".
                dev = await self._find_device() or dev
            client = BleakClient(dev, **self._adapter_kw)  # fresh per attempt: a half-connected client fails re-connect()
            try:
                await client.connect(timeout=self.connect_timeout)
                if self.pair:
                    await client.pair()
                break
            except Exception as e:
                last = e
                try:
                    await client.disconnect()
                except Exception:
                    pass
                # BlueZ raises BleakError('') on some failures, so an empty str(e) would print
                # "failed: " and say nothing — fall back to the exception type.
                # A stalled first attempt is routine on a scanning BlueZ host; only nag once the
                # retries start looking like a real failure.
                logger.log(logging.INFO if attempt < 3 else logging.WARNING,
                           "connect attempt %d/%d failed: %s",
                           attempt, self.connect_retries, str(e) or type(e).__name__)
                if attempt == self.connect_retries:
                    raise RuntimeError(f"could not connect to {dev.name} [{dev.address}] after "
                                       f"{attempt} attempts: {str(last) or type(last).__name__}"
                                       + await self._discovery_hint())
                await asyncio.sleep(1.5)
        try:
            await client.start_notify(self.TX_UUID, self._on_notify)
        except Exception as e:
            self._explain_cccd_failure(dev, e)
            raise
        if self.tele_cb is not None:
            try:
                await client.start_notify(self.TELE_UUID, lambda _c, d: self.tele_cb(bytes(d)))
            except Exception as e:
                raise RuntimeError(
                    f"telemetry characteristic not available ({e}) — "
                    "firmware built with CONFIG_FUGU_WITH_BLE_TELE?") from e
        self._client = client

    @staticmethod
    def _explain_cccd_failure(dev, e):
        # macOS caches the GATT table per bonded peer; after a BLE OTA shifts attribute handles the
        # cached CCCD handle no longer maps to the TX descriptor and the subscribe write is rejected
        # with ATT code 3 ("Writing is not permitted"). Forgetting the bond clears the stale cache.
        msg = str(e).lower()
        if sys.platform != "darwin" or ("not permitted" not in msg and "code=3" not in msg):
            return
        logger.error(
            "enabling notifications failed — this is macOS using a stale cached GATT for a bonded\n"
            "  device (the cache no longer matches the firmware after a BLE OTA), not a device fault.\n"
            "  Clear it and reconnect:\n"
            "    blueutil --unpair $(blueutil --paired | sed -n 's/.*address: \\([^,]*\\),.*name: \"%s\".*/\\1/p')\n"
            "    # or: System Settings > Bluetooth > %s > Forget This Device\n"
            "  then toggle Bluetooth off/on and reconnect.",
            dev.name or "<device>", dev.name or "the device")

    def _on_notify(self, _char, data: bytearray):
        self._rx.put(bytes(data))

    def is_alive(self) -> bool:
        return self._client is not None and self._client.is_connected

    def read(self) -> bytes:
        deadline = time.time() + self.read_timeout
        while True:
            nl = self._buf.find(b'\n')
            if nl >= 0:
                line, self._buf = self._buf[:nl + 1], self._buf[nl + 1:]
                return line
            remaining = deadline - time.time()
            if remaining <= 0:
                return b''
            try:
                self._buf += self._rx.get(timeout=remaining)
            except queue.Empty:
                return b''

    def write(self, data: bytes):
        # A dropped link clears bleak's service cache, so the write would surface as the very
        # confusing "Service Discovery has not been performed yet" — name the real fault instead.
        if not self.is_alive():
            raise ConnectionError(f"BLE link to {self.name or self.address} is down "
                                  "(peer disconnected) — reopen the transport")
        # write-with-response: the RX char requires an encrypted write under
        # ble_security=justworks|passkey, and some stacks drop write-without-response there.
        for off in range(0, len(data), self.ATT_CHUNK):
            self._submit(self._client.write_gatt_char(
                self.RX_UUID, data[off:off + self.ATT_CHUNK], response=True))

    def close(self):
        try:
            if self._client is not None:
                try:
                    # shorter than the _submit default: close is on the exit path, and a caller
                    # staring at a 30 s "hang" reaches for Ctrl+C, which used to abort the
                    # teardown below and leak the loop, the thread and the ACL
                    self._submit(self._client.disconnect(), timeout=10.0)
                except BaseException as e:
                    # warning, not debug: an unconfirmed disconnect means the peripheral may still
                    # hold its single connection slot until the supervision timeout, and the next
                    # open() then fails with a bare connect TimeoutError that explains nothing
                    logger.warning("ble disconnect did not confirm (%s: %s) — the peripheral may "
                                   "still hold the link", type(e).__name__, str(e) or "-")
                finally:
                    self._client = None
        finally:
            # runs even when a Ctrl+C lands in the disconnect wait above. The join is itself a
            # 2 s window, so shield it too — otherwise the interrupt escapes close() and the
            # loop/thread stay behind after all.
            try:
                if self._loop is not None:
                    self._loop.call_soon_threadsafe(self._loop.stop)
                if self._thread is not None:
                    self._thread.join(timeout=2)
            except BaseException as e:
                logger.warning("ble loop teardown incomplete (%s: %s)", type(e).__name__, str(e) or "-")


class EspHomeBleTransport(Transport):
    """NUS console reached through an ESPHome `bluetooth_proxy` (active connections).

    Talks the ESPHome native API (aioesphomeapi) to a proxy at <host:port>, opens an active GATT
    connection to the target peripheral, and bridges its NUS RX/TX characteristics to the
    synchronous Transport interface — same line-at-a-time read() as BleTransport. Plaintext API
    only (no noise PSK); an optional legacy API password is supported. The proxy must run a
    `bluetooth_proxy:` with `active: true`. Requires `aioesphomeapi`.

    The peripheral is addressed by MAC (`address`, e.g. "AA:BB:CC:DD:EE:FF") or, when none is
    given, discovered by scanning the proxy's advertisements for `name`/NUS. Bridging mirrors
    BleTransport: a private event loop runs in a background thread, notifications land in a byte
    queue, and read() returns one decoded line.
    """

    NUS_SERVICE = BleTransport.NUS_SERVICE
    RX_UUID = BleTransport.RX_UUID  # write  (host -> device)
    TX_UUID = BleTransport.TX_UUID  # notify (device -> host)
    CCCD_UUID = "00002902-0000-1000-8000-00805f9b34fb"
    API_PORT = 6053  # ESPHome native API
    ATT_CHUNK = BleTransport.ATT_CHUNK

    def __init__(self, host, proxy_port=API_PORT, password="", address=None, name="fugu",
                 address_type=0, scan_timeout=30.0, connect_timeout=20.0, connect_retries=2,
                 read_timeout=0.3):
        self.host = host
        self.proxy_port = proxy_port
        self.password = password or ""
        self.address = address  # peripheral MAC, or None to scan the proxy
        self.name = name
        self.address_type = address_type  # used only when `address` is given (0=public, 1=random)
        self.scan_timeout = scan_timeout
        self.connect_timeout = connect_timeout
        self.connect_retries = connect_retries
        self.read_timeout = read_timeout
        self._rx: "queue.Queue[bytes]" = queue.Queue()
        self._buf = b''
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._thread: Optional[threading.Thread] = None
        self._api = None
        self._addr_int = None
        self._rx_handle = None
        self._tx_handle = None
        self._mtu = 0
        self._stop_notify = None
        self._closing = False

    def _submit(self, coro, timeout=30.0):
        # Bounded: a GATT op can stall forever (e.g. BlueZ on-demand pairing for an encrypted
        # char never completing headlessly) — fail fast instead of hanging the caller.
        return asyncio.run_coroutine_threadsafe(coro, self._loop).result(timeout)

    def open(self):
        if self._api is not None:
            return
        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self._loop.run_forever, daemon=True)
        self._thread.start()
        try:
            self._submit(self._connect(), timeout=90.0)
        except BaseException:
            self.close()  # a timed-out connect must not leak the loop+thread
            raise

    @staticmethod
    def _mac_to_int(mac) -> int:
        return int(str(mac).replace(":", "").replace("-", ""), 16)

    @staticmethod
    def _parse_adv(data: bytes):
        """Parse BLE AD structures → (local_name, [128-bit-uuid-str, …], {company: mfr_bytes}).

        Modern ESPHome proxies forward raw advertisement bytes; pull out the local name (AD types
        0x08/0x09), the 128-bit service-UUID lists (0x06/0x07) and manufacturer data (0xFF) so
        name/NUS/telemetry-adv matching still works.
        """
        name, uuids, mfr = "", [], {}
        i, n = 0, len(data)
        while i + 1 < n:
            ln = data[i]
            if ln == 0 or i + 1 + ln > n:
                break
            typ, val = data[i + 1], data[i + 2:i + 1 + ln]
            if typ in (0x08, 0x09):
                name = val.decode("utf-8", "replace")
            elif typ in (0x06, 0x07):
                for off in range(0, len(val) - 15, 16):
                    h = val[off:off + 16][::-1].hex()
                    uuids.append(f"{h[:8]}-{h[8:12]}-{h[12:16]}-{h[16:20]}-{h[20:]}")
            elif typ == 0xFF and len(val) >= 2:
                mfr[int.from_bytes(val[:2], "little")] = bytes(val[2:])
            i += 1 + ln
        return name, uuids, mfr

    async def _scan(self):
        """Scan the proxy's raw advertisements; return (address, address_type, name)."""
        loop = asyncio.get_running_loop()
        found = loop.create_future()
        want = (self.name or "").lower()

        def on_raw(resp):
            if found.done():
                return
            for a in resp.advertisements:
                name, uuids, mfr = self._parse_adv(bytes(a.data))
                has_nus = self.NUS_SERVICE in uuids or BleTransport.is_tele_adv(mfr)
                # fugu firmware puts the NUS UUID in the scan response, which a passive proxy never sees
                ok = (want in name.lower()) if want else has_nus or name.lower().startswith("fugu")
                if ok:
                    found.set_result((a.address, a.address_type, name))
                    return

        unsub = self._api.subscribe_bluetooth_le_raw_advertisements(on_raw)
        try:
            return await asyncio.wait_for(found, self.scan_timeout)
        except asyncio.TimeoutError:
            raise RuntimeError(
                f"no NUS device (name~{self.name!r}) seen via proxy {self.host} in "
                f"{self.scan_timeout:.0f}s — is it advertising (`svc on ble`)? "
                f"otherwise pass --address <MAC>")
        finally:
            unsub()

    async def _connect(self):
        from aioesphomeapi import APIClient, BluetoothProxyFeature
        # noise_psk left at its None default → plaintext session (no noise encryption)
        self._api = APIClient(self.host, self.proxy_port, self.password or None)
        await self._api.connect(login=True)
        info = await self._api.device_info()
        flags = info.bluetooth_proxy_feature_flags_compat(self._api.api_version)
        if not flags & BluetoothProxyFeature.ACTIVE_CONNECTIONS:
            raise RuntimeError(
                f"{self.host} is a passive bluetooth_proxy — needs `bluetooth_proxy: active: true`")

        if self.address:
            self._addr_int, addr_type = self._mac_to_int(self.address), self.address_type
        else:
            self._addr_int, addr_type, dev_name = await self._scan()
            logger.info("proxy %s saw %s", self.host, dev_name)

        # A connect right after a previous disconnect (e.g. one-shot `-c` reconnects) can hang
        # while the device re-advertises; retry the whole GATT bring-up a couple of times.
        last = None
        for attempt in range(1, self.connect_retries + 1):
            try:
                await self._bringup(flags, addr_type)
                return
            except Exception as e:
                last = e
                logger.warning("proxy %s: NUS bring-up attempt %d/%d failed: %s",
                               self.host, attempt, self.connect_retries, e)
                try:
                    await self._api.bluetooth_device_disconnect(self._addr_int)
                except Exception:
                    pass
                if attempt < self.connect_retries:
                    await asyncio.sleep(2.0)
        raise RuntimeError(f"could not establish NUS link via proxy {self.host}: {last}")

    async def _bringup(self, flags, addr_type):
        # bluetooth_device_connect resolves on the first connection response (success OR failure),
        # so capture the outcome+MTU via the state callback and re-raise a failure ourselves.
        state = asyncio.get_running_loop().create_future()

        def on_state(connected, mtu, error):
            self._mtu = mtu
            if not state.done():
                if connected:
                    state.set_result(True)
                else:
                    state.set_exception(RuntimeError(f"BLE connect rejected (gatt error {error})"))
            elif not connected and not self._closing:
                # 534 (HCI 0x16, terminated by local host) is expected on our own close()
                logger.warning("proxy %s: peripheral disconnected (error %s)", self.host, error)

        await self._api.bluetooth_device_connect(
            self._addr_int, on_state, timeout=self.connect_timeout,
            feature_flags=flags, has_cache=False, address_type=addr_type)
        await state  # already resolved; raises if the connection response reported a failure

        svcs = await self._api.bluetooth_gatt_get_services(self._addr_int)
        cccd = None
        for s in svcs.services:
            for c in s.characteristics:
                if c.uuid == self.RX_UUID:
                    self._rx_handle = c.handle
                elif c.uuid == self.TX_UUID:
                    self._tx_handle = c.handle
                    cccd = next((d.handle for d in c.descriptors if d.uuid.lower() == self.CCCD_UUID), None)
        if self._rx_handle is None or self._tx_handle is None:
            raise RuntimeError("peripheral has no NUS RX/TX characteristics")
        if cccd is None:
            raise RuntimeError("NUS TX characteristic has no CCCD")

        self._stop_notify, _ = await self._api.bluetooth_gatt_start_notify(
            self._addr_int, self._tx_handle, self._on_notify)
        # The notify request only registers the proxy-side callback (aioesphomeapi and the proxy
        # leave the CCCD to the client, as bleak-esphome does); without this write a peer only
        # notifies if it restored a subscription stored with the bond.
        await self._api.bluetooth_gatt_write_descriptor(self._addr_int, cccd, b'\x01\x00')

    def _on_notify(self, _handle, data):
        self._rx.put(bytes(data))

    def read(self) -> bytes:
        deadline = time.time() + self.read_timeout
        while True:
            nl = self._buf.find(b'\n')
            if nl >= 0:
                line, self._buf = self._buf[:nl + 1], self._buf[nl + 1:]
                return line
            remaining = deadline - time.time()
            if remaining <= 0:
                return b''
            try:
                self._buf += self._rx.get(timeout=remaining)
            except queue.Empty:
                return b''

    def write(self, data: bytes):
        # chunk to the negotiated MTU (ATT overhead 3 B); fall back to the pre-MTU 20 B payload
        chunk = self._mtu - 3 if self._mtu > 23 else self.ATT_CHUNK
        for off in range(0, len(data), chunk):
            self._submit(self._api.bluetooth_gatt_write(
                self._addr_int, self._rx_handle, data[off:off + chunk], True))

    def close(self):
        self._closing = True
        try:
            if self._api is not None:
                for what, coro in (("stop_notify", self._stop_notify() if self._stop_notify else None),
                                   ("disconnect", self._api.bluetooth_device_disconnect(self._addr_int)
                                    if self._addr_int is not None else None),
                                   ("api", self._api.disconnect())):
                    if coro is None:
                        continue
                    try:
                        self._submit(coro, timeout=10.0)
                    except BaseException as e:
                        # see BleTransport.close(): an unconfirmed disconnect can leave the
                        # peripheral's connection slot allocated, so say so
                        logger.warning("ble-proxy %s did not confirm (%s: %s)",
                                       what, type(e).__name__, str(e) or "-")
                self._api = None
        finally:
            # runs even when a Ctrl+C lands in one of the waits above (the join is a 2 s window
            # of its own, so shield that too — see BleTransport.close())
            try:
                if self._loop is not None:
                    self._loop.call_soon_threadsafe(self._loop.stop)
                if self._thread is not None:
                    self._thread.join(timeout=2)
            except BaseException as e:
                logger.warning("ble-proxy loop teardown incomplete (%s: %s)",
                               type(e).__name__, str(e) or "-")


class MqttTransport(Transport):
    """Console over MQTT, via the broker the device is configured to use.

    The firmware mirrors all console output to `pv/log/<hostname>` and (with the command
    subscription in `MqttService::onStart`) accepts commands on `pv/log/<hostname>/cmd`; the
    OK/ERR marker comes back on the log topic. `device` is matched as a substring of the
    advertised hostname (like the BLE name filter); the full hostname is learned from the first
    log message and used for the command topic. Requires `paho-mqtt`.

    `writable=False` makes it a read-only monitor — `write()` is a no-op, so it streams the
    device's output without ever publishing commands.
    """

    LOG_ROOT = "pv/log/"

    def __init__(self, host, port=1883, username=None, password=None, device="fugu",
                 writable=True, discover_timeout=10.0, read_timeout=0.3):
        self.host = host
        self.port = port
        self.username = username
        self.password = password
        self.device = device or ""
        self.writable = writable
        self.discover_timeout = discover_timeout
        self.read_timeout = read_timeout
        self.hostname = None  # full device hostname, learned from the first matching log topic
        self._rx: "queue.Queue[bytes]" = queue.Queue()
        self._buf = b''
        self._client = None
        self._learned = threading.Event()
        self._seen = set()  # non-matching hostnames, for the discovery error
        self._subscribed = threading.Event()
        self._connect_rc = None
        self._echo = threading.Condition()
        self._want = None  # command awaiting its echo on .../cmd, and how often it came back
        self._got = 0
        self._echo_timeout = 15.0  # a tunnelled broker can take several s

    def _on_connect(self, client, _userdata, _flags, rc, _props=None):
        self._connect_rc = rc
        if not rc.is_failure:
            client.subscribe(self.LOG_ROOT + "#")  # output is pv/log/<hostname>, cmd echo is .../cmd

    def _on_cmd_echo(self, _client, _userdata, msg):
        if msg.topic == f"{self.LOG_ROOT}{self.hostname}/cmd":
            with self._echo:
                if msg.payload == self._want:
                    self._got += 1
                    self._echo.notify_all()

    def _on_subscribe(self, _client, _userdata, _mid, reason_codes, _props=None):
        if not any(rc.is_failure for rc in reason_codes):
            self._subscribed.set()

    def open(self):
        if self._client is not None:
            return
        import paho.mqtt.client as mqtt
        from paho.mqtt.enums import CallbackAPIVersion
        c = mqtt.Client(CallbackAPIVersion.VERSION2)
        if self.username:
            c.username_pw_set(self.username, self.password or "")
        c.on_message = self._on_message
        c.on_connect = self._on_connect
        c.on_subscribe = self._on_subscribe
        c.message_callback_add(self.LOG_ROOT + "+/cmd", self._on_cmd_echo)
        logger.info("connecting to broker %s:%u", self.host, self.port)
        c.connect(self.host, self.port, 60)
        c.loop_start()
        self._client = c
        # a command published before CONNACK/SUBACK is lost without an error, so wait for both
        if not self._subscribed.wait(self.discover_timeout):
            self.close()
            raise ConnectionError(f"MQTT broker {self.host}:{self.port}: no CONNACK/SUBACK within "
                                  f"{self.discover_timeout:g} s ({self._connect_rc or 'no reply'})")
        # learn the device hostname from its log stream (needed to address the command topic)
        if not self._learned.wait(self.discover_timeout):
            seen = ", ".join(sorted(self._seen)) or "none"
            if self.device and (self.device.lower() != "fugu" or not self.writable):
                logger.warning("no log seen on %s*%s*; assuming hostname=%r (seen: %s)",
                               self.LOG_ROOT, self.device, self.device, seen)
                self.hostname = self.device
            else:
                self.close()
                raise RuntimeError(f"no hostname matching {self.device!r} under {self.LOG_ROOT} within "
                                   f"{self.discover_timeout:g} s (seen: {seen}); pass the device name")

    def _on_message(self, _client, _userdata, msg):
        parts = msg.topic.split("/")
        if len(parts) != 3:
            return
        hostname = parts[2]
        if self.device.lower() not in hostname.lower():
            if len(self._seen) < 16:
                self._seen.add(hostname)
            return
        if self.hostname is None:
            self.hostname = hostname
            logger.info("device hostname: %s", hostname)
            self._learned.set()
        self._rx.put(msg.payload)

    def read(self) -> bytes:
        deadline = time.time() + self.read_timeout
        while True:
            nl = self._buf.find(b'\n')
            if nl >= 0:
                line, self._buf = self._buf[:nl + 1], self._buf[nl + 1:]
                return line
            remaining = deadline - time.time()
            if remaining <= 0:
                return b''
            try:
                self._buf += self._rx.get(timeout=remaining)
            except queue.Empty:
                return b''

    def write(self, data: bytes):
        if not self.writable:
            return  # read-only monitor
        if not self.hostname:
            raise RuntimeError("device hostname unknown; cannot publish command")
        # MQTT is message-framed, not a byte stream: publish one trimmed command per write
        cmd = data.decode("utf-8", "replace").strip()
        if cmd:
            # QoS 0 is never retransmitted, so a command cannot run twice; the broker routing it
            # back to our own pv/log/# subscription confirms it was accepted
            with self._echo:
                self._want, self._got = cmd.encode(), 0
            # paho's loop thread holds its callback mutex while delivering the echo: publish unlocked
            rc = self._client.publish(f"{self.LOG_ROOT}{self.hostname}/cmd", cmd, qos=0).rc
            if rc != 0:
                raise ConnectionError(f"MQTT publish of {cmd!r} failed (rc {rc})")
            with self._echo:
                if not self._echo.wait_for(lambda: self._got > 0, self._echo_timeout):
                    raise ConnectionError(f"MQTT broker did not route command {cmd!r} back within {self._echo_timeout:g} s")

    def close(self):
        if self._client is not None:
            try:
                self._client.loop_stop()
                self._client.disconnect()
            except Exception as e:
                logger.debug("mqtt disconnect: %s", e)
            self._client = None
        self._subscribed.clear()
