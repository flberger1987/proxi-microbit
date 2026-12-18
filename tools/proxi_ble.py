"""One discovery policy for Ozzy and the dashboard's OTA client."""

import asyncio
from dataclasses import dataclass
import re

from bleak import BleakScanner
from bleak.exc import BleakError

NUS_SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
NUS_RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
NUS_TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"


def board_id(value):
    if not re.fullmatch(r"[a-fA-F0-9]{8}", value):
        raise ValueError("Expected eight hexadecimal digits")
    return value.upper()


@dataclass(frozen=True)
class Peer:
    device: object
    name: str
    ident: str = ""
    rssi: int | None = None

    @property
    def key(self):
        return self.ident or "@" + self.device.address


def peer(device, advertisement):
    name = getattr(advertisement, "local_name", None) or device.name
    if name not in ("Ozzy", "IMU-Sensor"):
        return None
    data = getattr(advertisement, "service_data", {}).get(NUS_SERVICE_UUID)
    ident = f"{int.from_bytes(data, 'little'):08X}" if data and len(data) == 4 else ""
    return Peer(device, name, ident, getattr(advertisement, "rssi", None))


async def nearby(timeout):
    """Enumerate candidates for manual selection or the OTA uniqueness check."""
    devices = await BleakScanner.discover(timeout=timeout, return_adv=True)
    return [p for d, ad in devices.values() if (p := peer(d, ad))]


async def find_peer(timeout, target=""):
    """Match the selected board in the current scan, even if its OS ID changed."""
    legacy = current = None

    def match(device, advertisement):
        nonlocal legacy, current
        p = peer(device, advertisement)
        if p is None or (target and p.key != target):
            return False
        if not target and p.name == "IMU-Sensor":
            legacy = p
            return False
        current = p
        return True

    result = await BleakScanner.find_device_by_filter(match, timeout=timeout)
    if result is None:
        return legacy
    return current


@dataclass(frozen=True)
class Link:
    ident: str
    interval_us: int
    latency: int
    timeout_ms: int
    mtu: int
    mode: str


def parse_link(data):
    """LINK:1 reports Zephyr's current interval, latency, supervision and ATT MTU."""
    try:
        version, ident, us, latency, timeout, mtu, mode = bytes(data).decode("ascii").strip().split(",")
        if version != "LINK:1" or mode not in ("N", "S", "P"):
            return None
        values = (us, latency, timeout, mtu)
        if any(not field.isdecimal() for field in values):
            return None
        us, latency, timeout, mtu = map(int, values)
        if not (7500 <= us <= 4000000 and 0 <= latency <= 499 and
                10 <= timeout <= 3200 and 23 <= mtu <= 517):
            return None
        return Link(board_id(ident), us, latency, timeout * 10, mtu, mode)
    except ValueError:
        return None


async def subscribe(client, notify, ident=""):
    """Check a public selector before forwarding frames or allowing commands."""
    if not ident:
        await client.start_notify(NUS_TX_UUID, notify)
        return None
    answer = asyncio.get_running_loop().create_future()
    active = False

    def gate(sender, data):
        if active:
            notify(sender, data)
        elif data.startswith(b"LINK:") and not answer.done():
            answer.set_result(parse_link(data))

    await client.start_notify(NUS_TX_UUID, gate)
    await asyncio.wait_for(client.write_gatt_char(NUS_RX_UUID, b"LINK?", response=True), 2.5)
    info = await asyncio.wait_for(answer, 2.0)
    if info is None or info.ident != ident:
        raise BleakError("Proxi ID mismatch")
    active = True
    return info
