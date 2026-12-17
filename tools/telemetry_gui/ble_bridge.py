"""
BLE-Qt Bridge for Telemetry Receiver

Uses qasync for asyncio-Qt integration.
"""

import asyncio
import struct
from typing import Optional

from bleak import BleakClient, BleakScanner
from display_text import Message
from ir_compare import decode as decode_ir
from ir_modulation import HELLO, Probe
from mag_protocol import SIZES as MAG_SIZES
from mag_protocol import decode_mag
from mag_spectrum import SIZES as FFT_SIZES
from mag_spectrum import decode as decode_fft
from PyQt6.QtCore import QObject, pyqtSignal
from radar_protocol import NAV_STATES, RadarDecoder
from radar_protocol import SIZES as RADAR_SIZES
from telemetry_stream import frames, rate_hz

# BLE UUIDs for Nordic UART Service (NUS)
NUS_SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
NUS_RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"  # Write to robot
NUS_TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"  # Receive from robot

# Telemetry packet format (36 bytes, little-endian)
TELEMETRY_MAGIC = 0xAB
TELEMETRY_FORMAT = '<BBIhhHhHHbbBBHhhhhhh'
TELEMETRY_SIZE = 36

# Thread stats packet format (12 bytes, little-endian)
THREAD_STATS_MAGIC = 0xAC
THREAD_STATS_FORMAT = '<BBBBIHH'  # magic, version, thread_id, thread_count, timestamp, cpu_permille, stack_used
THREAD_STATS_SIZE = 12

# Thread ID names (matches firmware enum thread_id in telemetry.h)
THREAD_NAMES = {
    0: "main",
    1: "motor",
    2: "sensor",
    3: "ble_ctrl",
    4: "telemetry",
    5: "audio",
    6: "ir_sensors",
    7: "autonav",
    8: "idle",
}

def parse_telemetry(data: bytes) -> Optional[dict]:
    """Parse a telemetry packet from raw bytes."""
    if len(data) != TELEMETRY_SIZE:
        return None
    if data[0] != TELEMETRY_MAGIC or data[1] != 1:
        return None

    fields = struct.unpack(TELEMETRY_FORMAT, data)

    return {
        'type': 'telemetry',
        'magic': fields[0],
        'version': fields[1],
        'timestamp_ms': fields[2],
        'roll': fields[3] / 10.0,
        'pitch': fields[4] / 10.0,
        'heading': fields[5] / 10.0,
        'yaw_rate': fields[6] / 10.0,
        'ir_left_mm': fields[7],
        'ir_right_mm': fields[8],
        'motor_linear': fields[9],
        'motor_angular': fields[10],
        'nav_state': fields[11],
        'nav_state_name': NAV_STATES.get(fields[11], f"UNKNOWN({fields[11]})"),
        'autonav_enabled': bool(fields[12] & 0x01),
        'motors_enabled': bool(fields[12] & 0x02),
        'heading_stale': bool(fields[12] & 0x04),
        'ir_stale': bool(fields[12] & 0x08),
        'target_heading': fields[13] / 10.0 if fields[13] != 0xFFFF else None,
        'raw_accel': (fields[14], fields[15], fields[16]),
        'raw_mag': (fields[17], fields[18], fields[19]),
    }


def parse_thread_stats(data: bytes) -> Optional[dict]:
    """Parse a thread stats packet from raw bytes."""
    if len(data) != THREAD_STATS_SIZE:
        return None
    if data[0] != THREAD_STATS_MAGIC or data[1] != 1:
        return None

    fields = struct.unpack(THREAD_STATS_FORMAT, data)

    return {
        'type': 'thread_stats',
        'magic': fields[0],
        'version': fields[1],
        'thread_id': fields[2],
        'thread_name': THREAD_NAMES.get(fields[2], f"thread_{fields[2]}"),
        'thread_count': fields[3],
        'timestamp_ms': fields[4],
        'cpu_percent': fields[5] / 10.0,  # permille to percent
        'stack_used': fields[6],
    }


class BLEReceiver(QObject):
    """BLE receiver with Qt signals for telemetry packets."""

    # Signals
    packet_received = pyqtSignal(dict)          # Main telemetry packet
    thread_stats_received = pyqtSignal(dict)    # Thread stats packet
    ir_received = pyqtSignal(list)
    mag_received = pyqtSignal(dict)
    fft_received = pyqtSignal(dict)
    radar_received = pyqtSignal(dict)
    text_received = pyqtSignal(str)             # Text response (PID:, CAL:, etc.)
    connection_changed = pyqtSignal(bool, str)  # connected, device_name
    scan_progress = pyqtSignal(object)             # status message
    error_occurred = pyqtSignal(object)            # error message

    # Reconnect settings
    RECONNECT_DELAY = 2.0  # seconds before reconnect attempt
    SCAN_TIMEOUT = 10.0    # seconds for BLE scan

    def __init__(self, address: Optional[str] = None, auto_reconnect: bool = True):
        super().__init__()
        self.write_lock = asyncio.Lock()
        self.address = address
        self.auto_reconnect = auto_reconnect
        self.client: Optional[BleakClient] = None
        self.buffer = bytearray()
        self.radar = RadarDecoder()
        self.packet_count = 0
        self.last_timestamp = None
        self.probe = None
        self._hello = None
        self.current_rate = 0.0
        self._running = False
        self._device_name = ""
        self._last_device_address: Optional[str] = None

    def _handle_notification(self, sender, data: bytes):
        if data == HELLO:
            if self._hello and not self._hello.done():
                self._hello.set_result(True)
            return
        if self.probe:
            self.probe.notify(sender, data)
            return
        if not self.buffer and data[:1] == b"\xd5":
            return
        for tag, packet in frames(self.buffer, data):
            if self._hello and not self._hello.done():
                self._hello.set_result(False)
            if tag == TELEMETRY_MAGIC:
                pkt = parse_telemetry(packet)
                self.packet_count += 1
                self.current_rate = rate_hz(self.last_timestamp, pkt['timestamp_ms'])
                self.last_timestamp = pkt['timestamp_ms']
                pkt.update(rate_hz=self.current_rate, packet_count=self.packet_count)
                self.packet_received.emit(pkt)
            elif tag == THREAD_STATS_MAGIC:
                self.thread_stats_received.emit(parse_thread_stats(packet))
            elif tag in RADAR_SIZES:
                radar = self.radar.feed(packet)
                if radar:
                    self.radar_received.emit(radar)
            elif tag in FFT_SIZES:
                record = decode_fft(packet)
                if record:
                    self.fft_received.emit(record)
            elif tag in MAG_SIZES:
                mag = decode_mag(packet)
                if mag:
                    self.mag_received.emit(mag)
            elif tag == 0xad:
                rows = decode_ir(packet)
                if rows:
                    self.ir_received.emit(rows)
            else:
                self.text_received.emit(packet.decode("utf-8", errors="replace").strip())

    def reset_stream(self):
        self.buffer.clear()
        self.radar = RadarDecoder()
        self.last_timestamp = None
        self.current_rate = self.packet_count = 0
        self.probe = None
        self._hello = None

    async def _subscribe(self):
        self.reset_stream()
        self._hello = asyncio.get_running_loop().create_future()
        await self.client.start_notify(NUS_TX_UUID, self._handle_notification)
        await self.client.write_gatt_char(NUS_RX_UUID, b"IRP?", response=True)
        try:
            is_probe = await asyncio.wait_for(self._hello, 1.5)
        except asyncio.TimeoutError:
            is_probe = False  # Legacy firmware may not understand IRP?.
        if is_probe:
            self.probe = Probe(self.client)
        else:
            await self.client.write_gatt_char(NUS_RX_UUID, b"TELEON\n", response=True)

    async def _find_robot(self) -> Optional[object]:
        self.scan_progress.emit("Scanning for Ozzy...")
        devices = await BleakScanner.discover(timeout=self.SCAN_TIMEOUT)
        for name in ("Ozzy", "IMU-Sensor"):
            for device in devices:
                if device.name == name:
                    return device
        return None

    async def connect(self):
        """One link shared by the dashboard and the measurement tab."""
        self._running = True
        while self._running:
            try:
                device = self.address or self._last_device_address or await self._find_robot()
                if not self._running:
                    return
                if not device:
                    raise RuntimeError("Ozzy not found")
                if not isinstance(device, str):
                    self._device_name = device.name
                    self._last_device_address = device.address
                self.scan_progress.emit("Connecting to Ozzy...")
                async with BleakClient(device) as client:
                    if not self._running:
                        return
                    self.client = client
                    await self._subscribe()
                    self.connection_changed.emit(True, self._device_name or str(device))
                    while self._running and client.is_connected:
                        await asyncio.sleep(.1)
            except Exception as exc:
                self._last_device_address = None
                self.error_occurred.emit(str(exc))
            finally:
                self.client = self.probe = self._hello = None
                self.connection_changed.emit(False, "")
            if not self._running or not self.auto_reconnect:
                break
            self.scan_progress.emit(Message("Disconnected. Reconnecting in {}s...", self.RECONNECT_DELAY))
            await asyncio.sleep(self.RECONNECT_DELAY)

    async def disconnect(self):
        self._running = False
        self.auto_reconnect = False
        if self.client and self.client.is_connected:
            await self.client.disconnect()

    async def send_command(self, command: str):
        if self.probe or not self.client or not self.client.is_connected:
            return False
        try:
            data = (command.rstrip("\n") + "\n").encode()
            # CoreBluetooth associates one response future with a characteristic
            # handle. Concurrent queries must not overwrite one another's future.
            client=self.client
            async with self.write_lock:
                if client is not self.client or self.probe or not client.is_connected:
                    return False
                await asyncio.wait_for(client.write_gatt_char(NUS_RX_UUID, data, response=True), 2.5)
            return True
        except Exception as exc:
            self.error_occurred.emit(Message("Failed to send command: {}", exc))
            return False
