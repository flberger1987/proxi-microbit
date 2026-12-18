#!/usr/bin/env python3
"""
OTA Firmware Upload Tool for Kosmos Proxi Robot

Uploads firmware over BLE using Nordic UART Service (NUS).
Supports Intel HEX and binary firmware files.

Usage:
    python ota_upload.py firmware.hex              # Full update (with backup)
    python ota_upload.py firmware.hex --no-backup  # Skip backup
    python ota_upload.py --backup                  # Only backup current firmware
    python ota_upload.py --status                  # Query OTA status
    python ota_upload.py --benchmark 128           # Link speed only, no flash writes

Requirements:
    pip install bleak tqdm intelhex

Protocol:
    - Commands prefixed with 0xF0
    - 224-byte data blocks
    - CRC16-CCITT for blocks, CRC32 for full image
"""

import argparse
from boot_report import parse_boot
import asyncio
import os
import struct
import sys
import time
from datetime import datetime
from enum import IntEnum
from pathlib import Path
from typing import Optional

try:
    from bleak import BleakClient, BleakScanner
    from bleak.exc import BleakError
except ImportError:
    print("Please install bleak: pip install bleak")
    sys.exit(1)

try:
    from tqdm import tqdm
except ImportError:
    # Fallback progress bar if tqdm not available
    class tqdm:
        def __init__(self, total=0, desc="", unit="", unit_scale=False, initial=0, **kwargs):
            self.total = total
            self.desc = desc
            self.n = initial

        def update(self, n=1):
            self.n += n
            pct = (self.n / self.total * 100) if self.total > 0 else 0
            print(f"\r{self.desc}: {pct:.1f}% ({self.n}/{self.total})", end="", flush=True)

        def set_postfix(self, d):
            pass  # Ignore postfix in fallback

        def close(self):
            print()

        def __enter__(self):
            return self

        def __exit__(self, *args):
            self.close()

try:
    from intelhex import IntelHex
except ImportError:
    IntelHex = None

from proxi_ble import (NUS_RX_UUID, NUS_SERVICE_UUID, NUS_TX_UUID,
                       board_id, find_peer, nearby, subscribe)

# OTA Protocol Constants
OTA_PREFIX = 0xF0
OTA_DATA_BLOCK_SIZE = 224  # Max data per block (MTU - overhead)
OTA_MAX_RETRIES = 3
OTA_MAX_WINDOW = 8
FLASH_BATCHES = (256, 384, 512)
# Timeout settings
OTA_TIMEOUT_FAST = 3.0   # seconds - for data blocks (short, with retries)
OTA_TIMEOUT_SLOW = 30.0  # seconds - for init/validate (flash erase takes time)
OTA_VERSION_SIZE = 16

# Device name
DEVICE_NAME = "Ozzy"


class OtaCommand(IntEnum):
    """OTA command codes (sent after 0xF0 prefix)."""
    TEST = 0x09      # CRC-checked RAM probe on window-capable firmware
    INIT = 0x01      # Start OTA: size(4B), crc32(4B), version(16B)
    DATA = 0x02      # Send block: block_num(2B), crc16(2B), data(224B)
    QUERY = 0x03     # Query status
    ABORT = 0x04     # Abort transfer
    RESUME = 0x08      # Explicitly resume the matching image
    VALIDATE = 0x05  # Verify and activate
    STAGE = 0x0A     # Verify and leave the inactive image pending
    BACKUP_REQ = 0x06   # Request backup
    BACKUP_ACK = 0x07   # Acknowledge backup block


class OtaResponse(IntEnum):
    """OTA response codes."""
    TEST = 0x09        # Probe response with sequence and CRC
    READY = 0x01       # Ready status struct
    ACK = 0x02         # Block acknowledged
    NAK = 0x03         # Block rejected (retransmit)
    STATUS = 0x04
    VALID_OK = 0x05    # Validation successful
    VALID_FAIL = 0x06  # Validation failed
    BACKUP_DATA = 0x07 # Backup data block
    BACKUP_DONE = 0x08 # Backup complete
    STAGED = 0x0A      # Verified without committing the new image
    ERROR = 0x10       # Two-byte header followed by one error code


class OtaError(IntEnum):
    """OTA error codes (in NAK response)."""
    NONE = 0x00
    CRC_MISMATCH = 0x01
    SEQUENCE_ERROR = 0x02
    SIZE_ERROR = 0x03
    FLASH_ERROR = 0x04
    INVALID_STATE = 0x05
    TIMEOUT = 0x06
    INVALID_PACKET = 0x07
    UNKNOWN = 0xFF

    @classmethod
    def describe(cls, code: int) -> str:
        return cls._value2member_map_.get(code, cls.UNKNOWN).name


# CRC16-CCITT lookup table (polynomial 0x1021)
CRC16_TABLE = None


def _init_crc16_table():
    """Initialize CRC16-CCITT lookup table."""
    global CRC16_TABLE
    if CRC16_TABLE is not None:
        return

    CRC16_TABLE = []
    for i in range(256):
        crc = i << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
        CRC16_TABLE.append(crc)


def crc16_ccitt(data: bytes, initial: int = 0xFFFF) -> int:
    """Calculate CRC16-CCITT checksum."""
    _init_crc16_table()
    crc = initial
    for byte in data:
        crc = ((crc << 8) ^ CRC16_TABLE[((crc >> 8) ^ byte) & 0xFF]) & 0xFFFF
    return crc


def crc32(data: bytes) -> int:
    """Calculate CRC32 checksum (standard polynomial)."""
    import binascii
    return binascii.crc32(data) & 0xFFFFFFFF


def load_firmware(filepath: str) -> tuple[bytes, str]:
    """
    Load firmware from file.

    Args:
        filepath: Path to .hex or .bin file

    Returns:
        Tuple of (firmware_bytes, detected_version)
    """
    path = Path(filepath)

    if not path.exists():
        raise FileNotFoundError(f"Firmware file not found: {filepath}")

    if path.suffix.lower() == '.hex':
        if IntelHex is None:
            raise ImportError(
                "Intel HEX support requires intelhex package.\n"
                "Install with: pip install intelhex"
            )
        ih = IntelHex(str(path))
        # Get binary data from HEX file
        start_addr = ih.minaddr()
        end_addr = ih.maxaddr()
        firmware = bytes(ih.tobinarray(start=start_addr, end=end_addr))
    elif path.suffix.lower() == '.bin':
        firmware = path.read_bytes()
    else:
        # Try to detect format
        content = path.read_bytes()
        if content.startswith(b':'):
            # Looks like Intel HEX
            if IntelHex is None:
                raise ImportError("Intel HEX support requires: pip install intelhex")
            ih = IntelHex(str(path))
            start_addr = ih.minaddr()
            end_addr = ih.maxaddr()
            firmware = bytes(ih.tobinarray(start=start_addr, end=end_addr))
        else:
            # Assume binary
            firmware = content

    # Try to detect version string in firmware
    # Look for unique "FWVER=" marker (won't conflict with format strings)
    version = "unknown"
    marker = b"FWVER="
    idx = firmware.find(marker)
    if idx >= 0:
        # Extract version string (null-terminated or until non-printable)
        ver_start = idx + len(marker)
        ver_bytes = []
        for i in range(ver_start, min(ver_start + 32, len(firmware))):
            c = firmware[i]
            if c == 0 or c < 32 or c > 126:
                break
            ver_bytes.append(c)
        if ver_bytes:
            version = bytes(ver_bytes).decode('ascii', errors='ignore').strip()

    return firmware, version


def data_frame(index: int, payload: bytes, opcode=OtaCommand.DATA) -> bytes:
    """The CRC covers the padded block, including the final erased bytes."""
    if not 1 <= len(payload) <= OTA_DATA_BLOCK_SIZE:
        raise ValueError("Invalid OTA payload length")
    padded = payload.ljust(OTA_DATA_BLOCK_SIZE, b'\xff')
    return struct.pack("<BBHH", OTA_PREFIX, opcode, index, crc16_ccitt(padded)) + padded


def receiver_window(version_line: Optional[str]) -> int:
    """Build 47 has two independent receive slots. Older builds stay serial."""
    fields = (version_line or "").split(",")
    for field in fields:
        if field.startswith("WIN:") and field[4:].isdigit():
            return max(1, min(int(field[4:]), OTA_MAX_WINDOW))
    return 2 if fields[0] == "VER:1.0.0-ble.47" else 1


class StreamError(Exception):
    """The transfer must stop or synchronize before sending more data."""


class OtaUploader:
    """OTA firmware uploader over BLE NUS."""

    def __init__(self, address: Optional[str] = None, window: int = OTA_MAX_WINDOW, *, proxi_id=None):
        if address and proxi_id:
            raise ValueError("Choose address or Proxi ID")
        self.proxi_id = board_id(proxi_id) if proxi_id else ""
        self.link = None
        self.address = address
        if not 1 <= window <= OTA_MAX_WINDOW:
            raise ValueError("Invalid OTA window")
        self.window = window
        self._responses = None
        self.recoveries = 0
        self.last_timing = None
        self.client: Optional[BleakClient] = None
        self.response_event = asyncio.Event()
        self.response_data: Optional[bytes] = None
        self.last_block_acked = -1
        self.boot_event = asyncio.Event()
        self.boot_times = None
        self.version_event = asyncio.Event()
        self.active_slot = None
        self.version_line = None
        self.connected = False

    async def find_device(self):
        """Keep the full multi-robot check unless a specific ID was requested."""
        print(f"Scanning for {DEVICE_NAME}...")
        if self.proxi_id:
            return await find_peer(10.0, self.proxi_id)
        matches = [p for p in await nearby(10.0) if p.name == DEVICE_NAME]
        if len(matches) != 1:
            print(f"Found {len(matches)} matching robots. Specify --proxi-id or --address.")
            return None
        return matches[0]

    def _notification_handler(self, sender, data: bytes):
        """Handle incoming BLE notifications."""
        if data.startswith(b"BOOT:"):
            self.boot_times = parse_boot(data.decode("ascii", errors="replace"))
            if self.boot_times is not None:
                self.boot_event.set()
            return
        if data.startswith(b"VER:"):
            for part in data.strip().split(b","):
                if part in (b"SLOT:A", b"SLOT:B"):
                    self.version_line = data.strip().decode("ascii", errors="replace")
                    self.active_slot = int(part == b"SLOT:B")
                    self.version_event.set()
            return
        # Check for OTA response (starts with 0xF0)
        if len(data) >= 2 and data[0] == OTA_PREFIX:
            if self._responses is not None:
                if not self._responses.full():
                    self._responses.put_nowait(bytes(data))
                return
            self.response_data = data
            self.response_event.set()

    async def connect(self) -> bool:
        """Connect to the device."""
        self.link = None
        self.connected = False
        self.client = None
        try:
            target, ident = self.address, ""
            if target is None:
                selected = await self.find_device()
                if selected is None or (self.proxi_id and self.proxi_id != selected.ident):
                    print("Requested Proxi not found or ambiguous.")
                    return False
                target, ident = selected.device, selected.ident

            print(f"Connecting to {ident or DEVICE_NAME}...")
            self.client = BleakClient(target, timeout=30.0, services=[NUS_SERVICE_UUID])
            await self.client.connect()

            if not self.client.is_connected:
                print("Failed to connect!")
                return False

            if not self.client.services.get_service(NUS_SERVICE_UUID):
                raise BleakError("Nordic UART Service missing")
            # Start notifications
            self.link = await subscribe(self.client, self._notification_handler, ident)
            if self.link:
                link = self.link
                print(f"Proxi {link.ident}  {link.interval_us / 1000:g} ms  "
                      f"latency {link.latency}  timeout {link.timeout_ms} ms  MTU {link.mtu}")
                if link.mode == "P":
                    raise BleakError("IR probe mode. Restart in normal mode for OTA.")
            self.connected = True
            print("Connected!")
            return True

        except (BleakError, TimeoutError) as e:
            await self.disconnect()
            print(f"Connection error: {e}")
            return False

    async def disconnect(self):
        """Disconnect from device."""
        if self.client and self.client.is_connected:
            try:
                await self.client.stop_notify(NUS_TX_UUID)
            except Exception:
                pass
            await self.client.disconnect()
        self.connected = False

    async def _send_command(self, data: bytes, timeout: float = OTA_TIMEOUT_FAST) -> Optional[bytes]:
        """Send command and wait for response."""
        if not self.client or not self.client.is_connected:
            return None

        self.response_event.clear()
        self.response_data = None

        try:
            await self.client.write_gatt_char(NUS_RX_UUID, data, response=False)
        except (BleakError, TimeoutError) as e:
            print(f"Write error: {e}")
            return None

        try:
            await asyncio.wait_for(self.response_event.wait(), timeout=timeout)
            if (self.response_data and len(self.response_data) == 3 and
                    self.response_data[1] == OtaResponse.ERROR):
                print(f"Device rejected command 0x{data[1]:02X}: {OtaError.describe(self.response_data[2])}")
            return self.response_data
        except asyncio.TimeoutError:
            return None

    async def query_status(self) -> Optional[dict]:
        """Query OTA status from device."""
        cmd = bytes([OTA_PREFIX, OtaCommand.QUERY])
        response = await self._send_command(cmd)

        if response is None:
            print("No response (timeout)")
            return None

        if len(response) < 2:
            print(f"Invalid response: {response.hex()}")
            return None

        if len(response) != 20 or response[1] not in (OtaResponse.STATUS, OtaResponse.READY):
            return None
        state, target, last, blocks, size, crc, received = struct.unpack_from("<BBHHIII", response, 2)
        return dict(state=state, target_slot=target, last_block=last, total_blocks=blocks,
                    expected_size=size, expected_crc=crc, received_size=received)

    async def query_boot(self):
        """Read the current boot's first milestones without changing OTA state."""
        if not self.client:
            return None
        self.boot_times = None
        self.boot_event.clear()
        try:
            await self.client.write_gatt_char(NUS_RX_UUID, b"BOOT?", response=True)
            await asyncio.wait_for(self.boot_event.wait(), 1.0)
        except (BleakError, TimeoutError):
            return None
        return self.boot_times

    async def query_version(self) -> Optional[str]:
        if not self.client:
            return None
        self.version_line = None
        self.version_event.clear()
        self.active_slot = None
        try:
            await self.client.write_gatt_char(NUS_RX_UUID, b"VER", response=True)
            await asyncio.wait_for(self.version_event.wait(), OTA_TIMEOUT_FAST)
        except (BleakError, TimeoutError):
            return None
        return self.version_line

    async def matches_inactive_slot(self, firmware: bytes) -> bool:
        if not 8 <= len(firmware) <= 0x3D000 or not await self.query_version():
            return False
        base = 0x3F000 if self.active_slot == 0 else 0x2000
        sp, pc = struct.unpack_from("<II", firmware)
        return (0x20000000 < sp <= 0x20020000 and sp % 4 == 0 and pc % 2 == 1
                and base + 8 <= pc < base + len(firmware))

    def _supports_plan(self, batch, stage_only, resume):
        fields = (self.version_line or "").split(",")
        if stage_only and "STAGE:1" not in fields:
            print("Receiver cannot stage an image without rebooting. No update started.")
            return False
        if batch not in FLASH_BATCHES:
            print("Unsupported flash write size.")
            return False
        if batch != 256 and (resume or "WB:512" not in fields):
            print("Experimental writes require a compatible receiver and a fresh upload.")
            return False
        return True

    async def init_transfer(
        self,
        size: int,
        crc: int,
        version: str,
        resume: bool = False,
        flash_batch: int = 256,
    ) -> bool:
        """Keep the original INIT wire format for default transfers."""
        if not self._supports_plan(flash_batch, False, resume):
            return False
        # Pad/truncate version to 16 bytes
        ver_bytes = version.encode('utf-8')[:OTA_VERSION_SIZE]
        ver_bytes = ver_bytes.ljust(OTA_VERSION_SIZE, b'\x00')

        # Build INIT command: prefix(1), cmd(1), size(4), crc32(4), version(16)
        cmd = struct.pack(
            '<BBII',
            OTA_PREFIX,
            OtaCommand.RESUME if resume else OtaCommand.INIT,
            size,
            crc
        ) + ver_bytes

        if flash_batch != 256:
            cmd += struct.pack("<H", flash_batch)

        print(f"Initializing transfer: {size} bytes, CRC32=0x{crc:08X}")
        # Use long timeout - init erases flash which takes time
        response = await self._send_command(cmd, timeout=OTA_TIMEOUT_SLOW)

        if response is None:
            print("Init timeout - no response from device")
            return False

        if len(response) == 20 and response[1] == OtaResponse.READY:
            state, slot, last, total, length, checksum, received = struct.unpack_from("<BBHHIII", response, 2)
            if (state not in (3, 5) or length != size or checksum != crc or
                    (self.active_slot is not None and slot != 1-self.active_slot) or
                    total != (size+223)//224 or last > total or
                    received != min(last*224,size) or (not resume and last)):
                return False
            self.last_block_acked = last
            print("Device ready for transfer")
            return True
        elif len(response) >= 2 and response[1] == OtaResponse.NAK:
            error = response[4] if len(response) > 4 else 0xFF
            print(f"Init rejected: error={OtaError.describe(error)}")
            return False
        else:
            print(f"Unexpected response: {response.hex()}")
            return False

    async def _pipeline(self, first, stop, width, request, accept):
        """One writer, ordered responses. Return credits only on confirmed blocks."""
        replies = self._responses = asyncio.Queue(2 * width + 2)
        sent = done = first
        try:
            while done < stop:
                while sent < min(stop, done + width):
                    await self.client.write_gatt_char(NUS_RX_UUID, request(sent), response=False)
                    sent += 1
                reply = await asyncio.wait_for(replies.get(), OTA_TIMEOUT_FAST)
                if len(reply) == 3 and reply[1] == OtaResponse.ERROR:
                    raise StreamError(OtaError.describe(reply[2]))
                if len(reply) == 5 and reply[1] == OtaResponse.NAK:
                    if reply[4] not in (OtaError.SEQUENCE_ERROR, OtaError.CRC_MISMATCH):
                        raise StreamError(OtaError.describe(reply[4]))
                if not accept(done, reply):
                    break
                done += 1
            return done, sent
        except asyncio.TimeoutError:
            return done, sent
        except (BleakError, ConnectionError) as exc:
            raise StreamError("BLE connection lost") from exc
        finally:
            self._responses = None

    async def _sync_status(self):
        """The receiver processes QUERY after pending DATA, even on a page boundary."""
        replies = self._responses = asyncio.Queue(2 * OTA_MAX_WINDOW + 2)
        try:
            for _ in range(OTA_MAX_RETRIES):
                await self.client.write_gatt_char(
                    NUS_RX_UUID, bytes([OTA_PREFIX, OtaCommand.QUERY]), response=False)
                deadline = time.monotonic() + OTA_TIMEOUT_FAST
                while time.monotonic() < deadline:
                    try:
                        packet = await asyncio.wait_for(replies.get(), deadline - time.monotonic())
                    except asyncio.TimeoutError:
                        break
                    if len(packet) == 20 and packet[1] == OtaResponse.STATUS:
                        return struct.unpack_from("<BBHHIII", packet, 2)
            raise StreamError("No matching status after a missing response")
        except (BleakError, ConnectionError, TimeoutError) as exc:
            raise StreamError("BLE connection lost during recovery") from exc
        finally:
            self._responses = None

    async def _upload_blocks(self, firmware, checksum, count, bar):
        def request(index):
            start = (index - 1) * OTA_DATA_BLOCK_SIZE
            return data_frame(index, firmware[start:start + OTA_DATA_BLOCK_SIZE])

        def accept(index, reply):
            if reply != struct.pack("<BBH", OTA_PREFIX, OtaResponse.ACK, index):
                return False
            self.last_block_acked = index
            bar.update(1)
            return True

        width = min(self.window, receiver_window(self.version_line))
        print(f"Upload window: {width} blocks")
        self.recoveries = 0
        if width > 1:
            done, sent = await self._pipeline(self.last_block_acked + 1, count + 1,
                                              width, request, accept)
            if done <= count:
                # Quiesce the queue before retrying. Never infer flash state
                # from the number of writes accepted by the host Bluetooth stack.
                state, slot, last, total, size, crc, received = await self._sync_status()
                if (slot != 1 - self.active_slot or total != count or size != len(firmware)
                        or crc != checksum or not done - 1 <= last < sent
                        or received != min(last * OTA_DATA_BLOCK_SIZE, size)
                        or state != (5 if last == count else 3)):
                    raise StreamError("Receiver status does not match this transfer")
                bar.update(last - self.last_block_acked)
                self.last_block_acked = last
                self.recoveries += 1
                print(f"Receiver confirmed {last} blocks. Switching to single-block mode.")
        for index in range(self.last_block_acked + 1, count + 1):
            start = (index - 1) * OTA_DATA_BLOCK_SIZE
            if not await self.send_block(index, firmware[start:start + OTA_DATA_BLOCK_SIZE]):
                raise StreamError(f"Failed at block {index}")
            bar.update(1)

    def _supports_data_write(self):
        services = getattr(self.client, "services", None)
        if services is None:  # In-process virtual transport
            return self.client is not None
        rx = services.get_characteristic(NUS_RX_UUID)
        return bool(rx and rx.max_write_without_response_size >= OTA_DATA_BLOCK_SIZE + 6)

    async def benchmark(self, blocks: int, window: int) -> float:
        """Measure equivalent payload throughput without starting a transfer."""
        if not 1 <= blocks <= 4096 or not 1 <= window <= OTA_MAX_WINDOW:
            raise ValueError("Invalid benchmark size")
        if not self._supports_data_write():
            raise StreamError("BLE must support 230-byte writes")
        version = await self.query_version()
        if not version:
            raise StreamError("Could not verify the receiver version")
        window = min(window, receiver_window(version))
        if ",WIN:" in version:
            seed = os.urandom(OTA_DATA_BLOCK_SIZE - 2)
            packets = [data_frame(i, struct.pack("<H", i) + seed, OtaCommand.TEST)
                       for i in range(1, blocks + 1)]

            def request(index):
                return packets[index - 1]

            def accept(index, reply):
                return reply == bytes([OTA_PREFIX, OtaResponse.TEST]) + request(index)[2:6]

            mode = "RAM, numbered CRC replies"
        elif version.split(",")[0] == "VER:1.0.0-ble.47":
            # Build 47 QUERY is read-only and ignores all bytes after the
            # opcode. The 20-byte status replies have no sequence number.
            query = bytes([OTA_PREFIX, OtaCommand.QUERY]).ljust(OTA_DATA_BLOCK_SIZE + 6, b"\0")

            def request(index):
                return query

            def accept(index, reply):
                return (len(reply) == 20 and reply[1] == OtaResponse.STATUS and
                        reply[2] == 0 and reply[3] == 1 - self.active_slot)

            mode = "Build 47 padded status, no block CRC"
        else:
            raise StreamError("Firmware does not support a read-only speed test")
        status = await self.query_status()
        if not status or status["state"] != 0:
            raise StreamError("Speed test requires an idle updater")
        print(f"Link test: {mode}, {blocks} packets, window {window}")
        started = time.monotonic()
        done, _ = await self._pipeline(1, blocks + 1, window, request, accept)
        seconds = time.monotonic() - started
        if done != blocks + 1 or await self.query_status() != status:
            raise StreamError(f"Unverified test result after {done - 1}/{blocks} replies")
        return blocks * OTA_DATA_BLOCK_SIZE / (1024 * seconds)

    async def send_block(
        self,
        block_num: int,
        data: bytes,
        retries: int = OTA_MAX_RETRIES
    ) -> bool:
        """Send a data block with retries."""
        cmd = data_frame(block_num, data)

        # Exponential backoff: 3s, 9s, 27s
        base_timeout = OTA_TIMEOUT_FAST

        for attempt in range(retries):
            # Calculate timeout with exponential backoff
            timeout = base_timeout * (3 ** attempt)  # 3s, 9s, 27s
            response = await self._send_command(cmd, timeout=timeout)

            if response is None:
                if attempt < retries - 1:
                    print(f"\rBlock {block_num}: timeout ({timeout:.0f}s), retry {attempt + 1}")
                    await asyncio.sleep(0.5)  # Short pause before retry
                    continue
                return False

            if len(response) == 3 and response[1] == OtaResponse.ERROR:
                return False
            if len(response) >= 4:
                resp_code = response[1]
                resp_block = struct.unpack('<H', response[2:4])[0]

                if resp_code == OtaResponse.ACK and len(response) == 4 and resp_block == block_num:
                    self.last_block_acked = block_num
                    # The device ACKs after its page write. Keep one block
                    # in flight and send the next one immediately on ACK.
                    return True
                elif resp_code == OtaResponse.NAK:
                    error = response[4] if len(response) > 4 else 0xFF
                    if error in (OtaError.FLASH_ERROR, OtaError.INVALID_STATE, OtaError.SIZE_ERROR):
                        print(f"Block {block_num} rejected: {OtaError.describe(error)}")
                        return False
                    if attempt < retries - 1:
                        print(f"\rBlock {block_num}: NAK error={error}, retry {attempt + 1}")
                        await asyncio.sleep(0.2)
                        continue
                    print(f"\rBlock {block_num}: NAK error={OtaError.describe(error)}")
                    return False

            if attempt < retries - 1:
                await asyncio.sleep(0.2)

        return False

    async def validate(self, stage_only=False) -> tuple[bool, Optional[tuple[int, int]]]:
        """Never fall back from staging to the activating command."""
        cmd = bytes([OTA_PREFIX, OtaCommand.STAGE if stage_only else OtaCommand.VALIDATE])
        # Use long timeout - CRC validation reads entire firmware
        response = await self._send_command(cmd, timeout=OTA_TIMEOUT_SLOW)

        if response is None:
            return False, None

        if len(response) >= 2:
            resp_code = response[1]

            expected = OtaResponse.STAGED if stage_only else OtaResponse.VALID_OK
            if resp_code == expected and len(response) == 2:
                print("Validation successful!")
                return True, None
            elif resp_code == OtaResponse.VALID_FAIL:
                if len(response) >= 10:
                    expected, actual = struct.unpack('<II', response[2:10])
                    print(f"Validation FAILED!")
                    print(f"  Expected CRC: 0x{expected:08X}")
                    print(f"  Actual CRC:   0x{actual:08X}")
                    return False, (expected, actual)
                return False, None

        return False, None

    async def abort(self) -> bool:
        """Abort current transfer."""
        cmd = bytes([OTA_PREFIX, OtaCommand.ABORT])
        reply = await self._send_command(cmd)
        return reply == bytes([OTA_PREFIX, 0])

    async def backup_firmware(self) -> Optional[bytes]:
        """Download current firmware from device."""
        print("Requesting firmware backup...")

        # Request backup
        cmd = bytes([OTA_PREFIX, OtaCommand.BACKUP_REQ])
        response = await self._send_command(cmd)

        if response is None:
            print("Backup request timeout")
            return None

        if len(response) != 8:
            print(f"Invalid backup response: {response.hex()}")
            return None

        resp_code = response[1]
        if resp_code != OtaResponse.READY:
            print(f"Backup not supported or error: code={resp_code}")
            return None

        # Parse backup info: prefix(1), code(1), size(4), total_blocks(2)
        backup_size = struct.unpack('<I', response[2:6])[0]
        total_blocks = struct.unpack('<H', response[6:8])[0]

        if (not 8 <= backup_size <= 0x3D000 or
                total_blocks != (backup_size + OTA_DATA_BLOCK_SIZE - 1) // OTA_DATA_BLOCK_SIZE):
            print("Invalid backup manifest")
            return None

        print(f"Backing up {backup_size} bytes ({total_blocks} blocks)...")

        firmware_data = bytearray()
        block_num = 0

        def request(index):
            return struct.pack("<BBH", OTA_PREFIX, OtaCommand.BACKUP_ACK, index)

        with tqdm(total=backup_size, desc="Downloading", unit="B", unit_scale=True) as pbar:
            def accept(index, reply):
                if len(reply) < 6 or reply[1] != OtaResponse.BACKUP_DATA:
                    return False
                seq, checksum = struct.unpack_from("<HH", reply, 2)
                block = reply[6:]
                if (index != seq or len(block) != min(OTA_DATA_BLOCK_SIZE, backup_size - len(firmware_data))
                        or crc16_ccitt(block) != checksum):
                    return False
                firmware_data.extend(block)
                pbar.update(len(block))
                return True

            # Only window-capable receivers support re-reading backup blocks.
            width = min(4, self.window, receiver_window(self.version_line))
            if width > 1 and ",WIN:" in (self.version_line or ""):
                try:
                    block_num, _ = await self._pipeline(0, total_blocks, width, request, accept)
                    if block_num != total_blocks:
                        if (await self._sync_status())[0] != 1:
                            return None
                        print(f"Retrying backup from block {block_num} in single-block mode.")
                except StreamError as exc:
                    print(f"Backup interrupted: {exc}")
                    return None
            while block_num < total_blocks:
                response = await self._send_command(request(block_num))
                if not response or not accept(block_num, response):
                    print(f"Invalid or missing backup block {block_num}")
                    return None
                block_num += 1

        # Final ACK returns the device CRC and releases its backup state.
        done = await self._send_command(struct.pack("<BBH", OTA_PREFIX, OtaCommand.BACKUP_ACK, block_num))
        firmware_data = bytes(firmware_data)
        if (not done or len(done) != 10 or done[1] != OtaResponse.BACKUP_DONE
                or struct.unpack_from("<II", done, 2) != (backup_size, crc32(firmware_data))):
            return None
        print(f"Backup complete: {len(firmware_data)} bytes")

        return firmware_data

    async def upload_firmware(
        self,
        firmware: bytes,
        version: str,
        resume_from: int = 0,
        *,
        flash_batch: int = 256,
        stage_only: bool = False,
    ) -> bool:
        """Upload firmware to the inactive slot. Staging never requests activation."""
        self.last_timing = None
        firmware_size = len(firmware)
        firmware_crc = crc32(firmware)
        total_blocks = (firmware_size + OTA_DATA_BLOCK_SIZE - 1) // OTA_DATA_BLOCK_SIZE

        print(f"\nFirmware: {firmware_size} bytes, {total_blocks} blocks")
        print(f"CRC32: 0x{firmware_crc:08X}")
        print(f"Version: {version}")

        # Do not let INIT erase the inactive slot if DATA cannot fit in one write.
        if not self._supports_data_write():
            print("Update stopped. BLE must support 230-byte writes.")
            return False
        if not await self.matches_inactive_slot(firmware):
            print("Update stopped. Check the inactive slot and the image start address.")
            return False
        if resume_from < 0 or resume_from > total_blocks:
            return False
        if not self._supports_plan(flash_batch, stage_only, resume_from):
            return False
        if stage_only:
            print("Staging replaces the inactive slot, including any previous fallback. "
                  "The running image will remain selected.")
        if flash_batch != 256:
            print(f"Experimental flash writes of up to {flash_batch} bytes. Resumes use 256.")
        # Keep discovery, backup and reboot out of the three wire phases.
        init_start = time.monotonic()
        if not await self.init_transfer(firmware_size, firmware_crc, version, resume_from > 0, flash_batch):
            return False
        # Only the firmware knows which bytes survived a power cycle.
        resume_from = self.last_block_acked

        start_time = time.monotonic()
        start_bytes = min(firmware_size, resume_from * OTA_DATA_BLOCK_SIZE)
        with tqdm(total=total_blocks, initial=resume_from, desc="Uploading", unit="blk") as pbar:
            try:
                await self._upload_blocks(firmware, firmware_crc, total_blocks, pbar)
            except StreamError as exc:
                print(f"Transfer interrupted: {exc}")
                option = " --stage-only" if stage_only else ""
                print(f"Check --status. For a matching suspended image use "
                      f"--resume {max(1, self.last_block_acked)}{option}")
                return False
        transfer_end = time.monotonic()
        elapsed = transfer_end - start_time
        speed = (firmware_size - start_bytes) / elapsed if elapsed > 0 else 0
        print(f"Transfer complete in {elapsed:.1f}s ({speed/1024:.2f} KiB/s)")

        # Validate
        print("Validating firmware...")
        valid, _ = await self.validate(stage_only=stage_only)
        end = time.monotonic()
        if valid and stage_only:
            status = await self.query_status()
            if (not status or status["state"] != 4 or status["target_slot"] != 1 - self.active_slot
                    or status["expected_crc"] != firmware_crc or status["expected_size"] != firmware_size
                    or status["received_size"] != firmware_size or status["total_blocks"] != total_blocks
                    or status["last_block"] != total_blocks):
                print("Could not confirm the stored image. Check --status before continuing.")
                return False
        if valid:
            self.last_timing = dict(
                init_s=start_time - init_start, transfer_s=elapsed,
                validation_s=end - transfer_end, total_s=end - init_start,
                payload_bytes=firmware_size - start_bytes,
                flash_batch=flash_batch, staged=stage_only,
                window=min(self.window, receiver_window(self.version_line)),
                recoveries=self.recoveries,
            )
            print(f"INIT to validation: {end-init_start:.2f} s "
                  f"(prepare {start_time-init_start:.2f}, transfer {elapsed:.2f}, "
                  f"verify {end-transfer_end:.2f}, recoveries {self.recoveries})")
        return valid


async def main_upload(args):
    """Main upload routine."""
    uploader = OtaUploader(args.address, args.window, proxi_id=getattr(args, "proxi_id", None))

    if not await uploader.connect():
        return 1

    try:
        # Load firmware
        firmware, version = load_firmware(args.firmware)
        print(f"Loaded: {args.firmware}")
        print(f"Size: {len(firmware)} bytes")
        print(f"Detected version: {version}")

        if not await uploader.matches_inactive_slot(firmware):
            print("Wrong slot or invalid reset vector. No backup or update started.")
            return 1

        if not uploader._supports_plan(args.flash_batch, args.stage_only, args.resume):
            return 1
        # Backup current firmware first (unless --no-backup)
        if not args.no_backup and not args.resume:
            backup_data = await uploader.backup_firmware()
            if backup_data:
                # Save backup
                timestamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S_%f")
                backup_path = f"{timestamp}_firmware.bin"
                with open(backup_path, 'xb') as f:
                    f.write(backup_data)
                print(f"Backup saved: {backup_path}")
            else:
                print("Warning: Backup failed or not supported")
                if not args.force:
                    confirm = input("Continue without backup? [y/N]: ")
                    if confirm.lower() != 'y':
                        print("Aborted")
                        return 1

        # Upload
        resume_from = args.resume if hasattr(args, 'resume') else 0
        if await uploader.upload_firmware(firmware, version, resume_from,
                                          flash_batch=args.flash_batch, stage_only=args.stage_only):
            if args.stage_only:
                print("Verified and staged. No reboot requested. To activate later, use the "
                      f"same file with --resume {uploader.last_block_acked} and omit --stage-only.")
            else:
                print("\nDevice accepted the image. Verify the running build with --status after reboot.")
            return 0
        else:
            print("\nOTA update failed!")
            return 1

    except FileNotFoundError as e:
        print(f"Error: {e}")
        return 1
    except ImportError as e:
        print(f"Error: {e}")
        return 1
    finally:
        await uploader.disconnect()


async def main_backup(args):
    """Main backup routine."""
    uploader = OtaUploader(args.address, args.window, proxi_id=getattr(args, "proxi_id", None))

    if not await uploader.connect():
        return 1

    try:
        await uploader.query_version()
        backup_data = await uploader.backup_firmware()
        if backup_data:
            timestamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S_%f")
            backup_path = f"{timestamp}_firmware.bin"
            with open(backup_path, 'xb') as f:
                f.write(backup_data)
            print(f"Backup saved: {backup_path}")
            print(f"Size: {len(backup_data)} bytes")
            print(f"CRC32: 0x{crc32(backup_data):08X}")
            return 0
        else:
            print("Backup failed!")
            return 1
    finally:
        await uploader.disconnect()


async def main_status(args):
    """Query device status."""
    uploader = OtaUploader(args.address, proxi_id=getattr(args, "proxi_id", None))

    if not await uploader.connect():
        return 1

    try:
        version = await uploader.query_version()
        if version:
            print(version)
            if not args.abort:
                boot = await uploader.query_boot()
                if boot:
                    print("First events since application entry (ms, excludes bootloader)")
                    for name, value in boot._asdict().items():
                        print(f"  {name}: {value if value is not None else 'pending'}")
        status = await uploader.query_status()
        if status:
            if args.abort:
                if status["state"] == 0:
                    print("No transfer in progress.")
                    return 0
                if status["state"] not in (1, 3, 4, 5) or not await uploader.abort():
                    print("Cancellation was not confirmed.")
                    return 1
                status = await uploader.query_status()
                if not status or status["state"] != 0:
                    return 1
                print("Transfer cancelled. Start a new upload to replace the discarded checkpoint.")
            print("\nOTA Status:")
            for key, value in status.items():
                if key == 'expected_crc':
                    print(f"  {key}: 0x{value:08X}")
                else:
                    print(f"  {key}: {value}")
            return 0
        else:
            print("Failed to query status")
            return 1
    finally:
        await uploader.disconnect()


async def main_benchmark(args):
    uploader = OtaUploader(args.address, args.window, proxi_id=getattr(args, "proxi_id", None))
    if not await uploader.connect():
        return 1
    try:
        speed = await uploader.benchmark(args.benchmark, args.window)
        print(f"Equivalent payload: {speed:.2f} KiB/s (no flash writes)")
        return 0
    except StreamError as exc:
        print(exc)
        return 1
    finally:
        await uploader.disconnect()


def main():
    parser = argparse.ArgumentParser(
        description="OTA Firmware Upload Tool for Kosmos Proxi Robot",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  python ota_upload.py firmware.hex              # Upload with backup
  python ota_upload.py firmware.hex --no-backup  # Upload without backup
  python ota_upload.py --backup                  # Only backup current firmware
  python ota_upload.py --status                  # Query OTA status
  python ota_upload.py --benchmark 128 --window 2  # Link speed with two in flight
  python ota_upload.py firmware.hex --resume 50  # Ask the device for its checkpoint
        """
    )

    parser.add_argument(
        'firmware',
        nargs='?',
        default=None,
        help='Firmware file to upload (.hex or .bin)'
    )

    selection = parser.add_mutually_exclusive_group()
    selection.add_argument("--proxi-id", type=board_id, metavar="XXXXXXXX",
                           help="Select and verify a board by its eight-digit ID (build 56+)")
    selection.add_argument(
        '-a', '--address',
        type=str,
        default=None,
        help='Explicit BLE device address or system identifier'
    )

    parser.add_argument(
        '--no-backup',
        action='store_true',
        help='Skip backup of current firmware'
    )

    parser.add_argument(
        '--backup',
        action='store_true',
        help='Only backup current firmware (no upload)'
    )

    parser.add_argument(
        '--status',
        action='store_true',
        help='Query OTA status'
    )

    parser.add_argument(
        '--resume',
        type=int,
        default=0,
        metavar='BLOCK',
        help="Request resume using the last known block. The device confirms its checkpoint"
    )

    parser.add_argument(
        '-f', '--force',
        action='store_true',
        help='Continue even if backup fails'
    )

    parser.add_argument("--abort", action="store_true",
                        help="Cancel an unfinished transfer and discard its checkpoint")
    parser.add_argument("--window", type=int, choices=range(1, OTA_MAX_WINDOW + 1), default=OTA_MAX_WINDOW,
                        help="Maximum unconfirmed blocks, 1 for the serial protocol")
    parser.add_argument("--benchmark", type=int, metavar="BLOCKS",
                        help="Measure link throughput without writing flash (1 to 4096 blocks)")
    parser.add_argument("--flash-batch", type=int, choices=FLASH_BATCHES, default=256,
                        help="Receiver flash write size, independent of BLE. 384 and 512 are experimental.")
    parser.add_argument("--stage-only", action="store_true",
                        help="Replace the inactive image and verify it without requesting a reboot")
    args = parser.parse_args()
    if args.stage_only or args.flash_batch != 256:
        if args.benchmark is not None or args.backup or args.status or args.abort or not args.firmware:
            parser.error("--flash-batch and --stage-only apply to an image upload only")
        if args.resume and args.flash_batch != 256:
            parser.error("Resuming requires --flash-batch 256 (the default)")
    if args.benchmark is not None:
        if (args.abort or args.firmware or args.backup or args.status or args.resume
                or not 1 <= args.benchmark <= 4096):
            parser.error("--benchmark requires 1 to 4096 blocks and no other action")
        return asyncio.run(main_benchmark(args))
    if args.abort and (args.status or args.backup or args.firmware or args.resume):
        parser.error("--abort must be used on its own or with a device selector")

    # Determine mode
    if args.status or args.abort:
        return asyncio.run(main_status(args))
    elif args.backup:
        return asyncio.run(main_backup(args))
    elif args.firmware:
        return asyncio.run(main_upload(args))
    else:
        parser.print_help()
        return 1


if __name__ == "__main__":
    sys.exit(main())
