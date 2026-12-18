"""Initial micro:bit V2 installation via the DAPLink mass-storage interface."""

from dataclasses import dataclass
import ctypes
import hashlib
from io import StringIO
import json
import os
from pathlib import Path
import re
import struct
import sys
import time
import zlib

from intelhex import IntelHex
from native import RESOURCE

BUNDLE = RESOURCE / "binaries"
FILENAME = "proxi-initial.hex"
V2 = {"9903", "9904", "9905", "9906"}


@dataclass(frozen=True)
class Board:
    mount: Path
    uid: str


@dataclass(frozen=True)
class Image:
    data: bytes
    build: int
    sha256: str


def load_image(folder=BUNDLE):
    """Only the bundled combined HEX can be written. OTA BINs are not USB images."""
    meta = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    data = (folder / FILENAME).read_bytes()
    digest = hashlib.sha256(data).hexdigest()
    if meta["board"] != "bbc_microbit_v2" or meta["sha256"][FILENAME] != digest:
        raise ValueError("Invalid image digest")
    h = IntelHex(StringIO(data.decode("ascii")))
    record = h.gets(0x7C000, 40)
    _, _, _, _, _, _, _, _, _, crc, _, size, _, build, _, _ = struct.unpack(
        "<I8B7I", record
    )
    prefix = struct.pack(
        "<I8B6I", 0xB007F1E0, 2, 0, 1, 0, 0, 0, 0, 0, crc, 0, size, 0, build, 0
    )
    if (
        record != prefix + struct.pack("<I", zlib.crc32(prefix))
        or build != meta["build"]
        or not 4096 < size <= 0x3D000
        or any(
            not (
                0 <= lo < hi <= 0x2000
                or 0x2000 <= lo < hi <= 0x2000 + size
                or 0x7C000 <= lo < hi <= 0x7C028
            )
            for lo, hi in h.segments()
        )
    ):
        raise ValueError("Invalid flash layout")
    a = h.tobinstr(start=0x2000, size=size)
    if (
        zlib.crc32(a) != crc
        or hashlib.sha256(a).hexdigest() != meta["sha256"]["slot-A.bin"]
        or a[260:288] != f"FWVER=1.0.0-ble.{build}".encode().ljust(28, b"\0")
    ):
        raise ValueError("Invalid slot A")
    for start, low, end in ((0, 8, 8192), (8192, 12288, 8192 + size)):
        sp, pc = struct.unpack("<II", h.gets(start, 8))
        if not (
            0x20000000 < sp <= 0x20020000 and sp % 4 == 0 and pc & 1 and low <= pc < end
        ):
            raise ValueError("Invalid reset vectors")
    return Image(data, build, digest)


def volumes():
    if sys.platform == "win32":
        k = ctypes.windll.kernel32
        mask = k.GetLogicalDrives()
        for i in range(26):
            if not mask & (1 << i):
                continue
            root = f"{chr(65 + i)}:\\"
            label = ctypes.create_unicode_buffer(256)
            if (
                k.GetDriveTypeW(root) == 2
                and k.GetVolumeInformationW(
                    root, label, len(label), None, None, None, None, 0
                )
                and label.value.upper() == "MICROBIT"
            ):
                yield Path(root)
    else:
        roots = (
            [Path("/Volumes")]
            if sys.platform == "darwin"
            else [
                Path("/media"),
                Path("/media") / Path.home().name,
                Path("/run/media") / Path.home().name,
            ]
        )
        for root in roots:
            if root.is_dir():
                for path in root.glob("MICROBIT*"):
                    if (
                        re.fullmatch(r"MICROBIT(?: \d+)?", path.name)
                        and not path.is_symlink()
                        and path.is_mount()
                    ):
                        yield path


def identify(path):
    details = path / "DETAILS.TXT"
    if path.is_symlink() or details.is_symlink() or not details.is_file():
        return None
    with details.open("rb") as stream:
        text = stream.read(8192).decode("ascii", "replace")
    serial = re.search(r"(?im)^Unique ID:[ \t]*([a-f0-9]{16,80})[ \t]*\r?$", text)
    if (
        not serial
        or serial[1][:4] not in V2
        or not re.search(r"(?im)^Daplink Mode:\s*Interface\s*$", text)
    ):
        return None
    return Board(path, serial[1].upper())


def boards():
    found = []
    for path in volumes():
        try:
            candidate = identify(path)
        except OSError:
            continue
        if candidate:
            found.append(candidate)
    return found


def install(target, image, progress, *, timeout=25):
    """Revalidate the selected device and release at the write boundary."""
    current = load_image()
    if current != image or boards() != [target] or identify(target.mount) != target:
        raise RuntimeError("Gerät oder Firmware hat sich geändert. Erneut suchen.")
    if any((target.mount / name).exists() for name in ("FAIL.TXT", "ASSERT.TXT")):
        raise RuntimeError(
            "DAPLink meldet einen Fehler. USB trennen, wieder anschließen und erneut prüfen."
        )
    # Exclusive creation also rejects existing files and symlinks. Never retry
    # a partial copy after a reboot, even if a drive appears at the same path.
    with (target.mount / "PROXI.HEX").open("xb", buffering=0) as output:
        data = memoryview(current.data)
        done = 0
        while done < len(data):
            size = output.write(data[done : done + 16384])
            if not size:
                raise IOError("Incomplete transfer")
            done += size
            progress(done * 100 // len(data))
        os.fsync(output.fileno())
    # DAPLink normally unmounts and returns. Copy completion alone is not
    # evidence that the program booted. Do not retry on an ambiguous result.
    absent = False
    returned = None
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        time.sleep(0.25)
        current_boards = boards()
        if target not in current_boards:
            absent = True
            returned = None
            continue
        if any((target.mount / name).exists() for name in ("FAIL.TXT", "ASSERT.TXT")):
            raise RuntimeError(
                "DAPLink hat die Datei abgelehnt. FAIL.TXT oder ASSERT.TXT prüfen."
            )
        if absent:
            returned = returned or time.monotonic()
            if time.monotonic() - returned > 1:
                return True
    return False
