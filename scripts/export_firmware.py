"""Export validated board images explicitly. Routine builds keep the release intact."""

from pathlib import Path
import hashlib
import json
import re
import sys
import zlib
import struct
from intelhex import IntelHex

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tests"))
from check_link_layout import check_build


def export():
    dist = ROOT / "binaries"
    dist.mkdir(exist_ok=True)
    build = ROOT / "imu_orientation/firmware/build/ncs"
    check_build(build)
    boot, a, b = [
        (build / k / "zephyr/zephyr.bin").read_bytes() for k in ("bootloader", "A", "B")
    ]
    version = re.fullmatch(rb"FWVER=1\.0\.0-ble\.(\d+)", a[260:288].rstrip(b"\0"))
    if not version:
        raise ValueError("Invalid version")
    number = int(version[1])
    path = build / "proxi-initial.hex"
    h = IntelHex(str(path))
    rec = struct.pack(
        "<I8B6I",
        0xB007F1E0,
        2,
        0,
        1,
        0,
        0,
        0,
        0,
        0,
        zlib.crc32(a),
        0,
        len(a),
        0,
        number,
        0,
    )
    if (
        h.tobinstr(start=0, size=len(boot)) != boot
        or h.tobinstr(start=8192, size=len(a)) != a
        or h.gets(0x7C000, 40) != rec + struct.pack("<I", zlib.crc32(rec))
        or any(
            not (
                0 <= lo < hi <= len(boot)
                or 8192 <= lo < hi <= 8192 + len(a)
                or 0x7C000 <= lo < hi <= 0x7C028
            )
            for lo, hi in h.segments()
        )
    ):
        raise ValueError(
            "Initial image differs from the linked binaries or contains extraneous data"
        )
    files = {"proxi-initial.hex": path.read_bytes(), "slot-A.bin": a, "slot-B.bin": b}
    sums = {k: hashlib.sha256(v).hexdigest() for k, v in files.items()}
    for k, data in files.items():
        (dist / k).write_bytes(data)
    (dist / "SHA256SUMS.txt").write_bytes(
        "".join(f"{digest}  {k}\n" for k, digest in sums.items()).encode()
    )
    (dist / "manifest.json").write_text(
        json.dumps(dict(board="bbc_microbit_v2", build=number, sha256=sums), indent=2)
        + "\n"
    )
    print("Validated bootloader, application, boot record, build", number)


if __name__ == "__main__":
    export()
