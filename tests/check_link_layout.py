"""Audit both NCS images. Optionally enforce a version-only rebuild in one slot."""
from pathlib import Path
import argparse
import re
import struct

ROOT = Path(__file__).resolve().parents[1]
FIRMWARE = ROOT / "imu_orientation/firmware"
PAGE = 4096
SLOT_BYTES = 61 * PAGE


def check_build(directory):
    rules = (FIRMWARE / "linker/text.ld").read_text()
    anchors = {name: int(offset, 16) for name, offset in
               re.findall(r"PROXI_ANCHOR\((__proxi_\w+),\s*(0x[\da-fA-F]+)\)", rules)}
    if not anchors:
        raise ValueError("No layout anchors defined")
    reference = None
    for slot, base in (("A", 0x2000), ("B", 0x3f000)):
        folder = directory / slot / "zephyr"
        image = (folder / "zephyr.bin").read_bytes()
        listing = (folder / "zephyr.map").read_text()
        symbols = {name: int(addr, 16) - base for addr, name in
                   re.findall(r"(0x[0-9a-fA-F]+)\s+(__proxi_\w+)\s+=\s+\.", listing)}
        required = dict(__proxi_release_start=256, __proxi_release_end=288)
        required.update({name: PAGE + off for name, off in anchors.items()})
        for name, offset in required.items():
            if symbols.get(name) != offset:
                raise ValueError(f"{slot}: {name} moved from {offset:#x}. Check growth and update anchors deliberately.")
        if not 288 < symbols["__proxi_assets_end"] <= PAGE or len(image) > SLOT_BYTES:
            raise ValueError(f"{slot}: image or asset overflow")
        if reference is not None and image[256:288] != reference:
            raise ValueError("Release records differ between slots")
        reference = image[256:288]
        magic, marker = struct.unpack("<I28s", reference)
        version = marker.rstrip(b"\0")
        if not re.fullmatch(rb"FWVER=1\.0\.0-ble\.[0-9]+", version):
            raise ValueError("Invalid version marker")
        if magic != 0x50580000 ^ int(version.split(b".")[-1]):
            raise ValueError("Reset record build number mismatch")
        if any(addr and (not addr & 1 or not base+PAGE <= addr < base+len(image))
               for addr in struct.unpack_from("<63I", image, 4)):
            raise ValueError(f"{slot}: invalid interrupt vector")
        print(f"PASS {slot} · {len(anchors)} text anchors · {PAGE-symbols['__proxi_assets_end']} "
              f"free bytes in page one · {SLOT_BYTES-len(image)} free at slot end")


def check_version_pair(first, second):
    a, b = first.read_bytes(), second.read_bytes()
    if a[256:288] == b[256:288] or a[:256] != b[:256] or a[288:] != b[288:]:
        raise ValueError("Expected changes confined to the version record in the same slot")
    print("PASS version-only rebuild · only the 32-byte record differs")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, default=FIRMWARE / "build/ncs")
    parser.add_argument("--version-pair", nargs=2, type=Path, metavar=("BEFORE", "AFTER"))
    args = parser.parse_args()
    check_build(args.build)
    if args.version_pair:
        check_version_pair(*args.version_pair)
