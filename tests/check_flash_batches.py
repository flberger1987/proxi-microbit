"""Replay a slot B transfer offline. Only explicit firmware sleeps advance the clock."""
import argparse
import asyncio
import contextlib
import csv
import io
from pathlib import Path
import sys
import tempfile
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import ota_upload as ota
from virtual_proxi import Robot, build

BASE = 0x3F000
END = 0x7C000
PAGE = 4096


async def replay(image, previous, csv_file):
    data, version = ota.load_firmware(image)
    if not 8 <= len(data) <= END - BASE:
        raise ValueError("Invalid image length")
    # Start with a used destination, never a physical connection.
    initial = bytearray(b"\xff" * 524288)
    old = previous.read_bytes() if previous else bytes(END - BASE)
    if not 0 < len(old) <= END - BASE:
        raise ValueError("Invalid previous image length")
    initial[BASE:END] = old.ljust(END - BASE, b"\xff")
    results = []
    with tempfile.TemporaryDirectory() as work:
        exe = build(work, sanitize=True)
        for size in ota.FLASH_BATCHES:
            path = Path(work) / "virtual-flash.bin"
            path.write_bytes(initial)
            with (Robot(exe, path) as robot, contextlib.redirect_stdout(io.StringIO()),
                  patch.object(ota, "tqdm")):
                client = ota.OtaUploader(window=8)
                client.client = robot
                robot.notify = client._notification_handler
                start = robot.state["ms"]
                ok = await client.upload_firmware(data, version, flash_batch=size, stage_only=True)
                if not ok or robot.state["slot"] != 0 or robot.state["slots"] != [1, 0]:
                    raise RuntimeError(f"Staging failed for {size}")
                if robot.state["reboot"] or robot.state["ota"] != 4 or any(robot.state["pwm"]):
                    raise RuntimeError("Unexpected reset, OTA state or motion")
                erases, writes, journal_erases, journal_writes = robot.state["flash_ops"]
                waits = robot.state["ms"] - start
                if client.last_timing["window"] != 8 or client.recoveries:
                    raise RuntimeError("Unexpected transfer window or failed recovery")
            raw = path.read_bytes()
            length = (len(data) + PAGE - 1) // PAGE * PAGE
            if (raw[BASE:BASE+length] != data.ljust(length, b"\xff") or
                    raw[:BASE] != initial[:BASE] or raw[0x7E000:] != initial[0x7E000:]):
                raise RuntimeError("Readback mismatch")
            results.append(dict(
                batch_bytes=size, payload_bytes=len(data), image_crc32=f"{ota.crc32(data):08X}",
                window=8, page_erases=erases, write_calls=writes, journal_erases=journal_erases,
                journal_writes=journal_writes, fixed_wait_ms=waits, reboot_requested=False,
                readback="verified",
            ))
    writer = csv.DictWriter(csv_file, fieldnames=results[0])
    writer.writeheader()
    writer.writerows(results)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--image", type=Path,
                        default=ROOT / "imu_orientation/firmware/build/ncs/B/zephyr/zephyr.bin")
    parser.add_argument("--previous", type=Path, help="Previous contents of B (default: all zeros)")
    args = parser.parse_args()
    asyncio.run(replay(args.image, args.previous, sys.stdout))
