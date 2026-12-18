"""Simulate first boot and a complete inactive-slot update using release files."""

import asyncio
import hashlib
from pathlib import Path
import tempfile
import sys

from intelhex import IntelHex

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / "tools"))
import usb_install as usb
import ota_upload as ota
from virtual_proxi import Robot, build


async def run():
    image = usb.load_image()
    for entry in (usb.BUNDLE / "SHA256SUMS.txt").read_text().splitlines():
        sha, name = entry.split()
        assert hashlib.sha256((usb.BUNDLE / name).read_bytes()).hexdigest() == sha
    a = (usb.BUNDLE / "slot-A.bin").read_bytes()
    b, version = ota.load_firmware(usb.BUNDLE / "slot-B.bin")
    assert version == f"1.0.0-ble.{image.build}"
    with tempfile.TemporaryDirectory() as tmp:
        binary = build(tmp)
        flash = Path(tmp) / "board.bin"
        flash.write_bytes(
            IntelHex(str(usb.BUNDLE / usb.FILENAME)).tobinstr(start=0, size=512 * 1024)
        )
        for slot, expected in enumerate((a, b)):
            with Robot(binary, flash) as bot:
                client = ota.OtaUploader(window=8)
                client.client = bot
                bot.notify = client._notification_handler
                assert (
                    bot.state["slot"] == slot
                    and bot.state["versions"][slot] == image.build
                )
                assert (await client.query_version()).startswith("VER:" + version + ",")
                assert not any(bot.state["pwm"])
                assert await client.backup_firmware() == expected
                if slot == 0:
                    assert not await client.matches_inactive_slot(a)
                    assert await client.upload_firmware(b, version, flash_batch=512)
                    assert bot.state["reboot"] and client.last_timing["window"] == 8
        print("PASS initial HEX, device record, both slot readbacks, simulated OTA")


if __name__ == "__main__":
    asyncio.run(run())
