"""Send both compiled images through the OTA client and virtual firmware. No radio."""

import asyncio
import contextlib
import io
from pathlib import Path
import sys
import tempfile
from unittest.mock import AsyncMock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import ota_upload as ota
from virtual_proxi import Robot, build


async def main():
    directory = ROOT / "imu_orientation/firmware/build/ncs"
    with tempfile.TemporaryDirectory() as d:
        executable = build(d, sanitize=True)
        flash = Path(d) / "virtual-flash.bin"
        previous = None
        for slot, base in ((1, 0x3F000), (0, 0x2000)):
            name = "AB"[slot]
            data, version = ota.load_firmware(directory / name / "zephyr/zephyr.bin")
            with Robot(executable, flash) as robot:
                client = ota.OtaUploader()
                client.client = robot
                robot.notify = client._notification_handler
                # Skip only the uploader's wall-clock pacing. Flash time runs in the simulator.
                with (
                    patch.object(ota, "tqdm"),
                    patch.object(ota.asyncio, "sleep", AsyncMock()),
                    contextlib.redirect_stdout(io.StringIO()),
                ):
                    assert robot.state["slot"] == 1 - slot
                    if previous is not None:
                        assert await client.backup_firmware() == previous
                        assert not await client.matches_inactive_slot(previous)
                    ok = await client.upload_firmware(data, version)
                    if not ok or not robot.state["reboot"] or robot.state["slot"] != slot:
                        raise AssertionError(f"Update for {name} failed: {robot.state}")
            if flash.read_bytes()[base : base + len(data)] != data:
                raise AssertionError("flash mismatch")
            previous = data
            print(f"PASS: simulated slot {name}, {len(data)} bytes, {version}")
        with Robot(executable, flash) as robot:
            assert robot.state["slot"] == 0 and robot.state["slots"] == [1, 1]
            assert robot.state["versions"] == [int(version.split(".")[-1])] * 2
            assert robot.state["ota"] == 0 and robot.state["pwm"] == [0, 0]


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Use Python without -O")
    asyncio.run(main())
