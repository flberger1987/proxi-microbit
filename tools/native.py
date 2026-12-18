"""Small C helpers shared by source checkouts and standalone desktop packages."""

from pathlib import Path
import ctypes
import os
import shutil
import subprocess
import sys
import tempfile

TOOLS = Path(__file__).resolve().parent
PROJECT = TOOLS.parent
FROZEN = bool(getattr(sys, "frozen", False))
DATA = Path.home() / "Proxi" if FROZEN else PROJECT
RESOURCE = TOOLS if FROZEN else PROJECT
WINDOWS = sys.platform == "win32"
NATIVE = TOOLS / "native" if FROZEN else PROJECT / "build" / "desktop" / "native"
SOURCE = PROJECT / "imu_orientation" / "firmware" / "src"
PARTS = {
    "sounds": ["sound_bank.c"],
    "radar": [TOOLS / "radar_sim.c", "nav_core.c"],
    "mag": [TOOLS / "mag_sim.c", "mag_model.c", "heading_filter.c", "mahony_filter.c"],
    "spectrum": ["mag_fft.c"],
}


def filename(name, windows=WINDOWS):
    if name == "virtual-proxi":
        return name + (".exe" if windows else "")
    return name + (
        ".dll" if windows else ".dylib" if sys.platform == "darwin" else ".so"
    )


def compile_helper(name, dest, windows=WINDOWS):
    dest = Path(dest).resolve()
    dest.mkdir(parents=True, exist_ok=True)
    target = dest / filename(name, windows)
    if windows:
        cc = [sys.executable, "-m", "ziglang", "cc", "-target", "x86_64-windows-gnu"]
    elif shutil.which("cc") and not os.getenv("PROXI_USE_ZIG"):
        cc = ["cc"]
    else:
        cc = [sys.executable, "-m", "ziglang", "cc"]
    with tempfile.TemporaryDirectory() as work:
        include = Path(work)
        for header in "kernel device sys/printk sys/time_units sys/crc sys/reboot input/input display/mb_display bluetooth/bluetooth bluetooth/conn bluetooth/gatt bluetooth/hci bluetooth/services/nus drivers/adc drivers/gpio drivers/pwm drivers/sensor drivers/i2c drivers/flash settings/settings storage/flash_map".split():
            stub = include / "zephyr" / (header + ".h")
            stub.parent.mkdir(exist_ok=True, parents=True)
            stub.touch()
        flags = ["-std=gnu11", "-O1", "-I", str(include), "-I", str(SOURCE)]
        if name == "virtual-proxi":
            vp = PROJECT / "tests" / "virtual"
            flags += [
                "-I",
                str(vp),
                "-include",
                str(vp / "zephyr_host.h"),
                "-DCONFIG_SOC_FLASH_NRF_RADIO_SYNC_TICKER=1",
                "-DBUILD_NUMBER=57",
                "-pthread",
                "-Wno-address-of-packed-member",
                "-UNDEBUG",
            ]
            files = [
                vp / (n + ".c")
                for n in "scheduler entry controller hardware runner".split()
            ]
            sources = "robot_state reset_trace sensors heading_filter mag_model mag_service mag_fft fft_service sound_bank orientation mahony_filter serial_output smp_bt ble_output keyboard_hid telemetry hid_parser motor_driver audio bench dance yaw_controller ir_sensors ir_range ir_profile autonomous_nav nav_core boot_control ota_update sysid"
            files.extend(SOURCE / (n + ".c") for n in sources.split())
        else:
            flags += ["-shared"] + (
                ["-Wl,--export-all-symbols"] if windows else ["-fPIC"]
            )
            files = [SOURCE / file for file in PARTS[name]]
        subprocess.run(
            cc + flags + list(map(str, files)) + ["-lm", "-o", str(target)],
            check=True,
            timeout=360,
        )
    return target


def library(name):
    if FROZEN or WINDOWS or (NATIVE / ".use-prebuilt").exists():
        path = NATIVE / filename(name)
        if not path.is_file():
            raise FileNotFoundError(
                f"Missing native library {name}. Run desktop setup again."
            )
        return ctypes.CDLL(str(path))
    with tempfile.TemporaryDirectory() as tmp:
        return ctypes.CDLL(str(compile_helper(name, tmp)))


if __name__ == "__main__":
    for key in (*PARTS, "virtual-proxi"):
        print(
            compile_helper(
                key,
                sys.argv[1] if len(sys.argv) > 1 else NATIVE,
                WINDOWS or "--windows" in sys.argv,
            ),
            flush=True,
        )
